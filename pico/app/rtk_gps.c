/*------------------------------------------------------------------------------
* rtk_gps.c : the RTK GPS firmware, as it flies
*
* A raw-capable u-blox receiver on one side, a flight controller GPS port on the
* other, and no radio: corrections reach this board only through the flight
* controller. Runs on a Pico 2, a Pico 2 W (its wireless chip stays off) and the
* board in hardware/rtk-gps.
*
*   UART0  GP0 -> receiver RX, GP1 <- receiver TX      230400, UBX
*   UART1  GP4 -> flight controller RX                 115200, NMEA
*          GP5 <- flight controller TX                 115200, raw RTCM3
*
*   ground --MAVLink GPS_RTCM_DATA--> light controller --> flight controller
*          --RTCM3--> this board --NMEA--> flight controller
*
* ArduPilot: SERIALn_PROTOCOL 5, SERIALn_BAUD 115, GPS1_TYPE 5 (NMEA).
* For the bench, app/fc_standin.c plays the flight controller.
*-----------------------------------------------------------------------------*/
#include <stdio.h>
#include "pico/stdlib.h"
#include "pico/binary_info.h"
#include "hardware/irq.h"
#include "hardware/uart.h"

#include "fc_link.h"
#include "rover_cfg.h"
#include "rtk_engine.h"
#include "rtk_platform.h"

#define ROVER_UART       uart0
#define ROVER_TX_PIN     0
#define ROVER_RX_PIN     1
#define ROVER_BAUD       230400
#define FC_UART          uart1
#define FC_TX_PIN        4
#define FC_RX_PIN        5
#define FC_BAUD          115200
#define SOLUTION_RATE_HZ 5

/* Ellipsoid minus sea level at the flying site, metres. */
#ifndef GEOID_SEP
#define GEOID_SEP        0.0
#endif

/* The Pico 2 W's LED hangs off its wireless chip, which stays off here, so that
 * board shows nothing. The Pico 2 and the RTK board have theirs on GP25. */
#if !defined(STATUS_LED_PIN) && defined(PICO_DEFAULT_LED_PIN)
#define STATUS_LED_PIN PICO_DEFAULT_LED_PIN
#endif

/* Main loop can be inside rtkpos() for ~100 ms: 2.3 KB at 230400 baud. */
#define RB_SIZE 8192
static uint8_t rb[RB_SIZE];
static volatile uint32_t rb_head, rb_tail, rb_dropped;

static void rover_irq(void)
{
    while (uart_is_readable(ROVER_UART)) {
        uint8_t b = (uint8_t)uart_getc(ROVER_UART);
        uint32_t n = (rb_head + 1) & (RB_SIZE - 1);
        if (n == rb_tail) { rb_dropped++; continue; }
        rb[rb_head] = b;
        rb_head = n;
    }
}

static rtkeng_t eng;                 /* ~190 KB: never on a stack */
static uint32_t last_sol_ms;

/* off: no power; 2 flashes/s: no corrections; 10/s: corrections, not fixed yet;
 * on: fixed and current. */
static const char *update_led(uint32_t now)
{
    bool corr  = fclink_corrections(now);
    bool ready = corr && last_sol_ms && now - last_sol_ms < 3000 &&
                 eng.rtk.sol.stat == SOLQ_FIX;
#ifdef STATUS_LED_PIN
    gpio_put(STATUS_LED_PIN, ready || (corr ? now / 50 : now / 250) % 2);
#endif
    return ready ? "fixed" : corr ? "converging" : "no corrections";
}

int main(void)
{
    rtkeng_cfg_t cfg;
    absolute_time_t next;
    uint8_t b;

    stdio_init_all();
    rtkpico_perf_init();
    bi_decl(bi_program_description("RTK GPS: RTCM3 in and NMEA out on the flight controller's GPS port"));
    bi_decl(bi_1pin_with_name(ROVER_TX_PIN, "receiver RX"));
    bi_decl(bi_1pin_with_name(ROVER_RX_PIN, "receiver TX"));
    bi_decl(bi_1pin_with_name(FC_TX_PIN, "flight controller RX (NMEA)"));
    bi_decl(bi_1pin_with_name(FC_RX_PIN, "flight controller TX (RTCM3)"));

#ifdef STATUS_LED_PIN
    gpio_init(STATUS_LED_PIN);
    gpio_set_dir(STATUS_LED_PIN, GPIO_OUT);
#endif

    rtkeng_default_cfg(&cfg);
    cfg.mode     = PMODE_KINEMA;
    cfg.base_fmt = RTKENG_BASE_RTCM3;    /* base position from RTCM 1005 */
    cfg.dynamics = 0;
    if (!rtkeng_init(&eng, &cfg)) {
        for (;;) { printf("rtkeng_init failed\n"); sleep_ms(1000); }
    }

    fclink_reset(GEOID_SEP);
    fclink_uart_init(FC_UART, FC_TX_PIN, FC_RX_PIN, FC_BAUD);

    uart_init(ROVER_UART, ROVER_BAUD);
    gpio_set_function(ROVER_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(ROVER_RX_PIN, GPIO_FUNC_UART);
    uart_set_fifo_enabled(ROVER_UART, true);
    /* Before the interrupt: this does its own blocking I/O and baud changes. */
    rover_cfg_apply(ROVER_UART, ROVER_BAUD, SOLUTION_RATE_HZ);
    irq_set_exclusive_handler(UART0_IRQ, rover_irq);
    irq_set_enabled(UART0_IRQ, true);
    uart_set_irq_enables(ROVER_UART, true, false);

    next = make_timeout_time_ms(1000);
    for (;;) {
        uint32_t now = rtkpico_tick_ms();
        const char *led;

        /* Corrections first, so they are in place for the epoch that uses them. */
        while (fclink_next_rtcm(&b)) rtkeng_base_byte(&eng, b);
        while (rb_tail != rb_head) {
            b = rb[rb_tail];
            rb_tail = (rb_tail + 1) & (RB_SIZE - 1);
            if (rtkeng_rover_byte(&eng, b) == RTKENG_SOLUTION) {
                last_sol_ms = rtkpico_tick_ms();
                fclink_solution(&eng.rtk, last_sol_ms);
                break;                       /* send it before the next epoch */
            }
        }
        now = rtkpico_tick_ms();
        fclink_uart_poll(now);
        led = update_led(now);

        if (time_reached(next)) {
            const fclink_stats_t *fs = fclink_stats();
            next = make_timeout_time_ms(1000);
            printf("%s | stat=%d ns=%d age=%.1f ratio=%.1f | sol=%lu fix=%lu "
                   "float=%lu | rtkpos %lu/%lu us | rover lost %lu\n",
                   led, eng.rtk.sol.stat, eng.rtk.sol.ns,
                   (double)eng.rtk.sol.age, (double)eng.rtk.sol.ratio,
                   (unsigned long)eng.stats.solutions,
                   (unsigned long)eng.stats.n_fix, (unsigned long)eng.stats.n_float,
                   (unsigned long)eng.stats.last_us, (unsigned long)eng.stats.max_us,
                   (unsigned long)rb_dropped);
            printf("  fc link: rtcm in %lu B, %lu base epochs, lost %lu, line errors %lu"
                   " | nmea out %lu epochs, %lu without a fix, dropped %lu\n",
                   (unsigned long)fs->rx_bytes, (unsigned long)eng.stats.base_epochs,
                   (unsigned long)fs->rx_dropped, (unsigned long)fs->rx_errors,
                   (unsigned long)fs->epochs, (unsigned long)fs->nofix_epochs,
                   (unsigned long)fs->tx_dropped);
        }
    }
}
