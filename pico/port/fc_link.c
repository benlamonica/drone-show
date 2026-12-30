/*------------------------------------------------------------------------------
* fc_link.c : see fc_link.h
*-----------------------------------------------------------------------------*/
#include "fc_link.h"
#include "nmea_out.h"
#include <string.h>
#ifdef PICO_BUILD
#include "pico/stdlib.h"
#include "hardware/irq.h"
#include "rtk_platform.h"
#endif

/* Corrections: written by the UART interrupt, read by the main loop, which can
 * be inside rtkpos() for ~100 ms. That is 1.2 KB at 115200 baud. */
#define RX_RING 8192                     /* powers of two */
#define TX_RING 1024                     /* three epochs */

static uint8_t rx_buf[RX_RING], tx_buf[TX_RING];
static volatile uint32_t rx_head, rx_tail;
static uint32_t tx_head, tx_tail;        /* main loop only */
static fclink_stats_t st;
static double   geoid_sep_;
static uint32_t last_sol_ms, last_nofix_ms;
static bool     have_sol;

void fclink_reset(double geoid_sep)
{
    memset(&st, 0, sizeof(st));
    rx_head = rx_tail = tx_head = tx_tail = 0;
    last_sol_ms = last_nofix_ms = 0;
    have_sol = false;
    geoid_sep_ = geoid_sep;
}

void fclink_rx(uint8_t b)
{
    uint32_t h = rx_head, n = (h + 1) & (RX_RING - 1);
    st.rx_bytes++;
    if (n == rx_tail) { st.rx_dropped++; return; }
    rx_buf[h] = b;
    rx_head = n;
}

bool fclink_next_rtcm(uint8_t *b)
{
    uint32_t t = rx_tail;
    if (t == rx_head) return false;
    *b = rx_buf[t];
    rx_tail = (t + 1) & (RX_RING - 1);
    return true;
}

bool fclink_corrections(uint32_t now_ms)
{
    return st.rx_bytes && (int32_t)(now_ms - st.last_rx_ms) < FCLINK_CORR_TIMEOUT_MS;
}

/* Whole epochs only: half a sentence would cost the next one too. */
static bool tx_put(const char *s, int n)
{
    uint32_t used = (tx_head - tx_tail) & (TX_RING - 1);
    if (n <= 0) return false;
    if (used + (uint32_t)n >= TX_RING) { st.tx_dropped++; return false; }
    for (int i = 0; i < n; i++) {
        tx_buf[tx_head] = (uint8_t)s[i];
        tx_head = (tx_head + 1) & (TX_RING - 1);
    }
    return true;
}

bool fclink_next_tx(uint8_t *b)
{
    if (tx_tail == tx_head) return false;
    *b = tx_buf[tx_tail];
    tx_tail = (tx_tail + 1) & (TX_RING - 1);
    return true;
}

void fclink_solution(const rtk_t *rtk, uint32_t now_ms)
{
    char s[NMEA_EPOCH_MAX];
    nav_report_t r;

    if (!nav_report(&r, rtk, geoid_sep_)) return;
    last_sol_ms = now_ms;
    have_sol = true;
    if (tx_put(s, nmea_epoch(s, sizeof(s), &r))) st.epochs++;
}

void fclink_poll(uint32_t now_ms)
{
    static uint32_t seen;
    char s[NMEA_EPOCH_MAX];

    if (st.rx_bytes != seen) { seen = st.rx_bytes; st.last_rx_ms = now_ms; }
    if (have_sol && now_ms - last_sol_ms < FCLINK_SOL_TIMEOUT_MS) return;
    have_sol = false;
    if (now_ms - last_nofix_ms < FCLINK_NOFIX_PERIOD_MS) return;
    last_nofix_ms = now_ms;
    if (tx_put(s, nmea_no_fix(s, sizeof(s)))) st.nofix_epochs++;
}

const fclink_stats_t *fclink_stats(void) { return &st; }

#ifdef PICO_BUILD
static uart_inst_t *uart_;

static void rx_irq(void)
{
    while (uart_is_readable(uart_)) {
        uint32_t dr = uart_get_hw(uart_)->dr;
        if (dr & (UART_UARTDR_OE_BITS | UART_UARTDR_BE_BITS |
                  UART_UARTDR_PE_BITS | UART_UARTDR_FE_BITS)) st.rx_errors++;
        fclink_rx((uint8_t)dr);
    }
}

void fclink_uart_init(uart_inst_t *u, unsigned tx_pin, unsigned rx_pin,
                      uint32_t baud)
{
    unsigned irq = UART_IRQ_NUM(u);
    uart_ = u;
    uart_init(u, baud);
    gpio_set_function(tx_pin, UART_FUNCSEL_NUM(u, tx_pin));
    gpio_set_function(rx_pin, UART_FUNCSEL_NUM(u, rx_pin));
    gpio_pull_up(rx_pin);                /* idle, not break, when unplugged */
    uart_set_fifo_enabled(u, true);
    irq_set_exclusive_handler(irq, rx_irq);
    irq_set_enabled(irq, true);
    uart_set_irq_enables(u, true, false);
}

void fclink_uart_poll(uint32_t now_ms)
{
    uint8_t b;
    fclink_poll(now_ms);
    while (uart_is_writable(uart_) && fclink_next_tx(&b)) uart_putc_raw(uart_, b);
}
#endif
