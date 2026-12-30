/*------------------------------------------------------------------------------
* fc_standin.c : a spare Pico 2 W playing the flight controller, for the bench
*
* In the drone, corrections go ground -> light controller -> flight controller
* -> RTK board. This stands in for everything before the RTK board: it takes the
* corrections off the caster over Wi-Fi and hands them on the way ArduPilot does
* (port/fc_model.h), and it reads the position back and reports it.
*
*   UART1  GP4 -> RTK board GP5 (FC_TX on J1)    115200, raw RTCM3
*          GP5 <- RTK board GP4 (FC_RX on J1)    115200, NMEA
*          GND -- GND
*
* LED: off = no Wi-Fi, 2 flashes/s = no corrections from the caster, 10/s = not
* fixed (or the RTK board is silent), on = the RTK board reports a fix.
*
* USB: one "P," line per position, and a status line a second.
*-----------------------------------------------------------------------------*/
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/binary_info.h"
#include "hardware/irq.h"
#include "hardware/uart.h"

#include "fc_model.h"
#include "ntrip_client.h"
#include "site_config.h"   /* Wi-Fi and caster settings */

#if !defined(WIFI_SSID) || !defined(WIFI_PASSWORD) || !defined(NTRIP_HOST)
#error "set RTKPICO_WIFI_SSID, RTKPICO_WIFI_PASSWORD and RTKPICO_NTRIP_HOST in the environment"
#endif
#ifndef NTRIP_PORT
#define NTRIP_PORT      2101
#endif
#ifndef NTRIP_MOUNT
#define NTRIP_MOUNT     "BASE1"
#endif
#ifndef NTRIP_USER
#define NTRIP_USER      ""
#endif
#ifndef NTRIP_PASSWORD
#define NTRIP_PASSWORD  ""
#endif

#define GPS_UART        uart1
#define GPS_TX_PIN      4
#define GPS_RX_PIN      5
#define GPS_BAUD        115200

typedef struct { volatile uint32_t head, tail, dropped; uint8_t buf[4096]; } ring_t;
static ring_t net, gps_in;

static void put(ring_t *r, uint8_t b)
{
    uint32_t n = (r->head + 1) & (sizeof(r->buf) - 1);
    if (n == r->tail) { r->dropped++; return; }
    r->buf[r->head] = b;
    r->head = n;
}
static bool take(ring_t *r, uint8_t *b)
{
    if (r->tail == r->head) return false;
    *b = r->buf[r->tail];
    r->tail = (r->tail + 1) & (sizeof(r->buf) - 1);
    return true;
}

/* lwIP calls this from an interrupt; the model runs in the main loop only. */
static void on_ntrip(const uint8_t *d, uint16_t n, void *arg)
{
    (void)arg;
    while (n--) put(&net, *d++);
}

static void gps_irq(void)
{
    while (uart_is_readable(GPS_UART)) put(&gps_in, (uint8_t)uart_getc(GPS_UART));
}

static const char *quality_name(const fcm_gps_t *g)
{
    static const char *n[] = {"no fix", "single", "dgps", "?", "FIXED", "float"};
    if (!g->gps_present) return "RTK board silent";
    return g->quality < 6 ? n[g->quality] : "?";
}

int main(void)
{
    ntrip_config_t ncfg;
    absolute_time_t next;
    bool radio, led = false;
    uint8_t b;

    stdio_init_all();
    bi_decl(bi_program_description("Bench stand-in for the flight controller: RTCM3 from Wi-Fi to the RTK board, NMEA back"));
    bi_decl(bi_1pin_with_name(GPS_TX_PIN, "RTK board FC_TX (its GP5)"));
    bi_decl(bi_1pin_with_name(GPS_RX_PIN, "RTK board FC_RX (its GP4)"));

    fcm_reset();
    uart_init(GPS_UART, GPS_BAUD);
    gpio_set_function(GPS_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(GPS_RX_PIN, GPIO_FUNC_UART);
    gpio_pull_up(GPS_RX_PIN);
    uart_set_fifo_enabled(GPS_UART, true);
    irq_set_exclusive_handler(UART1_IRQ, gps_irq);
    irq_set_enabled(UART1_IRQ, true);
    uart_set_irq_enables(GPS_UART, true, false);

    memset(&ncfg, 0, sizeof(ncfg));
    ncfg.wifi_ssid        = WIFI_SSID;
    ncfg.wifi_password    = WIFI_PASSWORD;
    ncfg.host             = NTRIP_HOST;
    ncfg.port             = NTRIP_PORT;
    ncfg.mountpoint       = NTRIP_MOUNT;
    ncfg.user             = NTRIP_USER;
    ncfg.password         = NTRIP_PASSWORD;
    ncfg.stall_timeout_ms = 5000;
    radio = ntrip_client_init(&ncfg, on_ntrip, NULL);

    printf("P,t_ms,utc,quality,sats,hdop,lat,lon,alt,vn,ve,vd,h_acc,v_acc,corr_age\n");
    next = make_timeout_time_ms(1000);
    for (;;) {
        uint32_t now = to_ms_since_boot(get_absolute_time());
        const ntrip_status_t *ns = ntrip_client_status();
        const fcm_gps_t *g = fcm_gps();
        bool on;

        while (take(&net, &b)) fcm_rtcm_byte(b);
        while (uart_is_writable(GPS_UART) && fcm_next_tx(&b)) uart_putc_raw(GPS_UART, b);
        while (take(&gps_in, &b)) {
            if (fcm_nmea_byte(b, now) && g->quality) {
                printf("P,%lu,%s,%u,%u,%.2f,%.8f,%.8f,%.3f,%.2f,%.2f,%.2f,%.3f,%.3f,%.1f\n",
                       (unsigned long)now, g->utc, g->quality, g->sats, g->hdop,
                       g->lat, g->lon, g->alt, (double)g->vn, (double)g->ve,
                       (double)g->vd, (double)g->h_acc, (double)g->v_acc, g->corr_age);
            }
        }
        fcm_poll(now);

        if (radio) {
            ntrip_client_poll();
            on = !ns->wifi_up             ? false :
                 !ntrip_client_streaming() ? now / 250 % 2 :
                 g->quality != 4           ? now / 50 % 2 : true;
            if (on != led) ntrip_client_led(led = on);
        }

        if (time_reached(next)) {
            const fcm_stats_t *s = fcm_stats();
            next = make_timeout_time_ms(1000);
            printf("%s, %u sats | wifi %s %ld dBm, caster %s, %lu reconnects | "
                   "rtcm in %lu msgs, bad %lu | sent %lu, dropped %lu full %lu long "
                   "%lu no gps | nmea %lu epochs, %lu bad, gps lost %lu | rings %lu %lu\n",
                   quality_name(g), g->sats, ns->wifi_up ? "up" : "DOWN",
                   (long)(ns->rssi_valid ? ns->rssi : 0),
                   ntrip_client_streaming() ? "streaming" : ns->status,
                   (unsigned long)ns->reconnects, (unsigned long)s->rtcm_msgs,
                   (unsigned long)s->rtcm_crc, (unsigned long)s->sent,
                   (unsigned long)s->drop_full, (unsigned long)s->drop_long,
                   (unsigned long)s->drop_no_gps, (unsigned long)s->epochs,
                   (unsigned long)s->nmea_bad, (unsigned long)s->gps_lost,
                   (unsigned long)net.dropped, (unsigned long)gps_in.dropped);
        }
    }
}
