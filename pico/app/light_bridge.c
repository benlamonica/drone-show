/*------------------------------------------------------------------------------
* light_bridge.c : flight firmware for the light controller
*
*   ground (UDP 14550, Wi-Fi) <-> light bridge <-> ArduPilot (UART0, 460800)
*
*   - Forwards MAVLink both ways. Traffic addressed to other drones is dropped
*     before the UART; untargeted traffic (RTCM, heartbeats) always passes.
*   - Consumes light commands and drives the four LED channels:
*       LED_CONTROL (#186) from the ground, addressed to us or to all
*       DEBUG_VECT "rgb" from the FC (Skybrush show firmware)
*       the web page (http://<ip>/)
*   - Owns the drone's MAVLink system id: stored here, written to the FC's
*     MAV_SYSID (or SYSID_THISMAV) and applied by rebooting the FC, only while
*     it is disarmed.
*   - Speaks for itself as component 25 (MAV_COMP_ID_USER1) with the same
*     system id: a heartbeat, LEDTEMP / LEDPWR / LEDDRT named values and
*     STATUSTEXT warnings when temperature derating starts or cuts the LEDs.
*   - Announces itself to the other light controllers (UDP 14560) so id
*     clashes show up on the web page and the status LED.
*   - Two automatic colour modes on top of whatever else is showing: a
*     colour cycle (web page / LED_CONTROL 250) and direction mode, red flying
*     away from home and blue towards it (an RC switch, the web page or
*     LED_CONTROL 251); see port/light_modes.h.
*   - Updates its own firmware over Wi-Fi (POST /api/ota) into the other A/B
*     slot, and only keeps the new image once it has proved healthy; see
*     port/light_ota.h.
*
* GP0 = UART0 TX to the FC, GP1 = UART0 RX from the FC. See pico/README.md.
*-----------------------------------------------------------------------------*/
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/binary_info.h"
#include "pico/cyw43_arch.h"
#include "hardware/uart.h"
#include "hardware/irq.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "lwip/udp.h"
#include "lwip/ip.h"
#include "lwip/ip_addr.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "lwip/raw.h"
#include "lwip/icmp.h"
#include "lwip/inet_chksum.h"
#if LWIP_MDNS_RESPONDER
#include "lwip/apps/mdns.h"
#include "mdns_light.h"
#endif
#include "cyw43.h"

#include "mavlink_min.h"
#include "mav_route.h"
#include "light_model.h"
#include "light_pwm.h"
#include "light_cfg.h"
#include "http_srv.h"
#include "light_ota.h"
#include "light_modes.h"
#include "wifi_mgr.h"
#include "dhcp_srv.h"
#include <stdlib.h>

/* The built-in network: the factory default, always tried after the
 * networks stored from the web page (see port/wifi_mgr.h). */
#if !defined(WIFI_SSID) || !defined(WIFI_PASSWORD)
#error "Configure with -DRTKPICO_WIFI_SSID=... -DRTKPICO_WIFI_PASSWORD=..."
#endif
/* Setup hotspot, started when no known network can be joined for 2 minutes. */
#define AP_PASSWORD      "lightsetup"
#ifndef LIGHT_FW_VERSION
#define LIGHT_FW_VERSION "dev"
#endif

/* --- wiring and protocol --------------------------------------------------- */
#define FC_UART          uart0
#define FC_UART_IRQ      UART0_IRQ
#define FC_TX_PIN        0
#define FC_RX_PIN        1
#ifndef FC_BAUD
#define FC_BAUD          460800
#endif

#define MAVLINK_UDP_PORT 14550
#define HELLO_PORT       14560
#define HTTP_PORT        80
#define GCS_TIMEOUT_MS   10000      /* ground stations heartbeat at 1 Hz        */
#define FC_TIMEOUT_MS    3000
#define SHOW_TIMEOUT_MS  2000       /* Skybrush stream stops -> go dark          */
#define HELLO_PERIOD_MS  2000
#define FLEET_MAX        64
#define FLEET_EXPIRE_MS  10000

#define OUR_COMPID       25         /* MAV_COMP_ID_USER1                         */
#define MAV_TYPE_ONBOARD_CONTROLLER 18
#define MAV_AUTOPILOT_INVALID       8
#define MAV_TYPE_GCS                6
#define MAV_COMP_ID_UDP_BRIDGE    240
#define MAV_STATE_ACTIVE            4
#define MAV_MODE_FLAG_SAFETY_ARMED  128

#define MSG_PARAM_VALUE        22
#define MSG_PARAM_SET          23
#define MSG_COMMAND_LONG       76
#define MSG_NAMED_VALUE_FLOAT 251
#define MSG_STATUSTEXT        253
#define MSG_NAMED_VALUE_INT   252
#define CRC_NAMED_VALUE_INT    44
#define MAV_CMD_SET_MESSAGE_INTERVAL 511
#define MAV_CMD_REQUEST_MESSAGE      512
#define CRC_PARAM_SET         168
#define CRC_COMMAND_LONG      152
#define CRC_NAMED_VALUE_FLOAT 170
#define CRC_STATUSTEXT         83
#define MSG_RADIO_STATUS      109
#define MSG_PARAM_REQUEST_READ 20
#define CRC_PARAM_REQUEST_READ 214

/* Wi-Fi link failsafe. While the link is good the board sends the FC a GCS
 * heartbeat once a second; when it goes bad the heartbeats stop and the FC's
 * own GCS failsafe (FS_GCS_ENABLE, after FS_GCS_TIMEOUT) does RTL, or Land
 * without home. "Good": joined, and in the last LINK_OK_MS the gateway
 * answered a ping or a datagram came from the ground station. */
#define LINK_PROBE_MS    500
#define LINK_OK_MS      1500
#define LINK_HB_MS      1000
#define LINK_PROBE_ID   0x4C46       /* "LF": our echo requests' id */
#define LINK_SIM_MAX_S   120
#define CRC_RADIO_STATUS      185
#define MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN 246
#define MAV_PARAM_TYPE_INT16    4

#define TEST_STEP_MS     250        /* self-test: R, G, B, W                     */
#ifndef LIGHT_BOOT_TEST
#define LIGHT_BOOT_TEST  1          /* 0: skip the self-test at power-up         */
#endif
#define TEST_DUTY        0.05f

#define RING_SIZE 8192              /* power of two */

/* Wi-Fi update: a trial image is accepted once Wi-Fi is up and the main loop
 * has run this long. The boot ROM's trial watchdog is 16.7 s. */
#define OTA_HEALTHY_MS   5000
#define ARMED_RECENT_MS  60000      /* refuse updates this long after seeing "armed" */
#ifndef LIGHT_OTA_TEST_NO_BUY
#define LIGHT_OTA_TEST_NO_BUY 0     /* test build: never accept a trial (rollback test) */
#endif

/* --- rings ------------------------------------------------------------------ */
typedef struct { uint8_t buf[RING_SIZE]; volatile uint32_t head, tail; } ring_t;
static inline uint32_t ring_used(const ring_t *r) { return (r->head - r->tail) & (RING_SIZE - 1); }
static inline uint32_t ring_free(const ring_t *r) { return RING_SIZE - 1 - ring_used(r); }
static inline void ring_put(ring_t *r, uint8_t b)
{
    r->buf[r->head] = b;
    r->head = (r->head + 1) & (RING_SIZE - 1);
}
static inline bool ring_get(ring_t *r, uint8_t *b)
{
    uint32_t t = r->tail;
    if (t == r->head) return false;
    *b = r->buf[t];
    r->tail = (t + 1) & (RING_SIZE - 1);
    return true;
}
static ring_t from_fc;       /* UART IRQ -> main loop */
static ring_t to_fc;         /* lwIP callback and main loop -> main loop */

/* Whole frames or nothing. Called from lwIP's context; the main loop wraps its
 * own calls in an interrupt-off section so the two producers never interleave. */
static bool to_fc_push(const uint8_t *d, uint16_t n)
{
    if (ring_free(&to_fc) < n) return false;
    for (uint16_t i = 0; i < n; i++) ring_put(&to_fc, d[i]);
    return true;
}
static bool to_fc_push_main(const uint8_t *d, uint16_t n)
{
    uint32_t s = save_and_disable_interrupts();
    bool ok = to_fc_push(d, n);
    restore_interrupts(s);
    return ok;
}

/* --- state ------------------------------------------------------------------- */
static light_cfg_t   cfg;
static light_model_t model;
static uint8_t       mac[6];
static char          mac_str[18], hostname[24], alias_name[24];
static mav_tx_t      tx;

/* Also the LEDMODE value sent to the ground (NAMED_VALUE_INT). */
typedef enum { SRC_NONE, SRC_SHOW, SRC_GCS, SRC_WEB, SRC_TEST, SRC_DEMO, SRC_DIRECTION } light_src_t;
static const char *const SRC_NAME[] = { "none", "Skybrush (FC)", "LED_CONTROL", "web page", "self-test",
                                        "colour cycle", "direction" };
static light_src_t   light_src;

/* Layers, highest first: direction mode (switch, web or LED_CONTROL 251),
 * the colour cycle, then the base colour from the show, LED_CONTROL or the
 * web page. The base is remembered so it comes back when a mode ends. */
static light_cmd_t   base_cmd = { .has_w = true };
static light_src_t   base_src;
static bool          demo_on;
static uint8_t       demo_bright = 64;
static uint32_t      demo_period_ms = 10000, demo_t0;
static bool          dir_forced;           /* web page or LED_CONTROL 251 */
static dir_input_t   dir_in;
static dir_state_t   dir_st;
static uint16_t      rc_us;                /* the switch channel, last seen */
static uint32_t      rc_ms, gpi_count, rc_count, home_ms;
static dir_input_t   dir_sim;              /* bench preview, /api/dirsim  */
static uint32_t      dir_sim_until;
static bool          dir_was_active;
#define DIR_SIM_MS   15000
static uint32_t      show_last_ms, test_start_ms, web_last_ms;
#define WEB_HOLD_MS     30000      /* web colour wins over the show this long */
static bool          test_running;

/* commands handed from lwIP's context to the main loop */
static volatile uint32_t pend_seq;
static light_cmd_t       pend_cmd;
static volatile light_src_t pend_src;
static uint32_t          applied_seq;
static volatile bool     pend_test, pend_cal, pend_cal_save, pend_sysid;
static light_cal_t       pend_cal_val;
static volatile uint8_t  pend_sysid_val;
static volatile bool     pend_dir, pend_dir_save;
typedef enum { WIFI_OP_NONE, WIFI_OP_ADD, WIFI_OP_TEST, WIFI_OP_REMOVE, WIFI_OP_HOTSPOT } wifi_op_t;
static volatile wifi_op_t pend_wifi;
static wifi_net_t        pend_wifi_net;
static volatile uint32_t pend_wifi_ms;
static light_cfg_t       pend_dir_cfg;
static const char       *save_status = "";

/* flight controller */
static uint8_t  fc_sysid;
static bool     fc_armed;
static uint32_t fc_hb_ms;
static bool     fc_seen;
static uint32_t fc_armed_ms;        /* last time a heartbeat said armed */
static float    fc_param_val = -1;
static char     fc_param_name[17];
static uint32_t fc_param_ms;

/* ground station (guarded by the lwIP lock) */
static struct udp_pcb *pcb, *hello_pcb;
static ip_addr_t gcs_ip;
static u16_t     gcs_port;
static bool      have_gcs;
static uint32_t  gcs_rx_ms;

/* fleet (written from lwIP's context, read by the HTTP handler in the same
 * context, and by the main loop under the lock) */
typedef struct {
    uint8_t  mac[6], sysid, fc_sysid;
    bool     assigned, used;
    ip_addr_t ip;
    char     host[17];
    uint32_t seen_ms;
} peer_t;
static peer_t fleet[FLEET_MAX];

/* Wi-Fi */
static wifi_mgr_t wm;
static char     ap_ssid[33];
static uint32_t page_ms;            /* last web request, keeps the hotspot up */
static char     wifi_msg[96] = "";  /* result of the last network change     */
static int32_t  rssi;
static char     ip_str[16] = "-";

/* sysid sync */
typedef enum { SYNC_IDLE, SYNC_WAIT_VALUE, SYNC_REBOOTING, SYNC_FAILED } sync_state_t;
static sync_state_t sync_state;
static int      sync_name, sync_attempts;
static uint32_t sync_t0;
static const char *sync_status = "starting";
static const char *const SYSID_PARAMS[] = { "MAV_SYSID", "SYSID_THISMAV" };

/* counters */
static volatile uint32_t fc_rx_bytes, fc_rx_dropped;
static volatile uint32_t net_rx_dgrams, net_rx_ignored, net_to_fc, net_to_fc_full, net_dropped_other;
/* Link quality for RADIO_STATUS, updated in on_udp: ground datagrams and LED
 * commands this second, and the longest gap between ground datagrams. */
static volatile uint32_t gnd_last_ms, gnd_gap_max_ms, gnd_dgrams_s, gnd_led_s;
/* Link failsafe state (see LINK_*). probe_ok_ms is written in lwIP context. */
static struct raw_pcb   *probe_pcb;
static volatile uint32_t probe_ok_ms;
static uint16_t          probe_seq;
static uint32_t          probe_sent;
static volatile uint32_t probe_replies;
static bool              link_ok;
static uint32_t          link_change_ms, link_hb_count, link_sim_until;
static uint8_t           gcs_sysid = 255;       /* the FC's MAV_GCS_SYSID      */
static bool              gcs_sysid_known;
static uint32_t          gcs_sysid_req_ms, gcs_sysid_tries;
static mav_tx_t          link_tx;
static volatile int8_t   pend_link_on = -1;     /* web: 0/1 to set and save    */
static volatile int32_t  pend_link_sim = -1;    /* web: fake loss, s (0 = end) */
static uint32_t fc_frames, fc_to_net, fc_lights;
static volatile uint32_t last_traffic_ms;

static uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }

/* --- UART ------------------------------------------------------------------- */
static void on_uart_rx(void)
{
    while (uart_is_readable(FC_UART)) {
        uint8_t c = (uint8_t)uart_get_hw(FC_UART)->dr;
        fc_rx_bytes++;
        if (ring_free(&from_fc)) ring_put(&from_fc, c); else fc_rx_dropped++;
    }
}

static void fc_uart_init(void)
{
    uart_init(FC_UART, FC_BAUD);
    gpio_set_function(FC_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(FC_RX_PIN, GPIO_FUNC_UART);
    gpio_pull_up(FC_RX_PIN);
    uart_set_hw_flow(FC_UART, false, false);
    uart_set_format(FC_UART, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(FC_UART, true);
    irq_set_exclusive_handler(FC_UART_IRQ, on_uart_rx);
    irq_set_enabled(FC_UART_IRQ, true);
    uart_set_irq_enables(FC_UART, true, false);
}

/* --- network ------------------------------------------------------------------ */
static void subnet_broadcast(ip_addr_t *a)
{
    ip_addr_set_ip4_u32(a, ip4_addr_get_u32(netif_ip4_addr(netif_default)) |
                           ~ip4_addr_get_u32(netif_ip4_netmask(netif_default)));
}

/* On a network or serving the setup hotspot (not mid-join or mid-test). */
static bool net_ok(void)
{
    return wm.test != WM_TEST_RUNNING && (wm.state == WM_UP || wm.state == WM_AP);
}

static bool gcs_live(uint32_t now)
{
    return have_gcs && (uint32_t)(now - gcs_rx_ms) < GCS_TIMEOUT_MS;
}

/* Send one frame to the ground. Without a known ground station only
 * heartbeats are broadcast: with 40 drones, broadcast goes out at basic rates
 * and sustained broadcast traffic would fill the air. Caller holds the lock. */
static void net_send_locked(const uint8_t *d, uint16_t n, bool heartbeat, uint32_t now)
{
    ip_addr_t dst;
    u16_t port;
    if (!net_ok() || !pcb) return;
    if (gcs_live(now)) { dst = gcs_ip; port = gcs_port; }
    else if (heartbeat) { subnet_broadcast(&dst); port = MAVLINK_UDP_PORT; }
    else return;
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, n, PBUF_RAM);
    if (!p) return;
    pbuf_take(p, d, n);
    if (udp_sendto(pcb, p, &dst, port) == ERR_OK) fc_to_net++;
    pbuf_free(p);
}

static void net_send(const uint8_t *d, uint16_t n, bool heartbeat, uint32_t now)
{
    cyw43_arch_lwip_begin();
    net_send_locked(d, n, heartbeat, now);
    cyw43_arch_lwip_end();
}

static uint8_t dgram[1600];

/* Runs in lwIP's context with the lock held. */
static void on_udp(void *arg, struct udp_pcb *pcb_, struct pbuf *p, const ip_addr_t *addr, u16_t port)
{
    (void)arg; (void)pcb_;
    if (!p) return;
    /* Every drone broadcasts heartbeats here; only unicast is ground traffic. */
    if (ip_addr_isbroadcast(ip_current_dest_addr(), ip_current_netif()) || p->tot_len > sizeof(dgram)) {
        net_rx_ignored++;
        pbuf_free(p);
        return;
    }
    uint16_t len = pbuf_copy_partial(p, dgram, p->tot_len, 0), off = 0;
    bool any = false;
    pbuf_free(p);

    uint32_t t = now_ms();
    if (gnd_last_ms && (uint32_t)(t - gnd_last_ms) > gnd_gap_max_ms) gnd_gap_max_ms = t - gnd_last_ms;
    gnd_last_ms = t;
    gnd_dgrams_s++;

    while (off < len) {
        uint16_t fl = mavr_frame_len(dgram + off, (uint16_t)(len - off));
        if (!fl) { off++; continue; }
        if (off + fl > len) break;
        const uint8_t *f = dgram + off;
        light_cmd_t cmd;
        any = true;
        switch (mavr_from_ground(f, fl, cfg.sysid, fc_sysid, &cmd)) {
        case MAVR_FORWARD:
            if (to_fc_push(f, fl)) net_to_fc++; else net_to_fc_full++;
            break;
        case MAVR_LIGHT:
            pend_cmd = cmd;
            pend_src = SRC_GCS;
            pend_seq++;
            gnd_led_s++;
            break;
        case MAVR_DROP:   net_dropped_other++; break;
        case MAVR_IGNORE: break;
        }
        off += fl;
    }
    if (!any) { net_rx_ignored++; return; }
    ip_addr_copy(gcs_ip, *addr);
    gcs_port  = port;
    have_gcs  = true;
    gcs_rx_ms = now_ms();
    net_rx_dgrams++;
    last_traffic_ms = gcs_rx_ms;
}

/* --- fleet announcements ------------------------------------------------------ */
typedef struct __attribute__((packed)) {
    char    magic[4];         /* "LBH1" */
    uint8_t mac[6];
    uint8_t sysid, assigned, fc_sysid, flags;
    char    host[16];
} hello_t;

static void on_hello(void *arg, struct udp_pcb *pcb_, struct pbuf *p, const ip_addr_t *addr, u16_t port)
{
    (void)arg; (void)pcb_; (void)port;
    hello_t h;
    if (!p) return;
    if (p->tot_len != sizeof(h) || pbuf_copy_partial(p, &h, sizeof(h), 0) != sizeof(h) ||
        memcmp(h.magic, "LBH1", 4) || !memcmp(h.mac, mac, 6)) {
        pbuf_free(p);
        return;
    }
    pbuf_free(p);
    uint32_t t = now_ms();
    peer_t *slot = NULL, *oldest = &fleet[0];
    for (int i = 0; i < FLEET_MAX; i++) {
        if (fleet[i].used && !memcmp(fleet[i].mac, h.mac, 6)) { slot = &fleet[i]; break; }
        if (!fleet[i].used && !slot) slot = &fleet[i];
        if (fleet[i].seen_ms < oldest->seen_ms) oldest = &fleet[i];
    }
    if (!slot) slot = oldest;
    memcpy(slot->mac, h.mac, 6);
    slot->sysid = h.sysid;
    slot->assigned = h.assigned;
    slot->fc_sysid = h.fc_sysid;
    ip_addr_copy(slot->ip, *addr);
    memcpy(slot->host, h.host, 16);
    slot->host[16] = 0;
    slot->seen_ms = t;
    slot->used = true;
}

static void send_hello(void)
{
    hello_t h;
    ip_addr_t dst;
    memset(&h, 0, sizeof(h));
    memcpy(h.magic, "LBH1", 4);
    memcpy(h.mac, mac, 6);
    h.sysid = cfg.sysid;
    h.assigned = cfg.assigned;
    h.fc_sysid = fc_seen ? fc_sysid : 0;
    strncpy(h.host, hostname, sizeof(h.host));
    cyw43_arch_lwip_begin();
    if (wm.state == WM_UP && hello_pcb) {
        struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, sizeof(h), PBUF_RAM);
        if (p) {
            pbuf_take(p, &h, sizeof(h));
            subnet_broadcast(&dst);
            udp_sendto(hello_pcb, p, &dst, HELLO_PORT);
            pbuf_free(p);
        }
    }
    cyw43_arch_lwip_end();
}

/* Another live light controller using our id, or NULL. Caller holds the lock. */
static const peer_t *conflict_locked(uint32_t t)
{
    for (int i = 0; i < FLEET_MAX; i++) {
        if (!fleet[i].used || (uint32_t)(t - fleet[i].seen_ms) > FLEET_EXPIRE_MS) continue;
        if (fleet[i].sysid == cfg.sysid) return &fleet[i];
    }
    return NULL;
}

/* --- frames we originate ------------------------------------------------------ */
static void send_ours(uint32_t msgid, uint8_t crc, const uint8_t *pay, uint16_t n,
                      bool to_ground, bool to_fc, uint32_t now)
{
    uint8_t f[MAVLINK_MAX_FRAME];
    uint16_t fl;
    tx.sysid = cfg.sysid;
    tx.compid = OUR_COMPID;
    fl = mav_pack(&tx, f, msgid, crc, pay, n);
    if (to_ground) net_send(f, fl, msgid == MAVLINK_MSG_HEARTBEAT, now);
    if (to_fc) to_fc_push_main(f, fl);
}

static void send_named_float(const char *name, float v, uint32_t now)
{
    uint8_t p[18] = {0};
    memcpy(p, &now, 4);
    memcpy(p + 4, &v, 4);
    strncpy((char *)p + 8, name, 10);
    send_ours(MSG_NAMED_VALUE_FLOAT, CRC_NAMED_VALUE_FLOAT, p, sizeof(p), true, true, now);
}

static void send_statustext(uint8_t severity, const char *text, uint32_t now)
{
    uint8_t p[54] = {0};
    p[0] = severity;
    strncpy((char *)p + 1, text, 50);
    send_ours(MSG_STATUSTEXT, CRC_STATUSTEXT, p, sizeof(p), true, true, now);
}

static void send_heartbeat(uint32_t now)
{
    uint8_t p[9];
    uint16_t n = mav_build_heartbeat(p, MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID,
                                     0, 0, MAV_STATE_ACTIVE);
    send_ours(MAVLINK_MSG_HEARTBEAT, MAVLINK_CRC_HEARTBEAT, p, n, true, false, now);
}

static void send_param_set(const char *name, float value, uint32_t now)
{
    uint8_t p[23] = {0};
    memcpy(p, &value, 4);
    p[4] = fc_sysid;
    p[5] = 1;                           /* MAV_COMP_ID_AUTOPILOT1 */
    strncpy((char *)p + 6, name, 16);
    p[22] = MAV_PARAM_TYPE_INT16;
    send_ours(MSG_PARAM_SET, CRC_PARAM_SET, p, sizeof(p), false, true, now);
}

static void send_reboot(uint32_t now)
{
    uint8_t p[33] = {0};
    float one = 1.0f;
    uint16_t cmd = MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN;
    memcpy(p, &one, 4);                 /* param1 = 1: reboot the autopilot */
    memcpy(p + 28, &cmd, 2);
    p[30] = fc_sysid;
    p[31] = 1;
    send_ours(MSG_COMMAND_LONG, CRC_COMMAND_LONG, p, sizeof(p), false, true, now);
}

/* Once a second, RADIO_STATUS to the FC, which logs it as RAD (with the PM
 * bit in LOG_BITMASK), and to the ground station, which shows the signal.
 * Fields, as they show in the log:
 *   RSSI, RemRSSI  Wi-Fi signal in SiK radio units, dBm = RSSI / 1.9 - 127
 *                  (141 = -53 dBm), so QGC shows the right dBm; 255 = not joined
 *   TxBuf          free space in the FC->Wi-Fi buffer, %. ArduPilot slows its
 *                  telemetry below 50, so this is real flow control
 *   Noise          LED commands received from the ground in the last second
 *   RemNoise       datagrams received from the ground in the last second
 *   RxErrors       packets dropped so far, both directions (wraps at 65535)
 *   Fixed          longest gap between ground datagrams in the last second, ms
 *                  (65535: nothing from the ground for that long) */
static void send_radio_status(uint32_t now)
{
    uint32_t gap, dg, led, drops;
    cyw43_arch_lwip_begin();
    gap = gnd_gap_max_ms;
    if (gnd_last_ms && (uint32_t)(now - gnd_last_ms) > gap) gap = now - gnd_last_ms;
    if (!gnd_last_ms) gap = 65535;
    dg = gnd_dgrams_s; led = gnd_led_s;
    gnd_gap_max_ms = gnd_dgrams_s = gnd_led_s = 0;
    drops = net_to_fc_full + fc_rx_dropped;
    cyw43_arch_lwip_end();

    int32_t r = (rssi + 127) * 19 / 10;
    uint8_t sig = wm.state != WM_UP ? 255 : (uint8_t)(r < 0 ? 0 : r > 254 ? 254 : r);
    uint8_t p[9];
    uint16_t e = (uint16_t)drops, fx = (uint16_t)(gap > 65535 ? 65535 : gap);
    memcpy(p, &e, 2);
    memcpy(p + 2, &fx, 2);
    p[4] = sig;
    p[5] = sig;
    p[6] = (uint8_t)(100u * ring_free(&from_fc) / (RING_SIZE - 1));
    p[7] = (uint8_t)(led > 254 ? 254 : led);
    p[8] = (uint8_t)(dg > 254 ? 254 : dg);
    send_ours(MSG_RADIO_STATUS, CRC_RADIO_STATUS, p, sizeof(p), true, true, now);
}

/* --- Wi-Fi link failsafe -------------------------------------------------------- */
/* lwIP context: our echo replies from the gateway mark the link alive. */
static u8_t on_probe(void *arg, struct raw_pcb *pcb, struct pbuf *p, const ip_addr_t *addr)
{
    (void)arg; (void)pcb; (void)addr;
    uint8_t b[68];
    uint16_t n = pbuf_copy_partial(p, b, sizeof(b), 0);
    if (n < 28) return 0;
    uint16_t hl = (uint16_t)((b[0] & 0x0F) * 4);
    if (hl < 20 || hl + 8 > n) return 0;
    const uint8_t *e = b + hl;
    if (e[0] != ICMP_ER || ((e[4] << 8) | e[5]) != LINK_PROBE_ID) return 0;   /* not ours */
    probe_ok_ms = now_ms();
    probe_replies++;
    pbuf_free(p);
    return 1;
}

/* Ping the gateway. Call with the lwIP lock held. */
static void probe_send_locked(void)
{
    struct netif *nf = &cyw43_state.netif[CYW43_ITF_STA];
    const ip4_addr_t *gw = netif_ip4_gw(nf);
    if (!probe_pcb) {
        probe_pcb = raw_new(IP_PROTO_ICMP);
        if (!probe_pcb) return;
        raw_recv(probe_pcb, on_probe, NULL);
    }
    if (!netif_is_up(nf) || ip4_addr_isany(gw)) return;
    struct pbuf *p = pbuf_alloc(PBUF_IP, (u16_t)(sizeof(struct icmp_echo_hdr) + 8), PBUF_RAM);
    if (!p) return;
    struct icmp_echo_hdr *h = (struct icmp_echo_hdr *)p->payload;
    ICMPH_TYPE_SET(h, ICMP_ECHO);
    ICMPH_CODE_SET(h, 0);
    h->id = lwip_htons(LINK_PROBE_ID);
    h->seqno = lwip_htons(++probe_seq);
    memset((uint8_t *)p->payload + sizeof(*h), 0x5A, 8);
    h->chksum = 0;
    h->chksum = inet_chksum(p->payload, p->len);
    ip_addr_t dst;
    ip_addr_copy_from_ip4(dst, *gw);
    if (raw_sendto(probe_pcb, p, &dst) == ERR_OK) probe_sent++;
    pbuf_free(p);
}

static bool link_sim_on(uint32_t now) { return (int32_t)(link_sim_until - now) > 0; }

static bool link_good(uint32_t now)
{
    if (wm.state != WM_UP || link_sim_on(now)) return false;
    uint32_t pk = probe_ok_ms, gd = gnd_last_ms;
    return (pk && (uint32_t)(now - pk) < LINK_OK_MS) || (gd && (uint32_t)(now - gd) < LINK_OK_MS);
}

static void request_gcs_sysid(uint32_t now)
{
    uint8_t p[20] = {0};
    int16_t idx = -1;
    memcpy(p, &idx, 2);
    p[2] = fc_sysid;
    p[3] = 1;
    /* ArduPilot 4.7+ calls it MAV_GCS_SYSID, older SYSID_MYGCS */
    strncpy((char *)p + 4, (gcs_sysid_tries++ & 1) ? "SYSID_MYGCS" : "MAV_GCS_SYSID", 16);
    send_ours(MSG_PARAM_REQUEST_READ, CRC_PARAM_REQUEST_READ, p, sizeof(p), false, true, now);
}

static void link_service(uint32_t now)
{
    static uint32_t probe_at, hb_at;
    if (wm.state == WM_UP && (uint32_t)(now - probe_at) >= LINK_PROBE_MS) {
        probe_at = now;
        cyw43_arch_lwip_begin();
        probe_send_locked();
        cyw43_arch_lwip_end();
    }
    bool good = link_good(now);
    if (good != link_ok) {
        link_ok = good;
        link_change_ms = now;
        printf("[link] %s%s\n", good ? "good" : "LOST", link_sim_on(now) ? " (simulated)" : "");
    }
    bool fc_fresh = fc_seen && (uint32_t)(now - fc_hb_ms) < FC_TIMEOUT_MS;
    if (fc_fresh && !gcs_sysid_known && (uint32_t)(now - gcs_sysid_req_ms) >= 3000) {
        gcs_sysid_req_ms = now;
        request_gcs_sysid(now);
    }
    if (!cfg.link_fs_off && good && fc_fresh && (uint32_t)(now - hb_at) >= LINK_HB_MS) {
        uint8_t p[9], f[MAVLINK_MAX_FRAME];
        hb_at = now;
        uint16_t n = mav_build_heartbeat(p, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
        link_tx.sysid = gcs_sysid;
        link_tx.compid = MAV_COMP_ID_UDP_BRIDGE;
        uint16_t fl = mav_pack(&link_tx, f, MAVLINK_MSG_HEARTBEAT, MAVLINK_CRC_HEARTBEAT, p, n);
        if (to_fc_push_main(f, fl)) link_hb_count++;
    }
}

/* --- light layers ----------------------------------------------------------------- */
static bool overlay_active(void) { return light_src == SRC_DEMO || light_src == SRC_DIRECTION; }

/* A new base colour: shown now unless a mode is on top. */
static void set_base(const light_cmd_t *c, light_src_t src, uint32_t now)
{
    base_cmd = *c;
    base_src = src;
    if (!overlay_active() && light_src != SRC_TEST) {
        lm_command(&model, c, now);
        light_src = src;
    }
}

static void send_command_long(uint16_t command, float p1, float p2, uint32_t now)
{
    uint8_t p[33] = {0};
    memcpy(p, &p1, 4);
    memcpy(p + 4, &p2, 4);
    memcpy(p + 28, &command, 2);
    p[30] = fc_sysid;
    p[31] = 1;
    send_ours(MSG_COMMAND_LONG, CRC_COMMAND_LONG, p, sizeof(p), false, true, now);
}

static bool dir_wanted(uint32_t now)
{
    return dir_forced || cfg.dir_rc_ch || (int32_t)(dir_sim_until - now) > 0;
}

/* Every 2 s while direction mode could be needed: make sure the FC sends the
 * position (and the switch channel) on this link often enough, and that we
 * know home. SET_MESSAGE_INTERVAL is per link on ArduPilot, and this link is
 * also the ground station's, so only ever raise a rate that is too low;
 * never lower one the ground station asked for. */
static void dir_streams(uint32_t now)
{
    static uint32_t at, home_req_at;
    bool fc_fresh = fc_seen && (uint32_t)(now - fc_hb_ms) < FC_TIMEOUT_MS;
    if ((uint32_t)(now - at) < 2000) return;
    uint32_t gpi = gpi_count, rc = rc_count;
    gpi_count = rc_count = 0;
    at = now;
    if (!fc_fresh || !(dir_forced || cfg.dir_rc_ch)) return;
    if (gpi < 8) send_command_long(MAV_CMD_SET_MESSAGE_INTERVAL, MAVLINK_MSG_GLOBAL_POSITION_INT, 200000, now);
    if (cfg.dir_rc_ch && rc < 8) send_command_long(MAV_CMD_SET_MESSAGE_INTERVAL, MAVLINK_MSG_RC_CHANNELS, 200000, now);
    if ((uint32_t)(now - home_req_at) >= (dir_in.home_ok ? 30000u : 4000u)) {
        home_req_at = now;
        send_command_long(MAV_CMD_REQUEST_MESSAGE, MAVLINK_MSG_HOME_POSITION, 0, now);
    }
}

static light_layer_t current_layer(uint32_t now)
{
    layer_in_t l = {
        .dir_forced = dir_forced, .dir_preview = (int32_t)(dir_sim_until - now) > 0,
        .rc_ch = cfg.dir_rc_ch, .rc_seen = rc_ms != 0, .rc_us = rc_us, .rc_thresh = cfg.dir_rc_thresh,
        .demo_on = demo_on,
    };
    return light_select(&l);
}

/* Called at 100 Hz: put the highest active layer on the LEDs. */
static void layers(uint32_t now)
{
    static light_cmd_t last;
    light_cmd_t c;
    if (light_src == SRC_TEST) return;
    light_layer_t layer = current_layer(now);
    bool dir = layer == LAYER_DIRECTION;
    if (dir != dir_was_active) {
        char txt[51];
        snprintf(txt, sizeof(txt), "Light %u: direction mode %s", cfg.sysid, dir ? "on" : "off");
        send_statustext(6, txt, now);
        dir_was_active = dir;
        memset(&dir_st, 0, sizeof(dir_st));
    }
    if (dir) {
        dir_cfg_t dc = { cfg.dir_max_m, cfg.dir_min_frac, 0.5f };
        const dir_input_t *in = (int32_t)(dir_sim_until - now) > 0 ? &dir_sim : &dir_in;
        dir_update(&dir_st, in, &dc, now, &c);
        if (light_src != SRC_DIRECTION || memcmp(&c, &last, sizeof(c))) lm_command(&model, &c, now);
        light_src = SRC_DIRECTION;
    } else if (layer == LAYER_DEMO) {
        demo_colour(now - demo_t0, demo_period_ms, demo_bright, &c);
        lm_command(&model, &c, now);
        light_src = SRC_DEMO;
    } else if (overlay_active()) {
        light_cmd_t b = base_cmd;            /* a mode ended: back to the base */
        b.fade_ms = 300;
        lm_command(&model, &b, now);
        light_src = base_src;
        memset(&c, 0, sizeof(c));
    }
    last = c;
}

/* --- flight controller traffic -------------------------------------------------- */
static void handle_fc_frame(const uint8_t *f, uint16_t len, uint32_t now)
{
    uint32_t id = mavr_msgid(f);
    light_cmd_t cmd;

    fc_frames++;
    if (id == MAVLINK_MSG_HEARTBEAT && mav_frame_compid(f) == 1) {
        fc_sysid = mav_frame_sysid(f);
        fc_armed = (mavr_u8(f, 6) & MAV_MODE_FLAG_SAFETY_ARMED) != 0;   /* base_mode */
        if (fc_armed) fc_armed_ms = now;
        fc_hb_ms = now;
        fc_seen  = true;
    } else if (id == MSG_PARAM_VALUE) {
        /* param_value f32 0, count 4, index 6, param_id[16] 8, type 24 */
        uint8_t pl[24];
        for (int i = 0; i < 24; i++) pl[i] = mavr_u8(f, i);
        memcpy(&fc_param_val, pl, 4);
        memcpy(fc_param_name, pl + 8, 16);
        fc_param_name[16] = 0;
        fc_param_ms = now;
        if ((!strcmp(fc_param_name, "MAV_GCS_SYSID") || !strcmp(fc_param_name, "SYSID_MYGCS")) &&
            fc_param_val >= 1.0f && fc_param_val <= 255.0f) {
            gcs_sysid = (uint8_t)fc_param_val;
            gcs_sysid_known = true;
        }
    } else if (id == MAVLINK_MSG_GLOBAL_POSITION_INT) {
        if (mavr_parse_global_position(f, &dir_in.lat, &dir_in.lon, &dir_in.vn, &dir_in.ve)) {
            dir_in.pos_ok = dir_in.lat != 0 || dir_in.lon != 0;     /* 0,0 = no fix */
            dir_in.pos_ms = now;
            gpi_count++;
        }
    } else if (id == MAVLINK_MSG_HOME_POSITION) {
        if (mavr_parse_home(f, &dir_in.home_lat, &dir_in.home_lon)) {
            dir_in.home_ok = dir_in.home_lat != 0 || dir_in.home_lon != 0;
            home_ms = now;
        }
    } else if (id == MAVLINK_MSG_RC_CHANNELS) {
        rc_count++;
        if (cfg.dir_rc_ch) {
            uint16_t v = mavr_rc_channel(f, cfg.dir_rc_ch);
            if (v) { rc_us = v; rc_ms = now; }
        }
    } else if (mavr_parse_debug_vect_rgb(f, &cmd)) {
        /* The show firmware's light stream is for us, not for the ground. */
        cmd.fade_ms = 0;
        bool web_hold = base_src == SRC_WEB && (uint32_t)(now - web_last_ms) < WEB_HOLD_MS;
        if (!web_hold) set_base(&cmd, SRC_SHOW, now);
        show_last_ms = now;
        fc_lights++;
        return;
    }
    net_send(f, len, id == MAVLINK_MSG_HEARTBEAT, now);
    last_traffic_ms = now;
}

/* --- system id sync ------------------------------------------------------------- */
static void sysid_sync(uint32_t now)
{
    bool fc_fresh = fc_seen && (uint32_t)(now - fc_hb_ms) < FC_TIMEOUT_MS;

    if (!cfg.assigned) { sync_status = "not assigned: FC left alone"; return; }
    if (sync_state == SYNC_FAILED) return;
    if (sync_state == SYNC_REBOOTING) {
        if (fc_fresh && fc_sysid == cfg.sysid) { sync_state = SYNC_IDLE; sync_attempts = 0; }
        else if ((uint32_t)(now - sync_t0) > 25000) { sync_state = SYNC_IDLE; sync_attempts++; }
        else { sync_status = "FC rebooting"; return; }
    }
    if (!fc_fresh) { sync_status = "no FC heartbeat"; return; }
    if (fc_sysid == cfg.sysid) { sync_status = "in sync"; sync_state = SYNC_IDLE; sync_attempts = 0; return; }
    if (fc_armed) { sync_status = "FC armed: will apply after disarm"; sync_state = SYNC_IDLE; return; }
    if (sync_attempts >= 3) {
        sync_state = SYNC_FAILED;
        sync_status = "FAILED: FC did not accept MAV_SYSID / SYSID_THISMAV";
        return;
    }

    switch (sync_state) {
    case SYNC_IDLE:
        fc_param_ms = 0;
        send_param_set(SYSID_PARAMS[sync_name], (float)cfg.sysid, now);
        sync_t0 = now;
        sync_state = SYNC_WAIT_VALUE;
        sync_status = "setting FC id";
        break;
    case SYNC_WAIT_VALUE:
        if (fc_param_ms && !strcmp(fc_param_name, SYSID_PARAMS[sync_name]) &&
            lroundf(fc_param_val) == cfg.sysid) {
            send_reboot(now);
            sync_t0 = now;
            sync_state = SYNC_REBOOTING;
            sync_status = "FC rebooting";
        } else if ((uint32_t)(now - sync_t0) > 1500) {
            sync_name ^= 1;                    /* try the other parameter name */
            if (sync_name == 0) sync_attempts++;
            sync_state = SYNC_IDLE;
        }
        break;
    default:
        break;
    }
}

/* --- Wi-Fi ------------------------------------------------------------------- */
static int hw_join(const char *ssid, const char *pass)
{
    cyw43_arch_lwip_begin();
    int r = cyw43_arch_wifi_connect_async(ssid, pass[0] ? pass : NULL,
                                          pass[0] ? CYW43_AUTH_WPA2_AES_PSK : CYW43_AUTH_OPEN);
    cyw43_arch_lwip_end();
    return r;
}
static int hw_link(void)
{
    cyw43_arch_lwip_begin();
    int l = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
    cyw43_arch_lwip_end();
    return l;
}
static void hw_leave(void)
{
    cyw43_arch_lwip_begin();
    cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);
    cyw43_arch_lwip_end();
}
static bool hw_ap_start(void)
{
    cyw43_arch_lwip_begin();
    cyw43_arch_enable_ap_mode(ap_ssid, AP_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
    bool ok = dhcp_srv_start(&cyw43_state.netif[CYW43_ITF_AP]);
    netif_set_default(&cyw43_state.netif[CYW43_ITF_AP]);
    cyw43_arch_lwip_end();
    return ok;
}
static void hw_ap_stop(void)
{
    cyw43_arch_lwip_begin();
    dhcp_srv_stop();
    cyw43_arch_disable_ap_mode();
    netif_set_default(&cyw43_state.netif[CYW43_ITF_STA]);
    cyw43_arch_lwip_end();
}
static const wm_hooks_t HW_WIFI = { hw_join, hw_link, hw_leave, hw_ap_start, hw_ap_stop };

static bool armed_recently(void);
static void save_config(void);

static void wifi_poll(uint32_t now)
{
    static uint32_t polled;
    static wm_state_t shown = (wm_state_t)-1;
    if ((uint32_t)(now - polled) < 250) return;
    polled = now;
    wm_poll(&wm, now, !armed_recently(), page_ms && (uint32_t)(now - page_ms) < WM_AP_IDLE_MS);

    if (wm.test == WM_TEST_OK) {
        /* the new network works: keep it as the first one */
        cfg.wifi_n = (uint8_t)wm_list_add(cfg.wifi, cfg.wifi_n, &wm.test_net, true);
        save_config();
        wm_set_networks(&wm, cfg.wifi, cfg.wifi_n);
        snprintf(wifi_msg, sizeof(wifi_msg), "switched to %s", wm.test_net.ssid);
        wm.test = WM_TEST_NONE;
    } else if (wm.test == WM_TEST_FAILED) {
        snprintf(wifi_msg, sizeof(wifi_msg), "could not join %s (%s); stayed on the old network",
                 wm.test_net.ssid, wm.test_msg);
        wm.test = WM_TEST_NONE;
    }
    if (wm.state != shown) {
        shown = wm.state;
        cyw43_arch_lwip_begin();
        if (wm.state == WM_UP) ip4addr_ntoa_r(netif_ip4_addr(&cyw43_state.netif[CYW43_ITF_STA]), ip_str, sizeof(ip_str));
        else if (wm.state == WM_AP) snprintf(ip_str, sizeof(ip_str), "192.168.4.1");
        else snprintf(ip_str, sizeof(ip_str), "-");
        cyw43_arch_lwip_end();
    }
}

static void make_hostname(void)
{
    if (cfg.assigned) snprintf(hostname, sizeof(hostname), "light%u", cfg.sysid);
    else snprintf(hostname, sizeof(hostname), "light-%02x%02x%02x", mac[3], mac[4], mac[5]);
    /* Once given an ID the board also keeps answering to its MAC-based name,
     * so a bookmark made before the ID was set still works. */
    if (cfg.assigned) snprintf(alias_name, sizeof(alias_name), "light-%02x%02x%02x", mac[3], mac[4], mac[5]);
    else alias_name[0] = 0;
}

/* --- Wi-Fi update ----------------------------------------------------------------- */
static char     ota_last[112] = "";       /* result of the last update, for the web page */
static char     ota_note[51] = "";        /* STATUSTEXT to send once after an update     */
static bool     ota_replied;
static uint32_t ota_reboot_at;

static bool armed_recently(void)
{
    uint32_t t = now_ms();
    if (fc_seen && fc_armed && (uint32_t)(t - fc_hb_ms) < FC_TIMEOUT_MS) return true;
    return fc_armed_ms && (uint32_t)(t - fc_armed_ms) < ARMED_RECENT_MS;
}

static int hexval(char c)
{
    return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 :
           c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
}

/* lwIP context: the headers of POST /api/ota are in. */
static const char *ota_begin(const char *headers, long clen)
{
    uint8_t sha[32];
    const char *h = strstr(headers, "X-Image-SHA256:");
    if (!h) h = strstr(headers, "x-image-sha256:");
    if (!h) return "missing X-Image-SHA256 header";
    h += 15;
    while (*h == ' ') h++;
    for (int i = 0; i < 32; i++) {
        int a = hexval(h[2 * i]), b = a < 0 ? -1 : hexval(h[2 * i + 1]);
        if (a < 0 || b < 0) return "bad X-Image-SHA256 header";
        sha[i] = (uint8_t)(a << 4 | b);
    }
    if (armed_recently()) return "FC is armed (or was in the last minute)";
    const char *eol = strstr(headers, "\r\n");
    const char *dn = strstr(headers, "downgrade=1");
    ota_replied = false;
    return light_ota_begin(clen > 0 ? (uint32_t)clen : 0, sha, dn && (!eol || dn < eol));
}

static void ota_consumed(uint32_t n)
{
    cyw43_arch_lwip_begin();
    http_stream_consumed(n);
    cyw43_arch_lwip_end();
}

static void ota_reply(int status, const char *json)
{
    cyw43_arch_lwip_begin();
    http_stream_reply(status, json);
    cyw43_arch_lwip_end();
    ota_replied = true;
}

static void save_config(void);

/* Main loop: write the upload, then reply and reboot into the new slot. */
static void ota_service(uint32_t now)
{
    const ota_status_t *o = light_ota_status();
    char msg[200];

    if (o->state == OTA_RECEIVING && light_ota_poll(ota_consumed)) {
        o = light_ota_status();           /* the poll filled in the new version */
        cfg.ota_slot = (int8_t)o->target_slot;
        cfg.ota_net = (int8_t)(wm.state == WM_AP ? -2 : wm.idx);   /* the trial tries this first */
        cfg.ota_version = o->new_version;
        save_config();
        snprintf(msg, sizeof(msg), "{\"ok\":true,\"slot\":\"%c\",\"version\":%lu,\"rebooting\":true}",
                 'A' + o->target_slot, (unsigned long)o->new_version);
        ota_reply(200, msg);
        ota_reboot_at = now + 800;        /* let the reply go out */
    }
    o = light_ota_status();
    if (o->state == OTA_FAILED && !ota_replied) {
        snprintf(msg, sizeof(msg), "{\"ok\":false,\"error\":\"%s\"}", o->message);
        ota_reply(400, msg);
        snprintf(ota_last, sizeof(ota_last), "upload failed: %s", o->message);
    }
    if (ota_reboot_at && (int32_t)(now - ota_reboot_at) >= 0) light_ota_reboot();

    /* A trial image proves itself: Wi-Fi joined and the loop running. */
    /* Healthy = the loop runs and Wi-Fi joined a known network (or, if the
     * update came over the setup hotspot, the hotspot is up again). The
     * update arrived over that network seconds ago, so not getting back on it
     * points at the new firmware and the trial is left to roll back. */
    bool net_back = wm.state == WM_UP || (wm.state == WM_AP && cfg.ota_net == -2);
    if (o->buy_pending && !LIGHT_OTA_TEST_NO_BUY && net_back && now > OTA_HEALTHY_MS) {
        if (light_ota_confirm()) {
            snprintf(ota_last, sizeof(ota_last), "updated to version %lu (slot %c)",
                     (unsigned long)o->running_version, 'A' + o->running_slot);
            snprintf(ota_note, sizeof(ota_note), "Light %u: firmware updated, slot %c",
                     cfg.sysid, 'A' + o->running_slot);
            cfg.ota_slot = -1;
            cfg.ota_net = -1;
            save_config();
        }
    }
}

/* At boot: did the last update stick? */
static void ota_boot_report(void)
{
    const ota_status_t *o = light_ota_status();
    if (cfg.ota_slot < 0) return;
    if (o->running_slot == cfg.ota_slot) {
        if (o->buy_pending)
            snprintf(ota_last, sizeof(ota_last), "trying version %lu in slot %c",
                     (unsigned long)cfg.ota_version, 'A' + cfg.ota_slot);
        return;                           /* cleared once confirmed */
    }
    snprintf(ota_last, sizeof(ota_last), "update to version %lu (slot %c) was rolled back; running slot %c",
             (unsigned long)cfg.ota_version, 'A' + cfg.ota_slot, 'A' + o->running_slot);
    snprintf(ota_note, sizeof(ota_note), "Light %u: update rolled back to slot %c",
             cfg.sysid, 'A' + o->running_slot);
    cfg.ota_slot = -1;
    cfg.ota_net = -1;
    save_config();
}

/* --- web API (lwIP context) ------------------------------------------------------ */
extern const char light_page[];
extern const unsigned light_page_len;

#define J(...) do { if (n < max) n += snprintf(out + n, (size_t)(max - n), __VA_ARGS__); } while (0)

static void json_str(char *out, size_t outsz, const char *in);

static void api_state(char *out, int max)
{
    int n = 0;
    uint32_t t = now_ms();
    bool ntc_ok;
    float temp = light_sense_temp_c(&ntc_ok);
    bool fc_fresh = fc_seen && (uint32_t)(t - fc_hb_ms) < FC_TIMEOUT_MS;
    const peer_t *c = conflict_locked(t);
    char gcs[24] = "";
    if (gcs_live(t)) {
        char a[16];
        ip4addr_ntoa_r(ip_2_ip4(&gcs_ip), a, sizeof(a));
        snprintf(gcs, sizeof(gcs), "%s:%u", a, gcs_port);
    }
    J("{\"fw\":\"%s\",\"hostname\":\"%s\",\"mac\":\"%s\",\"ip\":\"%s\",\"rssi\":%ld,",
      LIGHT_FW_VERSION, hostname, mac_str, ip_str, (long)rssi);
    J("\"sysid\":%u,\"assigned\":%s,\"sync\":\"%s\",\"save\":\"%s\",", cfg.sysid,
      cfg.assigned ? "true" : "false", sync_status, save_status);
    J("\"conflict\":\"%s\",", c ? c->host : "");
    {
        static const char *const WMS[] = { "joining", "connected", "waiting", "setup hotspot" };
        char e[2 * WM_SSID_MAX + 8];
        json_str(e, sizeof(e), wm.test == WM_TEST_RUNNING ? wm.test_net.ssid : wm.net[wm.idx].ssid);
        J("\"wifi\":{\"mode\":\"%s\",\"testing\":%s,\"ssid\":\"%s\",", wm.test == WM_TEST_RUNNING ? "testing" : WMS[wm.state],
          wm.test == WM_TEST_RUNNING ? "true" : "false", e);
        json_str(e, sizeof(e), ap_ssid);
        J("\"hotspot\":\"%s\",\"networks\":[", e);
        for (int i = 0; i < cfg.wifi_n; i++) {
            json_str(e, sizeof(e), cfg.wifi[i].ssid);
            J("%s{\"ssid\":\"%s\",\"has_pass\":%s}", i ? "," : "", e, cfg.wifi[i].pass[0] ? "true" : "false");
        }
        json_str(e, sizeof(e), WIFI_SSID);
        J("],\"builtin\":\"%s\",", e);
        char m[2 * sizeof(wifi_msg)];
        json_str(m, sizeof(m), wifi_msg);
        J("\"msg\":\"%s\"},", m);
    }
    {
        const ota_status_t *o = light_ota_status();
        static const char *const OS[] = { "idle", "receiving", "verifying", "done", "failed" };
        J("\"ota\":{\"slot\":\"%s\",\"version\":%lu,\"trial\":%s,\"state\":\"%s\",\"message\":\"%s\","
          "\"received\":%lu,\"total\":%lu,\"last\":\"%s\",\"uptime_ms\":%lu,\"boot_type\":%u,"
          "\"tbyb_flags\":%u,\"buy_rc\":%d,\"buy_tries\":%d},",
          o->running_slot < 0 ? "none" : o->running_slot ? "B" : "A", (unsigned long)o->running_version,
          o->buy_pending ? "true" : "false", OS[o->state], o->message,
          (unsigned long)o->received, (unsigned long)o->total, ota_last, (unsigned long)t,
          o->boot_type, o->tbyb_flags, o->buy_rc, o->buy_tries);
    }
    J("\"fc\":{\"seen\":%s,\"sysid\":%u,\"armed\":%s},\"gcs\":\"%s\",",
      fc_fresh ? "true" : "false", fc_sysid, fc_armed ? "true" : "false", gcs);
    {
        uint32_t tt = t;
        bool sim = (int32_t)(dir_sim_until - tt) > 0;
        const dir_input_t *in = sim ? &dir_sim : &dir_in;
        J("\"demo\":{\"on\":%s,\"bright\":%u,\"period_s\":%lu},", demo_on ? "true" : "false", demo_bright,
          (unsigned long)(demo_period_ms / 1000));
        J("\"dir\":{\"active\":%s,\"web\":%s,\"sim\":%s,\"rc\":%u,\"thresh\":%u,\"rc_us\":%u,\"rc_age_ms\":%lu,"
          "\"max_m\":%.0f,\"min_pct\":%.0f,\"home\":%s,\"pos\":%s,\"pos_age_ms\":%lu,\"valid\":%s,"
          "\"dist_m\":%.1f,\"radial\":%.2f,\"sense\":%d},",
          light_src == SRC_DIRECTION ? "true" : "false", dir_forced ? "true" : "false", sim ? "true" : "false",
          cfg.dir_rc_ch, cfg.dir_rc_thresh, rc_us, (unsigned long)(rc_ms ? tt - rc_ms : 0),
          (double)cfg.dir_max_m, (double)(cfg.dir_min_frac * 100.0f), in->home_ok ? "true" : "false",
          in->pos_ok ? "true" : "false", (unsigned long)(in->pos_ms ? tt - in->pos_ms : 0),
          dir_st.valid ? "true" : "false", (double)dir_st.dist_m, (double)dir_st.radial, (int)dir_st.sense);
    }
    {
        uint32_t tt = t, pk = probe_ok_ms, gd = gnd_last_ms;
        char gw[16] = "";
        ip4addr_ntoa_r(netif_ip4_gw(&cyw43_state.netif[CYW43_ITF_STA]), gw, sizeof(gw));
        J("\"link\":{\"fs\":%s,\"good\":%s,\"sim_s\":%ld,\"since_ms\":%lu,\"probe_age_ms\":%ld,"
          "\"ground_age_ms\":%ld,\"gw\":\"%s\",\"probes\":%lu,\"replies\":%lu,\"hb\":%lu,"
          "\"gcs_sysid\":%u,\"gcs_sysid_known\":%s},",
          cfg.link_fs_off ? "false" : "true", link_ok ? "true" : "false",
          link_sim_on(tt) ? (long)((link_sim_until - tt + 999) / 1000) : 0L,
          (unsigned long)(tt - link_change_ms), pk ? (long)(tt - pk) : -1L, gd ? (long)(tt - gd) : -1L, gw,
          (unsigned long)probe_sent, (unsigned long)probe_replies, (unsigned long)link_hb_count,
          gcs_sysid, gcs_sysid_known ? "true" : "false");
    }
    J("\"source\":\"%s\",\"temp_c\":%.2f,\"ntc_ok\":%s,\"vbat\":%.2f,", SRC_NAME[light_src],
      (double)temp, ntc_ok ? "true" : "false", (double)light_sense_vbat());
    J("\"derate\":%.3f,\"cap\":%.3f,\"req_w\":%.3f,\"out_w\":%.3f,\"avg_w\":%.3f,",
      (double)model.derate, (double)model.cap, (double)model.req_w, (double)model.out_w, (double)model.avg_w);
    J("\"duty\":[%.4f,%.4f,%.4f,%.4f],", (double)model.duty[0], (double)model.duty[1],
      (double)model.duty[2], (double)model.duty[3]);
    J("\"cal\":{\"r\":%.3f,\"g\":%.3f,\"b\":%.3f,\"w\":%.3f,\"mix\":%.3f,\"budget\":%.2f},",
      (double)cfg.cal.gain[0], (double)cfg.cal.gain[1], (double)cfg.cal.gain[2], (double)cfg.cal.gain[3],
      (double)cfg.cal.white_mix, (double)cfg.cal.budget_w);
    J("\"counters\":{\"fc_rx\":%lu,\"fc_frames\":%lu,\"to_ground\":%lu,\"ground_dgrams\":%lu,"
      "\"to_fc\":%lu,\"to_fc_full\":%lu,\"other_drones\":%lu,\"fc_rx_dropped\":%lu},",
      (unsigned long)fc_rx_bytes, (unsigned long)fc_frames, (unsigned long)fc_to_net,
      (unsigned long)net_rx_dgrams, (unsigned long)net_to_fc, (unsigned long)net_to_fc_full,
      (unsigned long)net_dropped_other, (unsigned long)fc_rx_dropped);
    J("\"fleet\":[");
    bool first = true;
    for (int i = 0; i < FLEET_MAX; i++) {
        const peer_t *p = &fleet[i];
        char a[16];
        if (!p->used || (uint32_t)(t - p->seen_ms) > FLEET_EXPIRE_MS) continue;
        if (max - n < 200) break;                 /* keep the JSON valid */
        ip4addr_ntoa_r(ip_2_ip4(&p->ip), a, sizeof(a));
        J("%s{\"sysid\":%u,\"assigned\":%s,\"host\":\"%s\",\"ip\":\"%s\","
          "\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\",\"fc\":%u}",
          first ? "" : ",", p->sysid, p->assigned ? "true" : "false", p->host, a,
          p->mac[0], p->mac[1], p->mac[2], p->mac[3], p->mac[4], p->mac[5], p->fc_sysid);
        first = false;
    }
    J("]}");
}

static bool fc_armed_now(void)
{
    return fc_seen && fc_armed && (uint32_t)(now_ms() - fc_hb_ms) < FC_TIMEOUT_MS;
}

/* A url-encoded text parameter. */
static bool param_str(const char *params, const char *name, char *out, size_t outsz)
{
    size_t n = strlen(name);
    for (const char *s = params; s && *s; s = strchr(s, '&') ? strchr(s, '&') + 1 : NULL) {
        if (strncmp(s, name, n) || s[n] != '=') continue;
        const char *v = s + n + 1, *e = strchr(v, '&');
        return wm_urldecode(v, e ? (size_t)(e - v) : strlen(v), out, outsz);
    }
    return false;
}

/* SSIDs can hold anything: escape them for JSON. */
static void json_str(char *out, size_t outsz, const char *in)
{
    size_t o = 0;
    for (; *in && o + 7 < outsz; in++) {
        unsigned char c = (unsigned char)*in;
        if (c == '"' || c == '\\') { out[o++] = '\\'; out[o++] = (char)c; }
        else if (c < 0x20) o += (size_t)snprintf(out + o, outsz - o, "\\u%04x", c);
        else out[o++] = (char)c;
    }
    out[o] = 0;
}

static void on_http(const char *method, const char *path, const char *params,
                    http_resp_t *r, char *out, int max)
{
    bool post = !strcmp(method, "POST");
    page_ms = now_ms();
    if (!strcmp(path, "/") || !strcmp(path, "/index.html")) {
        r->ctype = "text/html; charset=utf-8";
        r->body = light_page;
        r->len = (int)light_page_len;
        r->is_static = true;
    } else if (!strcmp(path, "/api/state")) {
        api_state(out, max);
    } else if (post && !strcmp(path, "/api/led")) {
        long v;
        light_cmd_t c = {0};
        if (http_param_int(params, "r", &v)) c.r = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
        if (http_param_int(params, "g", &v)) c.g = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
        if (http_param_int(params, "b", &v)) c.b = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
        if (http_param_int(params, "w", &v)) { c.w = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v); c.has_w = true; }
        if (http_param_int(params, "fade", &v)) c.fade_ms = (uint16_t)(v < 0 ? 0 : v > 60000 ? 60000 : v);
        pend_cmd = c;
        pend_src = SRC_WEB;
        pend_seq++;
        snprintf(out, (size_t)max, "{\"ok\":true}");
    } else if (post && !strcmp(path, "/api/cal")) {
        light_cal_t c = cfg.cal;
        float v;
        const char *k[LM_N] = { "r", "g", "b", "w" };
        for (int i = 0; i < LM_N; i++)
            if (http_param_float(params, k[i], &v)) c.gain[i] = fminf(fmaxf(v / 100.0f, 0.0f), 1.0f);
        if (http_param_float(params, "mix", &v)) c.white_mix = fminf(fmaxf(v / 100.0f, 0.0f), 1.0f);
        if (http_param_float(params, "budget", &v)) c.budget_w = fminf(fmaxf(v, 0.5f), 15.0f);
        long save = 0;
        http_param_int(params, "save", &save);
        if (save && fc_armed_now()) {
            r->status = 409;
            snprintf(out, (size_t)max, "{\"ok\":false,\"error\":\"FC is armed\"}");
            return;
        }
        pend_cal_val = c;
        pend_cal_save = save != 0;
        pend_cal = true;
        snprintf(out, (size_t)max, "{\"ok\":true}");
    } else if (post && !strcmp(path, "/api/sysid")) {
        long id = 0;
        if (!http_param_int(params, "id", &id) || id < 1 || id > 250) {
            r->status = 400;
            snprintf(out, (size_t)max, "{\"ok\":false,\"error\":\"id must be 1-250\"}");
        } else if (fc_armed_now()) {
            r->status = 409;
            snprintf(out, (size_t)max, "{\"ok\":false,\"error\":\"FC is armed\"}");
        } else {
            pend_sysid_val = (uint8_t)id;
            pend_sysid = true;
            snprintf(out, (size_t)max, "{\"ok\":true}");
        }
    } else if (post && !strcmp(path, "/api/demo")) {
        long on = -1, v;
        light_cmd_t c = {0};
        c.kind = LCMD_DEMO;
        http_param_int(params, "on", &on);
        c.mode_on = on < 0 ? demo_on : on != 0;
        if (http_param_int(params, "bright", &v)) c.bright = (uint8_t)(v < 1 ? 1 : v > 255 ? 255 : v);
        if (http_param_int(params, "period", &v)) c.period_s = (uint8_t)(v < 1 ? 1 : v > 120 ? 120 : v);
        pend_cmd = c;
        pend_src = SRC_WEB;
        pend_seq++;
        snprintf(out, (size_t)max, "{\"ok\":true}");
    } else if (post && !strcmp(path, "/api/direction")) {
        long v;
        float f;
        light_cfg_t d = cfg;
        if (http_param_int(params, "rc", &v)) d.dir_rc_ch = (uint8_t)(v < 0 ? 0 : v > 18 ? 0 : v);
        if (http_param_int(params, "thresh", &v)) d.dir_rc_thresh = (uint16_t)(v < 900 ? 900 : v > 2100 ? 2100 : v);
        if (http_param_float(params, "max", &f)) d.dir_max_m = fminf(fmaxf(f, 5.0f), 2000.0f);
        if (http_param_float(params, "min", &f)) d.dir_min_frac = fminf(fmaxf(f / 100.0f, 0.0f), 1.0f);
        long save = 0;
        http_param_int(params, "save", &save);
        if (save && fc_armed_now()) {
            r->status = 409;
            snprintf(out, (size_t)max, "{\"ok\":false,\"error\":\"FC is armed\"}");
            return;
        }
        if (http_param_int(params, "web", &v)) {
            light_cmd_t c = {0};
            c.kind = LCMD_DIRECTION;
            c.mode_on = v != 0;
            pend_cmd = c;
            pend_src = SRC_WEB;
            pend_seq++;
        }
        pend_dir_cfg = d;
        pend_dir_save = save != 0;
        pend_dir = true;
        snprintf(out, (size_t)max, "{\"ok\":true}");
    } else if (post && !strcmp(path, "/api/dirsim")) {
        /* Bench preview of direction mode: a made-up position for 15 s. */
        float n = 0, e = 0, vn = 0, ve = 0;
        long nohome = 0, off = 0;
        http_param_float(params, "n", &n);
        http_param_float(params, "e", &e);
        http_param_float(params, "vn", &vn);
        http_param_float(params, "ve", &ve);
        http_param_int(params, "nohome", &nohome);
        http_param_int(params, "off", &off);
        if (off) {
            dir_sim_until = 0;
        } else {
            const int32_t hlat = 300000000, hlon = 0;        /* anywhere will do */
            uint32_t t = now_ms();
            memset(&dir_sim, 0, sizeof(dir_sim));
            dir_sim.home_ok = !nohome;
            dir_sim.home_lat = hlat;
            dir_sim.home_lon = hlon;
            dir_sim.pos_ok = true;
            dir_sim.lat = hlat + (int32_t)lroundf(n * 89.9322f);           /* 1e7 deg per metre north */
            dir_sim.lon = hlon + (int32_t)lroundf(e * 89.9322f / 0.866025f); /* at 30 N */
            dir_sim.vn = vn;
            dir_sim.ve = ve;
            dir_sim.pos_ms = t;
            dir_sim_until = t + DIR_SIM_MS;
        }
        snprintf(out, (size_t)max, "{\"ok\":true}");
    } else if (post && !strcmp(path, "/api/wifi")) {
        /* action=add|test|remove, ssid, pass. Passwords are never sent back. */
        char action[8] = "";
        wifi_net_t n;
        memset(&n, 0, sizeof(n));
        param_str(params, "action", action, sizeof(action));
        bool ok_ssid = param_str(params, "ssid", n.ssid, sizeof(n.ssid)) && n.ssid[0];
        if (!param_str(params, "pass", n.pass, sizeof(n.pass))) n.pass[0] = 0;
        wifi_op_t op = !strcmp(action, "add") ? WIFI_OP_ADD : !strcmp(action, "test") ? WIFI_OP_TEST :
                       !strcmp(action, "remove") ? WIFI_OP_REMOVE : !strcmp(action, "hotspot") ? WIFI_OP_HOTSPOT :
                       WIFI_OP_NONE;
        if (op == WIFI_OP_HOTSPOT) ok_ssid = true;
        size_t pl = strlen(n.pass);
        if (op == WIFI_OP_NONE || !ok_ssid) {
            r->status = 400;
            snprintf(out, (size_t)max, "{\"ok\":false,\"error\":\"need action=add|test|remove|hotspot and ssid (1-32 chars)\"}");
        } else if ((op == WIFI_OP_ADD || op == WIFI_OP_TEST) && pl && (pl < 8 || pl > 63)) {
            r->status = 400;
            snprintf(out, (size_t)max, "{\"ok\":false,\"error\":\"WPA2 passwords are 8-63 characters (empty for an open network)\"}");
        } else if (fc_armed_now()) {
            r->status = 409;
            snprintf(out, (size_t)max, "{\"ok\":false,\"error\":\"FC is armed\"}");
        } else {
            pend_wifi_net = n;
            pend_wifi_ms = now_ms();
            pend_wifi = op;
            snprintf(out, (size_t)max, "{\"ok\":true}");
        }
        memset(&n, 0, sizeof(n));
    } else if (post && !strcmp(path, "/api/link")) {
        /* on=0|1: Wi-Fi link failsafe heartbeat, saved; sim=N: pretend the
         * link is lost for N seconds (0 ends it). */
        long on, sim;
        bool has_on = http_param_int(params, "on", &on), has_sim = http_param_int(params, "sim", &sim);
        if (!has_on && !has_sim) {
            r->status = 400;
            snprintf(out, (size_t)max, "{\"ok\":false,\"error\":\"need on=0|1 or sim=seconds\"}");
        } else if (has_on && fc_armed_now()) {
            r->status = 409;
            snprintf(out, (size_t)max, "{\"ok\":false,\"error\":\"FC is armed\"}");
        } else {
            if (has_on) pend_link_on = on != 0;
            if (has_sim) pend_link_sim = (int32_t)(sim < 0 ? 0 : sim > LINK_SIM_MAX_S ? LINK_SIM_MAX_S : sim);
            snprintf(out, (size_t)max, "{\"ok\":true}");
        }
    } else if (post && !strcmp(path, "/api/test")) {
        pend_test = true;
        snprintf(out, (size_t)max, "{\"ok\":true}");
    } else {
        r->status = 404;
        snprintf(out, (size_t)max, "{\"ok\":false,\"error\":\"not found\"}");
    }
}

/* --- main-loop services ------------------------------------------------------------ */
static void save_config(void)
{
    if (fc_armed_now()) { save_status = "not saved: FC armed"; return; }
    save_status = light_cfg_save(&cfg) ? "saved" : "FAILED to save";
}

static void apply_pending(uint32_t now)
{
    if (pend_seq != applied_seq) {
        uint32_t s = save_and_disable_interrupts();
        light_cmd_t c = pend_cmd;
        light_src_t src = pend_src;
        applied_seq = pend_seq;
        restore_interrupts(s);
        if (c.kind == LCMD_DEMO) {
            if (c.bright) demo_bright = c.bright;
            if (c.period_s) demo_period_ms = c.period_s * 1000u;
            if (c.mode_on && !demo_on) demo_t0 = now;
            demo_on = c.mode_on;
        } else if (c.kind == LCMD_DIRECTION) {
            dir_forced = c.mode_on;
        } else {
            test_running = false;
            if (src == SRC_WEB) { web_last_ms = now; demo_on = false; }   /* a picked colour ends the cycle */
            if (light_src == SRC_TEST) light_src = SRC_NONE;
            set_base(&c, src, now);
        }
    }
    if (pend_link_on >= 0) {
        cfg.link_fs_off = pend_link_on ? 0 : 1;
        pend_link_on = -1;
        save_config();
    }
    if (pend_link_sim >= 0) {
        link_sim_until = pend_link_sim ? now + (uint32_t)pend_link_sim * 1000u : now;
        pend_link_sim = -1;
    }
    if (pend_test) {
        pend_test = false;
        test_running = true;
        test_start_ms = now;
        light_src = SRC_TEST;
    }
    if (pend_cal) {
        pend_cal = false;
        cfg.cal = pend_cal_val;
        lm_set_cal(&model, &cfg.cal);
        if (pend_cal_save) save_config();
    }
    if (pend_dir) {
        pend_dir = false;
        cfg.dir_rc_ch = pend_dir_cfg.dir_rc_ch;
        cfg.dir_rc_thresh = pend_dir_cfg.dir_rc_thresh;
        cfg.dir_max_m = pend_dir_cfg.dir_max_m;
        cfg.dir_min_frac = pend_dir_cfg.dir_min_frac;
        rc_ms = 0;                         /* the channel may have changed */
        if (pend_dir_save) save_config();
    }
    /* Leaving the network (test, hotspot) waits half a second, so the
     * request's reply gets out first. */
    if (pend_wifi != WIFI_OP_NONE &&
        ((pend_wifi != WIFI_OP_TEST && pend_wifi != WIFI_OP_HOTSPOT) || (uint32_t)(now - pend_wifi_ms) >= 500)) {
        wifi_op_t op = pend_wifi;
        wifi_net_t n = pend_wifi_net;
        pend_wifi = WIFI_OP_NONE;
        if (op == WIFI_OP_ADD) {
            cfg.wifi_n = (uint8_t)wm_list_add(cfg.wifi, cfg.wifi_n, &n, false);
            save_config();
            wm_set_networks(&wm, cfg.wifi, cfg.wifi_n);
            snprintf(wifi_msg, sizeof(wifi_msg), "saved %s for later", n.ssid);
        } else if (op == WIFI_OP_REMOVE) {
            cfg.wifi_n = (uint8_t)wm_list_remove(cfg.wifi, cfg.wifi_n, n.ssid);
            save_config();
            wm_set_networks(&wm, cfg.wifi, cfg.wifi_n);
            snprintf(wifi_msg, sizeof(wifi_msg), "removed %s", n.ssid);
        } else if (op == WIFI_OP_HOTSPOT) {
            const char *err = wm_hotspot(&wm, now);
            snprintf(wifi_msg, sizeof(wifi_msg), err ? "no hotspot: %s" : "setup hotspot %s started", err ? err : ap_ssid);
        } else {
            const char *err = wm_test(&wm, &n, now);
            if (err) snprintf(wifi_msg, sizeof(wifi_msg), "not switched: %s", err);
            else snprintf(wifi_msg, sizeof(wifi_msg), "trying %s...", n.ssid);
        }
    }
    if (pend_sysid) {
        pend_sysid = false;
        cfg.sysid = pend_sysid_val;
        cfg.assigned = true;
        sync_state = SYNC_IDLE;
        sync_attempts = 0;
        save_config();
        make_hostname();
#if LWIP_MDNS_RESPONDER
        cyw43_arch_lwip_begin();
        mdns_resp_set_alias(alias_name);
        mdns_resp_rename_netif(&cyw43_state.netif[CYW43_ITF_STA], hostname);
        cyw43_arch_lwip_end();
#endif
    }
}

/* 100 Hz: sensors, colour model, limits, PWM */
static void light_tick(uint32_t now)
{
    static uint32_t last;
    bool ok;
    float temp;
    if ((uint32_t)(now - last) < 10) return;
    float dt = (now - last) / 1000.0f;
    last = now;

    light_sense_poll();
    temp = light_sense_temp_c(&ok);

    if (base_src == SRC_SHOW && (uint32_t)(now - show_last_ms) > SHOW_TIMEOUT_MS) {
        light_cmd_t off = { .has_w = true, .fade_ms = 200 };
        set_base(&off, SRC_NONE, now);
    }
    layers(now);
    lm_update(&model, now, dt, temp, ok);

    if (test_running) {
        uint32_t step = (now - test_start_ms) / TEST_STEP_MS;
        float d[LM_N] = {0};
        if (step < LM_N) d[step] = TEST_DUTY;
        else {                            /* test over: back to the base colour */
            test_running = false;
            light_src = base_src;
            lm_command(&model, &base_cmd, now);
        }
        light_pwm_set(d);
    } else {
        light_pwm_set(model.duty);
    }
}

/* 1 Hz telemetry and derating warnings */
static void telemetry(uint32_t now)
{
    static uint32_t last, warned_ms;
    static int warned_level;          /* 0 normal, 1 derating, 2 cut off */
    bool ok;
    float temp;
    char txt[51];
    if ((uint32_t)(now - last) < 1000) return;
    last = now;

    temp = light_sense_temp_c(&ok);
    send_heartbeat(now);
    send_named_float("LEDTEMP", ok ? temp : NAN, now);
    send_named_float("LEDPWR", model.out_w, now);
    send_named_float("LEDDRT", model.derate, now);
    {
        uint8_t p[18] = {0};
        int32_t mode = (int32_t)light_src;
        memcpy(p, &now, 4);
        memcpy(p + 4, &mode, 4);
        strncpy((char *)p + 8, "LEDMODE", 10);
        send_ours(MSG_NAMED_VALUE_INT, CRC_NAMED_VALUE_INT, p, sizeof(p), true, true, now);
    }

    /* 0 normal, 1 derating, 2 cut off. Getting worse is reported at once
     * (1 at most every 30 s, since the NTC hovers around 60 C); getting
     * better only once the board is back under 60 C for 10 s. */
    int level = model.derate <= 0.0f ? 2 : model.derate < 0.98f ? 1 : model.derate >= 1.0f ? 0 : warned_level;
    bool report = false;
    if (level == 2 && warned_level < 2) report = true;
    else if (level == 1 && warned_level == 0 && (uint32_t)(now - warned_ms) > 30000) report = true;
    else if (level < warned_level && (uint32_t)(now - warned_ms) > 10000) report = true;
    if (report) {
        if (level == 2) snprintf(txt, sizeof(txt), "Light %u: LEDs OFF, board %.0fC", cfg.sysid, (double)temp);
        else if (level == 1) snprintf(txt, sizeof(txt), "Light %u: derating LEDs, board %.0fC", cfg.sysid, (double)temp);
        else snprintf(txt, sizeof(txt), "Light %u: board temperature normal", cfg.sysid);
        send_statustext(level == 2 ? 2 : level == 1 ? 4 : 6, txt, now);
        warned_ms = now;
        warned_level = level;
    }
    if (!ok && (uint32_t)(now - warned_ms) > 30000) {
        snprintf(txt, sizeof(txt), "Light %u: NTC fault, LEDs at half", cfg.sysid);
        send_statustext(4, txt, now);
        warned_ms = now;
    }
}

static void status_led(uint32_t now, bool conflict)
{
    static int shown = -1;
    bool on;
    if (light_ota_status()->state == OTA_RECEIVING || light_ota_status()->state == OTA_VERIFYING)
        on = (now / 60) & 1;              /* firmware upload */
    else if (wm.state == WM_AP) on = (now % 2000) < 1800;    /* setup hotspot: long on, short off */
    else if (wm.state != WM_UP) on = (now / 500) & 1;
    else if (conflict) { uint32_t p = now % 1000; on = p < 100 || (p >= 200 && p < 300); }
    else on = !((uint32_t)(now - last_traffic_ms) < 200 && (now % 200) < 40);
    if ((int)on == shown) return;
    shown = on;
    cyw43_arch_lwip_begin();
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, on);
    cyw43_arch_lwip_end();
}

int main(void)
{
    bi_decl(bi_program_description("Light controller: MAVLink bridge, LEDs, web page"));
    bi_decl(bi_2pins_with_func(FC_RX_PIN, FC_TX_PIN, GPIO_FUNC_UART));

    light_pwm_init();                  /* outputs were already held low */
    light_sense_init();
    stdio_init_all();
    fc_uart_init();

    if (cyw43_arch_init()) {
        while (true) { printf("[light] CYW43 init failed\n"); sleep_ms(2000); }
    }
    cyw43_arch_enable_sta_mode();
    cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM);
    cyw43_wifi_get_mac(&cyw43_state, CYW43_ITF_STA, mac);
    snprintf(mac_str, sizeof(mac_str), "%02x:%02x:%02x:%02x:%02x:%02x",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    light_cfg_load(&cfg, mac);
    if (!(cfg.dir_max_m > 0)) {           /* settings from before direction mode */
        cfg.dir_rc_ch = 0;
        cfg.dir_rc_thresh = 1700;
        cfg.dir_max_m = 100.0f;
        cfg.dir_min_frac = 0.1f;
    }
    light_ota_init();
    ota_boot_report();
    lm_init(&model, &cfg.cal);
    make_hostname();

    cyw43_arch_lwip_begin();
    netif_set_hostname(&cyw43_state.netif[CYW43_ITF_STA], hostname);
    pcb = udp_new_ip_type(IPADDR_TYPE_V4);
    if (pcb) {
        ip_set_option(pcb, SOF_BROADCAST);
        udp_bind(pcb, IP_ANY_TYPE, MAVLINK_UDP_PORT);
        udp_recv(pcb, on_udp, NULL);
    }
    hello_pcb = udp_new_ip_type(IPADDR_TYPE_V4);
    if (hello_pcb) {
        ip_set_option(hello_pcb, SOF_BROADCAST);
        udp_bind(hello_pcb, IP_ANY_TYPE, HELLO_PORT);
        udp_recv(hello_pcb, on_hello, NULL);
    }
    http_srv_start(HTTP_PORT, on_http);
    http_srv_set_stream("/api/ota", ota_begin, light_ota_data, light_ota_abort);
#if LWIP_MDNS_RESPONDER
    mdns_resp_init();
    mdns_resp_set_alias(alias_name);
    mdns_resp_add_netif(&cyw43_state.netif[CYW43_ITF_STA], hostname);
    mdns_resp_add_service(&cyw43_state.netif[CYW43_ITF_STA], hostname, "_http",
                          DNSSD_PROTO_TCP, HTTP_PORT, NULL, NULL);
#endif
    cyw43_arch_lwip_end();

    {
        wifi_net_t builtin = { WIFI_SSID, WIFI_PASSWORD };
        bool trial = cfg.ota_slot >= 0;   /* came up after a Wi-Fi update */
        snprintf(ap_ssid, sizeof(ap_ssid), "%s-setup", hostname);
        wm_init(&wm, &HW_WIFI, cfg.wifi, cfg.wifi_n, &builtin, trial ? cfg.ota_net : -1,
                trial && cfg.ota_net == -2, now_ms());
    }

#if LIGHT_BOOT_TEST
    test_running = true;               /* short self-test: R, G, B, W at 5 % */
    test_start_ms = now_ms();
    light_src = SRC_TEST;
#endif

    uint32_t hello_at = 0, rssi_at = 0, print_at = 0, radio_at = 0;
    mav_parser_t parser;
    mav_parser_reset(&parser);

    while (true) {
        uint32_t now = now_ms();
        uint8_t b;
        const uint8_t *frame;
        uint16_t len;

        while (uart_is_writable(FC_UART) && ring_get(&to_fc, &b)) uart_putc_raw(FC_UART, b);

        for (int i = 0; i < 512 && ring_get(&from_fc, &b); i++) {
            if (mav_parse_byte(&parser, b, &frame, &len)) handle_fc_frame(frame, len, now);
        }

        apply_pending(now);
        light_tick(now);
        wifi_poll(now);
        sysid_sync(now);
        telemetry(now);
        ota_service(now);
        dir_streams(now);
        link_service(now);
        if (ota_note[0]) {
            /* Once, to the FC (its log) and the ground station: wait up to
             * 30 s for a ground station so the message reaches it too. */
            cyw43_arch_lwip_begin();
            bool live = gcs_live(now);
            cyw43_arch_lwip_end();
            if (live || now > 30000) { send_statustext(5, ota_note, now); ota_note[0] = 0; }
        }

        bool conflict;
        cyw43_arch_lwip_begin();
        conflict = conflict_locked(now) != NULL;
        cyw43_arch_lwip_end();
        status_led(now, conflict);

        if (wm.state == WM_UP && (uint32_t)(now - hello_at) >= HELLO_PERIOD_MS) {
            hello_at = now;
            send_hello();
        }
        if ((uint32_t)(now - rssi_at) >= 1000) {
            rssi_at = now;
            if (wm.state == WM_UP) {
                int32_t v;
                cyw43_arch_lwip_begin();
                if (cyw43_wifi_get_rssi(&cyw43_state, &v) == 0) rssi = v;
                cyw43_arch_lwip_end();
            }
        }
        if (fc_seen && (uint32_t)(now - radio_at) >= 1000) {
            radio_at = now;
            send_radio_status(now);
        }
        if ((uint32_t)(now - print_at) >= 3000) {
            print_at = now;
            bool tok;
            float t = light_sense_temp_c(&tok);
            printf("[light] %s id=%u%s ip=%s fc=%u%s src=%s temp=%.1f%s out=%.2fW sync=%s\n",
                   hostname, cfg.sysid, cfg.assigned ? "" : "(default)", ip_str, fc_sysid,
                   fc_armed ? "(armed)" : "", SRC_NAME[light_src], (double)t, tok ? "" : "(fault)",
                   (double)model.out_w, sync_status);
        }
    }
}
