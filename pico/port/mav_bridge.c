/*------------------------------------------------------------------------------
* mav_bridge.c : MAVLink bridge + RTK position injection (see mav_bridge.h)
*-----------------------------------------------------------------------------*/
#include "mav_bridge.h"
#include "mavlink_min.h"
#include "nav_report.h"
#include <string.h>
#include <math.h>

#ifdef PICO_BUILD
#include "pico/stdlib.h"
#include "hardware/sync.h"
#include "pico/cyw43_arch.h"
#include "lwip/udp.h"
#include "lwip/ip_addr.h"
#endif

#define FC_TX_RING 4096              /* power of two */

static mavbridge_cfg_t   cfg_;
static mavbridge_stats_t st_;
static mav_parser_t      fc_parser_;
static mav_parser_t      net_parser_;   /* observes ground -> FC traffic */
static mav_tx_t          tx_ = { .sysid = 1, .compid = 220, .seq = 0 };
static mavbridge_frame_hook_t frame_hook_;

/* Bytes waiting to go out of the UART to the flight controller. Filled from
 * the lwIP callback (an alarm IRQ) and from GPS_INPUT injection; drained by
 * the main loop. Single producer per side is not true here -- both the IRQ and
 * the main loop push -- so pushes are done with interrupts masked. */
static uint8_t  fc_tx_buf[FC_TX_RING];
static volatile uint32_t fc_tx_head, fc_tx_tail;

#ifdef PICO_BUILD
static struct udp_pcb *pcb_;
static ip_addr_t       server_ip_;
#endif

static void fc_tx_push(const uint8_t *d, uint16_t n)
{
#ifdef PICO_BUILD
    uint32_t save = save_and_disable_interrupts();
#endif
    for (uint16_t i = 0; i < n; i++) {
        uint32_t nx = (fc_tx_head + 1) & (FC_TX_RING - 1);
        if (nx == fc_tx_tail) { st_.dropped_to_fc++; break; }
        fc_tx_buf[fc_tx_head] = d[i];
        fc_tx_head = nx;
    }
    st_.to_fc_bytes += n;
#ifdef PICO_BUILD
    restore_interrupts(save);
#endif
}

int mavbridge_next_fc_byte(uint8_t *b)
{
    const uint8_t *f;
    uint16_t len;
    uint32_t t = fc_tx_tail;

    if (t == fc_tx_head) return 0;
    *b = fc_tx_buf[t];
    fc_tx_tail = (t + 1) & (FC_TX_RING - 1);

    /* Watch what we are handing the flight controller as well as what it sends
     * us. Skybrush's show firmware emits light commands outbound, but a ground
     * station can also drive colours directly, and this is where those arrive.
     * Parsing here rather than in the lwIP callback keeps the hook on the main
     * loop, so it cannot race the FC-direction parse. The forwarded bytes are
     * untouched -- this only observes. */
    if (frame_hook_ && mav_parse_byte(&net_parser_, *b, &f, &len)) {
        frame_hook_(f, len);
    }
    return 1;
}

/* --- network --------------------------------------------------------------- */
#ifdef PICO_BUILD
static void on_udp(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                   const ip_addr_t *addr, u16_t port)
{
    (void)arg; (void)pcb; (void)addr; (void)port;
    if (!p) return;
    /* Everything from the ground goes to the flight controller untouched: a
     * datagram may hold several MAVLink frames and the FC will reframe. */
    for (struct pbuf *q = p; q; q = q->next) {
        fc_tx_push((const uint8_t *)q->payload, q->len);
    }
    st_.from_net++;
    pbuf_free(p);
}

static void net_send(const uint8_t *d, uint16_t n)
{
    struct pbuf *p;
    if (!pcb_) return;
    cyw43_arch_lwip_begin();
    p = pbuf_alloc(PBUF_TRANSPORT, n, PBUF_RAM);
    if (p) {
        memcpy(p->payload, d, n);
        udp_sendto(pcb_, p, &server_ip_, cfg_.server_port);
        pbuf_free(p);
        st_.to_net++;
    }
    cyw43_arch_lwip_end();
}
#else
/* Host build: hand outbound frames to the test harness instead of a socket,
 * so the framing and forwarding logic is exercised without a network. */
__attribute__((weak)) void mavbridge_test_on_net(const uint8_t *d, uint16_t n)
{
    (void)d; (void)n;
}
static void net_send(const uint8_t *d, uint16_t n)
{
    mavbridge_test_on_net(d, n);
    st_.to_net++;
}
#endif

bool mavbridge_init(const mavbridge_cfg_t *cfg)
{
    memset(&st_, 0, sizeof(st_));
    cfg_ = *cfg;
    if (!cfg_.server_port) cfg_.server_port = 14550;
    if (!cfg_.local_port)  cfg_.local_port  = 14555;
    if (!cfg_.compid)      cfg_.compid      = 220;   /* MAV_COMP_ID_GPS */
    tx_.compid = cfg_.compid;
    tx_.sysid  = 1;
    mav_parser_reset(&fc_parser_);
    mav_parser_reset(&net_parser_);
    fc_tx_head = fc_tx_tail = 0;

#ifdef PICO_BUILD
    if (!ipaddr_aton(cfg_.server_ip, &server_ip_)) return false;
    cyw43_arch_lwip_begin();
    pcb_ = udp_new_ip_type(IPADDR_TYPE_V4);
    if (pcb_) {
        if (udp_bind(pcb_, IP_ANY_TYPE, cfg_.local_port) != ERR_OK) {
            udp_remove(pcb_); pcb_ = NULL;
        } else {
            udp_recv(pcb_, on_udp, NULL);
        }
    }
    cyw43_arch_lwip_end();
    st_.net_up = pcb_ != NULL;
    return st_.net_up;
#else
    st_.net_up = true;
    return true;
#endif
}

void mavbridge_fc_byte(uint8_t b)
{
    const uint8_t *f;
    uint16_t len;

    if (!mav_parse_byte(&fc_parser_, b, &f, &len)) return;

    st_.fc_frames = fc_parser_.frames;
    st_.resyncs   = fc_parser_.resyncs;

    /* Learn who the flight controller is, so injected GPS_INPUT carries the
     * same system id and the ground sees one coherent vehicle. */
    if (mav_frame_msgid(f) == MAVLINK_MSG_HEARTBEAT) {
        uint8_t sys = mav_frame_sysid(f);
        if (sys && sys != st_.fc_sysid) {
            st_.fc_sysid = sys;
            tx_.sysid    = sys;
        }
    }
    if (frame_hook_) frame_hook_(f, len);
    net_send(f, len);            /* one MAVLink frame per datagram */
}

/* --- RTK solution -> GPS_INPUT --------------------------------------------- */

static uint8_t fix_type_of(int stat)
{
    switch (stat) {
        case SOLQ_FIX:    return MAV_FIX_RTK_FIXED;
        case SOLQ_FLOAT:  return MAV_FIX_RTK_FLOAT;
        case SOLQ_DGPS:   return MAV_FIX_DGPS;
        case SOLQ_SBAS:   return MAV_FIX_DGPS;
        case SOLQ_SINGLE: return MAV_FIX_3D;
    }
    return MAV_FIX_NONE;
}

bool mavbridge_send_gps_input(const rtk_t *rtk)
{
    nav_report_t r;
    mav_gps_input_t g;
    uint8_t pay[80], frame[MAVLINK_MAX_FRAME];
    double tow;
    int week;
    uint16_t pl, fl;

    if (!nav_report(&r, rtk, cfg_.geoid_sep)) return false;

    memset(&g, 0, sizeof(g));
    tow = time2gpst(r.time, &week);
    g.time_week    = (uint16_t)week;
    g.time_week_ms = (uint32_t)(tow * 1000.0 + 0.5);
    g.lat_e7  = (int32_t)(r.lat * 1e7);
    g.lon_e7  = (int32_t)(r.lon * 1e7);
    g.alt_msl = (float)r.alt_msl;

    if (r.dop_valid) {
        g.hdop = r.hdop;
        g.vdop = r.vdop;
    } else {
        g.ignore_flags |= GPS_INPUT_IGNORE_HDOP | GPS_INPUT_IGNORE_VDOP;
    }

    g.horiz_acc = sqrtf(r.sd_e * r.sd_e + r.sd_n * r.sd_n);
    g.vert_acc  = r.sd_u;

    if (r.vel_valid) {
        g.vn = r.vn;
        g.ve = r.ve;
        g.vd = r.vd;
        g.speed_acc = r.speed_acc;
    } else {
        g.ignore_flags |= GPS_INPUT_IGNORE_VEL_HORIZ | GPS_INPUT_IGNORE_VEL_VERT
                        | GPS_INPUT_IGNORE_SPEED_ACC;
    }

    g.gps_id   = cfg_.gps_id;
    g.fix_type = fix_type_of(r.stat);
    g.sats     = r.sats;

    pl = mav_build_gps_input(pay, &g);
    fl = mav_pack(&tx_, frame, MAVLINK_MSG_GPS_INPUT, MAVLINK_CRC_GPS_INPUT, pay, pl);
    fc_tx_push(frame, fl);
    st_.gps_sent++;
    return true;
}

const mavbridge_stats_t *mavbridge_stats(void) { return &st_; }

void mavbridge_set_frame_hook(mavbridge_frame_hook_t hook) { frame_hook_ = hook; }
