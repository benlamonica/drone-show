/*------------------------------------------------------------------------------
* test_fclink.c : the serial link between the flight controller and the RTK board
*
* End to end over the two modules that sit on the wire: simulated base -> RTCM3
* -> fc_model (what ArduPilot does with it) -> fc_link -> RTKLIB -> NMEA ->
* fc_model, at the pace of a 115200 baud UART each way.
*-----------------------------------------------------------------------------*/
#include "fc_link.h"
#include "fc_model.h"
#include "nmea_out.h"
#include "sim_scenario.h"
#include "ubx_encode.h"
#include "test_util.h"
#include <stdlib.h>
#include <string.h>

static sim_scenario_t s;
static rtkeng_t eng, enc;                /* enc only collects the base's bytes */
static uint32_t now_ms;

/* One UART byte time each way at 115200 is 87 us; step in milliseconds. */
#define BYTES_PER_MS 11

static void wire_ms(int ms, int connected)
{
    uint8_t b;
    while (ms-- > 0) {
        now_ms++;
        for (int i = 0; i < BYTES_PER_MS && fcm_next_tx(&b); i++) if (connected) fclink_rx(b);
        for (int i = 0; i < BYTES_PER_MS && fclink_next_tx(&b); i++)
            if (connected) fcm_nmea_byte(b, now_ms);
        fclink_poll(now_ms);
        fcm_poll(now_ms);
    }
}

static void test_format(void)
{
    nav_report_t r;
    char out[NMEA_EPOCH_MAX];
    double ep[6] = {2026, 12, 31, 23, 59, 59.998};
    int n;

    TEST_BEGIN("NMEA sentences");
    memset(&r, 0, sizeof(r));
    r.time = utc2gpst(epoch2time(ep));
    r.stat = SOLQ_FIX; r.sats = 9; r.lat = -33.99999999999; r.lon = -118.25;
    r.alt_msl = 12.3456; r.age = 1.2; r.dop_valid = true; r.hdop = 0.84f;
    r.vel_valid = true; r.vn = -1.5f; r.ve = 2.25f; r.vd = 0.4f; r.speed_acc = 0.2f;
    r.sd_e = 0.004f; r.sd_n = 0.006f; r.sd_u = 0.011f;
    n = nmea_epoch(out, sizeof(out), &r);
    printf("%s", out);
    CHECK(n > 0 && n == (int)strlen(out), "epoch of %d bytes", n);
    CHECK(strstr(out, "$GPGGA,000000.00,3400.0000000,S,11815.0000000,W,4,09,0.84,12.346,M") != NULL,
          "minutes and seconds carry instead of printing as 60");
    CHECK(strstr(out, ",010127,,,R*") != NULL, "and so does the date");
    CHECK(strstr(out, ",-150,225,40,") != NULL, "velocity in cm/s, down positive");
    CHECK(strstr(out, ",4,6,11,200,200,200*") != NULL, "accuracies in mm");

    fcm_reset();
    for (int i = 0; i < n; i++) fcm_nmea_byte((uint8_t)out[i], 1000);
    CHECK(fcm_stats()->epochs == 1 && fcm_stats()->nmea_bad == 0, "reads back as one epoch");
    CHECK_NEAR(fcm_gps()->lat, r.lat, 1e-9, "latitude survives");
    CHECK_NEAR(fcm_gps()->lon, r.lon, 1e-9, "longitude survives");

    r.vel_valid = false; r.vn = r.ve = r.vd = 0;
    nmea_epoch(out, sizeof(out), &r);
    CHECK(strstr(out, ",99999,99999,99999*") != NULL, "unknown velocity is marked untrustworthy");
    CHECK(nmea_epoch(out, 200, &r) == 0, "too small a buffer writes no part epoch");
}

/* Take the simulated base's RTCM3 the way the caster would send it. */
static int feed_base(const obsd_t *obs, int n)
{
    static rtcm_t *r;
    int prn, sent = 0, glo = 0, types[] = {1005, 1077, 1087};

    if (!r) { r = calloc(1, sizeof(*r)); init_rtcm(r); }
    for (int i = 0; i < n; i++) {
        r->obs.data[i] = obs[i];
        if (satsys(obs[i].sat, NULL) == SYS_GLO) glo = 1;
    }
#ifdef ENAGLO
    for (int i = 0; i < s.con.n; i++) {
        if (satsys(s.con.sat[i], &prn) == SYS_GLO) r->nav.geph[prn - 1] = s.con.geph[prn - 1];
    }
#else
    (void)prn;
#endif
    r->obs.n = n; r->time = s.time; r->staid = 1;
    memcpy(r->sta.pos, s.base.pos, sizeof(double) * 3);
    for (int k = 0; k < 2 + glo; k++) {
        if (!gen_rtcm3(r, types[k], 0, k == 1 && glo)) continue;
        for (int i = 0; i < r->nbyte; i++) fcm_rtcm_byte(r->buff[i]);
        sent++;
    }
    return sent;
}

static int epoch(int base, int connected)
{
    static obsd_t obs[SIM_MAXSAT];
    static ubx_meas_aux_t aux[SIM_MAXSAT];
    static uint8_t buf[8192];
    uint8_t b;
    int n;

    /* Corrections once a second, position five times, as in the field. The
     * rover stands still where sim_scenario_step() put it. */
    if (base && s.epoch % 5 == 0) {
        n = sim_observe(&s.con, &s.base, &s.cfg.err, s.time, s.cfg.base_llh, obs, aux, SIM_MAXSAT);
        feed_base(obs, n);
    }
    wire_ms(100, connected);
    while (fclink_next_rtcm(&b)) rtkeng_base_byte(&eng, b);
    n = sim_observe(&s.con, &s.rover, &s.cfg.err, s.time, s.cfg.base_llh, obs, aux, SIM_MAXSAT);
    n = ubx_encode_rawx(buf, sizeof(buf), s.time, obs, n, aux);
    if (rtkeng_rover_buf(&eng, buf, n) > 0) fclink_solution(&eng.rtk, now_ms);
    wire_ms(100, connected);
    s.epoch++;
    s.time = timeadd(s.time, 0.2);
    return fcm_gps()->quality;
}

static void test_link(void)
{
    sim_scenario_cfg_t scfg;
    rtkeng_cfg_t cfg;
    const fcm_stats_t *fs = fcm_stats();
    double truth[3];
    uint32_t dropped, lost;
    int i, q = 0;

    TEST_BEGIN("corrections and position over the wire");
    sim_scenario_default(&scfg);
    rtkeng_default_cfg(&cfg);
    cfg.mode = PMODE_KINEMA;
    cfg.base_fmt = RTKENG_BASE_RTCM3;            /* base position from 1005 */
    fcm_reset();
    fclink_reset(0.0);
    now_ms = 0;
    CHECK(rtkeng_init(&eng, &cfg) && rtkeng_init(&enc, &cfg), "engine init");
    sim_scenario_init(&s, &scfg);
    sim_scenario_step(&s, &enc);                 /* places the rover, and gives
                                                    enc every ephemeris */
    eng.nav.n = enc.nav.n;
    memcpy(eng.nav.eph, enc.nav.eph, sizeof(eph_t) * (size_t)enc.nav.n);
#ifdef ENAGLO
    eng.nav.ng = enc.nav.ng;
    memcpy(eng.nav.geph, enc.nav.geph, sizeof(geph_t) * NSATGLO);
#endif

    feed_base(NULL, 0);
    CHECK(fs->sent == 0 && fs->drop_no_gps > 0, "nothing is passed on before the GPS is heard");
    wire_ms(500, 1);
    CHECK(fcm_gps()->gps_present && fcm_gps()->quality == 0,
          "the board announces itself before it has a position");

    for (i = 0; i < 200 && q != 4; i++) q = epoch(1, 1);
    CHECK(q == 4, "reads as fixed after %d epochs", i);
    CHECK(fs->drop_full == 0 && fs->nmea_bad == 0 && fclink_stats()->tx_dropped == 0,
          "nothing lost on the way (%u messages)", (unsigned)fs->sent);
    ecef2pos(s.true_rover_ecef, truth);
    CHECK_NEAR(fcm_gps()->lat * D2R * RE_WGS84, truth[0] * RE_WGS84, 0.03, "north error, m");
    CHECK_NEAR(fcm_gps()->lon * D2R * RE_WGS84 * cos(truth[0]),
               truth[1] * RE_WGS84 * cos(truth[0]), 0.03, "east error, m");
    CHECK_NEAR(fcm_gps()->alt, truth[2], 0.05, "height error, m");

    TEST_BEGIN("the wire comes loose for six seconds");
    lost = fs->gps_lost; dropped = fs->drop_no_gps;
    for (i = 0; i < 30; i++) epoch(1, 0);
    CHECK(fs->gps_lost == lost + 1, "the flight controller gives the GPS up");
    CHECK(fs->drop_no_gps > dropped, "and stops passing corrections on");
    CHECK(!fclink_corrections(now_ms), "the board sees corrections stop");
    for (i = 0, q = 0; i < 100 && q != 4; i++) q = epoch(1, 1);
    CHECK(q == 4, "fixed again %d epochs after it is plugged back in", i);
    rtkeng_free(&eng);
    rtkeng_free(&enc);
}

static void put_msg(int len)        /* a well-formed RTCM3 message of `len` bytes */
{
    static uint8_t m[1029];
    uint32_t c;
    memset(m, 0x5A, sizeof(m));
    m[0] = 0xD3; m[1] = (uint8_t)((len - 6) >> 8); m[2] = (uint8_t)(len - 6);
    c = rtk_crc24q(m, len - 3);
    m[len-3] = (uint8_t)(c >> 16); m[len-2] = (uint8_t)(c >> 8); m[len-1] = (uint8_t)c;
    for (int i = 0; i < len; i++) fcm_rtcm_byte(m[i]);
}

static void test_model(void)
{
    const fcm_stats_t *fs = fcm_stats();
    char out[NMEA_EPOCH_MAX];
    uint8_t b;
    int n = 0;

    TEST_BEGIN("flight controller model: what it drops");
    fcm_reset();
    n = nmea_no_fix(out, sizeof(out));
    for (int i = 0; i < n; i++) fcm_nmea_byte((uint8_t)out[i], 1);
    put_msg(300);
    CHECK(fs->sent == 1, "a message that fits goes out");
    put_msg(300);
    CHECK(fs->sent == 1 && fs->drop_full == 1, "one that finds the buffer too full is dropped whole");
    for (n = 0; fcm_next_tx(&b); n++) {}
    CHECK(n == 300, "with no part of it on the wire (%d bytes)", n);
    put_msg(800);
    CHECK(fs->drop_long == 1, "one too long for GPS_RTCM_DATA is dropped");
    for (int i = 0; i < 40; i++) fcm_rtcm_byte((uint8_t)(0xD3 + i % 2));
    put_msg(100); put_msg(100); put_msg(100);
    for (int i = 0; i < 1100; i++) fcm_rtcm_byte(0);
    CHECK(fs->sent == 4, "messages after line noise are found (%u)", (unsigned)fs->sent);
}

int main(void)
{
    printf("RTKLIB Pico port - flight controller serial link tests\n");
    test_format();
    test_link();
    test_model();
    TEST_SUMMARY();
    return g_tests_failed ? 1 : 0;
}
