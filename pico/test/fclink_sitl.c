/*------------------------------------------------------------------------------
* fclink_sitl.c : the RTK board's software as a GPS for ArduPilot SITL
*
* Runs fc_link, the engine and a simulated sky in real time, and speaks to a
* simulated ArduPilot over TCP where the board has a UART. The simulated base's
* RTCM3 comes out on a second socket; tools/sitl_fclink.py wraps it in MAVLink
* GPS_RTCM_DATA and sends it to ArduPilot, so the corrections only reach the
* engine if ArduPilot itself passes them on. Not a CTest test: it needs SITL.
*
*   fclink_sitl <gps port> <base port> <seconds>
*-----------------------------------------------------------------------------*/
#include "fc_link.h"
#include "rtk_platform.h"
#include "sim_scenario.h"
#include "ubx_encode.h"
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

static sim_scenario_t s;
static rtkeng_t eng, enc;

static int listen_on(int port)
{
    struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons((uint16_t)port)};
    int one = 1, fd = socket(AF_INET, SOCK_STREAM, 0);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    if (bind(fd, (struct sockaddr *)&a, sizeof(a)) || listen(fd, 1)) { perror("listen"); exit(1); }
    return fd;
}

static void base_epoch(int fd, const obsd_t *obs, int n)
{
    static rtcm_t *r;
    int prn, types[] = {1005, 1077, 1087};

    if (!r) { r = calloc(1, sizeof(*r)); init_rtcm(r); }
    for (int i = 0; i < s.con.n; i++)
        if (satsys(s.con.sat[i], &prn) == SYS_GLO) r->nav.geph[prn-1] = s.con.geph[prn-1];
    memcpy(r->obs.data, obs, sizeof(obsd_t) * (size_t)n);
    r->obs.n = n; r->time = s.time; r->staid = 1;
    memcpy(r->sta.pos, s.base.pos, sizeof(double) * 3);
    for (int k = 0; k < 3; k++)
        if (gen_rtcm3(r, types[k], 0, k == 1)) (void)!write(fd, r->buff, (size_t)r->nbyte);
}

int main(int argc, char **argv)
{
    static obsd_t obs[SIM_MAXSAT];
    static ubx_meas_aux_t aux[SIM_MAXSAT];
    static uint8_t buf[8192];
    sim_scenario_cfg_t scfg;
    rtkeng_cfg_t cfg;
    int gps, base, n, fix_at = -1, secs;
    uint32_t t0, next, now, base_msgs = 0;
    double llh[3];
    uint8_t b, out[2048];

    if (argc < 4) { fprintf(stderr, "usage: fclink_sitl <gps port> <base port> <seconds>\n"); return 2; }
    secs = atoi(argv[3]);
    signal(SIGPIPE, SIG_IGN);
    setvbuf(stdout, NULL, _IOLBF, 0);
    {
        int lg = listen_on(atoi(argv[1])), lb = listen_on(atoi(argv[2]));
        base = accept(lb, NULL, NULL);
        gps  = accept(lg, NULL, NULL);
    }
    fcntl(gps, F_SETFL, O_NONBLOCK);

    sim_scenario_default(&scfg);
    rtkeng_default_cfg(&cfg);
    cfg.mode = PMODE_KINEMA;
    cfg.base_fmt = RTKENG_BASE_RTCM3;
    rtkeng_init(&eng, &cfg);
    rtkeng_init(&enc, &cfg);
    sim_scenario_init(&s, &scfg);
    sim_scenario_step(&s, &enc);             /* places the rover, decodes the ephemerides */
    memcpy(eng.nav.eph, enc.nav.eph, sizeof(eph_t) * (size_t)enc.nav.n);
    memcpy(eng.nav.geph, enc.nav.geph, sizeof(geph_t) * NSATGLO);
    ecef2pos(s.true_rover_ecef, llh);
    printf("TRUTH %.9f %.9f %.4f\n", llh[0] * R2D, llh[1] * R2D, llh[2]);

    fclink_reset(0.0);
    t0 = rtkpico_tick_ms();
    next = t0 + 5000;                        /* no position for the first 5 s */
    while ((now = rtkpico_tick_ms()) - t0 < (uint32_t)secs * 1000u) {
        ssize_t k;
        int m = 0;

        while ((k = read(gps, buf, sizeof(buf))) > 0)
            for (ssize_t i = 0; i < k; i++) fclink_rx(buf[i]);
        while (fclink_next_rtcm(&b)) rtkeng_base_byte(&eng, b);

        if ((int32_t)(now - next) >= 0) {
            next += 200;
            if (s.epoch % 5 == 0) {
                n = sim_observe(&s.con, &s.base, &s.cfg.err, s.time, s.cfg.base_llh, obs, aux, SIM_MAXSAT);
                base_epoch(base, obs, n);
                base_msgs++;
            }
            n = sim_observe(&s.con, &s.rover, &s.cfg.err, s.time, s.cfg.base_llh, obs, aux, SIM_MAXSAT);
            n = ubx_encode_rawx(buf, sizeof(buf), s.time, obs, n, aux);
            if (rtkeng_rover_buf(&eng, buf, n) > 0) {
                fclink_solution(&eng.rtk, now);
                if (fix_at < 0 && eng.rtk.sol.stat == SOLQ_FIX) fix_at = (int)(now - t0);
            }
            s.epoch++;
            s.time = timeadd(s.time, 0.2);
        }
        fclink_poll(now);
        while (m < (int)sizeof(out) && fclink_next_tx(&b)) out[m++] = b;
        if (m) (void)!write(gps, out, (size_t)m);
        usleep(2000);
    }
    printf("BOARD rtcm_in=%u base_epochs=%u/%u first_fix_ms=%d fix=%u float=%u single=%u nofix_sent=%u\n",
           (unsigned)fclink_stats()->rx_bytes, (unsigned)eng.stats.base_epochs, (unsigned)base_msgs,
           fix_at, (unsigned)eng.stats.n_fix, (unsigned)eng.stats.n_float,
           (unsigned)eng.stats.n_single, (unsigned)fclink_stats()->nofix_epochs);
    return 0;
}
