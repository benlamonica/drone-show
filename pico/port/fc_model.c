/*------------------------------------------------------------------------------
* fc_model.c : see fc_model.h
*-----------------------------------------------------------------------------*/
#include "fc_model.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static fcm_gps_t   gps;
static fcm_stats_t st;

/* --- corrections: RTCM3 framing, then the port's transmit buffer ----------- */
static uint8_t  msg[1029];
static uint16_t got;
static uint8_t  tx[FCM_TX_BUF];
static uint32_t tx_head, tx_used;

static uint32_t crc24q(const uint8_t *d, int n)
{
    uint32_t c = 0;
    while (n--) {
        c ^= (uint32_t)*d++ << 16;
        for (int i = 0; i < 8; i++) c = (c << 1) ^ ((c & 0x800000u) ? 0x1864CFBu : 0);
    }
    return c & 0xFFFFFFu;
}

static void inject(const uint8_t *d, uint16_t n)
{
    if (!gps.gps_present)         { st.drop_no_gps++; return; }
    if (n > FCM_MAX_RTCM)         { st.drop_long++;   return; }
    if (FCM_TX_BUF - tx_used <= n) { st.drop_full++;  return; }
    for (uint16_t i = 0; i < n; i++) tx[(tx_head + tx_used++) % FCM_TX_BUF] = d[i];
    st.sent++;
}

/* Take one message off the front of msg[] if it is complete. False when more
 * bytes are needed. */
static bool take_message(void)
{
    uint16_t len, skip = 0;

    while (skip < got && msg[skip] != 0xD3) skip++;
    if (!skip && got >= 3) {
        len = (uint16_t)((((msg[1] & 3u) << 8) | msg[2]) + 6u);
        if (got < len) return false;
        if (crc24q(msg, len - 3) == ((uint32_t)msg[len-3] << 16 |
                                     (uint32_t)msg[len-2] << 8 | msg[len-1])) {
            st.rtcm_msgs++;
            st.last_type = (uint16_t)(msg[3] << 4 | msg[4] >> 4);
            inject(msg, len);
            skip = len;
        } else {                 /* not a message after all: look again inside */
            st.rtcm_crc++;
            skip = 1;
        }
    } else if (!skip) return false;
    else st.rtcm_junk += skip;
    got = (uint16_t)(got - skip);
    memmove(msg, msg + skip, got);
    return got > 0;
}

void fcm_rtcm_byte(uint8_t b)
{
    st.rtcm_bytes++;
    msg[got++] = b;              /* take_message() always leaves room */
    while (take_message()) {}
}

bool fcm_next_tx(uint8_t *b)
{
    if (!tx_used) return false;
    *b = tx[tx_head];
    tx_head = (tx_head + 1) % FCM_TX_BUF;
    tx_used--;
    return true;
}

/* --- position: NMEA -------------------------------------------------------- */
#define MAX_FIELDS 20
static char     line[128];
static uint8_t  line_n;
static uint32_t rmc_ms, gga_ms, gps_ms;
static bool     rmc_in, gga_in;

static double degrees_of(const char *s, const char *hemi)
{
    double v = atof(s), d = floor(v / 100.0);
    d += (v - d * 100.0) / 60.0;
    return (*hemi == 'S' || *hemi == 'W') ? -d : d;
}

static bool sentence(uint32_t now_ms)
{
    static char empty[] = "";
    char *f[MAX_FIELDS], *star = strchr(line, '*'), *p = line + 1;
    uint8_t ck = 0;
    int n = 0;

    if (line[0] != '$' || !star) return false;
    for (char *c = line + 1; c < star; c++) ck ^= (uint8_t)*c;
    if (strtoul(star + 1, NULL, 16) != ck) { st.nmea_bad++; return false; }
    *star = 0;
    st.nmea_ok++;
    for (int i = 0; i < MAX_FIELDS; i++) f[i] = empty;
    while (n < MAX_FIELDS) {
        f[n++] = p;
        if (!(p = strchr(p, ','))) break;
        *p++ = 0;
    }

    gps_ms = now_ms;
    gps.gps_present = true;

    if (!strcmp(f[0], "PHD") && atoi(f[2]) == 12) {
        gps.vn = atoi(f[6]) * 0.01f;
        gps.ve = atoi(f[7]) * 0.01f;
        gps.vd = atoi(f[8]) * 0.01f;
    } else if (!strcmp(f[0], "PHD") && atoi(f[2]) == 26) {
        int e = atoi(f[6]), nn = atoi(f[7]);
        gps.h_acc = (e > nn ? e : nn) * 0.001f;
        gps.v_acc = atoi(f[8]) * 0.001f;
        gps.s_acc = atoi(f[9]) * 0.001f;
    } else if (strlen(f[0]) == 5 && !strcmp(f[0] + 2, "RMC")) {
        rmc_ms = now_ms; rmc_in = true;
    } else if (strlen(f[0]) == 5 && !strcmp(f[0] + 2, "GGA")) {
        gps.quality = (uint8_t)atoi(f[6]);
        gps.sats    = (uint8_t)atoi(f[7]);
        gps.hdop    = atof(f[8]);
        if (gps.quality) {
            strncpy(gps.utc, f[1], sizeof(gps.utc) - 1);
            gps.lat = degrees_of(f[2], f[3]);
            gps.lon = degrees_of(f[4], f[5]);
            gps.alt = atof(f[9]);
        }
        gps.corr_age = *f[13] ? atof(f[13]) : -1.0;
        gga_ms = now_ms; gga_in = true;
    } else return false;

    if (!rmc_in || !gga_in || now_ms - rmc_ms > 150 || now_ms - gga_ms > 150) return false;
    rmc_in = gga_in = false;
    st.epochs++;
    return true;
}

bool fcm_nmea_byte(uint8_t b, uint32_t now_ms)
{
    if (b == '$') line_n = 0;
    if (b == '\r' || b == '\n') {
        bool done = false;
        line[line_n] = 0;
        if (line_n) done = sentence(now_ms);
        line_n = 0;
        return done;
    }
    if (line_n < sizeof(line) - 1) line[line_n++] = (char)b;
    return false;
}

void fcm_poll(uint32_t now_ms)
{
    if (!gps.gps_present || (int32_t)(now_ms - gps_ms) < FCM_GPS_TIMEOUT_MS) return;
    memset(&gps, 0, sizeof(gps));
    st.gps_lost++;
    tx_used = 0;                 /* the port is reopened to probe baud rates */
}

void fcm_reset(void)
{
    memset(&gps, 0, sizeof(gps));
    memset(&st, 0, sizeof(st));
    got = 0; tx_head = tx_used = 0; line_n = 0;
    rmc_in = gga_in = false;
}

const fcm_gps_t   *fcm_gps(void)   { return &gps; }
const fcm_stats_t *fcm_stats(void) { return &st; }
