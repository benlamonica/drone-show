/*------------------------------------------------------------------------------
* nmea_out.c : see nmea_out.h
*-----------------------------------------------------------------------------*/
#include "nmea_out.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

typedef struct { char *out; int cap, len; bool full; } nmea_buf_t;

/* Append "$<body>*CK\r\n". */
static void sentence(nmea_buf_t *b, const char *fmt, ...)
{
    va_list ap;
    int n, room = b->cap - b->len;
    uint8_t ck = 0;
    char *p = b->out + b->len;

    if (b->full) return;
    if (room < 8) { b->full = true; return; }
    *p = '$';
    va_start(ap, fmt);
    n = vsnprintf(p + 1, (size_t)(room - 1), fmt, ap);
    va_end(ap);
    if (n < 0 || n + 7 > room) { b->full = true; return; }
    for (int i = 1; i <= n; i++) ck ^= (uint8_t)p[i];
    snprintf(p + 1 + n, (size_t)(room - 1 - n), "*%02X\r\n", ck);
    b->len += n + 6;
}

/* Degrees to (d)ddmm.mmmmmmm. Rounded as one integer first, so 59.99999999'
 * carries into the degrees instead of printing as 60 minutes. */
static void deg_min(char *out, size_t cap, double deg, int width)
{
    int64_t u = (int64_t)(fabs(deg) * 60.0 * 1e7 + 0.5);   /* 1e-7 minutes */
    int d = (int)(u / 600000000LL);
    int32_t m = (int32_t)(u % 600000000LL);
    snprintf(out, cap, "%0*d%02d.%07d", width, d,
             (int)(m / 10000000), (int)(m % 10000000));
}

static int iround(double x, int lim)
{
    if (x >  lim) x =  lim;
    if (x < -lim) x = -lim;
    return (int)floor(x + 0.5);
}

static int quality(int stat)
{
    switch (stat) {
    case SOLQ_FIX:    return 4;
    case SOLQ_FLOAT:  return 5;
    case SOLQ_DGPS:
    case SOLQ_SBAS:   return 2;
    case SOLQ_SINGLE: return 1;
    }
    return 0;
}

int nmea_epoch(char *out, int cap, const nav_report_t *r)
{
    nmea_buf_t b = {out, cap, 0, false};
    char lat[20], lon[20], age[12] = "";
    double ep[6], tow, course, speed, hdop = r->dop_valid ? r->hdop : 99.99;
    char ns = r->lat < 0 ? 'S' : 'N', ew = r->lon < 0 ? 'W' : 'E';
    int cs, itow, sacc;

    /* Round to hundredths before splitting, so 59.996 s never prints as 60. */
    tow  = floor(time2gpst(r->time, NULL) * 100.0 + 0.5) / 100.0;
    itow = (int)floor(tow * 1000.0 + 0.5);
    {
        gtime_t t = r->time;
        t.sec = floor(t.sec * 100.0 + 0.5) / 100.0;
        time2epoch(gpst2utc(timeadd(t, 0.0)), ep);
    }
    cs = (int)floor(ep[5] * 100.0 + 0.5);

    deg_min(lat, sizeof(lat), r->lat, 2);
    deg_min(lon, sizeof(lon), r->lon, 3);

    /* There is no "velocity unknown" in these sentences. Say zero with an
     * accuracy no estimator will trust. */
    sacc = r->vel_valid ? iround(r->speed_acc * 1000.0, 99999) : 99999;
    sentence(&b, "PHD,01,12,,,%d,%d,%d,%d,0,0,0,0,0", itow,
             iround(r->vn * 100.0, 99999), iround(r->ve * 100.0, 99999),
             iround(r->vd * 100.0, 99999));
    sentence(&b, "PHD,01,26,,,%d,%d,%d,%d,%d,%d,%d", itow,
             iround(r->sd_e * 1000.0, 9999999), iround(r->sd_n * 1000.0, 9999999),
             iround(r->sd_u * 1000.0, 9999999), sacc, sacc, sacc);

    speed  = sqrt((double)r->vn * r->vn + (double)r->ve * r->ve);
    course = atan2(r->ve, r->vn) * R2D;
    if (course < 0.0) course += 360.0;
    sentence(&b, "GPRMC,%02d%02d%02d.%02d,A,%s,%c,%s,%c,%.3f,%.2f,%02d%02d%02d,,,%c",
             (int)ep[3], (int)ep[4], cs / 100, cs % 100, lat, ns, lon, ew,
             speed / 0.514444, course, (int)ep[2], (int)ep[1], (int)ep[0] % 100,
             r->stat == SOLQ_FIX ? 'R' : r->stat == SOLQ_FLOAT ? 'F' :
             r->stat == SOLQ_SINGLE ? 'A' : 'D');

    if (r->stat != SOLQ_SINGLE) snprintf(age, sizeof(age), "%.1f", r->age);
    sentence(&b, "GPGGA,%02d%02d%02d.%02d,%s,%c,%s,%c,%d,%02d,%.2f,%.3f,M,%.3f,M,%s,",
             (int)ep[3], (int)ep[4], cs / 100, cs % 100, lat, ns, lon, ew,
             quality(r->stat), r->sats, hdop > 99.99 ? 99.99 : hdop,
             r->alt_msl, r->geoid_sep, age);
    return b.full ? 0 : b.len;
}

int nmea_no_fix(char *out, int cap)
{
    nmea_buf_t b = {out, cap, 0, false};
    sentence(&b, "GPRMC,,V,,,,,,,,,,N");
    sentence(&b, "GPGGA,,,,,,0,00,99.99,,M,,M,,");
    return b.full ? 0 : b.len;
}
