/*------------------------------------------------------------------------------
* nav_report.h : an RTK solution in the units a flight controller wants
*
* Shared by the two ways of handing a position to ArduPilot: MAVLink GPS_INPUT
* (mav_bridge.c) and NMEA on a GPS serial port (nmea_out.c).
*-----------------------------------------------------------------------------*/
#ifndef NAV_REPORT_H
#define NAV_REPORT_H
#include <stdbool.h>
#include <stdint.h>
#include "rtklib.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    gtime_t  time;             /* GPST */
    uint8_t  stat;             /* SOLQ_xxx */
    uint8_t  sats;
    double   lat, lon;         /* degrees */
    double   alt_msl;          /* metres: ellipsoidal height - geoid_sep */
    double   geoid_sep;
    double   age;              /* age of the corrections used, seconds */
    float    hdop, vdop;
    bool     dop_valid;
    float    vn, ve, vd;       /* m/s, NED */
    float    speed_acc;        /* m/s, 1 sigma */
    bool     vel_valid;
    float    sd_e, sd_n, sd_u; /* m, 1 sigma, from the filter covariance */
} nav_report_t;

/* False when there is no position to report. */
bool nav_report(nav_report_t *r, const rtk_t *rtk, double geoid_sep);

#ifdef __cplusplus
}
#endif
#endif
