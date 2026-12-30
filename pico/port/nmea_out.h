/*------------------------------------------------------------------------------
* nmea_out.h : the RTK position as NMEA, for an ArduPilot GPS serial port
*
* On the flight controller: SERIALn_PROTOCOL 5 (GPS), SERIALn_BAUD 115,
* GPS1_TYPE 5 (NMEA). NMEA rather than MAVLink GPS_INPUT because ArduPilot only
* passes corrections on to a GPS that has a serial port of its own: with
* GPS_TYPE 14 (MAV) there is no port, and inject_data() drops them.
*
* Each epoch is four sentences, position last:
*   $PHD,01,12  velocity north/east/down, cm/s   (AllyStar extension, which
*   $PHD,01,26  1-sigma accuracies, mm and mm/s   ArduPilot's driver reads)
*   $GPRMC      date, time, position, ground speed and course
*   $GPGGA      position, altitude, fix quality (4 fixed, 5 float), sats, HDOP
* ArduPilot takes the epoch once it has all of them.
*-----------------------------------------------------------------------------*/
#ifndef NMEA_OUT_H
#define NMEA_OUT_H
#include "nav_report.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NMEA_EPOCH_MAX 400           /* bytes; an epoch is about 300 */

/* Write one epoch; returns its length, 0 if `cap` is too small. */
int nmea_epoch(char *out, int cap, const nav_report_t *r);

/* The same with no position. ArduPilot drops a GPS that is silent for 4 s and
 * goes back to probing baud rates, and while it does that it passes no
 * corrections on, so the port has to keep talking before the first fix. */
int nmea_no_fix(char *out, int cap);

#ifdef __cplusplus
}
#endif
#endif
