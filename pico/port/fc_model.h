/*------------------------------------------------------------------------------
* fc_model.h : what ArduPilot does between a correction stream and a GPS port
*
* The stand-in flight controller (app/fc_standin.c) uses this so that the RTK
* Pico sees corrections arrive as they will from the real one. Behaviour copied
* from ArduPilot's AP_GPS:
*   - corrections go out one whole RTCM message at a time, never a part
*   - a message is dropped, silently, if the serial port's transmit buffer does
*     not have room for all of it (AP_GPS_Backend::inject_data)
*   - a message over 720 bytes cannot be sent at all: GPS_RTCM_DATA carries at
*     most four fragments of 180 bytes
*   - nothing goes out until the GPS has been heard from, and nothing goes out
*     after it has been silent for 4 s
* and it reads the NMEA coming back with the driver's rules: an epoch counts
* once RMC and GGA are both in, with velocity from $PHD when present.
*-----------------------------------------------------------------------------*/
#ifndef FC_MODEL_H
#define FC_MODEL_H
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FCM_MAX_RTCM      720
#define FCM_GPS_TIMEOUT_MS 4000
/* ArduPilot's HAL_UART_MIN_TX_SIZE. Boards with 500 KB of RAM or more get
 * twice this; the smaller figure is the harder test. */
#ifndef FCM_TX_BUF
#define FCM_TX_BUF        512
#endif

typedef struct {
    bool     gps_present;
    uint8_t  quality;          /* GGA: 0 none, 1 single, 2 DGPS, 4 fix, 5 float */
    uint8_t  sats;
    double   lat, lon, alt, hdop;
    float    vn, ve, vd;
    float    h_acc, v_acc, s_acc;
    double   corr_age;         /* seconds, -1 if not given */
    char     utc[12];
} fcm_gps_t;

typedef struct {
    uint32_t rtcm_bytes, rtcm_msgs, rtcm_crc, rtcm_junk;
    uint32_t sent;                               /* messages passed to the GPS */
    uint32_t drop_full, drop_long, drop_no_gps;
    uint32_t nmea_ok, nmea_bad, epochs;
    uint32_t gps_lost;
    uint16_t last_type;
} fcm_stats_t;

void fcm_reset(void);

/* Corrections in, from the network. May be called from an interrupt as long as
 * the other calls are made with that interrupt held off. */
void fcm_rtcm_byte(uint8_t b);
/* Next byte for the GPS port. */
bool fcm_next_tx(uint8_t *b);

/* A byte from the GPS port. True when it completed an epoch. */
bool fcm_nmea_byte(uint8_t b, uint32_t now_ms);
void fcm_poll(uint32_t now_ms);

const fcm_gps_t   *fcm_gps(void);
const fcm_stats_t *fcm_stats(void);

#ifdef __cplusplus
}
#endif
#endif
