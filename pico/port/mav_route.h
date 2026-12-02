/*------------------------------------------------------------------------------
* mav_route.h : routing decisions for the light bridge
*
*   ground (Wi-Fi)  --->  light bridge  --->  flight controller (UART)
*
* Everything from the ground goes to the flight controller, except:
*   - LED_CONTROL addressed to this drone, which the bridge consumes and shows,
*   - anything carrying a target_system that is another drone's, which would
*     only cost UART time (the GCS addresses 40 drones over one network).
* Messages without a target (GPS_RTCM_DATA, heartbeats, ...) always pass, so
* RTK corrections and fragmented RTCM reach the FC untouched.
*
* Field offsets come from mav_msginfo.c, generated from pymavlink. Frames are
* never rewritten: the system id is set on the FC itself, not in packets.
*-----------------------------------------------------------------------------*/
#ifndef MAV_ROUTE_H
#define MAV_ROUTE_H
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MAVLINK_MSG_LED_CONTROL       186
#define MAVLINK_MSG_DEBUG_VECT        250
#define LED_CONTROL_PATTERN_OFF         0
#define LED_CONTROL_PATTERN_CUSTOM    255

/* LED_CONTROL patterns for the automatic modes (custom_bytes[0] 1 = on) */
#define LED_CONTROL_PATTERN_DEMO      250   /* bytes: on, brightness, period s */
#define LED_CONTROL_PATTERN_DIRECTION 251   /* bytes: on                       */

typedef enum { LCMD_COLOUR = 0, LCMD_DEMO, LCMD_DIRECTION } light_cmd_kind_t;

/* One light command, whatever its source. */
typedef struct {
    uint8_t  r, g, b, w;
    bool     has_w;      /* false: synthesise white from RGB (see light_model) */
    uint16_t fade_ms;
    light_cmd_kind_t kind;  /* COLOUR, or switching a mode: */
    bool     mode_on;
    uint8_t  bright;     /* demo brightness, 0 = keep                          */
    uint8_t  period_s;   /* demo period, 0 = keep                              */
} light_cmd_t;

typedef enum {
    MAVR_FORWARD = 0,    /* pass to the FC                                  */
    MAVR_DROP,           /* addressed to another system, or corrupt          */
    MAVR_LIGHT,          /* a light command for us: *cmd is filled, consume  */
    MAVR_IGNORE,         /* a light command for us that changes nothing      */
} mavr_action_t;

/* Frame accessors (v1 and v2). Payload bytes past a v2 frame's truncated
 * length read as zero, as the MAVLink 2 spec requires. */
uint32_t       mavr_msgid(const uint8_t *f);
uint8_t        mavr_payload_len(const uint8_t *f);
const uint8_t *mavr_payload(const uint8_t *f);
uint8_t        mavr_u8(const uint8_t *f, unsigned ofs);
/* Total frame length implied by the header, 0 if it is not a frame start. */
uint16_t       mavr_frame_len(const uint8_t *f, uint16_t avail);
/* CRC check against the generated CRC_EXTRA; false for unknown messages. */
bool           mavr_crc_ok(const uint8_t *f, uint16_t len);
/* target_system of a frame, or -1 if the message has none. */
int            mavr_target_system(const uint8_t *f);

/* LED_CONTROL (#186) in this project's format, see pico/README.md:
 *   pattern 0                 -> off
 *   pattern 255, custom_len>=3 -> custom_bytes R, G, B [, W [, fade 10 ms]]
 *   pattern 250                -> colour cycle: on, brightness, period s
 *   pattern 251                -> direction mode: on
 * Returns MAVR_LIGHT with *cmd set, MAVR_IGNORE for any other pattern. */
mavr_action_t  mavr_parse_led_control(const uint8_t *f, light_cmd_t *cmd);

/* Telemetry the light modes need, decoded from the FC's frames. */
#define MAVLINK_MSG_GLOBAL_POSITION_INT 33
#define MAVLINK_MSG_RC_CHANNELS         65
#define MAVLINK_MSG_HOME_POSITION      242
bool mavr_parse_global_position(const uint8_t *f, int32_t *lat, int32_t *lon, float *vn, float *ve);
bool mavr_parse_home(const uint8_t *f, int32_t *lat, int32_t *lon);
/* RC channel 1..18 in microseconds, 0 if absent or not this message. */
uint16_t mavr_rc_channel(const uint8_t *f, int ch);

/* Skybrush show firmware's DEBUG_VECT "rgb" (x, y, z in 0..1). */
bool           mavr_parse_debug_vect_rgb(const uint8_t *f, light_cmd_t *cmd);

/* Decide what to do with one complete frame from the ground. `fc_sysid` is
 * the FC's current id (0 if not seen), which may differ from ours until the
 * bridge has applied its id to the FC. */
mavr_action_t  mavr_from_ground(const uint8_t *f, uint16_t len, uint8_t our_sysid,
                                uint8_t fc_sysid, light_cmd_t *cmd);

#ifdef __cplusplus
}
#endif
#endif
