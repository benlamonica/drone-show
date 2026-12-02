/*------------------------------------------------------------------------------
* light_modes.h : the light controller's two automatic colour modes
*
*   Colour cycle (demo): a smooth sweep round the hue circle at full
*   saturation, at a set brightness and period, until it is stopped.
*
*   Direction: red while the drone flies away from home, blue while it flies
*   towards it, brighter the further away it is. Radial speed is the
*   horizontal velocity projected on the direction from home:
*       radial = (v_N * d_N + v_E * d_E) / |d|      (+ away, - towards)
*   Inside the deadband the colour holds (hysteresis), so a hovering drone
*   doesn't flicker. Without a GPS position or a home, a slow dim purple pulse.
*
* Pure arithmetic: the inputs are decoded MAVLink fields, so this runs in the
* host tests.
*-----------------------------------------------------------------------------*/
#ifndef LIGHT_MODES_H
#define LIGHT_MODES_H
#include <stdint.h>
#include <stdbool.h>
#include "mav_route.h"

#ifdef __cplusplus
extern "C" {
#endif

/* h in [0, 1) round the circle, s and v in [0, 1] */
void hsv_to_rgb8(float h, float s, float v, uint8_t *r, uint8_t *g, uint8_t *b);

/* Colour of the demo at time t. period_ms is a full cycle. */
void demo_colour(uint32_t t_ms, uint32_t period_ms, uint8_t bright, light_cmd_t *out);

typedef struct {
    bool     home_ok;
    int32_t  home_lat, home_lon;      /* degE7 */
    bool     pos_ok;
    int32_t  lat, lon;                /* degE7 */
    float    vn, ve;                  /* m/s */
    uint32_t pos_ms;                  /* when the position arrived */
} dir_input_t;

typedef struct {
    float max_m;                      /* full brightness at this distance */
    float min_frac;                   /* brightness at home, 0..1          */
    float deadband;                   /* m/s either side of zero           */
} dir_cfg_t;

typedef enum { DIR_NONE = 0, DIR_TOWARDS = -1, DIR_AWAY = 1 } dir_sense_t;

typedef struct {
    dir_sense_t sense;                /* held through the deadband */
    float       dist_m, radial;       /* last computed */
    bool        valid;                /* position and home both usable */
} dir_state_t;

#define DIR_STALE_MS 2000             /* no position this long: "no data" */

/* Advance the direction state and produce the colour to show. */
void dir_update(dir_state_t *st, const dir_input_t *in, const dir_cfg_t *cfg,
                uint32_t now_ms, light_cmd_t *out);

/* Horizontal offset from home, metres north and east (flat earth: fine for
 * show-sized distances). */
void dir_offset(int32_t home_lat, int32_t home_lon, int32_t lat, int32_t lon, float *dn, float *de);

/* Which layer is on the LEDs. Highest first: direction mode (the RC switch,
 * the web page / LED_CONTROL 251, or a bench preview), then the colour
 * cycle, then the base colour (show, LED_CONTROL, web page). */
typedef enum { LAYER_BASE = 0, LAYER_DEMO, LAYER_DIRECTION } light_layer_t;

typedef struct {
    bool     dir_forced;        /* web page or LED_CONTROL 251            */
    bool     dir_preview;       /* /api/dirsim running                     */
    uint8_t  rc_ch;             /* switch channel, 0 = none                */
    bool     rc_seen;           /* that channel has been reported at least once */
    uint16_t rc_us, rc_thresh;  /* last value, on above this               */
    bool     demo_on;
} layer_in_t;

/* The switch keeps its last reported position if RC_CHANNELS stops. */
light_layer_t light_select(const layer_in_t *in);

#ifdef __cplusplus
}
#endif
#endif
