/*------------------------------------------------------------------------------
* light_modes.c : colour cycle and direction mode (see light_modes.h)
*-----------------------------------------------------------------------------*/
#include "light_modes.h"
#include <math.h>
#include <string.h>

static uint8_t to8(float v) { return (uint8_t)(v <= 0 ? 0 : v >= 1 ? 255 : v * 255.0f + 0.5f); }

void hsv_to_rgb8(float h, float s, float v, uint8_t *r, uint8_t *g, uint8_t *b)
{
    float rr, gg, bb;
    h = h - floorf(h);
    float x = h * 6.0f;
    int i = (int)x;
    float f = x - i, p = v * (1 - s), q = v * (1 - s * f), t = v * (1 - s * (1 - f));
    switch (i % 6) {
    case 0:  rr = v; gg = t; bb = p; break;
    case 1:  rr = q; gg = v; bb = p; break;
    case 2:  rr = p; gg = v; bb = t; break;
    case 3:  rr = p; gg = q; bb = v; break;
    case 4:  rr = t; gg = p; bb = v; break;
    default: rr = v; gg = p; bb = q; break;
    }
    *r = to8(rr); *g = to8(gg); *b = to8(bb);
}

void demo_colour(uint32_t t_ms, uint32_t period_ms, uint8_t bright, light_cmd_t *out)
{
    memset(out, 0, sizeof(*out));
    if (!period_ms) period_ms = 10000;
    hsv_to_rgb8((float)(t_ms % period_ms) / (float)period_ms, 1.0f, bright / 255.0f, &out->r, &out->g, &out->b);
    out->has_w = true;                    /* W stays off: saturated colours */
}

void dir_offset(int32_t home_lat, int32_t home_lon, int32_t lat, int32_t lon, float *dn, float *de)
{
    const double R = 6371000.0, D = 3.14159265358979323846 / 180.0 * 1e-7;
    double la = (lat + home_lat) * 0.5 * D;
    *dn = (float)((double)(lat - home_lat) * D * R);
    *de = (float)((double)(lon - home_lon) * D * R * cos(la));
}

void dir_update(dir_state_t *st, const dir_input_t *in, const dir_cfg_t *cfg,
                uint32_t now_ms, light_cmd_t *out)
{
    memset(out, 0, sizeof(*out));
    out->has_w = true;
    out->fade_ms = 300;

    st->valid = in->home_ok && in->pos_ok && (uint32_t)(now_ms - in->pos_ms) < DIR_STALE_MS;
    if (!st->valid) {
        /* no position or no home: slow dim purple pulse, 2 s period */
        float ph = (float)(now_ms % 2000) / 2000.0f;
        float k = 0.5f - 0.5f * cosf(ph * 2.0f * 3.14159265f);
        out->r = (uint8_t)(10 + 30 * k);
        out->b = (uint8_t)(14 + 42 * k);
        out->fade_ms = 0;
        st->sense = DIR_NONE;
        return;
    }

    float dn, de;
    dir_offset(in->home_lat, in->home_lon, in->lat, in->lon, &dn, &de);
    st->dist_m = sqrtf(dn * dn + de * de);
    st->radial = st->dist_m > 0.5f ? (in->vn * dn + in->ve * de) / st->dist_m : 0.0f;

    if (st->radial > cfg->deadband) st->sense = DIR_AWAY;
    else if (st->radial < -cfg->deadband) st->sense = DIR_TOWARDS;
    /* inside the deadband: keep whatever it was */

    float max_m = cfg->max_m > 1.0f ? cfg->max_m : 1.0f;
    float frac = st->dist_m / max_m;
    if (frac > 1.0f) frac = 1.0f;
    float b = cfg->min_frac + (1.0f - cfg->min_frac) * frac;
    uint8_t v = to8(b);

    if (st->sense == DIR_AWAY) out->r = v;
    else if (st->sense == DIR_TOWARDS) out->b = v;
    else { out->r = out->g = out->b = (uint8_t)(v / 3); }   /* not yet moving: dim white */
}

light_layer_t light_select(const layer_in_t *in)
{
    bool sw = in->rc_ch && in->rc_seen && in->rc_us > in->rc_thresh;
    if (in->dir_forced || in->dir_preview || sw) return LAYER_DIRECTION;
    if (in->demo_on) return LAYER_DEMO;
    return LAYER_BASE;
}
