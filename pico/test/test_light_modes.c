/*------------------------------------------------------------------------------
* test_light_modes.c : colour cycle and direction mode
*
* HSV conversion, the radial-speed / distance / brightness math with its
* deadband, the no-data indication, and the telemetry decoders against frames
* produced by pymavlink.
*-----------------------------------------------------------------------------*/
#include "light_modes.h"
#include "mav_route.h"
#include "test_util.h"
#include <string.h>
#include <math.h>

/* GLOBAL_POSITION_INT lat 30.0 lon -90.0, vx 2.50 vy -1.25 m/s */
static const uint8_t GPI[] = {
    0xfd,0x1c,0x00,0x00,0x00,0x01,0x01,0x21,0x00,0x00,0x40,0xe2,
    0x01,0x00,0x00,0xa3,0xe1,0x11,0x00,0x17,0x5b,0xca,0x90,0xd0,
    0x03,0x00,0x98,0x3a,0x00,0x00,0xfa,0x00,0x83,0xff,0x1e,0x00,
    0x28,0x23,0x17,0x3d,
};
/* HOME_POSITION lat 29.999 lon -89.998 */
static const uint8_t HOME[] = {
    0xfd,0x1c,0x00,0x00,0x00,0x01,0x01,0xf2,0x00,0x00,0xf0,0x7b,
    0xe1,0x11,0x20,0x65,0x5b,0xca,0x40,0x0d,0x03,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x80,0x3f,0x41,0x95,
};
/* RC_CHANNELS: ch 1-9 1500, ch 10 1900, ch 11-18 1100 */
static const uint8_t RC[] = {
    0xfd,0x2a,0x00,0x00,0x00,0x01,0x01,0x41,0x00,0x00,0xe8,0x03,
    0x00,0x00,0xdc,0x05,0xdc,0x05,0xdc,0x05,0xdc,0x05,0xdc,0x05,
    0xdc,0x05,0xdc,0x05,0xdc,0x05,0xdc,0x05,0x6c,0x07,0x4c,0x04,
    0x4c,0x04,0x4c,0x04,0x4c,0x04,0x4c,0x04,0x4c,0x04,0x4c,0x04,
    0x4c,0x04,0x10,0xff,0x40,0xee,
};
/* LED_CONTROL to all: demo on, brightness 60, 8 s */
static const uint8_t LED_DEMO[] = {
    0xfd,0x08,0x00,0x00,0x00,0xff,0xbe,0xba,0x00,0x00,0x00,0x00,
    0x00,0xfa,0x03,0x01,0x3c,0x08,0x20,0x49,
};
/* LED_CONTROL to 12: direction mode off */
static const uint8_t LED_DIR_OFF[] = {
    0xfd,0x05,0x00,0x00,0x00,0xff,0xbe,0xba,0x00,0x00,0x0c,0x00,
    0x00,0xfb,0x01,0x2e,0x45,
};

#define LEN(a) ((uint16_t)sizeof(a))

/* home at 30N 90W; a position `n` m north and `e` m east of it */
#define HLAT 300000000
#define HLON -900000000
static dir_input_t at(float n, float e, float vn, float ve, uint32_t t)
{
    dir_input_t in = {0};
    in.home_ok = true; in.home_lat = HLAT; in.home_lon = HLON;
    in.pos_ok = true;
    in.lat = HLAT + (int32_t)lroundf(n / 6371000.0f * 180.0f / 3.14159265f * 1e7f);
    in.lon = HLON + (int32_t)lroundf(e / (6371000.0f * cosf(30.0f * 3.14159265f / 180.0f)) * 180.0f / 3.14159265f * 1e7f);
    in.vn = vn; in.ve = ve; in.pos_ms = t;
    return in;
}

int main(void)
{
    uint8_t r, g, b;
    light_cmd_t c;
    TEST_BEGIN("HSV");
    hsv_to_rgb8(0.0f, 1, 1, &r, &g, &b);       CHECK(r == 255 && g == 0 && b == 0, "0 deg red");
    hsv_to_rgb8(1.0f / 3, 1, 1, &r, &g, &b);   CHECK(r == 0 && g == 255 && b == 0, "120 deg green");
    hsv_to_rgb8(2.0f / 3, 1, 1, &r, &g, &b);   CHECK(r == 0 && g == 0 && b == 255, "240 deg blue");
    hsv_to_rgb8(1.0f / 6, 1, 1, &r, &g, &b);   CHECK(r == 255 && g == 255 && b == 0, "60 deg yellow");
    hsv_to_rgb8(0.5f, 1, 0.5f, &r, &g, &b);    CHECK(r == 0 && g == 128 && b == 128, "half-bright cyan");
    hsv_to_rgb8(1.25f, 1, 1, &r, &g, &b);      CHECK(r == 128 && g == 255 && b == 0, "wraps past 1");
    demo_colour(2500, 10000, 255, &c);         CHECK(c.g == 255 && c.b == 0 && c.w == 0 && c.has_w, "demo: quarter way is green-ish, W off");
    demo_colour(12500, 10000, 255, &c);        CHECK(c.g == 255 && c.r < 255, "demo wraps each period");
    demo_colour(0, 10000, 64, &c);             CHECK(c.r == 64, "demo brightness scales value");

    TEST_BEGIN("distance from home");
    float dn, de;
    dir_offset(HLAT, HLON, HLAT + 8993, HLON, &dn, &de);   /* ~100 m north */
    CHECK_NEAR(dn, 100.0, 0.2, "0.0008993 deg north is 100 m");
    dir_offset(HLAT, HLON, HLAT, HLON + 10385, &dn, &de);  /* ~100 m east at 30N */
    CHECK_NEAR(de, 100.0, 0.2, "east scaled by cos(latitude)");

    TEST_BEGIN("direction mode");
    dir_state_t st = {0};
    dir_cfg_t cfg = { 100.0f, 0.1f, 0.5f };
    dir_input_t in = at(50, 0, 3, 0, 1000);
    dir_update(&st, &in, &cfg, 1000, &c);
    CHECK(st.valid && st.sense == DIR_AWAY && c.r > 0 && c.b == 0, "50 m north flying north: red");
    CHECK_NEAR(st.dist_m, 50.0, 0.3, "distance");
    CHECK_NEAR(st.radial, 3.0, 0.01, "radial speed");
    CHECK_NEAR(c.r, 255 * (0.1 + 0.9 * 0.5), 1.0, "brightness: min + (1 - min) x 50 / 100");
    in = at(50, 0, -3, 0, 1100);
    dir_update(&st, &in, &cfg, 1100, &c);
    CHECK(st.sense == DIR_TOWARDS && c.b > 0 && c.r == 0, "flying south, towards home: blue");
    in = at(50, 0, 0.3f, 0, 1200);
    dir_update(&st, &in, &cfg, 1200, &c);
    CHECK(st.sense == DIR_TOWARDS && c.b > 0, "0.3 m/s away is inside the deadband: stays blue");
    in = at(30, 40, 0, 3, 1300);                /* 50 m out to the NE, flying east */
    dir_update(&st, &in, &cfg, 1300, &c);
    CHECK_NEAR(st.radial, 3.0 * 40 / 50, 0.02, "radial = v . d / |d| (2.4 m/s)");
    CHECK(st.sense == DIR_AWAY, "crossing outward at an angle: red");
    in = at(0, 50, 0, -3, 1350);                /* flying straight back west */
    dir_update(&st, &in, &cfg, 1350, &c);
    CHECK(st.sense == DIR_TOWARDS, "flying straight back: blue");
    in = at(50, 0, 0, 3, 1360);                 /* tangential: radial 0 */
    dir_update(&st, &in, &cfg, 1360, &c);
    CHECK(fabsf(st.radial) < 0.05f && st.sense == DIR_TOWARDS, "circling at constant range holds the colour");
    in = at(400, 0, 5, 0, 1400);
    dir_update(&st, &in, &cfg, 1400, &c);
    CHECK(c.r == 255, "beyond the max distance: full brightness");
    in = at(0, 0, 0, 0, 1500);
    dir_state_t fresh = {0};
    dir_update(&fresh, &in, &cfg, 1500, &c);
    CHECK(fresh.sense == DIR_NONE && c.r == c.g && c.g == c.b, "at home, not yet moving: dim white");
    in = at(50, 0, 3, 0, 1000);
    dir_update(&st, &in, &cfg, 1000 + DIR_STALE_MS + 1, &c);
    CHECK(!st.valid && c.r > 0 && c.b > c.r && c.g == 0, "stale position: purple pulse");
    in.home_ok = false;
    dir_update(&st, &in, &cfg, 1000, &c);
    CHECK(!st.valid && c.b > c.r, "no home: purple pulse");

    TEST_BEGIN("telemetry decoding (pymavlink frames)");
    int32_t lat, lon; float vn, ve;
    CHECK(mavr_parse_global_position(GPI, &lat, &lon, &vn, &ve) && lat == 300000000 && lon == -900000000,
          "GLOBAL_POSITION_INT lat/lon");
    CHECK_NEAR(vn, 2.5, 1e-6, "vx -> v north");
    CHECK_NEAR(ve, -1.25, 1e-6, "vy -> v east");
    CHECK(mavr_parse_home(HOME, &lat, &lon) && lat == 299990000 && lon == -899980000, "HOME_POSITION");
    CHECK(mavr_rc_channel(RC, 10) == 1900 && mavr_rc_channel(RC, 9) == 1500 && mavr_rc_channel(RC, 18) == 1100,
          "RC_CHANNELS by channel number");
    CHECK(mavr_rc_channel(GPI, 10) == 0, "RC from another message: 0");

    TEST_BEGIN("FC telemetry frames through to a colour");
    {
        dir_input_t din = {0};
        dir_state_t dst = {0};
        dir_cfg_t dcfg = { 100.0f, 0.1f, 0.5f };
        CHECK(mavr_parse_home(HOME, &din.home_lat, &din.home_lon), "home from HOME_POSITION");
        din.home_ok = true;
        CHECK(mavr_parse_global_position(GPI, &din.lat, &din.lon, &din.vn, &din.ve), "position from GLOBAL_POSITION_INT");
        din.pos_ok = true;
        din.pos_ms = 5000;
        dir_update(&dst, &din, &dcfg, 5100, &c);
        /* 111 m north and 193 m west of home, moving north and west: away */
        CHECK_NEAR(dst.dist_m, 223.0, 2.0, "distance from the two frames (%.1f m)", dst.dist_m);
        CHECK(dst.sense == DIR_AWAY && c.r == 255 && c.b == 0, "red at full brightness beyond 100 m");
    }

    TEST_BEGIN("LED_CONTROL mode patterns");
    CHECK(mavr_from_ground(LED_DEMO, LEN(LED_DEMO), 12, 12, &c) == MAVR_LIGHT && c.kind == LCMD_DEMO &&
          c.mode_on && c.bright == 60 && c.period_s == 8, "pattern 250: demo on, 60, 8 s");
    CHECK(mavr_from_ground(LED_DIR_OFF, LEN(LED_DIR_OFF), 12, 12, &c) == MAVR_LIGHT && c.kind == LCMD_DIRECTION &&
          !c.mode_on, "pattern 251: direction off");
    CHECK(mavr_from_ground(LED_DIR_OFF, LEN(LED_DIR_OFF), 13, 13, &c) == MAVR_DROP, "addressed to another drone: dropped");

    TEST_BEGIN("which layer is shown");
    layer_in_t L = {0};
    L.rc_thresh = 1700;
    CHECK(light_select(&L) == LAYER_BASE, "nothing on: base colour (show / LED_CONTROL / web)");
    L.demo_on = true;
    CHECK(light_select(&L) == LAYER_DEMO, "colour cycle over the base");
    L.rc_ch = 10; L.rc_seen = true; L.rc_us = 1900;
    CHECK(light_select(&L) == LAYER_DIRECTION, "switch high: direction over the colour cycle");
    L.rc_us = 1100;
    CHECK(light_select(&L) == LAYER_DEMO, "switch low: back to the colour cycle");
    L.rc_us = 1700;
    CHECK(light_select(&L) == LAYER_DEMO, "exactly at the threshold is off");
    L.rc_us = 1900; L.rc_seen = false;
    CHECK(light_select(&L) == LAYER_DEMO, "channel never reported: switch ignored");
    L.rc_seen = true; L.rc_ch = 0;
    CHECK(light_select(&L) == LAYER_DEMO, "no channel configured: switch ignored");
    L.demo_on = false; L.dir_forced = true;
    CHECK(light_select(&L) == LAYER_DIRECTION, "web page / LED_CONTROL 251 forces direction mode");
    L.dir_forced = false; L.dir_preview = true;
    CHECK(light_select(&L) == LAYER_DIRECTION, "bench preview shows direction mode");
    L.dir_preview = false;
    CHECK(light_select(&L) == LAYER_BASE, "all off: base colour again");

    TEST_SUMMARY();
    return g_tests_failed ? 1 : 0;
}
