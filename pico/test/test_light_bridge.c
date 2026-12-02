/*------------------------------------------------------------------------------
* test_light_bridge.c : light bridge routing, LED_CONTROL format and the
* colour / thermal / power model
*
* Frames below were produced by pymavlink (ardupilotmega), not by hand.
*-----------------------------------------------------------------------------*/
#include "mav_route.h"
#include "mav_msginfo.h"
#include "light_model.h"
#include "test_util.h"
#include <string.h>

/* LED_CONTROL to sys 12: pattern 255, R10 G20 B30 W40, fade 500 ms */
static const uint8_t LED_RGBW_FADE[] = {
    0xfd,0x0a,0x00,0x00,0x00,0xff,0xbe,0xba,0x00,0x00,0x0c,0x00,
    0x00,0xff,0x05,0x0a,0x14,0x1e,0x28,0x32,0xa4,0xb6,
};
/* LED_CONTROL to sys 0 (all): R255 G128 B0, no W */
static const uint8_t LED_RGB_BCAST[] = {
    0xfd,0x07,0x00,0x00,0x00,0xff,0xbe,0xba,0x00,0x00,0x00,0x00,
    0x00,0xff,0x03,0xff,0x80,0x57,0xe7,
};
/* LED_CONTROL to sys 13 (another drone): off */
static const uint8_t LED_OFF_OTHER[] = {
    0xfd,0x01,0x00,0x00,0x00,0xff,0xbe,0xba,0x00,0x00,0x0d,0xd7,
    0xbc,
};
/* LED_CONTROL to sys 12: pattern 1 (not ours) */
static const uint8_t LED_PATTERN_1[] = {
    0xfd,0x04,0x00,0x00,0x00,0xff,0xbe,0xba,0x00,0x00,0x0c,0x00,
    0x00,0x01,0x28,0x32,
};
/* COMMAND_LONG arm, to sys 12 */
static const uint8_t CMD_TO_12[] = {
    0xfd,0x20,0x00,0x00,0x00,0xff,0xbe,0x4c,0x00,0x00,0x00,0x00,
    0x80,0x3f,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x90,0x01,0x0c,0x01,0xe1,0xb1,
};
/* COMMAND_LONG arm, to sys 13 */
static const uint8_t CMD_TO_13[] = {
    0xfd,0x20,0x00,0x00,0x00,0xff,0xbe,0x4c,0x00,0x00,0x00,0x00,
    0x80,0x3f,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x90,0x01,0x0d,0x01,0x3d,0xeb,
};
/* COMMAND_LONG arm, to sys 1 (the FC before its id is applied) */
static const uint8_t CMD_TO_1[] = {
    0xfd,0x20,0x00,0x00,0x00,0xff,0xbe,0x4c,0x00,0x00,0x00,0x00,
    0x80,0x3f,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x90,0x01,0x01,0x01,0x9e,0x4e,
};
/* GPS_RTCM_DATA, fragmented, no target */
static const uint8_t RTCM[] = {
    0xfd,0x20,0x00,0x00,0x00,0xff,0xbe,0xe9,0x00,0x00,0x01,0x1e,
    0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0a,0x0b,
    0x0c,0x0d,0x0e,0x0f,0x10,0x11,0x12,0x13,0x14,0x15,0x16,0x17,
    0x18,0x19,0x1a,0x1b,0x1c,0x1d,0x8b,0xf1,
};
/* HEARTBEAT from QGC */
static const uint8_t HB_GCS[] = {
    0xfd,0x09,0x00,0x00,0x00,0xff,0xbe,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x06,0x08,0x00,0x04,0x03,0x3d,0x48,
};
/* PARAM_REQUEST_LIST to sys 0 */
static const uint8_t PARAM_LIST_0[] = {
    0xfd,0x01,0x00,0x00,0x00,0xff,0xbe,0x15,0x00,0x00,0x00,0xa5,
    0x2e,
};
/* DEBUG_VECT rgb 0,1,0.5 from the FC */
static const uint8_t DV_RGB[] = {
    0xfd,0x17,0x00,0x00,0x00,0x01,0x01,0xfa,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x80,0x3f,0x00,0x00,0x00,0x3f,0x72,0x67,0x62,0x15,0xdc,
};

#define LEN(a) ((uint16_t)sizeof(a))

static void test_table(void)
{
    TEST_BEGIN("generated message table");
    const mav_msginfo_t *mi = mav_msginfo_find(186);
    CHECK(mi && mi->crc_extra == 72 && mi->target_system == 0, "LED_CONTROL: crc 72, target at 0");
    mi = mav_msginfo_find(76);
    CHECK(mi && mi->target_system == 30 && mi->target_component == 31, "COMMAND_LONG targets at 30/31");
    mi = mav_msginfo_find(233);
    CHECK(mi && mi->target_system == MAV_NO_FIELD, "GPS_RTCM_DATA has no target");
    CHECK(mav_msginfo_find(54321) == NULL, "unknown id -> NULL");
    for (unsigned i = 1; i < mav_msginfo_count; i++)
        if (mav_msginfo[i].msgid <= mav_msginfo[i - 1].msgid) { CHECK(0, "table sorted at %u", i); return; }
    CHECK(1, "table sorted (%u messages)", mav_msginfo_count);
}

static void test_frames(void)
{
    TEST_BEGIN("frame helpers");
    CHECK(mavr_frame_len(LED_RGBW_FADE, LEN(LED_RGBW_FADE)) == LEN(LED_RGBW_FADE), "frame length from header");
    CHECK(mavr_crc_ok(LED_RGBW_FADE, LEN(LED_RGBW_FADE)), "CRC of a pymavlink frame");
    uint8_t bad[sizeof(LED_RGBW_FADE)];
    memcpy(bad, LED_RGBW_FADE, sizeof(bad));
    bad[16] ^= 1;
    CHECK(!mavr_crc_ok(bad, LEN(bad)), "flipped bit fails CRC");
    CHECK(mavr_target_system(CMD_TO_13) == 13, "COMMAND_LONG target read");
    CHECK(mavr_target_system(RTCM) == -1, "RTCM has no target");
    /* PARAM_REQUEST_LIST to 0/0 is truncated to one byte: the zero-fill rule */
    CHECK(mavr_target_system(PARAM_LIST_0) == 0, "truncated payload reads as zero");
}

static void test_led_control(void)
{
    light_cmd_t c;
    TEST_BEGIN("LED_CONTROL format");
    CHECK(mavr_from_ground(LED_RGBW_FADE, LEN(LED_RGBW_FADE), 12, 1, &c) == MAVR_LIGHT, "to us: consumed");
    CHECK(c.r == 10 && c.g == 20 && c.b == 30 && c.w == 40 && c.has_w, "RGBW bytes");
    CHECK(c.fade_ms == 500, "fade byte in 10 ms units");
    CHECK(mavr_from_ground(LED_RGB_BCAST, LEN(LED_RGB_BCAST), 12, 12, &c) == MAVR_LIGHT, "to all: consumed");
    CHECK(c.r == 255 && c.g == 128 && c.b == 0 && !c.has_w && c.fade_ms == 0, "RGB only, white synthesised later");
    CHECK(mavr_from_ground(LED_OFF_OTHER, LEN(LED_OFF_OTHER), 12, 12, &c) == MAVR_DROP, "another drone's: dropped");
    CHECK(mavr_from_ground(LED_OFF_OTHER, LEN(LED_OFF_OTHER), 13, 13, &c) == MAVR_LIGHT && c.r + c.g + c.b + c.w == 0,
          "pattern 0 is off");
    CHECK(mavr_from_ground(LED_PATTERN_1, LEN(LED_PATTERN_1), 12, 12, &c) == MAVR_IGNORE, "other patterns ignored");
    uint8_t bad[sizeof(LED_RGBW_FADE)];
    memcpy(bad, LED_RGBW_FADE, sizeof(bad));
    bad[15] = 99;
    CHECK(mavr_from_ground(bad, LEN(bad), 12, 12, &c) == MAVR_DROP, "corrupt LED_CONTROL dropped");
}

static void test_routing(void)
{
    light_cmd_t c;
    TEST_BEGIN("ground -> FC routing");
    CHECK(mavr_from_ground(CMD_TO_12, LEN(CMD_TO_12), 12, 12, &c) == MAVR_FORWARD, "command for us forwarded");
    CHECK(mavr_from_ground(CMD_TO_13, LEN(CMD_TO_13), 12, 12, &c) == MAVR_DROP, "command for drone 13 dropped");
    CHECK(mavr_from_ground(CMD_TO_1, LEN(CMD_TO_1), 12, 1, &c) == MAVR_FORWARD, "FC's old id still reachable");
    CHECK(mavr_from_ground(RTCM, LEN(RTCM), 12, 12, &c) == MAVR_FORWARD, "RTCM always forwarded");
    CHECK(mavr_from_ground(HB_GCS, LEN(HB_GCS), 12, 12, &c) == MAVR_FORWARD, "GCS heartbeat forwarded");
    CHECK(mavr_from_ground(PARAM_LIST_0, LEN(PARAM_LIST_0), 12, 12, &c) == MAVR_FORWARD, "broadcast request forwarded");
}

static void test_debug_vect(void)
{
    light_cmd_t c;
    TEST_BEGIN("Skybrush DEBUG_VECT rgb");
    CHECK(mavr_parse_debug_vect_rgb(DV_RGB, &c), "recognised");
    CHECK(c.r == 0 && c.g == 255 && c.b == 128 && !c.has_w, "0..1 floats to 8 bit");
    CHECK(!mavr_parse_debug_vect_rgb(CMD_TO_12, &c), "other messages are not");
}

static void test_model(void)
{
    light_cal_t cal;
    light_model_t m;
    light_cmd_t c = {0};
    float mix[LM_N];
    TEST_BEGIN("colour, power and temperature model");

    lm_default_cal(&cal);
    c.r = c.g = c.b = 200;
    lm_mix_white(&c, 1.0f, mix);
    CHECK(mix[LM_W] == 200 && mix[LM_R] == 0, "full white mix moves grey to W");
    lm_mix_white(&c, 0.5f, mix);
    CHECK(mix[LM_W] == 100 && mix[LM_R] == 100, "half mix splits it");

    lm_init(&m, &cal);
    c.r = 255; c.g = c.b = 0; c.has_w = true; c.w = 0;
    lm_command(&m, &c, 0);
    lm_update(&m, 0, 0.01f, 25.0f, true);
    CHECK_NEAR(m.duty[LM_R], 1.0, 1e-6, "full red at 25 C");
    CHECK_NEAR(m.out_w, LM_FULL_W[LM_R], 1e-4, "power estimate");
    lm_update(&m, 0, 0.01f, 70.0f, true);
    CHECK_NEAR(m.duty[LM_R], 0.5, 1e-6, "half at 70 C");
    lm_update(&m, 0, 0.01f, 85.0f, true);
    CHECK(m.duty[LM_R] == 0.0f, "off above 80 C");
    lm_update(&m, 0, 0.01f, 25.0f, false);
    CHECK_NEAR(m.duty[LM_R], 0.5, 1e-6, "broken NTC halves output");

    c.r = 128;
    lm_command(&m, &c, 0);
    lm_update(&m, 0, 0.01f, 25.0f, true);
    CHECK_NEAR(m.duty[LM_R], powf(128 / 255.0f, 2.2f), 1e-5, "gamma 2.2");

    /* Fade: halfway after half the time */
    lm_init(&m, &cal);
    c.r = 0; c.g = 255; c.fade_ms = 1000;
    lm_command(&m, &c, 1000);
    lm_update(&m, 1500, 0.01f, 25.0f, true);
    CHECK_NEAR(m.cur[LM_G], 127.5, 0.01, "fade halfway");
    lm_update(&m, 2100, 0.01f, 25.0f, true);
    CHECK_NEAR(m.cur[LM_G], 255.0, 0.01, "fade done");

    /* Power cap: full white on all four (23.6 W) is allowed briefly, then the
     * 30 s average settles at the budget. */
    lm_init(&m, &cal);
    c.r = c.g = c.b = c.w = 255; c.fade_ms = 0; c.has_w = true;
    lm_command(&m, &c, 0);
    lm_update(&m, 0, 0.01f, 25.0f, true);
    CHECK(m.out_w > 20.0f, "a flash of full power is allowed (%.1f W)", m.out_w);
    for (int i = 0; i < 30000; i++) lm_update(&m, 0, 0.01f, 25.0f, true);
    CHECK_NEAR(m.avg_w, cal.budget_w, 0.1, "300 s later the average sits at the budget");
    CHECK(m.out_w <= cal.budget_w + 0.01f, "and the output is capped (%.2f W)", m.out_w);

    /* Calibration gain scales a channel */
    cal.gain[LM_B] = 0.5f;
    lm_init(&m, &cal);
    c.r = c.g = c.w = 0; c.b = 255;
    lm_command(&m, &c, 0);
    lm_update(&m, 0, 0.01f, 25.0f, true);
    CHECK_NEAR(m.duty[LM_B], 0.5, 1e-6, "blue gain 0.5");
}

int main(void)
{
    test_table();
    test_frames();
    test_led_control();
    test_routing();
    test_debug_vect();
    test_model();
    TEST_SUMMARY();
    return g_tests_failed ? 1 : 0;
}
