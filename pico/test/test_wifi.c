/*------------------------------------------------------------------------------
* test_wifi.c : Wi-Fi network choice, test-and-switch, setup hotspot, stored
* settings migration, form decoding and the hotspot's DHCP replies
*-----------------------------------------------------------------------------*/
#include "wifi_mgr.h"
#include "light_cfg.h"
#include "dhcp_srv.h"
#include "test_util.h"
#include <string.h>

/* --- a fake radio ------------------------------------------------------------
 * Networks that exist, with their passwords; joining succeeds after 3 s if the
 * network exists and the password matches, fails with -3 (bad auth) or -2 (not
 * found) after 2 s otherwise. */
typedef struct { const char *ssid, *pass; bool up; } fake_net_t;
static fake_net_t air[4];
static uint32_t clk;
static char joining[40], jpass[70];
static uint32_t join_at;
static bool ap_on, linked;
static int joins, ap_starts;

static int f_join(const char *ssid, const char *pass)
{
    snprintf(joining, sizeof(joining), "%s", ssid);
    snprintf(jpass, sizeof(jpass), "%s", pass);
    join_at = clk;
    linked = false;
    joins++;
    return 0;
}
static int f_link(void)
{
    if (!joining[0]) return 0;
    for (int i = 0; i < 4; i++) {
        if (!air[i].ssid || strcmp(air[i].ssid, joining)) continue;
        if (!air[i].up) return clk - join_at > 2000 ? -2 : 1;
        if (strcmp(air[i].pass, jpass)) return clk - join_at > 2000 ? -3 : 1;
        if (clk - join_at > 3000) { linked = true; return WM_LINK_UP; }
        return 2;
    }
    return clk - join_at > 2000 ? -2 : 1;
}
static void f_leave(void) { joining[0] = 0; linked = false; }
static bool f_ap_start(void) { ap_on = true; ap_starts++; return true; }
static void f_ap_stop(void) { ap_on = false; }
static const wm_hooks_t H = { f_join, f_link, f_leave, f_ap_start, f_ap_stop };

static wifi_mgr_t w;
/* Run the manager for `ms`, polling every 250 ms like the firmware. */
static void run(uint32_t ms, bool ap_ok, bool page)
{
    for (uint32_t t = 0; t < ms; t += 250) { clk += 250; wm_poll(&w, clk, ap_ok, page); }
}
static wifi_net_t net(const char *s, const char *p)
{
    wifi_net_t n;
    memset(&n, 0, sizeof(n));
    strcpy(n.ssid, s);
    strcpy(n.pass, p);
    return n;
}

static void test_choice(void)
{
    TEST_BEGIN("network choice and fallback");
    wifi_net_t stored[2] = { net("venue", "venuepass"), net("drone-show", "showpass1") };
    wifi_net_t builtin = net("factory", "factorypw");
    memset(air, 0, sizeof(air));
    air[0] = (fake_net_t){ "drone-show", "showpass1", true };
    air[1] = (fake_net_t){ "factory", "factorypw", true };
    clk = 0;
    wm_init(&w, &H, stored, 2, &builtin, -1, false, clk);
    CHECK(w.nnet == 3 && !strcmp(w.net[2].ssid, "factory"), "stored networks first, built-in last");
    run(10000, true, false);
    CHECK(w.state == WM_UP && !strcmp(wm_ssid(&w), "drone-show"), "venue absent: on the second network");

    air[0].up = false;                                   /* drone-show goes away */
    run(30000, true, false);
    CHECK(w.state == WM_UP && !strcmp(wm_ssid(&w), "factory"), "lost it: falls back to the built-in network");

    wm_init(&w, &H, stored, 2, &builtin, 2, false, clk);  /* update came over network 2 */
    CHECK(!strcmp(joining, "factory"), "a trial image tries the update's network first");
}

static void test_hotspot(void)
{
    TEST_BEGIN("setup hotspot");
    wifi_net_t stored[1] = { net("drone-show", "showpass1") };
    wifi_net_t builtin = net("factory", "factorypw");
    memset(air, 0, sizeof(air));
    air[0] = (fake_net_t){ "drone-show", "showpass1", false };
    clk = 0; ap_on = false; ap_starts = 0;
    wm_init(&w, &H, stored, 1, &builtin, -1, false, clk);
    run(110000, false, false);
    CHECK(!ap_on, "FC armed: no hotspot, keeps trying the stations");
    run(60000, false, false);
    CHECK(!ap_on && w.state != WM_AP, "still none while armed");
    run(30000, true, false);
    CHECK(ap_on && w.state == WM_AP, "disarmed and 2 min without a network: hotspot up");
    run(WM_AP_RETRY_MS + 1000, true, true);
    CHECK(ap_on && w.state == WM_AP, "someone is using the setup page: hotspot stays");
    run(1000, true, false);
    CHECK(!ap_on && w.state == WM_JOINING, "page idle and 3 min up: tries the stations again");
    run(60000, true, false);
    CHECK(ap_on && w.state == WM_AP && ap_starts == 2, "still nothing: back to the hotspot after one round");
    air[0].up = true;
    run(WM_AP_RETRY_MS + 10000, true, false);
    CHECK(!ap_on && w.state == WM_UP && !strcmp(wm_ssid(&w), "drone-show"), "network back: joins it, hotspot off");

    wm_init(&w, &H, stored, 1, &builtin, -1, true, clk);
    CHECK(ap_on && w.state == WM_AP, "a trial after an update over the hotspot starts it straight away");

    wm_init(&w, &H, stored, 1, &builtin, -1, false, clk);
    run(8000, true, false);
    CHECK(w.state == WM_UP, "on drone-show again");
    CHECK(wm_hotspot(&w, clk) == NULL && ap_on && w.state == WM_AP, "hotspot on request");
    run(WM_AP_RETRY_MS + 10000, true, false);
    CHECK(!ap_on && w.state == WM_UP, "page idle: back on drone-show after 3 min");
}

static void test_switch(void)
{
    TEST_BEGIN("test and switch");
    wifi_net_t builtin = net("drone-show", "showpass1");
    memset(air, 0, sizeof(air));
    air[0] = (fake_net_t){ "drone-show", "showpass1", true };
    air[1] = (fake_net_t){ "newnet", "rightpass", true };
    clk = 0; ap_on = false;
    wm_init(&w, &H, NULL, 0, &builtin, -1, false, clk);
    run(5000, true, false);
    CHECK(w.state == WM_UP, "on drone-show");

    wifi_net_t bad = net("newnet", "wrongpass");
    CHECK(wm_test(&w, &bad, clk) == NULL && w.test == WM_TEST_RUNNING, "test started");
    run(3000, true, false);
    CHECK(w.test == WM_TEST_FAILED && !strcmp(w.test_msg, "wrong password"), "wrong password: %s", w.test_msg);
    run(5000, true, false);
    CHECK(w.state == WM_UP && !strcmp(wm_ssid(&w), "drone-show"), "back on drone-show");

    wifi_net_t gone = net("nowhere", "whatever1");
    w.test = WM_TEST_NONE;
    wm_test(&w, &gone, clk);
    run(3000, true, false);
    CHECK(w.test == WM_TEST_FAILED, "missing network: %s", w.test_msg);
    run(5000, true, false);
    CHECK(w.state == WM_UP && !strcmp(wm_ssid(&w), "drone-show"), "back again");

    wifi_net_t good = net("newnet", "rightpass");
    w.test = WM_TEST_NONE;
    wm_test(&w, &good, clk);
    run(5000, true, false);
    CHECK(w.test == WM_TEST_OK && w.state == WM_UP, "right password: joined newnet");

    /* the firmware then stores it first */
    wifi_net_t list[WM_MAX_NETS];
    int n = wm_list_add(list, 0, &good, true);
    wm_set_networks(&w, list, n);
    CHECK(w.nnet == 2 && !strcmp(w.net[0].ssid, "newnet") && !strcmp(wm_ssid(&w), "newnet"),
          "stored as first network, still connected to it");

    /* from the hotspot: a failed test goes back to the hotspot */
    air[0].up = air[1].up = false;
    wm_init(&w, &H, NULL, 0, &builtin, -1, true, clk);
    w.test = WM_TEST_NONE;
    wm_test(&w, &bad, clk);
    CHECK(!ap_on, "hotspot off while testing");
    run(4000, true, true);
    CHECK(w.test == WM_TEST_FAILED && ap_on && w.state == WM_AP, "test from the hotspot fails: hotspot again");
    memset(&w, 0, sizeof(w));
    CHECK(wm_test(&w, &good, clk) != NULL, "refused while not connected");
}

static void test_lists(void)
{
    TEST_BEGIN("stored network list");
    wifi_net_t l[WM_MAX_NETS];
    wifi_net_t a = net("a", "pass1234"), b = net("b", "pass1234"), c = net("c", "pass1234"), d = net("d", "pass1234");
    int n = 0;
    n = wm_list_add(l, n, &a, false);
    n = wm_list_add(l, n, &b, false);
    n = wm_list_add(l, n, &c, false);
    CHECK(n == 3 && !strcmp(l[2].ssid, "c"), "saved for later go to the end");
    n = wm_list_add(l, n, &d, true);
    CHECK(n == 3 && !strcmp(l[0].ssid, "d") && !strcmp(l[2].ssid, "b"), "switched-to goes first; the last drops");
    wifi_net_t b2 = net("b", "newpass99");
    n = wm_list_add(l, n, &b2, true);
    CHECK(n == 3 && !strcmp(l[0].ssid, "b") && !strcmp(l[0].pass, "newpass99") && strcmp(l[2].ssid, "b"),
          "same name again replaces, no duplicate");
    n = wm_list_remove(l, n, "d");
    CHECK(n == 2 && !strcmp(l[0].ssid, "b") && !strcmp(l[1].ssid, "a"), "remove");
    CHECK(wm_list_remove(l, n, "zzz") == 2, "removing an unknown name changes nothing");

    char o[40];
    CHECK(wm_urldecode("My+Net%21%26x", 13, o, sizeof(o)) && !strcmp(o, "My Net!&x"), "url-decoding (%s)", o);
    CHECK(!wm_urldecode("bad%2", 5, o, sizeof(o)), "truncated escape rejected");
    CHECK(!wm_urldecode("abcdef", 6, o, 4), "too long rejected");
}

static void test_cfg(void)
{
    TEST_BEGIN("settings format and migration");
    const uint8_t mac[6] = { 0x28, 0xcd, 0xc1, 0x1b, 0x1a, 0x14 };
    light_cfg_t c, d;
    uint8_t blob[1024];
    memset(&c, 0, sizeof(c));
    c.sysid = 12; c.assigned = true; lm_default_cal(&c.cal); c.cal.budget_w = 6.5f;
    c.ota_slot = -1; c.ota_net = -1; c.dir_rc_ch = 10; c.dir_rc_thresh = 1700; c.dir_max_m = 100; c.dir_min_frac = 0.1f;
    c.wifi_n = 1; c.wifi[0] = net("venue", "venuepass");
    size_t n = light_cfg_encode(&c, blob, sizeof(blob));
    CHECK(n > 0 && n < sizeof(blob), "encodes (%u bytes)", (unsigned)n);
    CHECK(light_cfg_decode(blob, sizeof(blob), &d, mac) && d.sysid == 12 && d.wifi_n == 1 &&
          !strcmp(d.wifi[0].ssid, "venue") && d.cal.budget_w == 6.5f && d.dir_rc_ch == 10, "round trip");
    c.link_fs_off = 1;
    n = light_cfg_encode(&c, blob, sizeof(blob));
    CHECK(light_cfg_decode(blob, sizeof(blob), &d, mac) && d.link_fs_off == 1, "link failsafe off round trip");
    {
        /* A version-4 blob whose tail byte (padding back then) is set: the
         * link failsafe must still load as on. */
        uint8_t v4[1024];
        uint16_t ver4 = 4, sz = (uint16_t)sizeof(light_cfg_t);
        memcpy(v4, blob, n);
        memcpy(v4 + 4, &ver4, 2);
        memcpy(v4 + 6, &sz, 2);
        CHECK(light_cfg_decode(v4, sizeof(v4), &d, mac) && d.link_fs_off == 0 && d.wifi_n == 1,
              "version 4 loads with the link failsafe on");
    }
    c.link_fs_off = 0;
    n = light_cfg_encode(&c, blob, sizeof(blob));

    /* A version-3 blob: everything before the Wi-Fi fields. */
    uint16_t v3size = (uint16_t)offsetof(light_cfg_t, wifi_n), ver = 3;
    uint8_t old[512];
    memset(old, 0xFF, sizeof(old));
    memcpy(old, blob, 4);
    memcpy(old + 4, &ver, 2);
    memcpy(old + 6, &v3size, 2);
    memcpy(old + 8, &c, v3size);
    uint32_t crc = light_cfg_crc32(old + 8, v3size);
    memcpy(old + 8 + ((v3size + 3u) & ~3u), &crc, 4);
    CHECK(light_cfg_decode(old, sizeof(old), &d, mac) && d.sysid == 12 && d.wifi_n == 0 && d.ota_net == -1 &&
          d.dir_rc_ch == 10 && d.cal.budget_w == 6.5f, "version 3 loads: no stored networks, other settings kept");

    /* A blob from a newer firmware: bigger, loads what this one knows. */
    uint8_t big[1024];
    uint16_t bsize = (uint16_t)(sizeof(light_cfg_t) + 16), ver5 = 6;
    memset(big, 0xAB, sizeof(big));
    memcpy(big, blob, 4);
    memcpy(big + 4, &ver5, 2);
    memcpy(big + 6, &bsize, 2);
    memcpy(big + 8, &c, sizeof(c));
    crc = light_cfg_crc32(big + 8, bsize);
    memcpy(big + 8 + ((bsize + 3u) & ~3u), &crc, 4);
    CHECK(light_cfg_decode(big, sizeof(big), &d, mac) && d.sysid == 12 && !strcmp(d.wifi[0].ssid, "venue"),
          "a newer, bigger config loads its known fields");

    blob[20] ^= 1;
    CHECK(!light_cfg_decode(blob, sizeof(blob), &d, mac) && d.sysid == light_cfg_default_sysid(mac) && !d.assigned &&
          d.wifi_n == 0, "corrupt: defaults");
    memset(blob, 0xFF, sizeof(blob));
    CHECK(!light_cfg_decode(blob, sizeof(blob), &d, mac) && d.ota_slot == -1 && d.ota_net == -1, "blank flash: defaults");
}

static void test_dhcp(void)
{
    TEST_BEGIN("setup hotspot DHCP");
    uint8_t req[300], rep[300];
    memset(req, 0, sizeof(req));
    req[0] = 1; req[1] = 1; req[2] = 6;
    req[4] = 0xde; req[5] = 0xad; req[6] = 0xbe; req[7] = 0xef;               /* xid */
    uint8_t mac[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
    memcpy(req + 28, mac, 6);
    req[236] = 99; req[237] = 130; req[238] = 83; req[239] = 99;
    req[240] = 53; req[241] = 1; req[242] = 1; req[243] = 255;                /* DISCOVER */
    size_t n = dhcp_srv_reply(req, 244, rep, sizeof(rep));
    CHECK(n >= 300 && rep[0] == 2 && !memcmp(rep + 4, req + 4, 4), "OFFER with the request's xid");
    CHECK(rep[16] == 192 && rep[17] == 168 && rep[18] == 4 && rep[19] >= 16 && rep[19] < 24, "address in 192.168.4.16-23");
    CHECK(rep[240] == 53 && rep[242] == 2, "message type OFFER");
    uint8_t first = rep[19];
    req[242] = 3;                                                              /* REQUEST */
    n = dhcp_srv_reply(req, 244, rep, sizeof(rep));
    CHECK(n && rep[242] == 5 && rep[19] == first, "REQUEST -> ACK, same address for the same MAC");
    mac[5] = 0x66;
    memcpy(req + 28, mac, 6);
    n = dhcp_srv_reply(req, 244, rep, sizeof(rep));
    CHECK(n && rep[19] != first, "another MAC, another address");
    req[242] = 7;                                                              /* RELEASE */
    CHECK(dhcp_srv_reply(req, 244, rep, sizeof(rep)) == 0, "other message types: no reply");
}

int main(void)
{
    test_choice();
    test_hotspot();
    test_switch();
    test_lists();
    test_cfg();
    test_dhcp();
    TEST_SUMMARY();
    return g_tests_failed ? 1 : 0;
}
