/*------------------------------------------------------------------------------
* wifi_mgr.h : which Wi-Fi network the light controller is on
*
* Networks, in the order tried: up to WM_MAX_NETS stored ones (web page /
* set_wifi.py), then the one compiled into the firmware. Each try gets
* WM_JOIN_MS; after a full round fails the board waits WM_RETRY_MS and starts
* again. If no network has been joined for WM_AP_AFTER_MS, the board starts
* its own setup hotspot (unless the FC is armed), serves the web page on it,
* and every WM_AP_RETRY_MS - when nobody has used the page for a while -
* leaves it to try the stations again.
*
* "Test and switch" tries a new network for WM_TEST_MS. If it joins, the
* caller saves it as the first network; if not, the board goes back to the
* network (or hotspot) it was on, so a typo can't strand it.
*
* No hardware here: the radio is reached through hooks, so the state machine
* runs in the host tests.
*-----------------------------------------------------------------------------*/
#ifndef WIFI_MGR_H
#define WIFI_MGR_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define WM_MAX_NETS     3
#define WM_SSID_MAX     32
#define WM_PASS_MAX     64
#define WM_JOIN_MS      20000
#define WM_TEST_MS      30000
#define WM_RETRY_MS     5000
#define WM_AP_AFTER_MS  120000
#define WM_AP_RETRY_MS  180000
#define WM_AP_IDLE_MS   120000     /* page untouched this long before leaving the hotspot */

typedef struct {
    char ssid[WM_SSID_MAX + 1];
    char pass[WM_PASS_MAX + 1];
} wifi_net_t;

/* What the radio reports while joining, as cyw43_tcpip_link_status():
 * > 0 joined with an address, 0..2 in progress, < 0 failed. */
#define WM_LINK_UP 3

typedef struct {
    int  (*join)(const char *ssid, const char *pass);   /* start; 0 = started */
    int  (*link)(void);                                  /* see above          */
    void (*leave)(void);
    bool (*ap_start)(void);
    void (*ap_stop)(void);
} wm_hooks_t;

typedef enum { WM_JOINING, WM_UP, WM_WAIT, WM_AP } wm_state_t;
typedef enum { WM_TEST_NONE, WM_TEST_RUNNING, WM_TEST_OK, WM_TEST_FAILED } wm_test_t;

typedef struct {
    const wm_hooks_t *h;
    wifi_net_t  net[WM_MAX_NETS + 1];   /* stored networks, then the built-in one */
    int         nnet;
    int         idx;                    /* network being tried / in use */
    wm_state_t  state;
    uint32_t    t0, last_up_ms, ap_since_ms, retry_at;
    bool        ever_up;
    int         last_fail;              /* link status of the last failure */
    /* test and switch */
    wm_test_t   test;
    wifi_net_t  test_net;
    bool        on_test_net;            /* switched; not in the stored list yet */
    wm_state_t  test_from;              /* UP or AP: where to go back to */
    int         test_from_idx;
    uint32_t    test_t0;
    const char *test_msg;
} wifi_mgr_t;

/* `first` is the index to try first (the network an update came over), or
 * -1. `start_ap` starts with the hotspot (an update made over it). */
void wm_init(wifi_mgr_t *w, const wm_hooks_t *h, const wifi_net_t *stored, int nstored,
             const wifi_net_t *builtin, int first, bool start_ap, uint32_t now);
/* Replace the stored list (after an add or remove); keeps the connection. */
void wm_set_networks(wifi_mgr_t *w, const wifi_net_t *stored, int nstored);

/* ap_allowed: false while the FC is armed. page_recent: someone used the web
 * page in the last WM_AP_IDLE_MS (don't drop the hotspot under them). */
void wm_poll(wifi_mgr_t *w, uint32_t now, bool ap_allowed, bool page_recent);

/* Start test-and-switch. Returns NULL or why not. */
const char *wm_test(wifi_mgr_t *w, const wifi_net_t *n, uint32_t now);

/* Start the setup hotspot now (web page button). It goes back to the stations
 * after WM_AP_RETRY_MS once the page is idle, as usual. */
const char *wm_hotspot(wifi_mgr_t *w, uint32_t now);

const char *wm_ssid(const wifi_mgr_t *w);   /* current network, "" if none */

/* Stored-list helpers (pure). Returns the new count. */
int wm_list_add(wifi_net_t *list, int n, const wifi_net_t *net, bool first);
int wm_list_remove(wifi_net_t *list, int n, const char *ssid);

/* url-decoding for form fields ("a%20b+c" -> "a b c"); returns false if it
 * doesn't fit. */
bool wm_urldecode(const char *in, size_t inlen, char *out, size_t outsz);
#endif
