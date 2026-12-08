/*------------------------------------------------------------------------------
* wifi_mgr.c : Wi-Fi network choice, fallback and setup hotspot (wifi_mgr.h)
*-----------------------------------------------------------------------------*/
#include "wifi_mgr.h"
#include <string.h>

static void start_join(wifi_mgr_t *w, int idx, uint32_t now)
{
    w->idx = idx;
    w->state = WM_JOINING;
    w->t0 = now;
    if (w->h->join(w->net[idx].ssid, w->net[idx].pass) != 0) {
        w->last_fail = -1;
        w->t0 = now - WM_JOIN_MS;       /* counts as failed at the next poll */
    }
}

static void start_ap(wifi_mgr_t *w, uint32_t now)
{
    w->h->leave();
    if (w->h->ap_start()) {
        w->state = WM_AP;
        w->ap_since_ms = now;
    } else {
        w->state = WM_WAIT;
        w->retry_at = now + WM_RETRY_MS;
    }
}

void wm_set_networks(wifi_mgr_t *w, const wifi_net_t *stored, int nstored)
{
    wifi_net_t builtin = w->net[w->nnet - 1];
    char cur[WM_SSID_MAX + 1];
    strcpy(cur, w->on_test_net ? w->test_net.ssid : w->net[w->idx].ssid);
    w->on_test_net = false;
    if (nstored > WM_MAX_NETS) nstored = WM_MAX_NETS;
    for (int i = 0; i < nstored; i++) w->net[i] = stored[i];
    w->net[nstored] = builtin;
    w->nnet = nstored + 1;
    w->idx = w->nnet - 1;
    for (int i = 0; i < w->nnet; i++) if (!strcmp(w->net[i].ssid, cur)) { w->idx = i; break; }
}

void wm_init(wifi_mgr_t *w, const wm_hooks_t *h, const wifi_net_t *stored, int nstored,
             const wifi_net_t *builtin, int first, bool start_ap_now, uint32_t now)
{
    memset(w, 0, sizeof(*w));
    w->h = h;
    w->nnet = 1;
    w->net[0] = *builtin;
    wm_set_networks(w, stored, nstored);
    w->last_up_ms = now;                 /* the hotspot clock starts at boot */
    if (start_ap_now) { start_ap(w, now); return; }
    start_join(w, (first >= 0 && first < w->nnet) ? first : 0, now);
}

const char *wm_ssid(const wifi_mgr_t *w)
{
    if (w->test == WM_TEST_RUNNING || (w->on_test_net && w->state == WM_UP)) return w->test_net.ssid;
    return w->state == WM_UP ? w->net[w->idx].ssid : "";
}

static void test_finish(wifi_mgr_t *w, bool ok, const char *msg, uint32_t now)
{
    w->test = ok ? WM_TEST_OK : WM_TEST_FAILED;
    w->test_msg = msg;
    if (ok) { w->state = WM_UP; w->last_up_ms = now; w->ever_up = true; w->on_test_net = true; return; }
    /* back to where we were */
    w->h->leave();
    if (w->test_from == WM_AP) start_ap(w, now);
    else start_join(w, w->test_from_idx, now);
}

void wm_poll(wifi_mgr_t *w, uint32_t now, bool ap_allowed, bool page_recent)
{
    if (w->test == WM_TEST_RUNNING) {
        int l = w->h->link();
        if (l >= WM_LINK_UP) test_finish(w, true, "joined", now);
        else if (l < 0) test_finish(w, false, l == -3 ? "wrong password" : l == -2 ? "network not found" : "join failed", now);
        else if ((uint32_t)(now - w->test_t0) > WM_TEST_MS) test_finish(w, false, "timed out", now);
        return;
    }

    switch (w->state) {
    case WM_UP:
        if (w->h->link() >= WM_LINK_UP) { w->last_up_ms = now; break; }
        start_join(w, w->idx, now);       /* link lost: try the same network first */
        break;

    case WM_JOINING: {
        int l = w->h->link();
        if (l >= WM_LINK_UP) {
            w->state = WM_UP;
            w->last_up_ms = now;
            w->ever_up = true;
            break;
        }
        if (l < 0 || (uint32_t)(now - w->t0) >= WM_JOIN_MS) {
            w->last_fail = l < 0 ? l : 0;
            w->h->leave();
            if (w->idx + 1 < w->nnet) { start_join(w, w->idx + 1, now); break; }
            /* a full round failed */
            if (ap_allowed && (uint32_t)(now - w->last_up_ms) >= WM_AP_AFTER_MS) { start_ap(w, now); break; }
            w->state = WM_WAIT;
            w->retry_at = now + WM_RETRY_MS;
        }
        break;
    }

    case WM_WAIT:
        if ((int32_t)(now - w->retry_at) >= 0) start_join(w, 0, now);
        break;

    case WM_AP:
        /* Periodically give the stations another go, but not while someone
         * is using the setup page, and stay put while the FC is armed. */
        if (ap_allowed && !page_recent && (uint32_t)(now - w->ap_since_ms) >= WM_AP_RETRY_MS) {
            w->h->ap_stop();
            w->last_up_ms = now - WM_AP_AFTER_MS;   /* back to the hotspot after one round */
            start_join(w, 0, now);
        }
        break;
    }
}

const char *wm_test(wifi_mgr_t *w, const wifi_net_t *n, uint32_t now)
{
    if (!n->ssid[0]) return "no network name";
    if (w->test == WM_TEST_RUNNING) return "a test is already running";
    if (w->state != WM_UP && w->state != WM_AP) return "not connected: wait until the board is on a network or its hotspot";
    w->test_from = w->state;
    w->test_from_idx = w->idx;
    w->test_net = *n;
    w->test = WM_TEST_RUNNING;
    w->test_t0 = now;
    w->test_msg = "trying";
    if (w->state == WM_AP) w->h->ap_stop(); else w->h->leave();
    if (w->h->join(n->ssid, n->pass) != 0) { test_finish(w, false, "join failed", now); return NULL; }
    w->state = WM_JOINING;
    return NULL;
}

const char *wm_hotspot(wifi_mgr_t *w, uint32_t now)
{
    if (w->test == WM_TEST_RUNNING) return "a network test is running";
    if (w->state == WM_AP) return NULL;
    start_ap(w, now);
    return w->state == WM_AP ? NULL : "hotspot did not start";
}

int wm_list_add(wifi_net_t *list, int n, const wifi_net_t *net, bool first)
{
    n = wm_list_remove(list, n, net->ssid);           /* no duplicates */
    if (first) {
        if (n == WM_MAX_NETS) n--;                     /* oldest last one drops */
        memmove(list + 1, list, (size_t)n * sizeof(*list));
        list[0] = *net;
    } else {
        if (n == WM_MAX_NETS) n--;
        list[n] = *net;
    }
    return n + 1;
}

int wm_list_remove(wifi_net_t *list, int n, const char *ssid)
{
    for (int i = 0; i < n; i++) {
        if (strcmp(list[i].ssid, ssid)) continue;
        memmove(list + i, list + i + 1, (size_t)(n - i - 1) * sizeof(*list));
        return n - 1;
    }
    return n;
}

static int hexv(char c)
{
    return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
}

bool wm_urldecode(const char *in, size_t inlen, char *out, size_t outsz)
{
    size_t o = 0;
    for (size_t i = 0; i < inlen; i++) {
        char c = in[i];
        if (c == '+') c = ' ';
        else if (c == '%') {
            int a = i + 1 < inlen ? hexv(in[i + 1]) : -1, b = i + 2 < inlen ? hexv(in[i + 2]) : -1;
            if (a < 0 || b < 0) return false;
            c = (char)(a << 4 | b);
            i += 2;
        }
        if (o + 1 >= outsz) return false;
        out[o++] = c;
    }
    out[o] = 0;
    return true;
}
