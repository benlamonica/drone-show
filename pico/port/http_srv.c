/*------------------------------------------------------------------------------
* http_srv.c : minimal HTTP server (see http_srv.h)
*-----------------------------------------------------------------------------*/
#include "http_srv.h"
#include "lwip/tcp.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#define MAX_CONN    3
#define RX_MAX      1024
#define OUT_MAX     4096
#define POLL_S      2            /* lwIP poll interval units are 0.5 s */
#define IDLE_POLLS  10           /* ~10 s */

typedef struct {
    struct tcp_pcb *pcb;
    bool  used;
    char  rx[RX_MAX + 1];
    int   rxlen;
    char  hdr[192];
    char  out[OUT_MAX];
    const char *p[2];            /* header, body */
    int   left[2];
    bool  copy[2];
    bool  replying;
    int   idle;
} conn_t;

static conn_t conns[MAX_CONN];
static http_handler_t handler_;

static void conn_free(conn_t *c)
{
    if (c->pcb) {
        tcp_arg(c->pcb, NULL);
        tcp_recv(c->pcb, NULL);
        tcp_sent(c->pcb, NULL);
        tcp_err(c->pcb, NULL);
        tcp_poll(c->pcb, NULL, 0);
    }
    c->pcb = NULL;
    c->used = false;
}

static void finish(conn_t *c)
{
    struct tcp_pcb *pcb = c->pcb;
    conn_free(c);
    if (pcb && tcp_close(pcb) != ERR_OK) tcp_abort(pcb);
}

/* Queue as much as the send buffer takes; close once everything is queued.
 * Static data is referenced, not copied, which is why it must outlive us. */
static void send_more(conn_t *c)
{
    for (int i = 0; i < 2; i++) {
        while (c->left[i] > 0) {
            u16_t room = tcp_sndbuf(c->pcb);
            int n = c->left[i] < room ? c->left[i] : room;
            if (n > 1460) n = 1460;
            if (n <= 0) goto out;
            if (tcp_write(c->pcb, c->p[i], (u16_t)n,
                          (c->copy[i] ? TCP_WRITE_FLAG_COPY : 0) | TCP_WRITE_FLAG_MORE) != ERR_OK)
                goto out;
            c->p[i] += n;
            c->left[i] -= n;
        }
    }
out:
    tcp_output(c->pcb);
    if (c->left[0] == 0 && c->left[1] == 0) finish(c);
}

bool http_param_float(const char *params, const char *name, float *out)
{
    size_t n = strlen(name);
    const char *s = params;
    while (s && *s) {
        if (strncmp(s, name, n) == 0 && s[n] == '=') {
            char *end;
            float v = strtof(s + n + 1, &end);
            if (end == s + n + 1) return false;
            *out = v;
            return true;
        }
        s = strchr(s, '&');
        if (s) s++;
    }
    return false;
}

bool http_param_int(const char *params, const char *name, long *out)
{
    float v;
    if (!http_param_float(params, name, &v)) return false;
    *out = (long)(v < 0 ? v - 0.5f : v + 0.5f);
    return true;
}

static const char *reason(int st)
{
    switch (st) {
    case 200: return "OK";
    case 400: return "Bad Request";
    case 404: return "Not Found";
    case 409: return "Conflict";
    default:  return "Error";
    }
}

static void handle_request(conn_t *c, char *body)
{
    char *method = c->rx, *path, *q, *sp;
    http_resp_t r = { 200, "application/json", NULL, 0, false };

    path = strchr(method, ' ');
    if (!path) { finish(c); return; }
    *path++ = 0;
    sp = strchr(path, ' ');
    if (sp) *sp = 0;
    q = strchr(path, '?');
    if (q) *q++ = 0;

    handler_(method, path, strcmp(method, "POST") == 0 ? body : (q ? q : ""), &r, c->out, OUT_MAX);
    if (!r.body) { r.body = c->out; r.len = (int)strlen(c->out); }

    c->p[0] = c->hdr;
    c->left[0] = snprintf(c->hdr, sizeof(c->hdr),
        "HTTP/1.0 %d %s\r\nContent-Type: %s\r\nContent-Length: %d\r\n"
        "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
        r.status, reason(r.status), r.ctype, r.len);
    c->copy[0] = true;
    c->p[1] = r.body;
    c->left[1] = r.len;
    c->copy[1] = !r.is_static;
    c->replying = true;
    send_more(c);
}

static err_t on_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err)
{
    conn_t *c = arg;
    (void)err;
    if (!c) { if (p) pbuf_free(p); tcp_abort(pcb); return ERR_ABRT; }
    if (!p) { finish(c); return ERR_OK; }
    if (c->replying) { tcp_recved(pcb, p->tot_len); pbuf_free(p); return ERR_OK; }

    int room = RX_MAX - c->rxlen;
    int n = p->tot_len < room ? p->tot_len : room;
    pbuf_copy_partial(p, c->rx + c->rxlen, (u16_t)n, 0);
    c->rxlen += n;
    c->rx[c->rxlen] = 0;
    tcp_recved(pcb, p->tot_len);
    pbuf_free(p);
    c->idle = 0;

    char *eoh = strstr(c->rx, "\r\n\r\n");
    if (!eoh) {
        if (c->rxlen >= RX_MAX) finish(c);
        return ERR_OK;
    }
    long clen = 0;
    const char *cl = strstr(c->rx, "Content-Length:");
    if (!cl) cl = strstr(c->rx, "content-length:");
    if (cl && cl < eoh) clen = strtol(cl + 15, NULL, 10);
    char *body = eoh + 4;
    if (clen < 0 || clen > RX_MAX) { finish(c); return ERR_OK; }
    if ((c->rx + c->rxlen) - body < clen) {
        if (c->rxlen >= RX_MAX) finish(c);
        return ERR_OK;                         /* wait for the rest of the body */
    }
    body[clen] = 0;
    *eoh = 0;
    {   /* cut the request line off the headers */
        char *nl = strstr(c->rx, "\r\n");
        if (nl) *nl = 0;
    }
    handle_request(c, body);
    return ERR_OK;
}

static err_t on_sent(void *arg, struct tcp_pcb *pcb, u16_t len)
{
    conn_t *c = arg;
    (void)pcb; (void)len;
    if (c && c->replying) { c->idle = 0; send_more(c); }
    return ERR_OK;
}

static err_t on_poll(void *arg, struct tcp_pcb *pcb)
{
    conn_t *c = arg;
    if (!c) { tcp_abort(pcb); return ERR_ABRT; }
    if (++c->idle > IDLE_POLLS) { conn_free(c); tcp_abort(pcb); return ERR_ABRT; }
    if (c->replying) send_more(c);
    return ERR_OK;
}

static void on_err(void *arg, err_t err)
{
    conn_t *c = arg;
    (void)err;
    if (c) { c->pcb = NULL; c->used = false; }   /* pcb already freed by lwIP */
}

static err_t on_accept(void *arg, struct tcp_pcb *pcb, err_t err)
{
    (void)arg;
    if (err != ERR_OK || !pcb) return ERR_VAL;
    for (int i = 0; i < MAX_CONN; i++) {
        conn_t *c = &conns[i];
        if (c->used) continue;
        memset(c, 0, sizeof(*c));
        c->used = true;
        c->pcb = pcb;
        tcp_arg(pcb, c);
        tcp_recv(pcb, on_recv);
        tcp_sent(pcb, on_sent);
        tcp_err(pcb, on_err);
        tcp_poll(pcb, on_poll, POLL_S);
        return ERR_OK;
    }
    tcp_abort(pcb);                    /* busy: the browser will retry */
    return ERR_ABRT;
}

bool http_srv_start(uint16_t port, http_handler_t handler)
{
    struct tcp_pcb *pcb = tcp_new_ip_type(IPADDR_TYPE_ANY), *lpcb;
    handler_ = handler;
    if (!pcb) return false;
    if (tcp_bind(pcb, IP_ANY_TYPE, port) != ERR_OK) { tcp_close(pcb); return false; }
    lpcb = tcp_listen_with_backlog(pcb, 4);
    if (!lpcb) { tcp_close(pcb); return false; }
    tcp_accept(lpcb, on_accept);
    return true;
}
