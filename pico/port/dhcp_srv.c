/*------------------------------------------------------------------------------
* dhcp_srv.c : minimal DHCP server for the setup hotspot (see dhcp_srv.h)
*-----------------------------------------------------------------------------*/
#include "dhcp_srv.h"
#include <string.h>

#define POOL_FIRST  16
#define POOL_N      8
#define LEASE_S     3600

static uint8_t leases[POOL_N][6];
static const uint8_t SERVER[4] = { 192, 168, 4, 1 };

static int lease_for(const uint8_t mac[6])
{
    int empty = -1;
    for (int i = 0; i < POOL_N; i++) {
        if (!memcmp(leases[i], mac, 6)) return i;
        static const uint8_t zero[6];
        if (empty < 0 && !memcmp(leases[i], zero, 6)) empty = i;
    }
    if (empty < 0) empty = mac[5] % POOL_N;      /* full: reuse a slot */
    memcpy(leases[empty], mac, 6);
    return empty;
}

static const uint8_t *opt(const uint8_t *req, size_t len, uint8_t code)
{
    size_t i = 240;
    while (i + 1 < len && req[i] != 255) {
        if (req[i] == 0) { i++; continue; }
        if (req[i] == code && i + 2 + req[i + 1] <= len) return req + i;
        i += 2 + req[i + 1];
    }
    return NULL;
}

size_t dhcp_srv_reply(const uint8_t *req, size_t len, uint8_t *out, size_t outsz)
{
    static const uint8_t cookie[4] = { 99, 130, 83, 99 };
    if (len < 244 || outsz < 300 || req[0] != 1 || memcmp(req + 236, cookie, 4)) return 0;
    const uint8_t *t = opt(req, len, 53);
    if (!t || t[1] != 1) return 0;
    uint8_t type = t[2], reply;
    if (type == 1) reply = 2;                     /* DISCOVER -> OFFER */
    else if (type == 3) reply = 5;                /* REQUEST  -> ACK   */
    else return 0;

    int slot = lease_for(req + 28);
    uint8_t yi[4] = { 192, 168, 4, (uint8_t)(POOL_FIRST + slot) };

    memset(out, 0, 300);
    out[0] = 2;                                   /* BOOTREPLY */
    out[1] = 1; out[2] = 6;                       /* ethernet, 6-byte MAC */
    memcpy(out + 4, req + 4, 4);                  /* xid */
    memcpy(out + 10, req + 10, 2);                /* flags */
    memcpy(out + 16, yi, 4);                      /* yiaddr */
    memcpy(out + 20, SERVER, 4);                  /* siaddr */
    memcpy(out + 28, req + 28, 16);               /* chaddr */
    memcpy(out + 236, cookie, 4);
    uint8_t *o = out + 240;
    uint32_t lease = LEASE_S;
    *o++ = 53; *o++ = 1; *o++ = reply;
    *o++ = 54; *o++ = 4; memcpy(o, SERVER, 4); o += 4;
    *o++ = 51; *o++ = 4; *o++ = lease >> 24; *o++ = lease >> 16; *o++ = lease >> 8; *o++ = lease;
    *o++ = 1;  *o++ = 4; *o++ = 255; *o++ = 255; *o++ = 255; *o++ = 0;
    *o++ = 3;  *o++ = 4; memcpy(o, SERVER, 4); o += 4;
    *o++ = 6;  *o++ = 4; memcpy(o, SERVER, 4); o += 4;
    *o++ = 255;
    return (size_t)(o - out) < 300 ? 300 : (size_t)(o - out);
}

#ifndef DHCP_SRV_HOST_TEST
#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "lwip/netif.h"

static struct udp_pcb *pcb;
static struct netif *ap_if;

static void on_dhcp(void *arg, struct udp_pcb *upcb, struct pbuf *p, const ip_addr_t *addr, u16_t port)
{
    static uint8_t req[548], rep[300];
    (void)arg; (void)upcb; (void)addr; (void)port;
    if (!p) return;
    size_t n = pbuf_copy_partial(p, req, sizeof(req), 0);
    pbuf_free(p);
    size_t r = dhcp_srv_reply(req, n, rep, sizeof(rep));
    if (!r) return;
    struct pbuf *q = pbuf_alloc(PBUF_TRANSPORT, (u16_t)r, PBUF_RAM);
    if (!q) return;
    pbuf_take(q, rep, (u16_t)r);
    ip_addr_t bc;
    IP_ADDR4(&bc, 255, 255, 255, 255);
    udp_sendto_if(pcb, q, &bc, 68, ap_if);
    pbuf_free(q);
}

bool dhcp_srv_start(struct netif *nif)
{
    if (pcb) return true;
    ap_if = nif;
    memset(leases, 0, sizeof(leases));
    pcb = udp_new();
    if (!pcb) return false;
    ip_set_option(pcb, SOF_BROADCAST);
    if (udp_bind(pcb, IP_ANY_TYPE, 67) != ERR_OK) { udp_remove(pcb); pcb = NULL; return false; }
    udp_recv(pcb, on_dhcp, NULL);
    return true;
}

void dhcp_srv_stop(void)
{
    if (pcb) { udp_remove(pcb); pcb = NULL; }
}
#endif
