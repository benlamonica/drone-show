/*------------------------------------------------------------------------------
* dhcp_srv.h : a minimal DHCP server for the setup hotspot
*
* Hands out 192.168.4.16-23 to whoever joins the light controller's setup
* hotspot (the board itself is 192.168.4.1), so a phone or laptop can open the
* web page. DISCOVER/OFFER and REQUEST/ACK only; leases are per MAC, 1 hour.
*-----------------------------------------------------------------------------*/
#ifndef DHCP_SRV_H
#define DHCP_SRV_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

struct netif;
bool dhcp_srv_start(struct netif *nif);   /* lwIP context (caller holds the lock) */
void dhcp_srv_stop(void);

/* The message handling on its own, for the host tests: builds the reply for
 * one request into `out` and returns its length, 0 for no reply. */
size_t dhcp_srv_reply(const uint8_t *req, size_t len, uint8_t *out, size_t outsz);
#endif
