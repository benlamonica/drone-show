/*------------------------------------------------------------------------------
* mdns_light.h : additions to lwIP 2.2.1's mDNS responder (vendored here)
*
* Two things the stock responder lacks, both needed by the light controller:
*
*  - NSEC negative answers (RFC 6762 section 6.1). We have no IPv6 address,
*    and stock lwIP stays silent when asked for one. macOS then waits ~5 s for
*    an AAAA answer before using the A record, so every lightNN.local lookup
*    stalled for 5 s. We now answer "this name has only an A record".
*
*  - A second host name (alias) answering A queries, so the board still
*    answers to its MAC-based light-xxxxxx.local name after it is given a
*    drone ID and becomes lightNN.local. The alias is not probed or
*    announced; it only answers questions.
*-----------------------------------------------------------------------------*/
#ifndef MDNS_LIGHT_H
#define MDNS_LIGHT_H

#include "lwip/err.h"

/* Extra host_replies bits (stock lwIP uses 0x01..0x08). */
#define REPLY_HOST_NSEC         0x10   /* NSEC for the host name   */
#define REPLY_ALIAS_A           0x20   /* A record for the alias   */
#define REPLY_ALIAS_NSEC        0x40   /* NSEC for the alias       */

/* Set (or with NULL/"" clear) the alias host label, without ".local".
 * Call with the lwIP lock held, like the other mdns_resp_* calls. */
void mdns_resp_set_alias(const char *label);

/* Internal, shared by mdns.c, mdns_out.c and mdns_domain.c */
struct mdns_domain;
const char *mdns_light_alias(void);
/* alias.local, or ERR_VAL when no alias is set */
err_t mdns_build_alias_domain(struct mdns_domain *domain);

#endif
