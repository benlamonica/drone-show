/*------------------------------------------------------------------------------
* lwipopts.h : lwIP configuration for the NTRIP correction link
*
* Tuned for exactly one thing: a single long-lived inbound TCP stream carrying
* RTCM3 at a few kbit/s. No server sockets, no UDP services, no TLS. Keeping
* the pool counts low matters because the RTK engine already owns ~128 KB of
* the RP2350's SRAM.
*
* NO_SYS=1: we use pico_cyw43_arch_lwip_threadsafe_background, which drives
* lwIP from an alarm IRQ. That is the important choice for this application --
* rtkpos() blocks the main loop for ~100 ms per epoch, and the polling variant
* would stall the TCP stack for exactly that long, every epoch.
*-----------------------------------------------------------------------------*/
#ifndef LWIPOPTS_H
#define LWIPOPTS_H

#define NO_SYS                      1
#define LWIP_SOCKET                 0
#define LWIP_NETCONN                0

#define MEM_LIBC_MALLOC             0
#define MEM_ALIGNMENT               4
#define MEM_SIZE                    8000
#define MEMP_NUM_TCP_SEG            32
#define MEMP_NUM_ARP_QUEUE          10
#define PBUF_POOL_SIZE              24

#define LWIP_ARP                    1
#define LWIP_ETHERNET               1
#define LWIP_ICMP                   1
#define LWIP_RAW                    1
#define LWIP_DHCP                   1
#define LWIP_DNS                    1
#define LWIP_UDP                    1
#define LWIP_TCP                    1

#define TCP_MSS                     1460
#define TCP_WND                     (8 * TCP_MSS)
#define TCP_SND_BUF                 (2 * TCP_MSS)   /* we barely transmit */
#define TCP_SND_QUEUELEN            ((4 * (TCP_SND_BUF) + (TCP_MSS - 1)) / (TCP_MSS))

#define LWIP_NETIF_STATUS_CALLBACK  1
#define LWIP_NETIF_LINK_CALLBACK    1
#define LWIP_NETIF_HOSTNAME         1
#define LWIP_NETCONN_FULLDUPLEX     0
#define LWIP_NETIF_TX_SINGLE_PBUF   1
#define DHCP_DOES_ARP_CHECK         0
#define LWIP_DHCP_DOES_ACD_CHECK    0

#define LWIP_CHKSUM_ALGORITHM       3
#define LWIP_TCP_KEEPALIVE          1   /* notice a dead base link promptly */

#define LWIP_STATS                  0
#define LWIP_STATS_DISPLAY          0

#ifndef NDEBUG
#define LWIP_DEBUG                  1
#define LWIP_STATS                  1
#define LWIP_STATS_DISPLAY          1
#endif

#define ETHARP_DEBUG                LWIP_DBG_OFF
#define NETIF_DEBUG                 LWIP_DBG_OFF
#define PBUF_DEBUG                  LWIP_DBG_OFF
#define API_LIB_DEBUG               LWIP_DBG_OFF
#define API_MSG_DEBUG               LWIP_DBG_OFF
#define SOCKETS_DEBUG               LWIP_DBG_OFF
#define ICMP_DEBUG                  LWIP_DBG_OFF
#define INET_DEBUG                  LWIP_DBG_OFF
#define IP_DEBUG                    LWIP_DBG_OFF
#define IP_REASS_DEBUG              LWIP_DBG_OFF
#define RAW_DEBUG                   LWIP_DBG_OFF
#define MEM_DEBUG                   LWIP_DBG_OFF
#define MEMP_DEBUG                  LWIP_DBG_OFF
#define SYS_DEBUG                   LWIP_DBG_OFF
#define TCP_DEBUG                   LWIP_DBG_OFF
#define TCP_INPUT_DEBUG             LWIP_DBG_OFF
#define TCP_OUTPUT_DEBUG            LWIP_DBG_OFF
#define TCPIP_DEBUG                 LWIP_DBG_OFF
#define PPP_DEBUG                   LWIP_DBG_OFF
#define SLIP_DEBUG                  LWIP_DBG_OFF
#define DHCP_DEBUG                  LWIP_DBG_OFF

/* The light bridge also serves a web page and answers mDNS: more TCP send
 * buffer, IGMP for the mDNS multicast group, and the responder's timers. */
#ifdef LIGHT_BRIDGE_LWIP
#undef  MEM_SIZE
#define MEM_SIZE                    16000
#undef  TCP_SND_BUF
#define TCP_SND_BUF                 (4 * TCP_MSS)
#undef  TCP_SND_QUEUELEN
#define TCP_SND_QUEUELEN            ((4 * (TCP_SND_BUF) + (TCP_MSS - 1)) / (TCP_MSS))
#undef  MEMP_NUM_TCP_SEG
#define MEMP_NUM_TCP_SEG            48
#define MEMP_NUM_TCP_PCB            6
#define MEMP_NUM_UDP_PCB            6
#define LWIP_IGMP                   1
#define LWIP_MDNS_RESPONDER         1
#define LWIP_NUM_NETIF_CLIENT_DATA  1
#define MDNS_RESP_USENETIF_EXTCALLBACK 1
#define LWIP_NETIF_EXT_STATUS_CALLBACK 1
#define MEMP_NUM_SYS_TIMEOUT        (LWIP_NUM_SYS_TIMEOUT_INTERNAL + 4)
#endif

#endif /* LWIPOPTS_H */
