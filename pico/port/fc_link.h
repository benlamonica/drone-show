/*------------------------------------------------------------------------------
* fc_link.h : the RTK Pico's serial link to the flight controller
*
* One UART pair to a flight controller GPS port, nothing else and no radio:
*   in   raw RTCM3, which the flight controller unwraps from the GPS_RTCM_DATA
*        messages it gets over MAVLink and writes to its GPS port
*   out  the position as NMEA (nmea_out.h), one epoch per solution, or an empty
*        epoch five times a second while there is none to send
*-----------------------------------------------------------------------------*/
#ifndef FC_LINK_H
#define FC_LINK_H
#include <stdbool.h>
#include <stdint.h>
#include "rtklib.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FCLINK_SOL_TIMEOUT_MS   1000   /* no solution for this long: say so    */
#define FCLINK_NOFIX_PERIOD_MS   200
#define FCLINK_CORR_TIMEOUT_MS  5000   /* no corrections for this long: lost   */

typedef struct {
    uint32_t rx_bytes, rx_dropped;     /* corrections in                       */
    uint32_t rx_errors;                /* UART overrun, framing, break         */
    uint32_t last_rx_ms;
    uint32_t epochs, nofix_epochs;     /* NMEA out                             */
    uint32_t tx_dropped;               /* epochs dropped, link too slow        */
} fclink_stats_t;

void fclink_reset(double geoid_sep);

/* Corrections. fclink_rx() may be called from the UART interrupt. */
void fclink_rx(uint8_t b);
bool fclink_next_rtcm(uint8_t *b);
bool fclink_corrections(uint32_t now_ms);   /* arriving now? */

/* Position out. Call fclink_solution() for each new solution, fclink_poll()
 * from the main loop, and send what fclink_next_tx() returns. */
void fclink_solution(const rtk_t *rtk, uint32_t now_ms);
void fclink_poll(uint32_t now_ms);
bool fclink_next_tx(uint8_t *b);

const fclink_stats_t *fclink_stats(void);

#ifdef PICO_BUILD
#include "hardware/uart.h"
/* Set up the UART with its receive interrupt. Pins must belong to `u`. */
void fclink_uart_init(uart_inst_t *u, unsigned tx_pin, unsigned rx_pin,
                      uint32_t baud);
/* fclink_poll(), then write whatever fits in the UART without blocking. */
void fclink_uart_poll(uint32_t now_ms);
#endif

#ifdef __cplusplus
}
#endif
#endif
