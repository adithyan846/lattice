#ifndef LATTICE_M10Q_H
#define LATTICE_M10Q_H

#include <stdint.h>
#include <stdbool.h>
#include "hal_uart.h"

/* ============================================================================
 * u-blox SAM-M10Q GNSS RECEIVER (e.g. the Orbit SAM-M10Q breakout)
 *
 * Serial UBX protocol on the module's UART1, wired to a free board UART:
 *     module TX -> board UART RX,  module RX -> board UART TX,  GND, VCC.
 *
 * At init the driver looks for the module at 38400 (factory default), then
 * 9600, 115200 and 57600 baud.  At each rate it sends one UBX-CFG-VALSET
 * (RAM layer only, so it is re-applied every boot) and waits for UBX-ACK:
 *
 *     UART1 input UBX on, output UBX on, output NMEA off
 *     UBX-NAV-PVT on UART1 every navigation solution
 *     measurement rate 200 ms (5 Hz), 1 solution per measurement
 *     dynamic model 8 = airborne < 4 g  (ArduPilot's copter default)
 *
 * After that every UBX-NAV-PVT is decoded and published through the GPS
 * interface (interfaces/gps).  Integer only; no floats.
 * ========================================================================== */

#define M10Q_OK                  0
#define M10Q_ERR_NOT_READY      -1  /* update before a good init               */
#define M10Q_ERR_NO_ANSWER      -2  /* no UBX / NMEA at any baud: wiring/power */
#define M10Q_ERR_NO_ACK         -3  /* NMEA arrives but config is not ACKed:
                                     * board TX -> module RX wire missing      */
#define M10Q_ERR_NAK            -4  /* module rejected the configuration       */
#define M10Q_ERR_UART           -5

int  m10q_init(hal_uart_t port);
int  m10q_update(void);              /* >= 0: new solutions decoded */

uint32_t m10q_baud(void);            /* rate the module answered at, 0 = none */
uint32_t m10q_nmea_sentences(void);  /* NMEA starts seen (diagnostics)        */
uint32_t m10q_bad_checksums(void);

#endif
