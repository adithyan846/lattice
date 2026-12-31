/***********************************************************************************
 * FILE ID         : esp_link.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Byte pipe to the ESP32, over I2C or a UART (board/ports.h)
 *
 * tune_link puts its frames in and takes bytes out; it does not know which
 * wire is used.  Over a UART this is a thin layer on hal_uart_*.
 *
 * OVER I2C the ARIES is the master and the ESP32 the slave (address
 * PORT_ESP_I2C_ADDR), so the ARIES asks for the ESP32's bytes.  One round is a
 * write packet, a pause of at least 0.5 ms, and a 16-byte read.  Everything runs in the background
 * (hal_i2c_xfer_*); the control loop never waits for the bus.
 *
 *   ARIES -> ESP32   kind u8 | seq u8 | ack u8 | data[0..112] | crc16
 *       0xA1 SYNC  start over; seq = first number, the ESP32 repeats it as ack
 *       0xA2 DATA  the next bytes, numbered seq
 *       0xA3 POLL  nothing to send, only asking
 *       ack = number of the last ESP32 data taken
 *   ESP32 -> ARIES   kind u8 | ack u8 | seq u8 | len u8 | data[10] | crc16
 *       0xB0 the ESP32 (re)started and needs a SYNC    0xB1 normal
 *       ack = number of the last ARIES data taken; len 0 = no data
 *   crc16 = CRC-16/CCITT-FALSE over everything before it, low byte first.
 *
 * Data is sent again until it is acknowledged, and a number seen twice is
 * dropped.  That matters because the ESP32 cannot answer while it writes its
 * log to flash: those packets arrive damaged and are simply repeated.
 * The other half: tools/tuner/lattice_esp32/i2c_link_slave.h.
 ***********************************************************************************/
#ifndef LATTICE_ESP_LINK_H
#define LATTICE_ESP_LINK_H

#include <stdint.h>
#include <stdbool.h>
#include "ports.h"

#define ESP_LINK_FITTED         (PORT_ESP_I2C != PORT_NONE || PORT_ESP_UART != PORT_NONE)

/* Fastest sample stream the wire can carry (must divide 500 Hz). */
#if PORT_ESP_I2C != PORT_NONE
#define ESP_LINK_MAX_STREAM_HZ  125U
#else
#define ESP_LINK_MAX_STREAM_HZ  250U
#endif

/* Opens the port.  Returns after at most 50 ms, with or without an ESP32. */
void esp_link_init(void);

/* Once per main-loop pass; never waits.  true = the ESP32 has just appeared or
 * restarted: whatever was queued before is gone. */
bool esp_link_service(uint32_t now_ms);

/* Queue all len bytes or none: len, or < 0 when full or no ESP32 answers. */
int esp_link_write_nb(const uint8_t *data, uint32_t len);

/* The same, but waits for room, at most 100 ms.  Not for the control loop. */
int esp_link_write(const uint8_t *data, uint32_t len);

/* Bytes queued and not yet with the ESP32. */
uint32_t esp_link_tx_pending(void);

/* Bytes from the ESP32: 0..max, never waits. */
int esp_link_read(uint8_t *data, uint32_t max);

/* The ESP32 answers right now.  I2C only: a UART cannot tell, always false. */
bool esp_link_up(void);

/* For tests/esp32_link.c (I2C only, else 0): rounds that worked / failed. */
uint32_t esp_link_rounds_ok(void);
uint32_t esp_link_rounds_bad(void);

#endif
