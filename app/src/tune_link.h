/***********************************************************************************
 * FILE ID         : tune_link.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : PID tuner link: binary telemetry + parameters (UART0 USB or UART2 ESP32)
 *
 * Two ways in (the same protocol on both):
 *   - ARIES USB (UART0, 115200, max 100 Hz): no extra hardware.  Shared with
 *     the console and the text GCS link; the board stays silent there until
 *     the app sends a frame, then the GCS text telemetry pauses.
 *   - ESP32 bridge on UART2 (GPIO16 RX2 / GPIO17 TX2), 250000 8N1, max 250 Hz.
 *     The ESP32 forwards the bytes unchanged to/from UDP on the laptop.
 *     250000 is exact on both sides: 100 MHz / (16 * 250000) = 25, and
 *     80 MHz / 250000 = 320 on the ESP32.
 *
 * This link only shows data and changes tuning parameters.  It can never arm,
 * spin a motor or give a stick input, and losing it changes nothing in flight.
 *
 * FRAME (all multi-byte fields little-endian)
 *   0xA5 0x5A | type u8 | len u8 | payload[len] | crc u16
 *   crc = CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over type, len, payload
 *   len <= 64
 *
 * BOARD -> PC
 *   0x01 HEARTBEAT 5 Hz, 20 bytes
 *        u8 proto_version, u8 state (orchestrator_state_t, 5 = NOT_SAFE: the
 *        self-test failed and flight control never started),
 *        u8 flags (bit0 armed, bit1 imu_ok, bit2 rc_link, bit3 baro_ok,
 *                  bit4 I-term active (airborne), bit5 level calibration running),
 *        u8 self-test FAILs (bit0 ESC, bit1 IMU, bit2 barometer, bit3 receiver),
 *        u32 uptime_ms, u16 stream_hz, u16 param_count,
 *        u16 tick_us_max, u16 late_us_max   (since the last heartbeat)
 *        u16 tx_dropped (samples that did not fit, total), u16 rx_bad_crc
 *   0x02 SAMPLE  at stream_hz, 58 bytes
 *        u32 count (control updates since boot; gaps = lost samples)
 *        u32 time_us
 *        i16 rate_sp[3]  0.1 dps        (roll, pitch, yaw)
 *        i16 gyro[3]     0.1 dps        filtered gyro the PID sees
 *        i16 p[3], i[3], d[3], out[3]   1e-4 of full mixer command
 *        i16 roll, pitch 0.01 deg
 *        u16 throttle    1e-4
 *        u16 motor_us[4]
 *   0x10 PARAM 38 bytes: u16 id, u16 count, i32 value, i32 min, i32 max,
 *        i32 default, u8 decimals, u8 flags, char name[16] (NUL padded)
 *        values are real value * 10^decimals (see params.h)
 *   0x11 ACK  4 bytes: u8 cmd, u8 status (0 = ok, else param_status_t;
 *        4 = refused because the board is NOT_SAFE), u16 param id (or 0)
 *
 * PC -> BOARD
 *   0x81 PING                       -> ACK
 *   0x82 PARAM_LIST                 -> PARAM for every id (paced)
 *   0x83 PARAM_GET  u16 id          -> PARAM, or ACK status 1
 *   0x84 PARAM_SET  u16 id, i32 val -> ACK (status) then PARAM (value in use)
 *   0x85 STREAM     u16 hz          -> ACK; hz = 0 or a divisor of 500,
 *                                      <= 250 (UART2) / 100 (UART0)
 *   0x86 PARAM_RESET                -> ACK (status 2 while armed)
 *   0x88 PARAM_SAVE                 -> ACK (0 ok, 2 armed, 10 flash error)
 *                                      then STORE_STATUS.  Current values ->
 *                                      board flash (param_store.h).
 *   0x89 PARAM_LOAD                 -> ACK (0 ok, 2 armed, 9 nothing saved)
 *                                      then STORE_STATUS; re-read the list.
 *   0x8A PARAM_ERASE                -> ACK, STORE_STATUS: forget the saved
 *                                      values (firmware defaults next boot)
 *   0x8B STORE_GET                  -> STORE_STATUS 0x22: u8 saved, u32 seq,
 *                                      u8 slot, u16 loaded, u16 skipped,
 *                                      i16 last flash error
 *   0x90 FLASH_INFO (any state)     -> 0x20: i8 ret, u8 id[3], u32 size,
 *                                      u32 write window start, end
 *   0x91 FLASH_READ u32 addr, u8 n  -> 0x21: u32 addr, i8 ret, u8 n, data
 *        (n <= 48, read-only, any state)
 *   0x87 LEVEL_CAL                  -> ACK id 0 (status 0 started, 2 armed,
 *                                      7 IMU not ready); about 1 s later ACK
 *                                      id 1 with the result (0 ok, 5 moved,
 *                                      6 tilted > 10 deg, 8 aborted) and, if
 *                                      ok, PARAM ACC_TRIM_ROLL / _PITCH.
 *                                      Also sent after a stick-command
 *                                      calibration.
 *
 * The app sends PING at least once a second.  After 3 s without a valid frame
 * the board stops the SAMPLE stream (heartbeats continue on UART2 only).
 ***********************************************************************************/
#ifndef LATTICE_TUNE_LINK_H
#define LATTICE_TUNE_LINK_H

#include <stdint.h>
#include <stdbool.h>

/* After orchestrator_init() and params_init(). */
void tune_link_init(void);

#define TL_FAIL_ESC     0x01U
#define TL_FAIL_IMU     0x02U
#define TL_FAIL_BARO    0x04U
#define TL_FAIL_RC      0x08U

/* Self-test failed (main.c fault loop): report NOT_SAFE and the failures,
 * answer PING, refuse everything else.  Call after tune_link_init(). */
void tune_link_set_not_safe(uint8_t fail_mask);

/* Once per main-loop pass.  Never blocks. */
void tune_link_service(void);

/* UART0 byte from gcs_link.  true = part of a tuner frame (consumed), false =
 * ordinary text for gcs_link.  Always false before tune_link_init(). */
bool tune_link_feed_usb(uint8_t b);

/* The app is using UART0: gcs_link pauses its text telemetry. */
bool tune_link_usb_active(void);

#endif
