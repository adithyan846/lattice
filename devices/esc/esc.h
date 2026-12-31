#ifndef LATTICE_ESC_H
#define LATTICE_ESC_H

#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * QUAD ESC DEVICE
 *
 * Four brushless ESCs on HAL PWM channels 0..3 (header PWM0..PWM3), driven
 * with standard 1000..2000 us servo pulses (AM32 / BLHeli read the pulse
 * width; the frame rate may be anything from 50 Hz to ~490 Hz).
 *
 * FRAME TIMING ON THEJAS32
 *   Every write is PWMC disable -> reload -> enable, which RESTARTS the frame:
 *   the pulse begins at the write.  So
 *     - writes must be further apart than the longest pulse (2000 us) plus a
 *       gap, or a pulse is cut short and the ESC sees a lower throttle;
 *     - the hardware frame must be LONGER than the time between writes, or the
 *       controller starts a pulse of its own just before the next write cuts
 *       it short.
 *   The flight loop writes every 4 ms (250 Hz, every 2nd 500 Hz tick) and the
 *   frame is 5 ms: writes set the rate, the 5 ms frame only keeps pulses
 *   coming (200 Hz) between occasional writes (pre-flight, GCS motor test).
 *
 * The output sequence is the one verified in tests/motors_sensors.c:
 *
 *     1000 us -> ESCs arm
 *     >= 1100 us -> motor spins (exact start value depends on the ESC)
 *
 * hal_pwm_write() reloads all configured channels in one controller cycle, so
 * every frame reaches the ESCs together.
 *
 *   >>> PROPS OFF WHEN TESTING <<<
 * ========================================================================== */

#define ESC_MOTOR_COUNT         4U
#define ESC_PWM_PERIOD_US       5000U   /* 200 Hz frame; see FRAME TIMING */
#define ESC_MIN_US              1000U   /* disarmed / zero throttle       */
#define ESC_MAX_US              2000U   /* hard clamp                     */

/* ============================================================================
 * ERROR CODES
 *
 * All ESC functions return 0 on success or one of these negative codes.
 * HAL PWM errors are reported as ESC_ERR_PWM.
 * ========================================================================== */

#define ESC_OK                  0
#define ESC_ERR_NOT_READY      -1   /* write before a good esc_init()     */
#define ESC_ERR_INVALID        -2   /* bad motor index / NULL pointer     */
#define ESC_ERR_PWM            -3   /* HAL PWM configuration/write failed */
#define ESC_ERR_GUARD          -4   /* the hang guard cut the motors: locked */

/*
 * Configure channels 0..3 and immediately drive all of them at 1000 us.
 *
 * Call this as early as possible after boot: the ESCs need a valid, stable
 * 1000 us pulse before anything slow (sensor init, UART banners) happens, or
 * they may not arm.  No other driver owns these channels.
 */
int esc_init(void);

/* Write all four pulse widths in one controller cycle.  Values are clamped to
 * ESC_MIN_US..ESC_MAX_US.  This is the normal per-control-loop entry point. */
int esc_write(const uint16_t pulse_us[ESC_MOTOR_COUNT]);

/* Same value on every motor. */
int esc_write_all(uint16_t pulse_us);

/* Change one motor, keeping the other three at their last written values. */
int esc_set_pulse_us(uint8_t motor, uint16_t pulse_us);

/* Hang guard while armed: each write then keeps the pulses going for only
 * ESC_HANG_GUARD_FRAMES frames (40 x 5 ms = 200 ms).  The flight loop writes
 * every 4 ms, so in normal flight the count never runs out; if the firmware
 * hangs, the pulses stop and AM32 / BLHeli treat it as signal loss and stop
 * the motors (instead of holding the last throttle).  Turn it OFF before the
 * disarm write, so the disarmed 1000 us output is continuous again.
 * Takes effect on the next write. */
#define ESC_HANG_GUARD_FRAMES   40U
int esc_set_hang_guard(bool on);

/* Once the guard has cut the motors they stay off: every write then sends
 * ESC_MIN_US to all four, and returns ESC_ERR_GUARD if it asked for more, until
 * esc_guard_clear().  A gap of one frame less than the guard already counts, so
 * no write can fall just behind the last pulse and start the motors again.
 * esc_guard_cut_ms(): 0 = not cut, else ms from the last write to the discovery. */
#define ESC_GUARD_CUT_US        ((ESC_HANG_GUARD_FRAMES - 1U) * ESC_PWM_PERIOD_US)
uint32_t esc_guard_cut_ms(void);

/* Only for arming by the pilot: the motors may run again. */
void esc_guard_clear(void);

/* Drive every motor at ESC_MIN_US. */
int esc_disarm(void);

/* Last successfully written pulse width for one motor. */
int esc_get_pulse_us(uint8_t motor, uint16_t *pulse_us);

bool esc_is_ready(void);

#endif
