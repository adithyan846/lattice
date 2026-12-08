#ifndef LATTICE_ESC_H
#define LATTICE_ESC_H

#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * QUAD ESC DEVICE
 *
 * Four brushless ESCs on HAL PWM channels 0..3 (header PWM0..PWM3), driven
 * with the standard 50 Hz / 1000..2000 us servo frame.  The output sequence is
 * the one verified in tests/motors_sensors.c:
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
#define ESC_PWM_PERIOD_US       20000U  /* 50 Hz frame                    */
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

/* Drive every motor at ESC_MIN_US. */
int esc_disarm(void);

/* Last successfully written pulse width for one motor. */
int esc_get_pulse_us(uint8_t motor, uint16_t *pulse_us);

bool esc_is_ready(void);

#endif
