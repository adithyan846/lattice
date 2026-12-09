#pragma once
#include <stdint.h>
#include <stdbool.h>

/* Channels map 1:1 to the PWMC channels (header PWM0..PWM7). */
typedef enum {
    HAL_PWM_CH_0 = 0,
    HAL_PWM_CH_1 = 1,
    HAL_PWM_CH_2 = 2,
    HAL_PWM_CH_3 = 3,
    HAL_PWM_CH_4 = 4,
    HAL_PWM_CH_5 = 5,
    HAL_PWM_CH_6 = 6,
    HAL_PWM_CH_7 = 7,
    HAL_PWM_CHANNEL_COUNT = 8,
} hal_pwm_ch_t;

/* All times are microseconds. The output is a continuous, left-aligned,
 * active-high pulse: pulse_us high, then low for the rest of period_us.
 * That is the ESC/servo convention (period_us = 20000, pulse_us = 1000..2000). */
typedef struct {
    uint32_t period_us;   /* frame period, e.g. 20000 us = 50 Hz */
    uint32_t pulse_us;    /* high time, e.g. 1000..2000 us for an ESC */
    bool     idle_high;   /* output level when the controller is stopped */
} hal_pwm_config_t;

/* Configure one channel and start driving it. The controller is restarted
 * (disable -> program -> enable), so initialise every channel that belongs to
 * the same frame before the output matters (ESCs need a stable pulse to arm). */
int hal_pwm_init(hal_pwm_ch_t ch, const hal_pwm_config_t *config);

/* Apply pulse_us[0..count-1] to HAL_PWM_CH_0..count-1 in ONE controller cycle.
 * Use this for multi-channel updates (e.g. four ESCs per control-loop frame):
 * the PWMC does not latch new values on a running channel, and updating the
 * channels one by one would restart the frame between them. */
int hal_pwm_write(const uint32_t *pulse_us, uint32_t count);

/* Change a single channel. Also restarts the controller, so prefer
 * hal_pwm_write() when several channels change together. */
int hal_pwm_set_pulse_us(hal_pwm_ch_t ch, uint32_t pulse_us);

/* Hang guard.  frames > 0: every following write sends that many frames and
 * then the outputs STOP on their own (one-shot mode with a repeat count), so
 * if the firmware stops writing - a crash or an endless loop - the pulses end
 * within frames * period_us and an ESC sees signal loss.  Each write restarts
 * the count.  frames = 0: continuous output (the default).  Takes effect on
 * the next write. */
int hal_pwm_set_auto_stop(uint32_t frames);

int hal_pwm_start(void);
int hal_pwm_stop(void);
int hal_pwm_deinit(hal_pwm_ch_t ch);
