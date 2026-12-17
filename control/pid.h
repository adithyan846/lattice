#ifndef PID_H
#define PID_H

#include <stdint.h>
#include "fix16.h"
#include "filter.h"

/* PID gains are Q4.28, not Q16.16.  The rate-loop gains are tiny (Kd around
 * 0.00003): in Q16.16 that is 1.97 counts, which F16() truncates to 1, so Kd
 * ran at half its intended value and could only be tuned in 50% steps.
 * Q4.28 resolves 3.7e-9 and still reaches 7.99, far above any rate gain.
 * PID_GAIN() is for compile-time constants only (it uses double). */
typedef int32_t pid_gain_t;
#define PID_GAIN_SHIFT  28
#define PID_GAIN_ONE    ((int64_t)1 << PID_GAIN_SHIFT)
#define PID_GAIN(x)     ((pid_gain_t)((x) * 268435456.0 + 0.5))

typedef struct {
    pid_gain_t kp;            /* >= 0 */
    pid_gain_t ki;            /* >= 0 */
    pid_gain_t kd;            /* >= 0 */
    fix16_t i_limit;          /* largest I-term OUTPUT (same units as out) */
    fix16_t out_limit;        /* the largest output the actuator can use */
    fix16_t dterm_cutoff_hz;
} pid_params_t;

typedef struct {
    pid_params_t params;
    fix16_t integral;
    fix16_t integral_max;     /* i_limit / ki, worked out when params change */
    fix16_t prev_measurement;
    pt1_t   dterm_filter;

    /* Terms of the last pid_update(), for tuning telemetry. */
    fix16_t p_term;
    fix16_t i_term;
    fix16_t d_term;
    fix16_t output;           /* after the out_limit clamp */
} pid_ctrl_t;

void    pid_init(pid_ctrl_t *pid, const pid_params_t *params, fix16_t dt);

/* Change gains on a running controller (safe between two updates).  The
 * integral is rescaled when ki changes so the I-term output does not jump. */
void    pid_set_params(pid_ctrl_t *pid, const pid_params_t *params, fix16_t dt);

fix16_t pid_update(pid_ctrl_t *pid, fix16_t setpoint, fix16_t measurement, fix16_t dt);

#endif
