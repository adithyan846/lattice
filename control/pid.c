#include "pid.h"

/* gain (Q4.28) * value (Q16.16) -> Q16.16, rounded and saturated */
static fix16_t gain_mul(pid_gain_t gain, fix16_t value) {
    int64_t product = (int64_t)gain * (int64_t)value;
    product += (int64_t)1 << (PID_GAIN_SHIFT - 1);
    product >>= PID_GAIN_SHIFT;

    if (product > FIX16_MAX) return FIX16_MAX;
    if (product < FIX16_MIN) return FIX16_MIN;
    return (fix16_t)product;
}

static fix16_t clamp_sym(fix16_t value, fix16_t limit) {
    if (value >  limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

/* i_limit bounds the I-term OUTPUT (ki * integral), like ArduPilot's IMAX,
 * so the integral itself is bounded by i_limit / ki. */
static fix16_t integral_limit(const pid_params_t *p) {
    if (p->ki <= 0 || p->i_limit <= 0)
        return 0;

    int64_t max = ((int64_t)p->i_limit << PID_GAIN_SHIFT) / p->ki;
    return (max > FIX16_MAX) ? FIX16_MAX : (fix16_t)max;
}

void pid_init(pid_ctrl_t *pid, const pid_params_t *params, fix16_t dt) {
    pid->params           = *params;
    pid->integral         = 0;
    pid->integral_max     = integral_limit(params);
    pid->prev_measurement = 0;
    pid->p_term = pid->i_term = pid->d_term = pid->output = 0;
    pt1_init(&pid->dterm_filter, params->dterm_cutoff_hz, dt);
}

void pid_set_params(pid_ctrl_t *pid, const pid_params_t *params, fix16_t dt) {
    pid_gain_t old_ki = pid->params.ki;

    pid->params       = *params;
    pid->integral_max = integral_limit(params);

    if (params->ki <= 0) {
        pid->integral = 0;
    } else if (old_ki > 0 && old_ki != params->ki) {
        /* keep ki * integral (the I-term output) the same */
        int64_t scaled = (int64_t)pid->integral * old_ki / params->ki;
        if (scaled >  FIX16_MAX) scaled =  FIX16_MAX;
        if (scaled < -FIX16_MAX) scaled = -FIX16_MAX;
        pid->integral = (fix16_t)scaled;
    }
    pid->integral = clamp_sym(pid->integral, pid->integral_max);

    pt1_set_cutoff(&pid->dterm_filter, params->dterm_cutoff_hz, dt);
}

fix16_t pid_update(pid_ctrl_t *pid, fix16_t setpoint, fix16_t measurement, fix16_t dt) {
    const pid_params_t *p = &pid->params;
    fix16_t neg_limit = fix16_sub(0, p->out_limit);
    fix16_t error = fix16_sub(setpoint, measurement);

    /* P */
    fix16_t p_term = gain_mul(p->kp, error);

    /* D on measurement, negated, then low-passed */
    fix16_t change     = fix16_sub(measurement, pid->prev_measurement);
    fix16_t derivative = fix16_div(change, dt);
    derivative = pt1_apply(&pid->dterm_filter, derivative);
    fix16_t d_term = gain_mul(p->kd, fix16_sub(0, derivative));

    /* I: work out what the integral would become */
    fix16_t i_max = pid->integral_max;
    fix16_t new_integral = clamp_sym(fix16_add(pid->integral, fix16_mul(error, dt)), i_max);

    fix16_t i_term = gain_mul(p->ki, new_integral);
    fix16_t output = fix16_add(fix16_add(p_term, i_term), d_term);

    /* conditional integration: if the output is clamped and the error would
     * push it further into the clamp, do not let the integral grow */
    int pushing_high = (output > p->out_limit) && (error > 0);
    int pushing_low  = (output < neg_limit)    && (error < 0);

    if (pushing_high || pushing_low) {
        i_term = gain_mul(p->ki, pid->integral);       /* keep the old integral */
        output = fix16_add(fix16_add(p_term, i_term), d_term);
    } else {
        pid->integral = new_integral;
    }

    pid->prev_measurement = measurement;

    if (output >  p->out_limit) output = p->out_limit;
    if (output < neg_limit)     output = neg_limit;

    pid->p_term = p_term;
    pid->i_term = i_term;
    pid->d_term = d_term;
    pid->output = output;
    return output;
}
