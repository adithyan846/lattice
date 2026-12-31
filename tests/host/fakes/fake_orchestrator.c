/***********************************************************************************
 * FILE ID         : fake_orchestrator.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Stand-in for app/src/orchestrator.c in the host tests.
 *                   Holds the tunable settings in plain variables so
 *                   params.c / param_store.c / tune_link.c can be tested
 *                   without the control loop or any sensor.
 ***********************************************************************************/
#include "fake_orchestrator.h"
#include "orchestrator.h"

#include <string.h>

fake_orch_t g_fake_orch;

void fake_orch_reset(void)
{
    memset(&g_fake_orch, 0, sizeof(g_fake_orch));
    g_fake_orch.state = ORCH_STATE_DISARMED;
    for (int a = 0; a < ORCH_AXIS_COUNT; a++)
    {
        g_fake_orch.pid[a].kp = PID_GAIN(0.0012);
        g_fake_orch.pid[a].ki = PID_GAIN(0.0012);
        g_fake_orch.pid[a].kd = PID_GAIN(0.00003);
        g_fake_orch.pid[a].i_limit = F16(0.25);
        g_fake_orch.pid[a].out_limit = F16(0.5);
        g_fake_orch.pid[a].dterm_cutoff_hz = F16(20.0);
    }
    /* yaw: ORCH_YAW_* in orchestrator.c */
    g_fake_orch.pid[ORCH_AXIS_YAW].kp = PID_GAIN(0.0016);
    g_fake_orch.pid[ORCH_AXIS_YAW].ki = PID_GAIN(0.00016);
    g_fake_orch.pid[ORCH_AXIS_YAW].kd = 0;
    g_fake_orch.pid[ORCH_AXIS_YAW].dterm_cutoff_hz = F16(40.0);
    g_fake_orch.angle_kp = F16(3.0);
    g_fake_orch.angle_max_rate = F16(90.0);
    g_fake_orch.gyro_lpf_hz = F16(40.0);
    g_fake_orch.iterm_takeoff = F16(0.50);
    g_fake_orch.trim_roll = 0;
    g_fake_orch.trim_pitch = 0;
    g_fake_orch.alt_cfg.pos_p = F16(0.30);
    g_fake_orch.alt_cfg.vel_p = F16(0.0009);
    g_fake_orch.alt_cfg.vel_i = F16(0.0002);
    g_fake_orch.alt_cfg.max_vs = F16(100.0);
    g_fake_orch.alt_cfg.min_thr = F16(0.15);
    g_fake_orch.alt_cfg.max_thr = F16(0.85);
    g_fake_orch.alt_hold_active = false;
    g_fake_orch.alt_hold_request = false;
    g_fake_orch.batt_divider = F16(6.6);
}

bool orchestrator_is_armed(void)            { return g_fake_orch.state == ORCH_STATE_ARMED; }
orchestrator_state_t orchestrator_state(void) { return g_fake_orch.state; }
bool orchestrator_is_airborne(void)         { return g_fake_orch.airborne; }
void orchestrator_set_text_status(bool on)  { g_fake_orch.text_status = on; }

void orchestrator_get_rate_pid(orch_axis_t axis, pid_params_t *p)       { *p = g_fake_orch.pid[axis]; }
void orchestrator_set_rate_pid(orch_axis_t axis, const pid_params_t *p) { g_fake_orch.pid[axis] = *p; }
fix16_t orchestrator_get_angle_kp(void)         { return g_fake_orch.angle_kp; }
fix16_t orchestrator_get_angle_max_rate(void)   { return g_fake_orch.angle_max_rate; }
void orchestrator_set_angle(fix16_t kp, fix16_t mr) { g_fake_orch.angle_kp = kp; g_fake_orch.angle_max_rate = mr; }
fix16_t orchestrator_get_gyro_lpf_hz(void)      { return g_fake_orch.gyro_lpf_hz; }
void orchestrator_set_gyro_lpf_hz(fix16_t hz)   { g_fake_orch.gyro_lpf_hz = hz; }
void orchestrator_get_alt_hold_config(alt_hold_config_t *c) { *c = g_fake_orch.alt_cfg; }
void orchestrator_set_alt_hold_config(const alt_hold_config_t *c) { g_fake_orch.alt_cfg = *c; }
void orchestrator_set_alt_hold(bool hold)
{
    g_fake_orch.alt_hold_request = hold;
    if (!hold)
        g_fake_orch.alt_hold_active = false;
}
bool orchestrator_alt_hold_active(void) { return g_fake_orch.alt_hold_active; }
fix16_t orchestrator_get_iterm_takeoff(void)    { return g_fake_orch.iterm_takeoff; }
void orchestrator_set_iterm_takeoff(fix16_t t)  { g_fake_orch.iterm_takeoff = t; }
void orchestrator_get_level_trim(fix16_t *r, fix16_t *p) { *r = g_fake_orch.trim_roll; *p = g_fake_orch.trim_pitch; }
void orchestrator_set_level_trim(fix16_t r, fix16_t p)   { g_fake_orch.trim_roll = r; g_fake_orch.trim_pitch = p; }

fix16_t orchestrator_get_batt_divider(void)     { return g_fake_orch.batt_divider; }
void orchestrator_set_batt_divider(fix16_t r, bool l) { (void)l; g_fake_orch.batt_divider = r; }
bool orchestrator_get_batt_action(void)         { return g_fake_orch.batt_action; }
void orchestrator_set_batt_action(bool on, bool l)    { (void)l; g_fake_orch.batt_action = on; }

void orchestrator_get_status(orchestrator_status_t *s)
{
    memset(s, 0, sizeof(*s));
    s->state = g_fake_orch.state;
    s->armed = orchestrator_is_armed();
    s->imu_ok = !g_fake_orch.imu_bad;
    s->rc_ok = true;
    s->alt_hold = g_fake_orch.alt_hold_active;
    s->roll_deg = g_fake_orch.roll_deg;
    s->pitch_deg = g_fake_orch.pitch_deg;
    s->compass_ok = g_fake_orch.compass_ok;
    s->compass_valid = g_fake_orch.compass_valid;
    s->compass_heading_cdeg = g_fake_orch.heading_cdeg;
    s->battery = g_fake_orch.battery;
}

void orchestrator_get_tuning(orchestrator_tuning_t *t)
{
    memset(t, 0, sizeof(*t));
    t->count = g_fake_orch.tick_count;
    t->time_us = g_fake_orch.tick_count * 2000U;
    for (int m = 0; m < 4; m++)
        t->motor_us[m] = 1000;
    for (int a = 0; a < 3; a++)
        t->gyro[a] = g_fake_orch.gyro[a];
}

void orchestrator_take_loop_stats(uint32_t *tick_us_max, uint32_t *late_us_max)
{
    *tick_us_max = 350;
    *late_us_max = 2;
}

int orchestrator_level_cal_start(void)
{
    if (g_fake_orch.state != ORCH_STATE_DISARMED)
        return -1;
    if (g_fake_orch.level_refusal != 0)
        return g_fake_orch.level_refusal;
    g_fake_orch.level_starts++;
    return 0;
}
bool orchestrator_level_cal_active(void)  { return false; }
orchestrator_level_result_t orchestrator_level_cal_result(uint32_t *seq)
{
    *seq = 0;
    return ORCH_LEVEL_NONE;
}
