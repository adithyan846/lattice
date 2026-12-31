/***********************************************************************************
 * FILE ID         : fake_orchestrator.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : State of the fake orchestrator used by the host tests.
 ***********************************************************************************/
#ifndef LATTICE_FAKE_ORCHESTRATOR_H
#define LATTICE_FAKE_ORCHESTRATOR_H

#include "orchestrator.h"

typedef struct
{
    orchestrator_state_t state;
    bool         airborne;
    bool         text_status;
    pid_params_t pid[ORCH_AXIS_COUNT];
    fix16_t      angle_kp, angle_max_rate, gyro_lpf_hz, iterm_takeoff;
    fix16_t      trim_roll, trim_pitch;
    alt_hold_config_t alt_cfg;
    bool         alt_hold_active;
    bool         alt_hold_request;
    uint32_t     tick_count;
    uint32_t     level_starts;
    int          level_refusal;     /* what level_cal_start() returns, 0 = starts */
    bool         imu_bad;
    fix16_t      roll_deg, pitch_deg, gyro[3];
    bool         compass_ok, compass_valid;
    fix16_t      batt_divider;
    bool         batt_action;
    battery_status_t battery;
    int32_t      heading_cdeg;
} fake_orch_t;

extern fake_orch_t g_fake_orch;

/* F450 firmware defaults, DISARMED */
void fake_orch_reset(void);

#endif
