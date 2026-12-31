#ifndef LATTICE_ORCHESTRATOR_H
#define LATTICE_ORCHESTRATOR_H

#include "battery.h"
#include <stdint.h>
#include <stdbool.h>

#include "fix16.h"
#include "pid.h"
#include "alt_hold.h"

/* ============================================================================
 * FLIGHT ORCHESTRATOR
 *
 * Owns the complete application wiring:
 *
 *   barometer interface  -> BMP280 / altitude telemetry
 *   compass interface    -> magnetometer on the GPS module (I2C0)
 *   IMU interface        -> LSM6DSO or MPU6050
 *   control/             -> attitude estimate, gyro calibration, cascade PID,
 *                           Quad-X mixer
 *   ESC device           -> 50 Hz motor outputs
 *
 * The orchestrator runs one fixed-rate superloop.  Motors stay at 1000 us
 * until an explicit arm request is made through this API, so the app is safe
 * to boot with props fitted.
 * ========================================================================== */

typedef enum
{
    ORCH_STATE_BOOT = 0,       /* waiting for a working IMU             */
    ORCH_STATE_CALIBRATING,    /* collecting stationary gyro samples     */
    ORCH_STATE_DISARMED,       /* control running, motors at 1000 us     */
    ORCH_STATE_ARMED,          /* control outputs applied to the ESCs    */
    ORCH_STATE_FAILSAFE,       /* sensor failure, motors at 1000 us      */
} orchestrator_state_t;

/* 1: refuse to arm without fresh barometer data, because after a lost radio link
 * the drone would come down blind and hit the ground hard.
 * 0: allow it.  Build with:  make clean && make EXTRA_CFLAGS=-DORCH_ARM_NEEDS_BARO=0
 * Checked only when arming; it never stops a drone that is flying. */
#ifndef ORCH_ARM_NEEDS_BARO
#define ORCH_ARM_NEEDS_BARO     1
#endif

/*
 * Initialise every subsystem.  ESC outputs are driven to 1000 us before any
 * slow sensor work.  Sensor failures are logged and retried by the loop; the
 * return value is 0 when the board and ESC output came up.
 */
int orchestrator_init(void);

/* Run one fixed-rate control tick.  Blocks until the next tick is due. */
void orchestrator_step(void);

/* One control tick at an explicit timestamp.  No pacing, no blocking.
 * SITL calls this from its own scheduler with simulated time. */
void orchestrator_tick(uint32_t now_us);

typedef struct
{
    orchestrator_state_t state;
    bool armed;
    bool imu_ok;
    bool baro_ok;
    bool rc_ok;          /* iBUS link up and inside its timeout */
    bool compass_ok;     /* magnetometer found and configured */
    bool compass_valid;  /* at least one magnetometer sample received */
    battery_status_t battery;
    bool compass_off_armed;  /* compass off while armed: values are from before */

    int32_t compass_heading_cdeg;      /* 0..35999, level magnetic heading */
    int32_t compass_mag_mg[3];         /* magnetic field, FRD, mG */

    fix16_t roll_deg;
    fix16_t pitch_deg;
    fix16_t roll_rate_sp_dps;
    fix16_t pitch_rate_sp_dps;
    fix16_t yaw_rate_sp_dps;
    fix16_t throttle;

    /* Altitude hold (barometer) */
    bool    alt_hold;            /* controller engaged and armed */
    int32_t altitude_cm;         /* estimated altitude, cm */
    int32_t alt_target_cm;       /* commanded altitude, cm */
    fix16_t vertical_speed_cm_s; /* estimated climb rate, cm/s */
    fix16_t alt_hold_throttle;   /* throttle commanded by the controller */

    uint16_t motor_us[4];        /* mixer output for the next ESC frame */
    uint16_t applied_us[4];      /* last frame actually written         */

    const char *imu_name;
} orchestrator_status_t;

/* Snapshot for telemetry, logging and SITL.  Safe to call from the loop. */
void orchestrator_get_status(orchestrator_status_t *status);

/* Command inputs.  The iBUS receiver drives these every tick when its link is
 * up (orchestrator.c, rc_service); SITL and tests call them directly.
 * Call them from the control loop/task context, not from an ISR. */
void orchestrator_set_attitude_setpoint(fix16_t roll_deg,
                                        fix16_t pitch_deg,
                                        fix16_t yaw_rate_dps);
void orchestrator_set_throttle(fix16_t throttle);   /* 0..1 */
/* Altitude hold request (RC AUX2 off -> on also drives this).  The controller
 * engages only while armed, airborne and with a fresh barometer; releasing
 * the request disengages.  A barometer failure aborts and latches until the
 * request is cycled off; leaving ARMED cancels the request. */
void orchestrator_set_alt_hold(bool hold);
bool orchestrator_alt_hold_active(void);
/* Arming is accepted only from DISARMED with throttle at zero; while ARMED a
 * repeated arm request just keeps it armed.  Leaving ARMED for any reason
 * (disarm, IMU fault, ESC fault) cancels the request, so recovery from
 * FAILSAFE never re-arms on its own. */
void orchestrator_request_arm(bool arm);

/* Telemetry / diagnostics. */
orchestrator_state_t orchestrator_state(void);
const char *orchestrator_state_name(void);
const char *orchestrator_imu_name(void);
bool orchestrator_is_armed(void);

/* Periodic text status line on UART0 on/off (default on). */
void orchestrator_set_text_status(bool on);

/* ============================================================================
 * TUNING (used by app/src/params.c and app/src/tune_link.c)
 *
 * The setters apply at once (call them from the main loop, between ticks).
 * They do no range or armed checks: params.c owns that policy.  Settings live
 * in RAM; orchestrator_init() loads the compiled-in defaults.
 * ========================================================================== */

typedef enum
{
    ORCH_AXIS_ROLL = 0,
    ORCH_AXIS_PITCH,
    ORCH_AXIS_YAW,
    ORCH_AXIS_COUNT
} orch_axis_t;

void orchestrator_get_rate_pid(orch_axis_t axis, pid_params_t *params);
void orchestrator_set_rate_pid(orch_axis_t axis, const pid_params_t *params);

fix16_t orchestrator_get_angle_kp(void);
fix16_t orchestrator_get_angle_max_rate(void);
void    orchestrator_set_angle(fix16_t kp, fix16_t max_rate_dps);

fix16_t orchestrator_get_gyro_lpf_hz(void);
void    orchestrator_set_gyro_lpf_hz(fix16_t hz);

void orchestrator_get_alt_hold_config(alt_hold_config_t *config);
void orchestrator_set_alt_hold_config(const alt_hold_config_t *config);

typedef struct
{
    uint32_t count;              /* control updates since boot */
    uint32_t time_us;            /* time of that update        */
    fix16_t  rate_sp[3];         /* rate setpoint, dps (roll, pitch, yaw) */
    fix16_t  gyro[3];            /* filtered gyro, dps         */
    fix16_t  p[3], i[3], d[3];   /* PID terms (mixer units)    */
    fix16_t  out[3];             /* PID output after clamp     */
    fix16_t  roll_deg;
    fix16_t  pitch_deg;
    fix16_t  throttle;           /* 0..1, 0 when not armed     */
    uint16_t motor_us[4];        /* last frame written to ESCs */
} orchestrator_tuning_t;

void orchestrator_get_tuning(orchestrator_tuning_t *t);

/* Longest tick and latest tick start (us) since the last call; resets them. */
void orchestrator_take_loop_stats(uint32_t *tick_us_max, uint32_t *late_us_max);

/* I-term hold: the rate I-terms stay at zero after arming until the throttle
 * reaches this level (0..1), and again after it drops to the bottom. */
fix16_t orchestrator_get_iterm_takeoff(void);
void    orchestrator_set_iterm_takeoff(fix16_t throttle);

/* Battery: pack volts / ADC pin volts, and the automatic action on CRITICAL
 * (off at every first start).  `loading` = the value comes from the saved
 * parameters.  Otherwise the action can be switched on only with a valid voltage,
 * and a new divider switches it off. */
fix16_t orchestrator_get_batt_divider(void);
void    orchestrator_set_batt_divider(fix16_t ratio, bool loading);
bool    orchestrator_get_batt_action(void);
void    orchestrator_set_batt_action(bool on, bool loading);
bool    orchestrator_is_airborne(void);     /* armed and I-term released */

/* Level trim (degrees) subtracted from the estimated roll / pitch. */
void orchestrator_get_level_trim(fix16_t *roll_deg, fix16_t *pitch_deg);
void orchestrator_set_level_trim(fix16_t roll_deg, fix16_t pitch_deg);

typedef enum
{
    ORCH_LEVEL_NONE = 0,     /* never run since boot      */
    ORCH_LEVEL_RUNNING,
    ORCH_LEVEL_OK,           /* trim updated              */
    ORCH_LEVEL_MOVED,        /* gyro saw movement         */
    ORCH_LEVEL_TILTED,       /* more than 10 deg off level */
    ORCH_LEVEL_ABORTED,      /* armed during calibration  */
} orchestrator_level_result_t;

/* Level calibration: 1 s average of the attitude, disarmed, still, within
 * 10 deg of level.  0 = started, -1 = not disarmed, -2 = IMU not ready,
 * -3 = attitude estimate not settled, -4 = accelerometer not near 1 g.
 * Also started by the sticks (see orchestrator.c). */
int  orchestrator_level_cal_start(void);
bool orchestrator_level_cal_active(void);

/* Result of the last calibration; *seq goes up by one each time one ends. */
orchestrator_level_result_t orchestrator_level_cal_result(uint32_t *seq);

#endif
