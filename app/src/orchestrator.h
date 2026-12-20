#ifndef LATTICE_ORCHESTRATOR_H
#define LATTICE_ORCHESTRATOR_H

#include <stdint.h>
#include <stdbool.h>

#include "fix16.h"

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

    int32_t compass_heading_cdeg;      /* 0..35999, level magnetic heading */
    int32_t compass_mag_mg[3];         /* magnetic field, FRD, mG */

    fix16_t roll_deg;
    fix16_t pitch_deg;
    fix16_t roll_rate_sp_dps;
    fix16_t pitch_rate_sp_dps;
    fix16_t yaw_rate_sp_dps;
    fix16_t throttle;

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

#endif
