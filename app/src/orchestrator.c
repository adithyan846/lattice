/***********************************************************************************
 * FILE ID         : orchestrator.c
 * VERSION         : 1.0.0
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Application orchestrator for the complete flight stack
 *
 * Data path:
 *
 *   IMU interface -> gyro calibration -> complementary attitude
 *                 -> angle loop -> rate PID -> Quad-X mixer -> ESC device
 *
 *   barometer interface -> pressure / temperature / altitude telemetry
 *
 * The loop runs at ORCH_CONTROL_HZ.  ESC frames are refreshed at 50 Hz, which
 * matches the 20 ms servo/ESC period.  Motors are held at 1000 us until the
 * application explicitly arms them.
 *
 * Everything is integer-only.  No floating point is used at run time.
 *
 *   >>> PROPS OFF UNTIL THE CONTROL SIGNS AND GAINS ARE VERIFIED <<<
 ***********************************************************************************/

#include "orchestrator.h"

#include "angle.h"
#include "attitude.h"
#include "gyro_cal.h"
#include "mixer.h"
#include "pid.h"

#include "barometer.h"
#include "bmp280.h"
#include "compass.h"
#include "esc.h"
#include "gps.h"
#include "ibus.h"
#include "imu.h"

#include "board.h"
#include "hal_timer.h"
#include "hal_uart.h"

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

/* ============================================================================
 * LOOP / SCHEDULER CONFIGURATION
 * ========================================================================== */

#define ORCH_APP_VERSION            "1.0.0"

#define ORCH_CONTROL_HZ             500U
#define ORCH_CONTROL_PERIOD_US      (1000000U / ORCH_CONTROL_HZ)

#define ORCH_ESC_PERIOD_US          20000U      /* 50 Hz, one ESC frame       */
#define ORCH_TELEMETRY_PERIOD_US    500000U     /* 2 Hz console status        */
#define ORCH_BARO_PERIOD_US         1000000U    /* 1 Hz slow sensor           */
#define ORCH_BARO_RETRY_US          5000000U
#define ORCH_IMU_RETRY_US           3000000U
#define ORCH_GPS_RETRY_US           15000000U   /* search blocks ~1.3 s        */
#define ORCH_COMPASS_PERIOD_US      50000U      /* 20 Hz magnetometer          */
#define ORCH_COMPASS_RETRY_US       3000000U

#define ORCH_IMU_ERROR_LIMIT        5U
#define ORCH_DT_MIN_US              500U
#define ORCH_DT_MAX_US              20000U      /* 50 Hz, the ESC frame       */

/* ============================================================================
 * GYRO CALIBRATION
 * ========================================================================== */

#define ORCH_CAL_SAMPLES            500
#define ORCH_CAL_ATTEMPTS           3
#define ORCH_CAL_MAX_SPREAD         F16(8.0)    /* deg/s range while still    */

/* ============================================================================
 * ATTITUDE / CONTROL GAINS
 *
 * These are safe starting values for a small quad.  They are intentionally
 * conservative; tune them props-off, with the frame restrained, before any
 * flight attempt.
 * ========================================================================== */

#define ORCH_ATT_ALPHA              F16(0.98)
#define ORCH_ACC_CUTOFF_HZ          F16(20.0)

#define ORCH_ANGLE_KP               F16(2.0)
#define ORCH_ANGLE_MAX_RATE_DPS     F16(60.0)

#define ORCH_RATE_KP                F16(0.006)
#define ORCH_RATE_KI                F16(0.003)
#define ORCH_RATE_KD                F16(0.0002)
#define ORCH_RATE_I_LIMIT           F16(0.30)
#define ORCH_RATE_OUT_LIMIT         F16(0.50)
#define ORCH_RATE_D_CUTOFF_HZ       F16(40.0)

#define ORCH_YAW_KP                 F16(0.008)
#define ORCH_YAW_KI                 F16(0.004)
#define ORCH_YAW_KD                 F16(0.0001)
#define ORCH_YAW_I_LIMIT            F16(0.30)
#define ORCH_YAW_OUT_LIMIT          F16(0.50)
#define ORCH_YAW_D_CUTOFF_HZ        F16(40.0)

#define ORCH_MIXER_IDLE             F16(0.05)   /* 1050 us at zero throttle   */

/* Below this throttle the attitude corrections are not applied and the PID
 * integrators are held at zero: armed with the stick at the bottom, every
 * motor sits at idle.  Without it the controller fights any angle error
 * (uneven ground, untrimmed sticks) at zero throttle - measured props-off:
 * 1800..2000 us on some motors with the throttle stick down. */
#define ORCH_LOW_THROTTLE           F16(0.05)
#define ORCH_SETPOINT_LIMIT_DEG     F16(45.0)
#define ORCH_YAW_RATE_LIMIT_DPS     F16(180.0)

/* ============================================================================
 * RC INPUT (FlySky iBUS receiver)
 *
 * Channels follow the conventional AETR layout.  Sticks map onto the existing
 * attitude / throttle / arm hooks, so all the clamping and the "throttle must
 * be zero to arm" rule still apply.  AUX1 above mid is the arm switch.
 *
 *   >>> CHECK STICK DIRECTIONS PROPS-OFF: flip the *_INVERT flags if an axis
 *       drives the wrong way before trusting the mixer signs. <<<
 * ========================================================================== */

#define ORCH_RC_UART                HAL_UART_1  /* console stays on UART0      */
#define ORCH_RC_DEADBAND_US         8U          /* ignore tiny stick jitter    */
#define ORCH_RC_ARM_THRESHOLD_US    1500U       /* AUX1 above this = arm        */
#define ORCH_RC_THROTTLE_LOW_US     1030U       /* at or below = zero throttle  */

#define ORCH_RC_ROLL_INVERT         0
#define ORCH_RC_PITCH_INVERT        1           /* stick fwd = nose down        */
#define ORCH_RC_YAW_INVERT          0

/* ============================================================================
 * DEVICE STATE
 * ========================================================================== */

typedef struct
{
    bool esc_ok;
    bool imu_ok;
    bool baro_ok;
    bool baro_valid;
    bool rc_ok;          /* iBUS driver initialised on its UART   */
    bool rc_link;        /* a valid frame seen within the timeout */
    bool gps_ok;         /* receiver found and configured          */
    bool compass_ok;     /* magnetometer found and configured      */
    bool compass_valid;  /* at least one sample received           */

    orchestrator_state_t state;

    /* Scheduling */
    uint32_t next_tick_us;
    uint32_t last_control_us;
    uint32_t last_esc_us;
    uint32_t last_telemetry_us;
    uint32_t last_baro_us;
    uint32_t last_baro_retry_us;
    uint32_t last_imu_retry_us;
    uint32_t last_gps_retry_us;
    uint32_t last_compass_us;
    uint32_t last_compass_retry_us;

    uint32_t imu_error_count;
    int32_t calibration_attempt;

    /* Commands */
    fix16_t setpoint_roll_deg;
    fix16_t setpoint_pitch_deg;
    fix16_t setpoint_yaw_dps;
    fix16_t throttle;
    bool arm_request;
    bool arm_refused_reported;  /* "arm refused" printed once per attempt */
    bool rc_arm_switch_prev;    /* AUX1 last tick, to arm on OFF -> ON only */

    /* Sensors */
    imu_data_t imu;
    barometer_data_t baro;
    compass_data_t compass;

    /* Control stack */
    attitude_t attitude;
    gyro_cal_t gyro_cal[3];
    angle_ctrl_t angle_roll;
    angle_ctrl_t angle_pitch;
    pid_ctrl_t rate_roll;
    pid_ctrl_t rate_pitch;
    pid_ctrl_t rate_yaw;
    mixer_t mixer;

    fix16_t roll_rate_sp;
    fix16_t pitch_rate_sp;
    fix16_t motor_out[MIXER_MOTORS];
    uint16_t motor_us[MIXER_MOTORS];
    uint16_t applied_us[MIXER_MOTORS];

    bool esc_disarmed;
} orchestrator_t;

static orchestrator_t g_orch;

/* Periodic text status line on the console. The GCS link turns it off so its
 * own machine-readable lines are not interleaved with it. Event messages
 * ([ORCH] ...) are always printed. */
static bool g_text_status = true;

void orchestrator_set_text_status(bool on)
{
    g_text_status = on;
}

/* ============================================================================
 * CONSOLE HELPERS
 * ========================================================================== */

static void console_print(const char *text)
{
    if (text == NULL)
        return;

    hal_uart_write(HAL_UART_0, (const uint8_t *)text, (uint32_t)strlen(text));
}

static void console_u32(uint32_t value)
{
    char buf[12];
    int i = 0;

    do
    {
        buf[i++] = (char)('0' + (value % 10U));
        value /= 10U;
    } while (value > 0U);

    while (i > 0)
        hal_uart_write(HAL_UART_0, (const uint8_t *)&buf[--i], 1);
}

static void console_i32(int32_t value)
{
    if (value < 0)
    {
        console_print("-");
        console_u32((uint32_t)(-(int64_t)value));
    }
    else
    {
        console_u32((uint32_t)value);
    }
}

static void console_hex8(uint8_t value)
{
    static const char hex[] = "0123456789ABCDEF";
    char text[2] = { hex[(value >> 4) & 0x0F], hex[value & 0x0F] };

    hal_uart_write(HAL_UART_0, (const uint8_t *)text, 2);
}

/* Print a Q16.16 value with two decimals. */
static void console_fix2(fix16_t value)
{
    int64_t hundredths = (int64_t)value * 100;

    if (hundredths >= 0)
        hundredths = (hundredths + 32768) >> 16;
    else
        hundredths = -(((-hundredths) + 32768) >> 16);

    bool negative = hundredths < 0;
    uint32_t magnitude = negative ? (uint32_t)(-hundredths)
                                  : (uint32_t)hundredths;

    if (negative)
        console_print("-");

    console_u32(magnitude / 100U);
    console_print(".");
    console_u32((magnitude % 100U) / 10U);
    console_u32(magnitude % 10U);
}

static void console_motors(const uint16_t us[MIXER_MOTORS])
{
    for (uint32_t motor = 0; motor < MIXER_MOTORS; motor++)
    {
        if (motor != 0U)
            console_print(",");

        console_u32(us[motor]);
    }
}

/* ============================================================================
 * BASIC HELPERS
 * ========================================================================== */

static void reset_pids(void);

static bool time_reached(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

static fix16_t clamp_fix16(fix16_t value, fix16_t minimum, fix16_t maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

/* Convert a milli-unit value (mdps, mg) to its base unit in Q16.16. */
static fix16_t milli_to_fix16(int32_t value)
{
    int64_t scaled = ((int64_t)value << 16);

    if (scaled >= 0)
        scaled += 500;
    else
        scaled -= 500;

    scaled /= 1000;

    if (scaled > FIX16_MAX) scaled = FIX16_MAX;
    if (scaled < FIX16_MIN) scaled = FIX16_MIN;

    return (fix16_t)scaled;
}

static fix16_t us_to_fix16(uint32_t us)
{
    return (fix16_t)(((uint64_t)us << 16) / 1000000U);
}

static void set_applied_disarmed(void)
{
    for (uint32_t motor = 0; motor < MIXER_MOTORS; motor++)
        g_orch.applied_us[motor] = ESC_MIN_US;
}

/* ============================================================================
 * STATE MACHINE
 * ========================================================================== */

const char *orchestrator_state_name(void)
{
    switch (g_orch.state)
    {
    case ORCH_STATE_BOOT:        return "BOOT";
    case ORCH_STATE_CALIBRATING: return "CALIBRATING";
    case ORCH_STATE_DISARMED:    return "DISARMED";
    case ORCH_STATE_ARMED:       return "ARMED";
    case ORCH_STATE_FAILSAFE:    return "FAILSAFE";
    default:                     return "UNKNOWN";
    }
}

orchestrator_state_t orchestrator_state(void)
{
    return g_orch.state;
}

const char *orchestrator_imu_name(void)
{
    return imu_device_name();
}

bool orchestrator_is_armed(void)
{
    return g_orch.state == ORCH_STATE_ARMED;
}

static void set_state(orchestrator_state_t state)
{
    if (g_orch.state == state)
        return;

    g_orch.state = state;

    console_print("[ORCH] state -> ");
    console_print(orchestrator_state_name());
    console_print("\r\n");

    if (state == ORCH_STATE_ARMED)
    {
        /* Start from a clean controller state; the disarmed loop may have
         * accumulated angle or rate error while the frame was sitting tilted. */
        reset_pids();

        g_orch.last_esc_us = 0;
        g_orch.esc_disarmed = false;
    }
    else
    {
        /* Any transition out of ARMED cancels the request, so a sensor fault
         * or a disarm cannot be followed by an automatic re-arm. */
        g_orch.arm_request = false;
    }

    if (state != ORCH_STATE_ARMED && g_orch.esc_ok)
    {
        if (esc_disarm() == ESC_OK)
        {
            g_orch.esc_disarmed = true;
            set_applied_disarmed();
        }
        else
        {
            console_print("[ORCH] ERROR: ESC disarm failed\r\n");
        }
    }
}

static void arm_refused(const char *why)
{
    g_orch.arm_request = false;
    if (g_orch.arm_refused_reported)
        return;                         /* once per attempt, not every tick */
    g_orch.arm_refused_reported = true;
    console_print("[ORCH] arm refused: ");
    console_print(why);
    console_print("\r\n");
}

void orchestrator_request_arm(bool arm)
{
    if (!arm)
    {
        g_orch.arm_request = false;
        g_orch.arm_refused_reported = false;
        return;
    }

    /* Already armed: keep it.  The throttle-zero rule is for ARMING only;
     * checking it here used to disarm the drone the moment throttle rose. */
    if (g_orch.state == ORCH_STATE_ARMED)
    {
        g_orch.arm_request = true;
        return;
    }

    /* Only from DISARMED: a request made during calibration (or failsafe)
     * must not be remembered and fire later on its own. */
    if (g_orch.state != ORCH_STATE_DISARMED)
    {
        arm_refused("not ready (calibrating or failsafe)");
        return;
    }

    if (g_orch.throttle > 0)
    {
        arm_refused("throttle must be zero");
        return;
    }

    g_orch.arm_request = true;
}

void orchestrator_set_attitude_setpoint(fix16_t roll_deg,
                                        fix16_t pitch_deg,
                                        fix16_t yaw_rate_dps)
{
    g_orch.setpoint_roll_deg =
        clamp_fix16(roll_deg,
                    fix16_sub(0, ORCH_SETPOINT_LIMIT_DEG),
                    ORCH_SETPOINT_LIMIT_DEG);

    g_orch.setpoint_pitch_deg =
        clamp_fix16(pitch_deg,
                    fix16_sub(0, ORCH_SETPOINT_LIMIT_DEG),
                    ORCH_SETPOINT_LIMIT_DEG);

    g_orch.setpoint_yaw_dps =
        clamp_fix16(yaw_rate_dps,
                    fix16_sub(0, ORCH_YAW_RATE_LIMIT_DPS),
                    ORCH_YAW_RATE_LIMIT_DPS);
}

void orchestrator_set_throttle(fix16_t throttle)
{
    g_orch.throttle = clamp_fix16(throttle, 0, FIX16_ONE);
}

/* ============================================================================
 * CONTROL STACK
 * ========================================================================== */

static fix16_t nominal_dt(void)
{
    return us_to_fix16(ORCH_CONTROL_PERIOD_US);
}

static void reset_pids(void)
{
    fix16_t dt = nominal_dt();

    const pid_params_t roll_pitch =
    {
        .kp = ORCH_RATE_KP,
        .ki = ORCH_RATE_KI,
        .kd = ORCH_RATE_KD,
        .i_limit = ORCH_RATE_I_LIMIT,
        .out_limit = ORCH_RATE_OUT_LIMIT,
        .dterm_cutoff_hz = ORCH_RATE_D_CUTOFF_HZ,
    };

    const pid_params_t yaw =
    {
        .kp = ORCH_YAW_KP,
        .ki = ORCH_YAW_KI,
        .kd = ORCH_YAW_KD,
        .i_limit = ORCH_YAW_I_LIMIT,
        .out_limit = ORCH_YAW_OUT_LIMIT,
        .dterm_cutoff_hz = ORCH_YAW_D_CUTOFF_HZ,
    };

    pid_init(&g_orch.rate_roll, &roll_pitch, dt);
    pid_init(&g_orch.rate_pitch, &roll_pitch, dt);
    pid_init(&g_orch.rate_yaw, &yaw, dt);
}

static void reset_gyro_calibration(int32_t attempt)
{
    for (uint32_t axis = 0; axis < 3; axis++)
        gyro_cal_init(&g_orch.gyro_cal[axis],
                      ORCH_CAL_SAMPLES,
                      ORCH_CAL_MAX_SPREAD);

    g_orch.calibration_attempt = attempt;
}

static void control_init(void)
{
    fix16_t dt = nominal_dt();

    attitude_init(&g_orch.attitude,
                  ORCH_ATT_ALPHA,
                  ORCH_ACC_CUTOFF_HZ,
                  dt);

    angle_init(&g_orch.angle_roll,
               ORCH_ANGLE_KP,
               ORCH_ANGLE_MAX_RATE_DPS);

    angle_init(&g_orch.angle_pitch,
               ORCH_ANGLE_KP,
               ORCH_ANGLE_MAX_RATE_DPS);

    mixer_init_quadx(&g_orch.mixer, ORCH_MIXER_IDLE);

    reset_pids();
}

static void gyro_calibration_done(void)
{
    bool failed = false;

    for (uint32_t axis = 0; axis < 3; axis++)
    {
        if (g_orch.gyro_cal[axis].failed)
            failed = true;
    }

    if (failed && g_orch.calibration_attempt < ORCH_CAL_ATTEMPTS)
    {
        console_print("[ORCH] gyro calibration noisy, retrying (");
        console_u32((uint32_t)(g_orch.calibration_attempt + 1));
        console_print("/");
        console_u32(ORCH_CAL_ATTEMPTS);
        console_print(")\r\n");

        reset_gyro_calibration(g_orch.calibration_attempt + 1);
        return;
    }

    console_print("[ORCH] gyro bias [dps] X=");
    console_fix2(g_orch.gyro_cal[0].bias);
    console_print(" Y=");
    console_fix2(g_orch.gyro_cal[1].bias);
    console_print(" Z=");
    console_fix2(g_orch.gyro_cal[2].bias);

    if (failed)
        console_print(" (noisy: bias left at zero)");
    console_print("\r\n");

    reset_pids();
    set_state(ORCH_STATE_DISARMED);
}

static void gyro_calibration_feed(void)
{
    for (uint32_t axis = 0; axis < 3; axis++)
    {
        fix16_t rate = milli_to_fix16(g_orch.imu.gyro_mdps[axis]);
        gyro_cal_feed(&g_orch.gyro_cal[axis], rate);
    }

    bool done = true;
    for (uint32_t axis = 0; axis < 3; axis++)
    {
        if (!g_orch.gyro_cal[axis].done)
            done = false;
    }

    if (done)
        gyro_calibration_done();
}

static void control_update(uint32_t dt_us)
{
    if (dt_us < ORCH_DT_MIN_US)
        dt_us = ORCH_DT_MIN_US;
    if (dt_us > ORCH_DT_MAX_US)
        dt_us = ORCH_DT_MAX_US;

    fix16_t dt = us_to_fix16(dt_us);

    fix16_t gx = gyro_cal_apply(&g_orch.gyro_cal[0],
                                milli_to_fix16(g_orch.imu.gyro_mdps[0]));
    fix16_t gy = gyro_cal_apply(&g_orch.gyro_cal[1],
                                milli_to_fix16(g_orch.imu.gyro_mdps[1]));
    fix16_t gz = gyro_cal_apply(&g_orch.gyro_cal[2],
                                milli_to_fix16(g_orch.imu.gyro_mdps[2]));

    fix16_t ax = milli_to_fix16(g_orch.imu.accel_mg[0]);
    fix16_t ay = milli_to_fix16(g_orch.imu.accel_mg[1]);
    fix16_t az = milli_to_fix16(g_orch.imu.accel_mg[2]);

    attitude_update(&g_orch.attitude, gx, gy, ax, ay, az, dt);

    g_orch.roll_rate_sp =
        angle_update(&g_orch.angle_roll,
                     g_orch.setpoint_roll_deg,
                     g_orch.attitude.roll);

    g_orch.pitch_rate_sp =
        angle_update(&g_orch.angle_pitch,
                     g_orch.setpoint_pitch_deg,
                     g_orch.attitude.pitch);

    fix16_t roll_cmd =
        pid_update(&g_orch.rate_roll, g_orch.roll_rate_sp, gx, dt);

    fix16_t pitch_cmd =
        pid_update(&g_orch.rate_pitch, g_orch.pitch_rate_sp, gy, dt);

    fix16_t yaw_cmd =
        pid_update(&g_orch.rate_yaw, g_orch.setpoint_yaw_dps, gz, dt);

    fix16_t throttle =
        (g_orch.state == ORCH_STATE_ARMED) ? g_orch.throttle : 0;

    /* Not armed, or armed with the throttle at the bottom: motors at idle,
     * no corrections, and no integral build-up while sitting on the ground. */
    if (throttle < ORCH_LOW_THROTTLE)
    {
        roll_cmd  = 0;
        pitch_cmd = 0;
        yaw_cmd   = 0;
        g_orch.rate_roll.integral  = 0;
        g_orch.rate_pitch.integral = 0;
        g_orch.rate_yaw.integral   = 0;
    }

    mixer_update(&g_orch.mixer, throttle,
                 roll_cmd, pitch_cmd, yaw_cmd,
                 g_orch.motor_out);

    for (uint32_t motor = 0; motor < MIXER_MOTORS; motor++)
        g_orch.motor_us[motor] = (uint16_t)mixer_to_us(g_orch.motor_out[motor]);
}

/* ============================================================================
 * SENSOR MAINTENANCE
 * ========================================================================== */

static void start_imu_calibration(void)
{
    if (imu_device_selected() == IMU_DEVICE_MPU6050)
    {
        console_print("[ORCH] calibrating MPU6050 (keep flat and still)\r\n");

        if (imu_calibrate() == 0)
        {
            for (uint32_t axis = 0; axis < 3; axis++)
                gyro_cal_init(&g_orch.gyro_cal[axis], 1, ORCH_CAL_MAX_SPREAD);

            /* Driver calibration already removed the bias. */
            for (uint32_t axis = 0; axis < 3; axis++)
            {
                g_orch.gyro_cal[axis].bias = 0;
                g_orch.gyro_cal[axis].done = 1;
                g_orch.gyro_cal[axis].failed = 0;
            }

            console_print("[ORCH] MPU6050 calibration done\r\n");
            reset_pids();
            set_state(ORCH_STATE_DISARMED);
            return;
        }

        console_print("[ORCH] MPU6050 calibration failed, using loop calibration\r\n");
    }

    console_print("[ORCH] gyro calibration: keep the board flat and still\r\n");
    reset_gyro_calibration(1);
    set_state(ORCH_STATE_CALIBRATING);
}

static bool imu_try_init(void)
{
    int ret = imu_init();

    if (ret != 0)
    {
        g_orch.imu_ok = false;
        console_print("[ORCH] IMU init failed (code ");
        console_i32(ret);
        console_print(", last ID 0x");
        console_hex8(imu_last_device_id());
        console_print(")\r\n");
        return false;
    }

    g_orch.imu_ok = true;
    g_orch.imu_error_count = 0;
    g_orch.last_control_us = 0;

    console_print("[ORCH] IMU ready: ");
    console_print(imu_device_name());
    console_print("\r\n");

    start_imu_calibration();
    return true;
}

static bool baro_try_init(void)
{
    int ret = barometer_init();

    if (ret != 0)
    {
        g_orch.baro_ok = false;
        console_print("[ORCH] barometer init failed (code ");
        console_i32(ret);
        console_print(", chip ID 0x");
        console_hex8(bmp280_last_chip_id());
        console_print(")\r\n");
        return false;
    }

    g_orch.baro_ok = true;
    g_orch.baro_valid = false;

    console_print("[ORCH] barometer ready: BMP280\r\n");
    return true;
}

static void imu_lost(void)
{
    console_print("[ORCH] ERROR: IMU lost, entering failsafe\r\n");

    g_orch.imu_ok = false;
    g_orch.imu_error_count = 0;
    g_orch.last_imu_retry_us = hal_time_us();

    set_state(ORCH_STATE_FAILSAFE);
}

static void imu_service(uint32_t now, bool *new_sample)
{
    *new_sample = false;

    if (g_orch.imu_ok)
    {
        int ret = imu_update();

        if (ret < 0)
        {
            if (++g_orch.imu_error_count >= ORCH_IMU_ERROR_LIMIT)
                imu_lost();
        }
        else if (ret == 0)
        {
            g_orch.imu_error_count = 0;

            if (imu_get_latest(&g_orch.imu) && g_orch.imu.valid)
                *new_sample = true;
        }
    }

    if (!g_orch.imu_ok &&
        time_reached(now, g_orch.last_imu_retry_us + ORCH_IMU_RETRY_US))
    {
        g_orch.last_imu_retry_us = now;

        if (imu_try_init())
            *new_sample = false;
    }
}

static void baro_service(uint32_t now)
{
    /* A forced BMP280 conversion blocks for ~50 ms.  While armed that would
     * starve the 500 Hz control loop and the 50 Hz ESC frame, and altitude is
     * not used by the control cascade yet, so sample only when disarmed. */
    if (g_orch.state == ORCH_STATE_ARMED)
        return;

    if (!g_orch.baro_ok)
    {
        if (time_reached(now, g_orch.last_baro_retry_us + ORCH_BARO_RETRY_US))
        {
            g_orch.last_baro_retry_us = now;

            if (baro_try_init())
                g_orch.last_baro_us = now;
        }

        return;
    }

    if (!time_reached(now, g_orch.last_baro_us + ORCH_BARO_PERIOD_US))
        return;

    g_orch.last_baro_us = now;

    int ret = barometer_update();

    if (ret != 0)
    {
        console_print("[ORCH] barometer read failed (code ");
        console_i32(ret);
        console_print(")\r\n");

        g_orch.baro_ok = false;
        g_orch.last_baro_retry_us = now;
        return;
    }

    if (barometer_get_latest(&g_orch.baro))
        g_orch.baro_valid = true;
}

static bool gps_try_init(void)
{
    int ret = gps_init();

    g_orch.gps_ok = (ret == 0);
    if (g_orch.gps_ok)
    {
        console_print("[ORCH] GPS ready: ");
        console_print(gps_device_name());
        console_print(" at ");
        console_u32(gps_baud());
        console_print(" baud, UBX NAV-PVT 5 Hz\r\n");
    }
    else
    {
        console_print("[ORCH] GPS not available (code ");
        console_i32(ret);
        console_print(")\r\n");
    }
    return g_orch.gps_ok;
}

static void gps_service(uint32_t now)
{
    if (g_orch.gps_ok)
    {
        (void)gps_update();     /* non-blocking decode */
        return;
    }

    /* Finding the receiver blocks for up to ~1.3 s: only retry on the
     * ground, never while armed. */
    if (g_orch.state == ORCH_STATE_ARMED ||
        !time_reached(now, g_orch.last_gps_retry_us + ORCH_GPS_RETRY_US))
        return;

    g_orch.last_gps_retry_us = now;
    (void)gps_try_init();
}

static bool compass_try_init(void)
{
    int ret = compass_init();

    g_orch.compass_ok = (ret == COMPASS_OK);
    if (g_orch.compass_ok)
    {
        console_print("[ORCH] compass ready: ");
        console_print(compass_device_name());
        console_print(" on I2C0\r\n");
    }
    else
    {
        console_print("[ORCH] compass not available (code ");
        console_i32(ret);
        console_print(")\r\n");
    }
    return g_orch.compass_ok;
}

static void compass_service(uint32_t now)
{
    if (g_orch.compass_ok)
    {
        if (!time_reached(now, g_orch.last_compass_us + ORCH_COMPASS_PERIOD_US))
            return;
        g_orch.last_compass_us = now;

        int ret = compass_update();
        if (ret < 0)
        {
            console_print("[ORCH] compass read failed (code ");
            console_i32(ret);
            console_print(")\r\n");
            g_orch.compass_ok = false;
            g_orch.last_compass_retry_us = now;
            return;
        }

        if (ret == 0 && compass_get_latest(&g_orch.compass) &&
            g_orch.compass.valid)
            g_orch.compass_valid = true;
        return;
    }

    if (g_orch.state == ORCH_STATE_ARMED ||
        !time_reached(now, g_orch.last_compass_retry_us + ORCH_COMPASS_RETRY_US))
        return;

    g_orch.last_compass_retry_us = now;
    (void)compass_try_init();
}

/* ============================================================================
 * MOTOR OUTPUT
 * ========================================================================== */

static void esc_service(uint32_t now)
{
    if (!g_orch.esc_ok)
        return;

    if (g_orch.state == ORCH_STATE_ARMED)
    {
        if (g_orch.last_esc_us != 0 &&
            !time_reached(now, g_orch.last_esc_us + ORCH_ESC_PERIOD_US))
        {
            return;
        }

        if (esc_write(g_orch.motor_us) != ESC_OK)
        {
            console_print("[ORCH] ERROR: ESC write failed, entering failsafe\r\n");
            g_orch.esc_ok = false;
            set_state(ORCH_STATE_FAILSAFE);
            return;
        }

        for (uint32_t motor = 0; motor < MIXER_MOTORS; motor++)
            g_orch.applied_us[motor] = g_orch.motor_us[motor];

        g_orch.last_esc_us = now;
        return;
    }

    if (!g_orch.esc_disarmed)
    {
        if (esc_disarm() == ESC_OK)
        {
            g_orch.esc_disarmed = true;
            set_applied_disarmed();
        }
        else
        {
            console_print("[ORCH] ERROR: ESC disarm failed\r\n");
            g_orch.esc_ok = false;
        }
    }
}

/* ============================================================================
 * RC INPUT
 * ========================================================================== */

/* Centred channel (1000..2000 us) -> [-1, 1] in Q16.16, with a small
 * dead-band around 1500 us so a trimmed-but-not-perfect stick reads as zero. */
static fix16_t rc_norm_centered(uint16_t us)
{
    int32_t centered = (int32_t)us - (int32_t)IBUS_US_MID;

    if (centered > -(int32_t)ORCH_RC_DEADBAND_US &&
        centered <  (int32_t)ORCH_RC_DEADBAND_US)
        return 0;

    if (centered >  500) centered =  500;
    if (centered < -500) centered = -500;

    return (fix16_t)(((int64_t)centered << 16) / 500);
}

/* Throttle channel -> [0, 1] in Q16.16.  The bottom ORCH_RC_THROTTLE_LOW_US
 * reads as exactly zero: many transmitters rest at 1005..1020 us, and any
 * non-zero value blocks arming. */
static fix16_t rc_norm_throttle(uint16_t us)
{
    const int32_t span = (int32_t)IBUS_US_MAX - (int32_t)ORCH_RC_THROTTLE_LOW_US;
    int32_t value = (int32_t)us - (int32_t)ORCH_RC_THROTTLE_LOW_US;

    if (value < 0)    value = 0;
    if (value > span) value = span;

    return (fix16_t)(((int64_t)value << 16) / span);
}

static fix16_t rc_axis(uint16_t us, fix16_t limit, int invert)
{
    fix16_t norm = rc_norm_centered(us);

    if (invert)
        norm = fix16_sub(0, norm);

    return fix16_mul(norm, limit);
}

static void rc_init(void)
{
    g_orch.rc_ok   = false;
    g_orch.rc_link = false;

    int ret = ibus_init(ORCH_RC_UART);

    if (ret != IBUS_OK)
    {
        /* No RC on this build/board (e.g. UART1 unsupported): the orchestrator
         * keeps running on its programmatic setpoint API, exactly as before. */
        console_print("[ORCH] RC receiver not available (code ");
        console_i32(ret);
        console_print("), using API setpoints\r\n");
        return;
    }

    g_orch.rc_ok = true;
    console_print("[ORCH] RC receiver ready: FlySky iBUS on UART");
    console_u32((uint32_t)ORCH_RC_UART);
    console_print("\r\n");
}

static void rc_service(uint32_t now)
{
    if (!g_orch.rc_ok)
        return;

    (void)now;   /* ibus_update() timestamps frames from hal_time_ms() */

    if (ibus_update() < 0)
    {
        /* Bus error: treat as a dropped link, fail safe below. */
    }

    uint32_t now_ms = (uint32_t)hal_time_ms();
    bool link = ibus_link_ok(now_ms);

    if (link)
    {
        fix16_t roll  = rc_axis(ibus_read_channel(IBUS_CH_ROLL),
                                ORCH_SETPOINT_LIMIT_DEG, ORCH_RC_ROLL_INVERT);
        fix16_t pitch = rc_axis(ibus_read_channel(IBUS_CH_PITCH),
                                ORCH_SETPOINT_LIMIT_DEG, ORCH_RC_PITCH_INVERT);
        fix16_t yaw   = rc_axis(ibus_read_channel(IBUS_CH_YAW),
                                ORCH_YAW_RATE_LIMIT_DPS, ORCH_RC_YAW_INVERT);

        /* Throttle first: orchestrator_request_arm() refuses arming unless the
         * throttle is already zero, so the stick state drives the arm gate. */
        orchestrator_set_throttle(rc_norm_throttle(
                                      ibus_read_channel(IBUS_CH_THROTTLE)));
        orchestrator_set_attitude_setpoint(roll, pitch, yaw);

        /* Arm only on an OFF -> ON flip of the switch.  A switch that is
         * already ON (left on, refused because throttle was up, or ON when
         * the link came back) must be flipped off and on again: the drone
         * never arms by itself when the throttle happens to reach zero. */
        bool sw = ibus_read_channel(IBUS_CH_AUX1) > ORCH_RC_ARM_THRESHOLD_US;

        if (!sw)
            orchestrator_request_arm(false);
        else if (!g_orch.rc_arm_switch_prev || g_orch.state == ORCH_STATE_ARMED)
            orchestrator_request_arm(true);

        g_orch.rc_arm_switch_prev = sw;
    }
    else if (g_orch.rc_link)
    {
        /* Link just dropped: cut throttle and disarm.  The state machine takes
         * ARMED -> DISARMED on the next tick from the cleared arm request. */
        console_print("[ORCH] RC link lost, disarming\r\n");
        orchestrator_set_throttle(0);
        orchestrator_set_attitude_setpoint(0, 0, 0);
        orchestrator_request_arm(false);
    }

    if (!link)
        g_orch.rc_arm_switch_prev = true;   /* re-arm needs a fresh flip */

    g_orch.rc_link = link;
}

/* ============================================================================
 * TELEMETRY
 * ========================================================================== */

static void telemetry_service(uint32_t now)
{
    if (!time_reached(now, g_orch.last_telemetry_us + ORCH_TELEMETRY_PERIOD_US))
        return;

    g_orch.last_telemetry_us = now;

    if (!g_text_status)
        return;

    console_print("state=");
    console_print(orchestrator_state_name());

    console_print(" imu=");
    console_print(g_orch.imu_ok ? orchestrator_imu_name() : "none");

    if (g_orch.rc_ok)
    {
        console_print(" rc=");
        console_print(g_orch.rc_link ? "ok" : "lost");
    }

    if (g_orch.state == ORCH_STATE_CALIBRATING)
    {
        console_print(" cal=");
        console_u32((uint32_t)g_orch.gyro_cal[0].count);
        console_print("/");
        console_u32(ORCH_CAL_SAMPLES);
        console_print(" attempt=");
        console_i32(g_orch.calibration_attempt);
    }
    else if (g_orch.imu_ok)
    {
        console_print(" roll=");
        console_fix2(g_orch.attitude.roll);
        console_print(" pitch=");
        console_fix2(g_orch.attitude.pitch);

        console_print(" gyro=");
        console_fix2(gyro_cal_apply(&g_orch.gyro_cal[0],
                                   milli_to_fix16(g_orch.imu.gyro_mdps[0])));
        console_print(",");
        console_fix2(gyro_cal_apply(&g_orch.gyro_cal[1],
                                   milli_to_fix16(g_orch.imu.gyro_mdps[1])));
        console_print(",");
        console_fix2(gyro_cal_apply(&g_orch.gyro_cal[2],
                                   milli_to_fix16(g_orch.imu.gyro_mdps[2])));

        console_print(" rate_sp=");
        console_fix2(g_orch.roll_rate_sp);
        console_print(",");
        console_fix2(g_orch.pitch_rate_sp);

        console_print(" thr=");
        console_fix2(g_orch.throttle);

        console_print(" motors=");
        console_motors(g_orch.motor_us);
    }

    console_print(" out=");
    console_motors(g_orch.applied_us);

    if (g_orch.gps_ok)
    {
        gps_data_t gd;
        console_print(" gps=");
        if (gps_get_latest(&gd) && gps_alive((uint32_t)hal_time_ms()))
        {
            console_print(gps_fix_name(gd.fix));
            console_print("/");
            console_u32(gd.num_sv);
            console_print("sv");
        }
        else
        {
            console_print("silent");
        }
    }

    if (g_orch.compass_valid)
    {
        uint32_t hdg = (uint32_t)g_orch.compass.heading_cdeg;
        console_print(" hdg=");
        console_u32(hdg / 100U);
        console_print(".");
        console_u32((hdg % 100U) / 10U);
        console_print(" mag=");
        console_i32(g_orch.compass.mag_mg[0]);
        console_print(",");
        console_i32(g_orch.compass.mag_mg[1]);
        console_print(",");
        console_i32(g_orch.compass.mag_mg[2]);
    }

    if (g_orch.baro_valid)
    {
        console_print(" alt=");
        console_i32(g_orch.baro.altitude_cm);
        console_print("cm p=");
        console_u32(g_orch.baro.pressure_pa);
        console_print("Pa");
    }

    console_print("\r\n");
}

/* ============================================================================
 * PUBLIC API
 * ========================================================================== */

int orchestrator_init(void)
{
    memset(&g_orch, 0, sizeof(g_orch));

    g_orch.state = ORCH_STATE_BOOT;
    g_orch.esc_disarmed = false;

    for (uint32_t motor = 0; motor < MIXER_MOTORS; motor++)
        g_orch.applied_us[motor] = ESC_MIN_US;

    /* Valid 1000 us outputs before any slow initialisation. */
    g_orch.esc_ok = (esc_init() == ESC_OK);

    int board_ret = board_init();

    hal_uart_config_t uart_config =
    {
        .baud_rate = 115200,
        .data_bits = 8,
        .stop_bits = 1,
        .parity = false,
    };

    hal_uart_init(HAL_UART_0, &uart_config);

    console_print("\r\n========================================\r\n");
    console_print("Lattice orchestrator " ORCH_APP_VERSION "\r\n");
    console_print("sensors -> attitude -> PID -> mixer -> ESC\r\n");
    console_print("control=");
    console_u32(ORCH_CONTROL_HZ);
    console_print(" Hz, ESC=");
    console_u32(1000000U / ORCH_ESC_PERIOD_US);
    console_print(" Hz\r\n");

    if (!g_orch.esc_ok)
        console_print("[ORCH] ERROR: ESC init failed\r\n");

    if (board_ret != 0)
    {
        console_print("[ORCH] ERROR: board init failed (code ");
        console_i32(board_ret);
        console_print(")\r\n");
    }

    control_init();

    uint32_t now = hal_time_us();

    g_orch.last_telemetry_us = now;
    g_orch.last_baro_us = now;
    g_orch.last_baro_retry_us = now;
    g_orch.last_imu_retry_us = now;
    g_orch.last_gps_retry_us = now;
    g_orch.last_compass_us = now;
    g_orch.last_compass_retry_us = now;
    g_orch.last_control_us = 0;
    g_orch.last_esc_us = 0;
    g_orch.next_tick_us = now;

    baro_try_init();
    (void)gps_try_init();
    (void)compass_try_init();
    imu_try_init();
    rc_init();

    console_print("[ORCH] ready, motors disarmed at 1000 us\r\n");
    console_print("========================================\r\n");

    return (g_orch.esc_ok && board_ret == 0) ? 0 : -1;
}

void orchestrator_tick(uint32_t now_us)
{
    bool new_sample = false;

    imu_service(now_us, &new_sample);

    /* Refresh setpoints / throttle / arm from the RC link before the state
     * machine and control cascade read them this tick. */
    rc_service(now_us);

    if (g_orch.imu_ok)
    {
        if (g_orch.state == ORCH_STATE_CALIBRATING)
        {
            if (new_sample)
                gyro_calibration_feed();
        }
        else if (g_orch.state == ORCH_STATE_DISARMED ||
                 g_orch.state == ORCH_STATE_ARMED)
        {
            if (g_orch.arm_request && g_orch.state == ORCH_STATE_DISARMED &&
                g_orch.throttle == 0)
                set_state(ORCH_STATE_ARMED);
            else if (!g_orch.arm_request && g_orch.state == ORCH_STATE_ARMED)
                set_state(ORCH_STATE_DISARMED);

            if (new_sample)
            {
                uint32_t dt_us = (g_orch.last_control_us == 0)
                    ? ORCH_CONTROL_PERIOD_US
                    : (now_us - g_orch.last_control_us);

                control_update(dt_us);
                g_orch.last_control_us = now_us;
            }
        }
    }

    esc_service(now_us);
    gps_service(now_us);
    compass_service(now_us);
    baro_service(now_us);
    telemetry_service(now_us);

    g_orch.next_tick_us += ORCH_CONTROL_PERIOD_US;

    /* If a blocking slow task or a UART line made us miss ticks, resync. */
    uint32_t after = hal_time_us();
    if ((int32_t)(after - g_orch.next_tick_us) > (int32_t)ORCH_CONTROL_PERIOD_US)
        g_orch.next_tick_us = after + ORCH_CONTROL_PERIOD_US;
}

void orchestrator_step(void)
{
    uint32_t now;

    /* Fixed-rate pacing.  Signed difference keeps 32-bit wraparound safe. */
    do
    {
        now = hal_time_us();
    } while ((int32_t)(now - g_orch.next_tick_us) < 0);

    orchestrator_tick(now);
}

void orchestrator_get_status(orchestrator_status_t *status)
{
    if (status == NULL)
        return;

    status->state = g_orch.state;
    status->armed = (g_orch.state == ORCH_STATE_ARMED);
    status->imu_ok = g_orch.imu_ok;
    status->baro_ok = g_orch.baro_ok;
    status->rc_ok = g_orch.rc_link;
    status->compass_ok = g_orch.compass_ok;
    status->compass_valid = g_orch.compass_valid;
    status->compass_heading_cdeg = g_orch.compass.heading_cdeg;
    for (uint32_t axis = 0; axis < 3; axis++)
        status->compass_mag_mg[axis] = g_orch.compass.mag_mg[axis];

    status->roll_deg = g_orch.attitude.roll;
    status->pitch_deg = g_orch.attitude.pitch;
    status->roll_rate_sp_dps = g_orch.roll_rate_sp;
    status->pitch_rate_sp_dps = g_orch.pitch_rate_sp;
    status->yaw_rate_sp_dps = g_orch.setpoint_yaw_dps;
    status->throttle = g_orch.throttle;

    for (uint32_t motor = 0; motor < MIXER_MOTORS; motor++)
    {
        status->motor_us[motor] = g_orch.motor_us[motor];
        status->applied_us[motor] = g_orch.applied_us[motor];
    }

    status->imu_name = imu_device_name();
}
