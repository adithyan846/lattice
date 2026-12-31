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
 * The loop runs at ORCH_CONTROL_HZ.  While armed the ESCs are written every
 * 2nd tick (250 Hz, see devices/esc/esc.h FRAME TIMING).  Motors are held at
 * 1000 us until the application explicitly arms them.
 *
 * Everything is integer-only.  No floating point is used at run time.
 *
 *   >>> PROPS OFF UNTIL THE CONTROL SIGNS AND GAINS ARE VERIFIED <<<
 ***********************************************************************************/

#include "orchestrator.h"

#include "angle.h"
#include "attitude.h"
#include "fs_descent.h"
#include "gyro_cal.h"
#include "mixer.h"
#include "pid.h"
#include "events.h"

#include "barometer.h"
#include "bmp280.h"
#include "compass.h"
#include "heading.h"
#include "nav.h"
#include "pos_est.h"
#include "ads1015.h"
#include "battery.h"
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

/* ESC writes every 2nd tick = 4 ms (250 Hz).  The threshold is 1.5 ticks so
 * tick jitter of a few us can never turn "2 ticks" into "3 ticks".  A write
 * restarts the PWM frame, so writes must stay > 2 ms (longest pulse) apart:
 * never write every tick.  (Was 20 ms / 50 Hz: up to 20 ms motor latency.) */
#define ORCH_ESC_WRITE_TICKS        2U
#define ORCH_ESC_PERIOD_US          (ORCH_CONTROL_PERIOD_US * ORCH_ESC_WRITE_TICKS)
#define ORCH_ESC_MIN_GAP_US         (ORCH_CONTROL_PERIOD_US * 3U / 2U)
#define ORCH_TELEMETRY_PERIOD_US    500000U     /* 2 Hz console status        */
#define ORCH_BARO_POLL_PERIOD_US    10000U      /* 100 Hz poll, ~20 Hz samples */
#define ORCH_ALT_BARO_TIMEOUT_US    500000U     /* stale barometer = no hold  */
#define ORCH_BARO_RETRY_US          5000000U
#define ORCH_IMU_RETRY_US           3000000U
#define ORCH_COMPASS_PERIOD_US      50000U      /* 20 Hz magnetometer          */
#define ORCH_COMPASS_RETRY_US       3000000U
#define ORCH_COMPASS_LOST_READS     10U         /* failed reads in a row: 0.5 s */

/* Age of a GPS solution when it arrives.  The simulator's value, not measured. */
#define ORCH_GPS_DELAY_MS           120U

/* Battery warnings: none while the first readings arrive, CRITICAL is repeated. */
#define ORCH_BATT_QUIET_MS          3000U
#define ORCH_BATT_REPEAT_MS         10000U

/* Compass calibration.  1 only with the numbers that tests/heading_bench.c printed
 * for THIS drone, after its axis check said PASS (notes/agents/NOTE_heading.md,
 * section 7).  With 0 the heading is never valid, so nothing navigates by it. */
#ifndef ORCH_COMPASS_CALIBRATED
#define ORCH_COMPASS_CALIBRATED     0
#endif
static const heading_cfg_t ORCH_HEADING_CFG =
{
    .calibrated      = ORCH_COMPASS_CALIBRATED,
    .hard_iron_mg    = { 0, 0, 0 },
    .soft_iron       = { F16(1.0), F16(1.0), F16(1.0) },
    .field_mg        = 410,                     /* Kottayam, WMM2025 */
    .dip_deg         = F16(6.7),
    .declination_deg = F16(-1.57),
    .mag_delay_ms    = HEADING_IST8310_DELAY_MS,
};

#define ORCH_IMU_ERROR_LIMIT        5U
#define ORCH_DT_MIN_US              500U
#define ORCH_DT_MAX_US              20000U      /* clamp after a stall        */

/* ============================================================================
 * GYRO CALIBRATION
 * ========================================================================== */

#define ORCH_CAL_SAMPLES            500
#define ORCH_CAL_ATTEMPTS           3
#define ORCH_CAL_MAX_SPREAD         F16(8.0)    /* deg/s range while still    */

/* ============================================================================
 * ATTITUDE / CONTROL GAINS
 *
 * Starting values for an F450 frame, 2210 920 KV motors, 3S, ~10" props,
 * derived from ArduPilot's default copter gains (designed as a safe first-
 * flight point for frames like this):
 *   ArduPilot ATC_RAT_RLL/PIT  P 0.135  I 0.135  D 0.0036  IMAX 0.5  (rad/s)
 *   ArduPilot ATC_RAT_YAW      P 0.18   I 0.018  D 0     IMAX 0.5
 *   ArduPilot ATC_ANG_*_P      4.5
 * Converted: x pi/180 for deg/s, then x 0.5 because a mixer command of 1 here
 * moves a motor by the full 0..1 range, where ArduPilot's moves it by 0.5.
 * The previous values (rate P 0.006) were ~5x higher - likely to oscillate.
 * They are NOT flight-proven: first hover low/tethered, then tune.
 * ========================================================================== */

/* Gyro weight of the attitude filter, applied every 2 ms control update.
 * Memory = 2 ms / (1 - alpha) = 4 s.  In flight the accelerometer feels thrust,
 * not gravity, so it reads "level" even while the drone is tilted: it may only
 * correct slow gyro drift.  Was 0.98 (0.1 s memory): the estimate forgot a real
 * tilt almost at once and the angle loop kept leaning (SITL, 10 deg held for
 * 3 s: 48 deg true roll, now 14).  NOT yet flown with this value. */
#define ORCH_ATT_ALPHA              F16(0.9995)
#define ORCH_ACC_CUTOFF_HZ          F16(20.0)

#define ORCH_ANGLE_KP               F16(3.0)
#define ORCH_ANGLE_MAX_RATE_DPS     F16(90.0)

/* Rate gains are Q4.28 (PID_GAIN): in Q16.16 Kd 0.00003 was 1 count, i.e.
 * half its value.  These are the boot defaults; the tuner link (app/src/
 * params.c) can change them at run time, in RAM only. */
#define ORCH_RATE_KP                PID_GAIN(0.0012)
#define ORCH_RATE_KI                PID_GAIN(0.0012)
#define ORCH_RATE_KD                PID_GAIN(0.00003)
#define ORCH_RATE_I_LIMIT           F16(0.25)   /* max I-term output */
#define ORCH_RATE_OUT_LIMIT         F16(0.50)
/* D-term low-pass, roll and pitch.  ArduPilot's starting point for 10" props
 * is ATC_RAT_RLL/PIT_FLTD = INS_GYRO_FILTER / 2 = 20 Hz (ardupilot.org/copter/
 * docs/setting-up-for-tuning.html).  Was 40 Hz.  Tunable: RATE_*_DLPF. */
#define ORCH_RATE_D_CUTOFF_HZ       F16(20.0)

/* Gyro low-pass before the attitude estimate and the rate PIDs.  With props
 * on, motor/prop vibration reaches the IMU; sampled at the 500 Hz loop rate
 * it would alias into the control band and make the PIDs (and motors)
 * twitch.  40 Hz is ArduPilot's INS_GYRO_FILTER starting value for 10" props
 * (80 Hz is its 5" value) - bigger props, slower and lower-frequency
 * vibration.  First-order PT1: ~4 ms delay at 40 Hz.  Was 80 Hz.  Revisit
 * with a gyro FFT from a real hover (a notch may then allow raising it).
 * Tunable: GYRO_LPF_HZ.  See notes/wiki/PID Tuning Notes.md. */
#define ORCH_GYRO_LPF_HZ            F16(40.0)

/* Refuse to arm when the frame is tilted more than this: arming on a slope
 * makes the angle loop lean the drone into the take-off. */
#define ORCH_ARM_MAX_TILT_DEG       F16(25.0)

/* Refuse to arm, and to start a level calibration, while the estimated roll or
 * pitch is further than this from the accelerometer angle.  The estimate follows
 * the accelerometer slowly (ORCH_ATT_ALPHA, 4 s), so it can still be wrong for
 * some seconds after the drone was moved or the IMU restarted. */
#define ORCH_ATT_MAX_ERROR_DEG      F16(3.0)

#define ORCH_YAW_KP                 PID_GAIN(0.0016)
#define ORCH_YAW_KI                 PID_GAIN(0.00016)
#define ORCH_YAW_KD                 PID_GAIN(0.0)
#define ORCH_YAW_I_LIMIT            F16(0.25)   /* max I-term output */
#define ORCH_YAW_OUT_LIMIT          F16(0.50)
#define ORCH_YAW_D_CUTOFF_HZ        F16(40.0)  /* yaw D is 0: no effect yet */

#define ORCH_MIXER_IDLE             F16(0.05)   /* 1050 us at zero throttle   */

/* Below this throttle the attitude corrections are not applied and the PID
 * integrators are held at zero: armed with the stick at the bottom, every
 * motor sits at idle.  Without it the controller fights any angle error
 * (uneven ground, untrimmed sticks) at zero throttle - measured props-off:
 * 1800..2000 us on some motors with the throttle stick down. */
#define ORCH_LOW_THROTTLE           F16(0.05)

/* I-term hold until takeoff.  On the ground the frame cannot rotate, so any
 * attitude error (uneven ground, level offset) winds the integrators up and
 * the drone tips over as it lifts off - seen on the bench: pitch I reached
 * 0.20 at 19% throttle.  The I-terms stay at zero until the throttle first
 * reaches this level after arming (or after dropping below
 * ORCH_LOW_THROTTLE, e.g. on landing).  Must stay below hover throttle.
 * Was 0.25.  Tunable: ITERM_TAKEOFF - a value saved on the board wins. */
#define ORCH_ITERM_TAKEOFF_THR      F16(0.50)

/* Level trim: subtracted from the estimated roll/pitch everywhere (angle loop,
 * arm tilt check, telemetry).  Measured by the level calibration below, or
 * set with ACC_TRIM_ROLL / ACC_TRIM_PITCH.  Degrees. */
/* Measured on this airframe 2026-12-17 (level calibration, drone on a level
 * surface): the IMU reads +1.55 deg roll / -0.40 deg pitch when level. */
#define ORCH_ACC_TRIM_ROLL_DEG      F16(1.55)
#define ORCH_ACC_TRIM_PITCH_DEG     F16(-0.40)

/* Altitude hold defaults (barometer only, integer/Q16.16).  Tuned parameters:
 * ALT_POS_P, ALT_VEL_P, ALT_VEL_I, ALT_MAX_VS, ALT_MIN_THR, ALT_MAX_THR. */
#define ORCH_ALT_POS_P              F16(0.30)    /* (cm/s) per cm altitude error */
#define ORCH_ALT_VEL_P              F16(0.0009)  /* throttle per (cm/s) error    */
#define ORCH_ALT_VEL_I              F16(0.0002)  /* throttle per (cm/s)*s        */
#define ORCH_ALT_MAX_VS             F16(100.0)   /* max climb/descent, cm/s      */
#define ORCH_ALT_MIN_THR            F16(0.15)    /* lowest commanded throttle    */
#define ORCH_ALT_MAX_THR            F16(0.85)    /* highest commanded throttle   */

/* Level calibration: average the attitude for 1 s while disarmed.  Refused if
 * the frame moves (gyro) or is tilted more than ORCH_LEVEL_CAL_MAX_TILT_DEG -
 * that is not a level surface.  Started by the tuner app or by the sticks:
 * throttle down + yaw full left + pitch full back for ORCH_LEVEL_STICK_MS. */
/* Events (events.h) */
#define ORCH_SATURATION_EVENT_MS    200U    /* report squeezes this long or longer */
#define ORCH_OVERRUN_TICK_US        1500U   /* of the 2000 us period */
#define ORCH_OVERRUN_LATE_US        1000U

#define ORCH_LEVEL_CAL_SAMPLES      500
#define ORCH_LEVEL_CAL_MAX_RATE_DPS F16(3.0)
#define ORCH_LEVEL_CAL_MAX_TILT_DEG F16(10.0)
#define ORCH_LEVEL_STICK_MS         2000U
#define ORCH_LEVEL_STICK_FRACTION   F16(0.8)    /* of full stick deflection */
#define ORCH_SETPOINT_LIMIT_DEG     F16(30.0)   /* full stick = 30 deg tilt  */
#define ORCH_YAW_RATE_LIMIT_DPS     F16(90.0)   /* full stick = 90 deg/s yaw */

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

#define ORCH_RC_UART                BOARD_RC_UART   /* board/ports.h           */
#define ORCH_RC_DEADBAND_US         8U          /* ignore tiny stick jitter    */
#define ORCH_RC_HANG_HOLD_MS        100U        /* frames older than a hang: ignore */
#define ORCH_RC_ARM_THRESHOLD_US    1500U       /* AUX1 above this = arm        */
#define ORCH_RC_ALT_THRESHOLD_US    1500U       /* AUX2 above this = alt hold   */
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
    uint32_t rc_good_ms;     /* last good frame, kept during a loss   */
    bool rc_lost_no_signal;  /* cause of the latest loss, see below   */
    uint16_t rc_losses;      /* since power-up                        */
    bool gps_ok;         /* receiver found and configured          */
    bool compass_found;  /* magnetometer found at start-up         */
    bool compass_ok;     /* ... and its last read worked           */
    bool compass_valid;  /* at least one sample received           */
    bool compass_bg;     /* read in the background, also armed      */
    bool compass_busy;   /* ... and such a read is running          */
    uint32_t compass_fails; /* failed reads in a row                */
    heading_t heading;   /* nose from true north                    */
    pos_est_t pos;       /* position and speed                      */
    nav_t     nav;
    nav_output_t nav_out;

    ads1015_t adc;                  /* battery voltage, header J10 pin 2 */
    battery_t batt;
    bool     batt_action;           /* parameter BATT_ACTION             */
    battery_state_t batt_told;      /* last state reported ...           */
    bool     batt_told_any;
    bool     batt_told_armed;
    uint32_t batt_told_ms;          /* ... and when                      */
    uint32_t batt_start_ms;

    orchestrator_state_t state;

    /* Scheduling */
    uint32_t next_tick_us;
    uint32_t last_control_us;
    uint32_t last_esc_us;
    uint32_t last_telemetry_us;
    uint32_t last_baro_us;
    uint32_t last_baro_retry_us;
    uint32_t last_alt_sample_us;
    uint32_t last_imu_retry_us;
    uint32_t last_compass_us;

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
    bool rc_hang;               /* a read hung, at rc_hang_ms: see after_hang() */
    uint32_t rc_hang_ms;
    bool rc_alt_switch_prev;    /* AUX2 last tick, to hold on OFF -> ON only */
    bool alt_hold_request;      /* AUX2 edge / programmatic level request */
    bool alt_hold_fault_latched;/* baro abort: wait for request off */

    /* Sensors */
    imu_data_t imu;
    barometer_data_t baro;
    compass_data_t compass;

    /* Control stack */
    attitude_t attitude;
    pt1_t gyro_lpf[3];
    bool gyro_lpf_primed;
    gyro_cal_t gyro_cal[3];
    angle_ctrl_t angle_roll;
    angle_ctrl_t angle_pitch;
    pid_ctrl_t rate_roll;
    pid_ctrl_t rate_pitch;
    pid_ctrl_t rate_yaw;
    mixer_t mixer;

    /* Altitude estimator / hold controller */
    alt_hold_t alt_hold;
    alt_hold_config_t alt_hold_cfg;

    /* Descent after a lost radio link.  The state stays ARMED meanwhile. */
    fs_descent_t fs;
    uint32_t last_fs_us;
    uint32_t last_fs_baro_us;

    /* Tunable settings (defaults from the #defines, changed by the tuner) */
    pid_params_t rate_params[ORCH_AXIS_COUNT];
    fix16_t angle_kp;
    fix16_t angle_max_rate;
    fix16_t gyro_lpf_hz;
    fix16_t iterm_takeoff;      /* throttle that releases the I-term hold */
    fix16_t trim_roll;          /* level trim, degrees */
    fix16_t trim_pitch;

    bool airborne;              /* I-term released since takeoff throttle */

    /* Event bookkeeping */
    uint32_t sat_since_ms;      /* mixer saturated since (0 = not) */
    uint32_t last_overrun_event_ms;
    bool     slow_ran;          /* this tick ran a blocking call that is
                                   allowed only while not armed (barometer,
                                   console status line) */
    bool     baro_fail_reported;
    bool     rc_seen;           /* had a link at least once */

    /* Level calibration */
    bool     level_active;
    int32_t  level_n;
    int64_t  level_sum_roll;
    int64_t  level_sum_pitch;
    orchestrator_level_result_t level_result;
    uint32_t level_seq;         /* +1 every time a calibration ends */
    uint32_t level_stick_since; /* ms the stick command started, 0 = not held */
    bool     level_stick_fired;

    /* Tuning telemetry */
    fix16_t gyro_filt[3];       /* gyro after calibration and LPF, dps */
    uint32_t control_count;     /* control updates since boot */
    uint32_t control_time_us;   /* time of the last control update */
    uint32_t tick_us_max;       /* longest orchestrator_tick() since read */
    uint32_t late_us_max;       /* latest tick start since read */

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

/* Queues the line and returns at once.  With no room in the queue the line is
 * dropped: its event still reaches the log. */
static void console_queue(const char *text)
{
    (void)hal_uart_write_nb(HAL_UART_0, (const uint8_t *)text, (uint32_t)strlen(text));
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
static fix16_t level_roll(void);
static fix16_t level_pitch(void);

typedef enum { ATT_OK = 0, ATT_UNSETTLED, ATT_NOT_1G } att_check_t;
static att_check_t attitude_check(void);

#define ATT_UNSETTLED_TEXT  "roll/pitch estimate not settled (over 3 deg from the accelerometer)" \
                            " - keep still 10 s, then try again"
#define ATT_NOT_1G_TEXT     "accelerometer not near 1 g - keep still; if it stays, check the IMU"

static bool time_reached(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

static fix16_t abs_fix16(fix16_t v)
{
    return v < 0 ? -v : v;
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

/* Order matters: the motors stop first, only then may a print wait for the UART.
 * Going to ARMED nothing may wait at all, so that line is queued. */
static void set_state(orchestrator_state_t state)
{
    if (g_orch.state == state)
        return;

    bool was_armed = (g_orch.state == ORCH_STATE_ARMED);
    bool alt_was_engaged = alt_hold_is_engaged(&g_orch.alt_hold);
    int32_t alt_at_exit = alt_hold_altitude_cm(&g_orch.alt_hold);

    g_orch.state = state;

    bool disarm_failed = false;
    if (state != ORCH_STATE_ARMED)
    {
        /* Any transition out of ARMED cancels the request, so a sensor fault
         * or a disarm cannot be followed by an automatic re-arm or altitude
         * hold on the next takeoff: the switches must be cycled. */
        g_orch.arm_request = false;
        g_orch.alt_hold_request = false;

        /* Continuous output again BEFORE the disarm write. */
        (void)esc_set_hang_guard(false);
        if (g_orch.esc_ok)
        {
            disarm_failed = esc_disarm() != ESC_OK;
            if (!disarm_failed)
            {
                g_orch.esc_disarmed = true;
                set_applied_disarmed();
            }
        }

        /* Also ends a link-loss descent, whatever the reason. */
        if (fs_descent_active(&g_orch.fs))
        {
            fs_descent_stop(&g_orch.fs);
            orchestrator_set_throttle(0);
            orchestrator_set_attitude_setpoint(0, 0, 0);
        }
        alt_hold_disengage(&g_orch.alt_hold);
        g_orch.alt_hold_fault_latched = false;
        if (was_armed && alt_was_engaged)
            events_post(EV_NOTICE, EV_ALTHOLD, 1, alt_at_exit);
    }

    events_post(state == ORCH_STATE_FAILSAFE ? EV_ERROR :
                state == ORCH_STATE_ARMED    ? EV_NOTICE : EV_INFO,
                EV_STATE, (uint16_t)state,
                state == ORCH_STATE_ARMED && g_orch.compass_found && !g_orch.compass_bg ? 1 : 0);

    if (state == ORCH_STATE_ARMED)
    {
        /* Start from a clean controller state; the disarmed loop may have
         * accumulated angle or rate error while the frame was sitting tilted. */
        reset_pids();
        alt_hold_disengage(&g_orch.alt_hold);
        g_orch.airborne = false;            /* I-term held until takeoff */
        fs_descent_forget(&g_orch.fs);      /* learn hover throttle again */
        if (g_orch.level_active)
        {
            g_orch.level_active = false;    /* never calibrate while armed */
            g_orch.level_result = ORCH_LEVEL_ABORTED;
            g_orch.level_seq++;
        }

        g_orch.last_esc_us = 0;
        g_orch.esc_disarmed = false;

        /* Pulses stop by themselves 200 ms after the last write. */
        esc_guard_clear();
        (void)esc_set_hang_guard(true);
        console_queue("[ORCH] state -> ARMED\r\n");
        return;
    }

    if (disarm_failed)
        events_post(EV_ERROR, EV_ESC_FAIL, 1, 0);
    console_print("[ORCH] state -> ");
    console_print(orchestrator_state_name());
    console_print("\r\n");
    if (disarm_failed)
        console_print("[ORCH] ERROR: ESC disarm failed\r\n");
}

static bool alt_hold_baro_fresh(uint32_t now);

static void arm_refused(ev_arm_reason_t reason, const char *why)
{
    g_orch.arm_request = false;
    if (g_orch.arm_refused_reported)
        return;                         /* once per attempt, not every tick */
    g_orch.arm_refused_reported = true;
    events_post(EV_WARNING, EV_ARM_REFUSED, (uint16_t)reason, 0);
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
        arm_refused(EV_ARM_NOT_DISARMED, "not ready (calibrating or failsafe)");
        return;
    }

    if (esc_guard_cut_ms() != 0U && g_orch.rc_arm_switch_prev)
    {
        arm_refused(EV_ARM_OTHER, "motor guard - arm switch off first");
        return;
    }

    if (g_orch.gyro_cal[0].failed || g_orch.gyro_cal[1].failed || g_orch.gyro_cal[2].failed)
    {
        arm_refused(EV_ARM_GYRO_CAL, "gyro calibration failed - keep still and restart");
        return;
    }

    if (g_orch.throttle > 0)
    {
        arm_refused(EV_ARM_THROTTLE_UP, "throttle must be zero");
        return;
    }

    /* Before the tilt check, which relies on the estimate. */
    att_check_t att = attitude_check();
    if (att != ATT_OK)
    {
        if (att == ATT_NOT_1G)
            arm_refused(EV_ARM_NOT_1G, ATT_NOT_1G_TEXT);
        else
            arm_refused(EV_ARM_UNSETTLED, ATT_UNSETTLED_TEXT);
        return;
    }

    fix16_t roll  = level_roll()  < 0 ? -level_roll()  : level_roll();
    fix16_t pitch = level_pitch() < 0 ? -level_pitch() : level_pitch();
    if (roll > ORCH_ARM_MAX_TILT_DEG || pitch > ORCH_ARM_MAX_TILT_DEG)
    {
        arm_refused(EV_ARM_TILTED, "tilted more than 25 deg - put it on level ground");
        return;
    }

    battery_status_t batt;
    battery_get(&g_orch.batt, &batt);
    if (batt.state == BATTERY_CRITICAL)
    {
        arm_refused(EV_ARM_BATTERY, "battery critical - fit a full pack");
        return;
    }

    if (ORCH_ARM_NEEDS_BARO && !alt_hold_baro_fresh(hal_time_us()))
    {
        arm_refused(EV_ARM_NO_BARO, "barometer not working - fix it, then switch OFF and ON");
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

void orchestrator_set_alt_hold(bool hold)
{
    g_orch.alt_hold_request = hold;
    if (!hold)
        g_orch.alt_hold_fault_latched = false;  /* must cycle off to re-arm */
}

bool orchestrator_alt_hold_active(void)
{
    return g_orch.state == ORCH_STATE_ARMED &&
           alt_hold_is_engaged(&g_orch.alt_hold);
}

/* ============================================================================
 * CONTROL STACK
 * ========================================================================== */

static fix16_t nominal_dt(void)
{
    return us_to_fix16(ORCH_CONTROL_PERIOD_US);
}

static void load_default_settings(void)
{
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

    g_orch.rate_params[ORCH_AXIS_ROLL]  = roll_pitch;
    g_orch.rate_params[ORCH_AXIS_PITCH] = roll_pitch;
    g_orch.rate_params[ORCH_AXIS_YAW]   = yaw;
    g_orch.angle_kp       = ORCH_ANGLE_KP;
    g_orch.angle_max_rate = ORCH_ANGLE_MAX_RATE_DPS;
    g_orch.gyro_lpf_hz    = ORCH_GYRO_LPF_HZ;
    g_orch.iterm_takeoff  = ORCH_ITERM_TAKEOFF_THR;
    g_orch.trim_roll      = ORCH_ACC_TRIM_ROLL_DEG;
    g_orch.trim_pitch     = ORCH_ACC_TRIM_PITCH_DEG;

    g_orch.alt_hold_cfg.pos_p   = ORCH_ALT_POS_P;
    g_orch.alt_hold_cfg.vel_p   = ORCH_ALT_VEL_P;
    g_orch.alt_hold_cfg.vel_i   = ORCH_ALT_VEL_I;
    g_orch.alt_hold_cfg.max_vs  = ORCH_ALT_MAX_VS;
    g_orch.alt_hold_cfg.min_thr = ORCH_ALT_MIN_THR;
    g_orch.alt_hold_cfg.max_thr = ORCH_ALT_MAX_THR;

    battery_config_t batt;
    battery_default_config(&batt);
    (void)battery_init(&g_orch.batt, &batt);
    g_orch.batt_action = false;
}

/* Attitude with the level trim applied: what "level" means to the pilot. */
static fix16_t level_roll(void)
{
    return fix16_sub(g_orch.attitude.roll, g_orch.trim_roll);
}

static fix16_t level_pitch(void)
{
    return fix16_sub(g_orch.attitude.pitch, g_orch.trim_pitch);
}

/* Can the attitude estimate be trusted?  Compares it (without level trim) with
 * the angle of the filtered accelerometer, same formulas as attitude_update().
 * "Near 1 g" is that filter's own window, 0.9 to 1.1 g. */
static att_check_t attitude_check(void)
{
    const attitude_t *a = &g_orch.attitude;

    if (!a->acc_lpf_primed)
        return ATT_UNSETTLED;               /* no control update yet */
    if (!a->acc_used)
        return ATT_NOT_1G;

    fix16_t ax = a->acc_lpf[0].state;
    fix16_t ay = a->acc_lpf[1].state;
    fix16_t az = a->acc_lpf[2].state;
    fix16_t yz = fix16_sqrt(fix16_add(fix16_mul(ay, ay), fix16_mul(az, az)));
    fix16_t roll_acc  = fix16_atan2(fix16_sub(0, ay), fix16_sub(0, az));
    fix16_t pitch_acc = fix16_atan2(ax, yz);

    if (abs_fix16(fix16_sub(a->roll,  roll_acc))  > ORCH_ATT_MAX_ERROR_DEG ||
        abs_fix16(fix16_sub(a->pitch, pitch_acc)) > ORCH_ATT_MAX_ERROR_DEG)
        return ATT_UNSETTLED;
    return ATT_OK;
}

static pid_ctrl_t *rate_pid(orch_axis_t axis)
{
    switch (axis)
    {
    case ORCH_AXIS_ROLL:  return &g_orch.rate_roll;
    case ORCH_AXIS_PITCH: return &g_orch.rate_pitch;
    default:              return &g_orch.rate_yaw;
    }
}

/* Clean controller state with the CURRENT settings (tuned values survive a
 * re-arm or an IMU re-calibration). */
static void reset_pids(void)
{
    fix16_t dt = nominal_dt();

    for (uint32_t axis = 0; axis < ORCH_AXIS_COUNT; axis++)
        pid_init(rate_pid((orch_axis_t)axis), &g_orch.rate_params[axis], dt);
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
               g_orch.angle_kp,
               g_orch.angle_max_rate);

    angle_init(&g_orch.angle_pitch,
               g_orch.angle_kp,
               g_orch.angle_max_rate);

    mixer_init_quadx(&g_orch.mixer, ORCH_MIXER_IDLE);

    for (uint32_t axis = 0; axis < 3; axis++)
        pt1_init(&g_orch.gyro_lpf[axis], g_orch.gyro_lpf_hz, dt);
    g_orch.gyro_lpf_primed = false;

    alt_hold_init(&g_orch.alt_hold, &g_orch.alt_hold_cfg);
    (void)heading_init(&g_orch.heading, &ORCH_HEADING_CFG);
    pos_est_init(&g_orch.pos, ORCH_GPS_DELAY_MS);
    nav_config_t nav_cfg;
    nav_default_config(&nav_cfg);
    nav_init(&g_orch.nav, &nav_cfg);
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
    events_post(failed ? EV_WARNING : EV_INFO, EV_GYRO_CAL, failed ? 1U : 0U, 0);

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

/* ============================================================================
 * LEVEL CALIBRATION
 * ========================================================================== */

static void level_cal_finish(orchestrator_level_result_t result)
{
    g_orch.level_active = false;
    g_orch.level_result = result;
    g_orch.level_seq++;

    switch (result)
    {
    case ORCH_LEVEL_OK:
        g_orch.trim_roll  = (fix16_t)(g_orch.level_sum_roll  / g_orch.level_n);
        g_orch.trim_pitch = (fix16_t)(g_orch.level_sum_pitch / g_orch.level_n);
        console_print("[ORCH] level calibration done: trim roll ");
        console_fix2(g_orch.trim_roll);
        console_print(" pitch ");
        console_fix2(g_orch.trim_pitch);
        console_print(" deg (RAM only: save it in the tuner profile)\r\n");
        break;
    case ORCH_LEVEL_MOVED:
        console_print("[ORCH] level calibration failed: the drone moved\r\n");
        break;
    case ORCH_LEVEL_TILTED:
        console_print("[ORCH] level calibration failed: tilted more than 10 deg\r\n");
        break;
    default:
        console_print("[ORCH] level calibration stopped\r\n");
        break;
    }
}

/* One control update while calibrating: raw (untrimmed) attitude. */
static void level_cal_feed(void)
{
    if (g_orch.state != ORCH_STATE_DISARMED)
    {
        level_cal_finish(ORCH_LEVEL_ABORTED);
        return;
    }

    for (uint32_t axis = 0; axis < 3; axis++)
    {
        if (abs_fix16(g_orch.gyro_filt[axis]) > ORCH_LEVEL_CAL_MAX_RATE_DPS)
        {
            level_cal_finish(ORCH_LEVEL_MOVED);
            return;
        }
    }

    if (abs_fix16(g_orch.attitude.roll)  > ORCH_LEVEL_CAL_MAX_TILT_DEG ||
        abs_fix16(g_orch.attitude.pitch) > ORCH_LEVEL_CAL_MAX_TILT_DEG)
    {
        level_cal_finish(ORCH_LEVEL_TILTED);
        return;
    }

    g_orch.level_sum_roll  += g_orch.attitude.roll;
    g_orch.level_sum_pitch += g_orch.attitude.pitch;
    if (++g_orch.level_n >= ORCH_LEVEL_CAL_SAMPLES)
        level_cal_finish(ORCH_LEVEL_OK);
}

/* Stick command (disarmed, arm switch off): throttle down + yaw full left +
 * pitch full back, held ORCH_LEVEL_STICK_MS.  Fires once per hold. */
static void level_stick_check(bool arm_switch, uint32_t now_ms)
{
    fix16_t pitch_back = fix16_mul(ORCH_SETPOINT_LIMIT_DEG, ORCH_LEVEL_STICK_FRACTION);
    fix16_t yaw_left   = fix16_sub(0, fix16_mul(ORCH_YAW_RATE_LIMIT_DPS, ORCH_LEVEL_STICK_FRACTION));

    bool held = !arm_switch &&
                g_orch.state == ORCH_STATE_DISARMED &&
                g_orch.throttle == 0 &&
                g_orch.setpoint_pitch_deg >= pitch_back &&     /* nose up  */
                g_orch.setpoint_yaw_dps   <= yaw_left;         /* nose left */

    if (!held)
    {
        g_orch.level_stick_since = 0;
        g_orch.level_stick_fired = false;
        return;
    }

    if (g_orch.level_stick_since == 0)
        g_orch.level_stick_since = now_ms | 1U;     /* 0 means "not held" */

    if (!g_orch.level_stick_fired &&
        (uint32_t)(now_ms - g_orch.level_stick_since) >= ORCH_LEVEL_STICK_MS)
    {
        g_orch.level_stick_fired = true;
        console_print("[ORCH] level calibration from sticks: release them, keep still\r\n");
        (void)orchestrator_level_cal_start();
    }
}

static void control_update(uint32_t dt_us)
{
    uint32_t real_dt_us = dt_us;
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

    /* Start the filters from the first reading, not from zero. */
    if (!g_orch.gyro_lpf_primed)
    {
        g_orch.gyro_lpf[0].state = gx;
        g_orch.gyro_lpf[1].state = gy;
        g_orch.gyro_lpf[2].state = gz;
        g_orch.gyro_lpf_primed = true;
    }
    gx = pt1_apply(&g_orch.gyro_lpf[0], gx);
    gy = pt1_apply(&g_orch.gyro_lpf[1], gy);
    gz = pt1_apply(&g_orch.gyro_lpf[2], gz);

    g_orch.gyro_filt[0] = gx;
    g_orch.gyro_filt[1] = gy;
    g_orch.gyro_filt[2] = gz;

    fix16_t ax = milli_to_fix16(g_orch.imu.accel_mg[0]);
    fix16_t ay = milli_to_fix16(g_orch.imu.accel_mg[1]);
    fix16_t az = milli_to_fix16(g_orch.imu.accel_mg[2]);

    attitude_update(&g_orch.attitude, gx, gy, gz, ax, ay, az, dt);

    heading_input_t hin =
    {
        .gyro_dps  = { gx, gy, gz },
        .roll_deg  = g_orch.attitude.roll,      /* not level_roll() */
        .pitch_deg = g_orch.attitude.pitch,
        .att_valid = g_orch.attitude.initialised != 0,
        .on_ground = g_orch.state != ORCH_STATE_ARMED,
    };
    uint32_t est_ms = (uint32_t)hal_time_ms();
    heading_update(&g_orch.heading, &hin, real_dt_us, est_ms);

    heading_output_t head;
    heading_get(&g_orch.heading, est_ms, &head);
    pos_est_input_t pin =
    {
        .accel_mg = { g_orch.imu.accel_mg[0], g_orch.imu.accel_mg[1], g_orch.imu.accel_mg[2] },
        .roll_deg = hin.roll_deg,
        .pitch_deg = hin.pitch_deg,
        .att_valid = hin.att_valid,
        .att_ms = est_ms,
        .heading_deg = head.heading_deg,
        .heading_valid = head.valid,
        .heading_ms = est_ms,
    };
    pos_est_predict(&g_orch.pos, &pin, real_dt_us, est_ms);

    g_orch.roll_rate_sp =
        angle_update(&g_orch.angle_roll,
                     g_orch.setpoint_roll_deg,
                     level_roll());

    g_orch.pitch_rate_sp =
        angle_update(&g_orch.angle_pitch,
                     g_orch.setpoint_pitch_deg,
                     level_pitch());

    fix16_t roll_cmd =
        pid_update(&g_orch.rate_roll, g_orch.roll_rate_sp, gx, dt);

    fix16_t pitch_cmd =
        pid_update(&g_orch.rate_pitch, g_orch.pitch_rate_sp, gy, dt);

    fix16_t yaw_cmd =
        pid_update(&g_orch.rate_yaw, g_orch.setpoint_yaw_dps, gz, dt);

    fix16_t pilot_throttle =
        (g_orch.state == ORCH_STATE_ARMED) ? g_orch.throttle : 0;
    bool alt_hold_active =
        (g_orch.state == ORCH_STATE_ARMED) &&
        alt_hold_is_engaged(&g_orch.alt_hold);
    fix16_t throttle = pilot_throttle;

    if (alt_hold_active)
    {
        throttle = alt_hold_update(&g_orch.alt_hold, pilot_throttle, dt);
        /* The controller may command low throttle while the pilot stick is at
         * the bottom; keep the flight state airborne so attitude control and
         * the I-terms stay active until the hold is disengaged. */
        g_orch.airborne = true;
    }
    else
    {
        /* Not armed, or armed with the pilot throttle at the bottom: motors
         * at idle, no corrections, and no integral build-up on the ground.
         * I-term hold: released at takeoff throttle, held again at the bottom. */
        bool was_airborne = g_orch.airborne;
        if (pilot_throttle < ORCH_LOW_THROTTLE)
            g_orch.airborne = false;
        else if (pilot_throttle >= g_orch.iterm_takeoff)
            g_orch.airborne = true;

        if (g_orch.state == ORCH_STATE_ARMED && g_orch.airborne != was_airborne)
        {
            if (g_orch.airborne)
                events_post(EV_INFO, EV_TAKEOFF, 0,
                            (int32_t)(((int64_t)pilot_throttle * 1000) >> 16));
            else
                events_post(EV_INFO, EV_LANDED, 0, 0);
        }
    }

    if (!g_orch.airborne)
    {
        g_orch.rate_roll.integral  = 0;
        g_orch.rate_pitch.integral = 0;
        g_orch.rate_yaw.integral   = 0;
    }

    if (throttle < ORCH_LOW_THROTTLE)
    {
        roll_cmd  = 0;
        pitch_cmd = 0;
        yaw_cmd   = 0;
        g_orch.rate_roll.integral  = 0;
        g_orch.rate_pitch.integral = 0;
        g_orch.rate_yaw.integral   = 0;
    }

    int squeezed = mixer_update(&g_orch.mixer, throttle,
                                roll_cmd, pitch_cmd, yaw_cmd,
                                g_orch.motor_out);

    /* Motor saturation in flight: the mixer had to shrink the corrections
     * or shift the throttle.  One event per episode of 200 ms or more. */
    uint32_t now_ms = (uint32_t)hal_time_ms();
    bool saturated = squeezed && g_orch.state == ORCH_STATE_ARMED && g_orch.airborne;
    if (saturated && g_orch.sat_since_ms == 0U)
        g_orch.sat_since_ms = now_ms | 1U;
    else if (!saturated && g_orch.sat_since_ms != 0U)
    {
        uint32_t ms = now_ms - g_orch.sat_since_ms;
        if (ms >= ORCH_SATURATION_EVENT_MS)
            events_post(EV_WARNING, EV_MOTOR_SATURATION, 0, (int32_t)ms);
        g_orch.sat_since_ms = 0;
    }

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

    if (g_orch.state == ORCH_STATE_FAILSAFE)
        events_post(EV_NOTICE, EV_IMU_RECOVERED, 0, 0);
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
        if (!g_orch.baro_fail_reported)
        {
            g_orch.baro_fail_reported = true;   /* retried every 5 s: report once */
            events_post(EV_WARNING, EV_BARO_FAIL, 0, ret);
        }
        console_print("[ORCH] barometer init failed (code ");
        console_i32(ret);
        console_print(", chip ID 0x");
        console_hex8(bmp280_last_chip_id());
        console_print(")\r\n");
        return false;
    }

    ret = barometer_start_continuous();
    if (ret != 0)
    {
        g_orch.baro_ok = false;
        if (!g_orch.baro_fail_reported)
        {
            g_orch.baro_fail_reported = true;
            events_post(EV_WARNING, EV_BARO_FAIL, 0, ret);
        }
        console_print("[ORCH] barometer continuous start failed (code ");
        console_i32(ret);
        console_print(")\r\n");
        return false;
    }

    g_orch.baro_ok = true;
    g_orch.baro_valid = false;
    g_orch.baro_fail_reported = false;
    g_orch.last_alt_sample_us = 0;
    alt_hold_estimator_reset(&g_orch.alt_hold);

    console_print("[ORCH] barometer ready: BMP280\r\n");
    return true;
}

static void imu_lost(void)
{
    events_post(EV_CRITICAL, EV_IMU_FAILSAFE, 0, 0);

    g_orch.imu_ok = false;
    g_orch.imu_error_count = 0;
    g_orch.last_imu_retry_us = hal_time_us();

    set_state(ORCH_STATE_FAILSAFE);         /* motors stop here, before any print */
    console_print("[ORCH] ERROR: IMU lost, entering failsafe\r\n");
}

/* After a hang the arm switch must go off and on again.  The receiver bytes still
 * waiting are from before or during it, so for 100 ms OFF does not count. */
static void after_hang(void)
{
    g_orch.arm_request = false;
    g_orch.rc_arm_switch_prev = true;
    g_orch.rc_hang = true;
    g_orch.rc_hang_ms = (uint32_t)hal_time_ms();
}

/* The hang guard has cut the motors: disarm.  esc.c keeps them off until the
 * pilot arms again. */
static void motor_guard_check(void)
{
    if (g_orch.state != ORCH_STATE_ARMED || esc_guard_cut_ms() == 0U)
        return;

    after_hang();
    set_state(ORCH_STATE_DISARMED);         /* motors off, before event and print */
    events_post(EV_CRITICAL, EV_MOTOR_GUARD, 0, (int32_t)esc_guard_cut_ms());
    console_print("[ORCH] MOTOR GUARD: loop hung, motors cut and locked\r\n");
}

static void imu_service(uint32_t now, bool *new_sample)
{
    *new_sample = false;

    if (g_orch.imu_ok)
    {
        uint32_t start = hal_time_us();
        int ret = imu_update();

        /* First thing after the read that can hang, whatever it returned.
         * Disarmed there is nothing to cut, but a switch flip made during a
         * hang must not arm. */
        motor_guard_check();
        if ((uint32_t)(hal_time_us() - start) >= ESC_GUARD_CUT_US)
            after_hang();

        if (ret < 0)
        {
            if (++g_orch.imu_error_count == 1U)
                events_post(EV_WARNING, EV_IMU_ERROR, 1, ret);   /* first of a run */
            if (g_orch.imu_error_count >= ORCH_IMU_ERROR_LIMIT)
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

static bool alt_hold_baro_fresh(uint32_t now)
{
    if (!g_orch.baro_ok || !g_orch.baro_valid ||
        g_orch.last_alt_sample_us == 0U)
        return false;

    return !time_reached(now, g_orch.last_alt_sample_us + ORCH_ALT_BARO_TIMEOUT_US);
}

static void baro_service(uint32_t now)
{
    if (!g_orch.baro_ok)
    {
        /* Initialisation (chip reset/calibration) blocks; never run it while
         * armed, so the 500 Hz loop and 250 Hz ESC writes stay on time. */
        if (g_orch.state == ORCH_STATE_ARMED)
            return;

        if (!time_reached(now, g_orch.last_baro_retry_us + ORCH_BARO_RETRY_US))
            return;

        g_orch.last_baro_retry_us = now;
        g_orch.slow_ran = true;

        if (baro_try_init())
            g_orch.last_baro_us = now;

        return;
    }

    if (!time_reached(now, g_orch.last_baro_us + ORCH_BARO_POLL_PERIOD_US))
        return;

    g_orch.last_baro_us = now;

    /* Non-blocking continuous-mode poll: returns 0 with a fresh sample,
     * BMP280_NO_DATA between conversions, or a negative error. */
    int ret = barometer_poll();

    if (ret > 0)
        return;                             /* no new sample yet */

    if (ret < 0)
    {
        if (g_orch.state == ORCH_STATE_ARMED)
            console_queue("[ORCH] barometer read failed\r\n");   /* never wait here */
        else
        {
            console_print("[ORCH] barometer read failed (code ");
            console_i32(ret);
            console_print(")\r\n");
        }

        g_orch.baro_ok = false;
        g_orch.last_baro_retry_us = now;
        if (!g_orch.baro_fail_reported)
        {
            g_orch.baro_fail_reported = true;
            events_post(EV_WARNING, EV_BARO_FAIL, 0, ret);
        }
        return;
    }

    if (barometer_get_latest(&g_orch.baro) && g_orch.baro.valid)
    {
        bool had_sample = g_orch.baro_valid &&
                          g_orch.last_alt_sample_us != 0U;
        uint32_t dt_us = 0;
        if (had_sample)
            dt_us = now - g_orch.last_alt_sample_us;

        g_orch.baro_valid = true;
        g_orch.last_alt_sample_us = now ? now : 1U;

        alt_hold_estimator_update(&g_orch.alt_hold,
                                  g_orch.baro.altitude_cm,
                                  us_to_fix16(dt_us));
    }
}

/* Engage / disengage / fault handling for altitude hold.  Runs after the
 * state machine and before control_update() so a fresh sample and a new
 * engage state apply on the same tick. */
static void alt_hold_service(uint32_t now)
{
    if (g_orch.state != ORCH_STATE_ARMED || !g_orch.alt_hold_request)
        g_orch.alt_hold_fault_latched = false;

    if (g_orch.state != ORCH_STATE_ARMED)
    {
        if (alt_hold_is_engaged(&g_orch.alt_hold))
        {
            int32_t alt = alt_hold_altitude_cm(&g_orch.alt_hold);
            alt_hold_disengage(&g_orch.alt_hold);
            events_post(EV_NOTICE, EV_ALTHOLD, 1, alt);
        }
        return;
    }

    bool fresh = alt_hold_baro_fresh(now);

    if (alt_hold_is_engaged(&g_orch.alt_hold))
    {
        int32_t alt = alt_hold_altitude_cm(&g_orch.alt_hold);

        if (!g_orch.alt_hold_request)
        {
            alt_hold_disengage(&g_orch.alt_hold);
            console_queue("[ORCH] altitude hold off\r\n");
            events_post(EV_NOTICE, EV_ALTHOLD, 1, alt);
        }
        else if (!fresh)
        {
            alt_hold_disengage(&g_orch.alt_hold);
            g_orch.alt_hold_fault_latched = true;
            console_queue("[ORCH] WARNING: altitude hold aborted: barometer stale or failed\r\n");
            events_post(EV_WARNING, EV_ALTHOLD, 2, alt);
        }
        return;
    }

    if (g_orch.alt_hold_request &&
        !fs_descent_active(&g_orch.fs) &&
        !g_orch.alt_hold_fault_latched &&
        g_orch.airborne &&
        fresh &&
        alt_hold_has_altitude(&g_orch.alt_hold) &&
        alt_hold_engage(&g_orch.alt_hold, g_orch.throttle))
    {
        int32_t alt = alt_hold_altitude_cm(&g_orch.alt_hold);
        console_queue("[ORCH] altitude hold engaged\r\n");
        events_post(EV_NOTICE, EV_ALTHOLD, 0, alt);
    }
}

/* ============================================================================
 * LINK-LOSS DESCENT (control/fs_descent.c decides, this connects it)
 *
 * No console text in here: hal_uart_write() blocks, and one line takes longer
 * than a 2 ms tick.  Events carry the same information.
 * ========================================================================== */

static void fs_event(ev_severity_t severity, ev_fs_descent_t what)
{
    events_post(severity, EV_FS_DESCENT, (uint16_t)what,
                alt_hold_altitude_cm(&g_orch.alt_hold));
}

/* The throttle the motors are getting now, whoever commands it. */
static fix16_t throttle_in_use(void)
{
    return alt_hold_is_engaged(&g_orch.alt_hold)
        ? alt_hold_output_throttle(&g_orch.alt_hold) : g_orch.throttle;
}

static void fs_start(uint32_t now)
{
    bool fresh = alt_hold_baro_fresh(now);
    fix16_t throttle = throttle_in_use();

    if (alt_hold_is_engaged(&g_orch.alt_hold))
    {
        events_post(EV_NOTICE, EV_ALTHOLD, 1, alt_hold_altitude_cm(&g_orch.alt_hold));
        alt_hold_disengage(&g_orch.alt_hold);
    }
    orchestrator_set_alt_hold(false);

    fs_descent_start(&g_orch.fs, (uint32_t)hal_time_ms(), throttle,
                     alt_hold_vertical_speed_cm_s(&g_orch.alt_hold), fresh);
    orchestrator_set_throttle(throttle);
    g_orch.last_fs_us = now;
    fs_event(EV_WARNING, fresh ? EV_FS_START_BARO : EV_FS_START_BLIND);
}

/* Every tick, before control_update(). */
static void fs_service(uint32_t now)
{
    uint32_t dt_us = now - g_orch.last_fs_us;
    g_orch.last_fs_us = now;
    if (g_orch.state != ORCH_STATE_ARMED && g_orch.state != ORCH_STATE_DISARMED)
        return;
    if (dt_us > ORCH_DT_MAX_US)
        dt_us = ORCH_DT_MAX_US;

    fs_descent_input_t in =
    {
        .now_ms = (uint32_t)hal_time_ms(),
        .dt_s = us_to_fix16(dt_us),
        .baro_fresh = alt_hold_baro_fresh(now),
        .baro_new = g_orch.last_alt_sample_us != g_orch.last_fs_baro_us,
        .vs_cm_s = alt_hold_vertical_speed_cm_s(&g_orch.alt_hold),
        .vel_p = g_orch.alt_hold_cfg.vel_p,
        .vel_i = g_orch.alt_hold_cfg.vel_i,
        .roll_deg = level_roll(),
        .pitch_deg = level_pitch(),
        .accel_is_body = true,
        .throttle = g_orch.state == ORCH_STATE_ARMED ? throttle_in_use() : 0,
        .altitude_cm = alt_hold_altitude_cm(&g_orch.alt_hold),
    };
    g_orch.last_fs_baro_us = g_orch.last_alt_sample_us;
    for (uint32_t axis = 0; axis < 3; axis++)
    {
        in.accel_g[axis] = g_orch.attitude.acc_lpf[axis].state;
        in.gyro_dps[axis] = g_orch.gyro_filt[axis];
    }

    if (!fs_descent_active(&g_orch.fs))
    {
        fs_descent_learn(&g_orch.fs, &in);
        return;
    }

    fs_descent_mode_t mode = g_orch.fs.mode;
    fs_descent_result_t result = fs_descent_update(&g_orch.fs, &in);

    if (mode == FS_DESCENT_BARO && g_orch.fs.mode == FS_DESCENT_BLIND)
        fs_event(EV_WARNING, EV_FS_BARO_STALE);

    if (result == FS_DESCENT_RUNNING)
    {
        orchestrator_set_throttle(fs_descent_throttle(&g_orch.fs));
        return;
    }

    if (result == FS_DESCENT_TOUCHDOWN)
        fs_event(EV_NOTICE, EV_FS_TOUCHDOWN);
    else
        fs_event(EV_CRITICAL, result == FS_DESCENT_TILT ? EV_FS_TILT : EV_FS_TIME_LIMIT);

    /* At once, not through arm_request: with the link back and the switch ON,
     * rc_service() would set the request again before it is looked at. */
    set_state(ORCH_STATE_DISARMED);
}

/* The search for the GPS blocks for ~1.3 s when nothing answers, so it runs once,
 * in the self-test, and never from the flight loop.  A GPS plugged in later is
 * found at the next power-on. */
static void gps_take_over(void)
{
    g_orch.gps_ok = gps_ready();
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
        console_print("[ORCH] GPS not available\r\n");
    }
}

static void gps_service(void)
{
    if (!g_orch.gps_ok)
        return;

    gps_data_t gps;
    uint32_t now_ms = (uint32_t)hal_time_ms();
    (void)gps_update();         /* non-blocking decode */
    if (gps_get_latest(&gps))
        (void)pos_est_gps(&g_orch.pos, &gps, now_ms);   /* a fix seen before is ignored */
}

/* Every tick, armed or not: nav learns home and the hover throttle. */
static void nav_service(void)
{
    uint32_t now_ms = (uint32_t)hal_time_ms();
    heading_output_t head;
    heading_get(&g_orch.heading, now_ms, &head);

    nav_input_t in =
    {
        .now_ms = now_ms,
        .armed = g_orch.state == ORCH_STATE_ARMED,
        .est = &g_orch.pos,
        .heading_deg = head.heading_deg,
        .heading_valid = head.valid,
        .heading_ms = now_ms,               /* it is integrated every tick */
        .altitude_cm = alt_hold_altitude_cm(&g_orch.alt_hold),
        .climb_cm_s = alt_hold_vertical_speed_cm_s(&g_orch.alt_hold),
        .altitude_valid = g_orch.baro_ok && g_orch.baro_valid && g_orch.last_alt_sample_us != 0U,
        .altitude_ms = now_ms - (hal_time_us() - g_orch.last_alt_sample_us) / 1000U,
        .roll_deg = level_roll(),
        .pitch_deg = level_pitch(),
        .throttle = throttle_in_use(),
        .stick_valid = g_orch.rc_link,
        .stick_roll_deg = g_orch.setpoint_roll_deg,
        .stick_pitch_deg = g_orch.setpoint_pitch_deg,
        .stick_throttle = g_orch.throttle,
    };
    for (uint32_t axis = 0; axis < 3; axis++)
    {
        in.accel_g[axis] = g_orch.attitude.acc_lpf[axis].state;
        in.gyro_dps[axis] = g_orch.gyro_filt[axis];
    }
    nav_update(&g_orch.nav, &in, &g_orch.nav_out);
}

static bool compass_try_init(void)
{
    int ret = compass_init();

    g_orch.compass_ok = (ret == COMPASS_OK);
    if (g_orch.compass_ok)
    {
        console_print("[ORCH] compass ready: ");
        console_print(compass_device_name());
        console_print(" on I2C" PORT_TEXT(PORT_COMPASS_I2C) "\r\n");
    }
    else
    {
        console_print("[ORCH] compass not available (code ");
        console_i32(ret);
        console_print(")\r\n");
    }
    g_orch.compass_found = g_orch.compass_ok;
    g_orch.compass_fails = 0;
    g_orch.compass_busy = false;
    /* An MPU6050 on the same bus is read with blocking calls. */
    g_orch.compass_bg = g_orch.compass_ok && compass_can_background() &&
                        !(PORT_IMU_I2C == PORT_COMPASS_I2C &&
                          imu_device_selected() == IMU_DEVICE_MPU6050);
    return g_orch.compass_ok;
}

static void compass_sample(void)
{
    if (!compass_get_latest(&g_orch.compass) || !g_orch.compass.valid)
        return;
    g_orch.compass_valid = true;
    (void)heading_mag(&g_orch.heading, g_orch.compass.mag_mg,
                      g_orch.compass.timestamp_ms, (uint32_t)hal_time_ms());
}

static void compass_lost(void)
{
    if (g_orch.compass_ok)                  /* once, not at every retry */
        console_queue("[ORCH] compass lost: reads fail\r\n");
    g_orch.compass_ok = false;
    g_orch.compass_valid = false;
}

/* Never waits, so it also runs while armed.  One failed read changes nothing;
 * several in a row mean lost, and it goes on trying at the same pace. */
static void compass_service_bg(uint32_t now)
{
    int ret;

    if (g_orch.compass_busy)
        ret = compass_bg_poll();
    else if (time_reached(now, g_orch.last_compass_us + ORCH_COMPASS_PERIOD_US))
    {
        g_orch.last_compass_us += ORCH_COMPASS_PERIOD_US;   /* on time: see mag_delay_ms */
        if (time_reached(now, g_orch.last_compass_us + ORCH_COMPASS_PERIOD_US))
            g_orch.last_compass_us = now;                   /* after a pause */
        ret = compass_bg_start() == COMPASS_OK ? COMPASS_BUSY : COMPASS_ERR_BUS;
    }
    else
        return;

    g_orch.compass_busy = ret == COMPASS_BUSY;
    if (g_orch.compass_busy)
        return;

    if (ret < 0)
    {
        if (g_orch.compass_fails < ORCH_COMPASS_LOST_READS)
            g_orch.compass_fails++;
        if (g_orch.compass_fails >= ORCH_COMPASS_LOST_READS)
            compass_lost();
        return;
    }

    g_orch.compass_fails = 0;
    g_orch.compass_ok = true;
    if (ret == 0)
        compass_sample();
}

/* The search takes long, so compass_init() runs only at start-up: a compass
 * plugged in later is found at the next power-on, like the GPS.  A chip that can
 * not be read in the background is left alone while armed; disarmed,
 * compass_update() waits at most 1.5 ms. */
static void compass_service(uint32_t now)
{
    if (!g_orch.compass_found)
        return;
    if (g_orch.compass_bg)
    {
        compass_service_bg(now);
        return;
    }
    if (g_orch.state == ORCH_STATE_ARMED)
        return;

    if (!time_reached(now, g_orch.last_compass_us + (g_orch.compass_ok
                               ? ORCH_COMPASS_PERIOD_US : ORCH_COMPASS_RETRY_US)))
        return;
    g_orch.last_compass_us = now;

    int ret = compass_update();
    if (ret < 0)
    {
        g_orch.slow_ran = true;             /* a stuck bus: not an overrun */
        compass_lost();
        return;
    }

    g_orch.compass_ok = true;
    if (ret == 0)
        compass_sample();
}

/* Warnings only, as events: nothing here touches the flight. */
static void battery_warn(uint32_t now_ms)
{
    battery_status_t st;
    battery_get(&g_orch.batt, &st);
    bool armed = g_orch.state == ORCH_STATE_ARMED;
    bool arming = armed && !g_orch.batt_told_armed;
    g_orch.batt_told_armed = armed;

    if (!arming && (uint32_t)(now_ms - g_orch.batt_start_ms) < ORCH_BATT_QUIET_MS)
        return;

    bool changed = !g_orch.batt_told_any || st.state != g_orch.batt_told;
    bool again = st.state == BATTERY_CRITICAL &&
                 (uint32_t)(now_ms - g_orch.batt_told_ms) >= ORCH_BATT_REPEAT_MS;
    if (!changed && !again && !(arming && st.state == BATTERY_UNKNOWN))
        return;

    g_orch.batt_told_any = true;
    g_orch.batt_told = st.state;
    g_orch.batt_told_ms = now_ms;
    events_post(st.state == BATTERY_CRITICAL ? EV_CRITICAL :
                st.state == BATTERY_OK ? EV_INFO : EV_WARNING,
                EV_BATTERY, (uint16_t)st.state, st.voltage_valid ? st.voltage_mv : 0);
}

/* The ADC driver takes one small step per tick and never waits. */
static void battery_service(uint32_t now_us)
{
    uint32_t now_ms = (uint32_t)hal_time_ms();
    battery_input_t in = { .armed = g_orch.state == ORCH_STATE_ARMED };

    ads1015_poll(&g_orch.adc, now_us);
    in.volt_new = ads1015_take(&g_orch.adc, 0, &in.volt_pin_mv);
    battery_update(&g_orch.batt, &in, now_ms);
    battery_warn(now_ms);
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
            !time_reached(now, g_orch.last_esc_us + ORCH_ESC_MIN_GAP_US))
        {
            return;
        }

        int ret = esc_write(g_orch.motor_us);
        if (ret == ESC_ERR_GUARD)
        {
            motor_guard_check();
            return;
        }
        if (ret != ESC_OK)
        {
            g_orch.esc_ok = false;
            set_state(ORCH_STATE_FAILSAFE);
            console_print("[ORCH] ERROR: ESC write failed, entering failsafe\r\n");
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
            events_post(EV_ERROR, EV_ESC_FAIL, 1, 0);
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
        /* No RC on this build/board (e.g. UART unsupported): the orchestrator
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

/* Time since the last good frame for EV_RC_LOST / EV_RC_RESTORED.  The sign is
 * the cause: + the receiver went silent, - it reported "no signal". */
static int32_t rc_loss_value(uint32_t now_ms)
{
    int32_t ms = (int32_t)(now_ms - g_orch.rc_good_ms);
    if (ms < 1)
        ms = 1;                             /* 0 means "not measured" */
    return g_orch.rc_lost_no_signal ? -ms : ms;
}

static void rc_service(uint32_t now)
{
    if (!g_orch.rc_ok)
        return;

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

        fix16_t stick = rc_norm_throttle(ibus_read_channel(IBUS_CH_THROTTLE));

        /* Link back during a descent: attitude goes to the pilot at once, the
         * throttle only when the stick meets it, so there is no jump. */
        if (fs_descent_active(&g_orch.fs))
        {
            if (!g_orch.rc_link)
            {
                fs_descent_link_back(&g_orch.fs);
                fs_event(EV_NOTICE, EV_FS_ATTITUDE_BACK);
            }
            if (fs_descent_stick_matches(&g_orch.fs, stick))
            {
                fs_descent_stop(&g_orch.fs);
                fs_event(EV_NOTICE, EV_FS_THROTTLE_BACK);
            }
        }

        /* Throttle first: orchestrator_request_arm() refuses arming unless the
         * throttle is already zero, so the stick state drives the arm gate. */
        if (!fs_descent_active(&g_orch.fs))
            orchestrator_set_throttle(stick);
        orchestrator_set_attitude_setpoint(roll, pitch, yaw);

        /* Arm only on an OFF -> ON flip of the switch.  A switch that is
         * already ON (left on, refused because throttle was up, or ON when
         * the link came back) must be flipped off and on again: the drone
         * never arms by itself when the throttle happens to reach zero. */
        bool sw = ibus_read_channel(IBUS_CH_AUX1) > ORCH_RC_ARM_THRESHOLD_US;
        bool alt_sw = ibus_read_channel(IBUS_CH_AUX2) > ORCH_RC_ALT_THRESHOLD_US;

        level_stick_check(sw, now_ms);

        if (!sw)
        {
            if (fs_descent_active(&g_orch.fs))
                fs_event(EV_NOTICE, EV_FS_SWITCH_OFF);
            orchestrator_request_arm(false);    /* the pilot's kill switch */
        }
        else if (!g_orch.rc_arm_switch_prev || g_orch.state == ORCH_STATE_ARMED)
            orchestrator_request_arm(true);

        if (g_orch.rc_hang && (uint32_t)(now_ms - g_orch.rc_hang_ms) >= ORCH_RC_HANG_HOLD_MS)
            g_orch.rc_hang = false;
        g_orch.rc_arm_switch_prev = sw || g_orch.rc_hang;

        /* Altitude hold also needs a fresh OFF -> ON flip: a switch left on
         * from before arming must not engage the hold on takeoff, and after
         * a barometer fault the pilot cycles it off to clear the latch. */
        if (!alt_sw)
            orchestrator_set_alt_hold(false);
        else if (!g_orch.rc_alt_switch_prev && g_orch.rc_seen)
            orchestrator_set_alt_hold(true);
        g_orch.rc_alt_switch_prev = alt_sw;
    }
    else if (g_orch.rc_link)
    {
        g_orch.rc_lost_no_signal = ibus_no_signal();
        if (g_orch.rc_losses < 0xFFFFU)
            g_orch.rc_losses++;

        /* airborne only means "throttle was above ITERM_TAKEOFF".  A light drone
         * can fly on less, so also ask the sensors. */
        if (g_orch.state == ORCH_STATE_ARMED &&
            (g_orch.airborne || fs_descent_flying(&g_orch.fs)))
        {
            /* Flying: level and descend instead of dropping.  A second loss
             * during a descent continues it with its own time limit. */
            events_post(EV_CRITICAL, EV_RC_LOST, 2U, rc_loss_value(now_ms));
            orchestrator_set_attitude_setpoint(0, 0, 0);
            if (!fs_descent_active(&g_orch.fs))
                fs_start(now);
        }
        else
        {
            /* On the ground: cut throttle and disarm here and now; the print
             * waits for the UART, so it comes after the motors have stopped. */
            events_post(g_orch.state == ORCH_STATE_ARMED ? EV_CRITICAL : EV_WARNING,
                        EV_RC_LOST, g_orch.state == ORCH_STATE_ARMED ? 1U : 0U,
                        rc_loss_value(now_ms));
            orchestrator_set_throttle(0);
            orchestrator_set_attitude_setpoint(0, 0, 0);
            orchestrator_request_arm(false);
            orchestrator_set_alt_hold(false);
            if (g_orch.state == ORCH_STATE_ARMED)
                set_state(ORCH_STATE_DISARMED);
            console_print("[ORCH] RC link lost, disarming\r\n");
        }
    }

    if (!link)
    {
        g_orch.rc_arm_switch_prev = true;   /* re-arm needs a fresh flip */
        g_orch.rc_alt_switch_prev = true;   /* alt hold needs a fresh flip */
    }
    else if (!g_orch.rc_link && g_orch.rc_seen)
        events_post(EV_NOTICE, EV_RC_RESTORED, g_orch.rc_losses, rc_loss_value(now_ms));
    if (link)
    {
        g_orch.rc_seen = true;
        g_orch.rc_good_ms = ibus_last_frame_ms();
    }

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

    /* Never while armed: hal_uart_write() blocks per byte, and a ~180-char
     * line at 115200 baud stalls the control loop for ~15 ms twice a second
     * (a twitch in flight).  The GCS link keeps streaming while armed - it
     * sends a few bytes per loop pass without blocking. */
    if (!g_text_status || g_orch.state == ORCH_STATE_ARMED)
        return;

    g_orch.slow_ran = true;     /* ~13 ms of blocking prints: not an overrun */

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
        console_fix2(level_roll());
        console_print(" pitch=");
        console_fix2(level_pitch());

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

    if (alt_hold_has_altitude(&g_orch.alt_hold))
    {
        console_print(" alt_est=");
        console_i32(alt_hold_altitude_cm(&g_orch.alt_hold));
        console_print("cm vs=");
        console_fix2(alt_hold_vertical_speed_cm_s(&g_orch.alt_hold));
        console_print("cm/s");
    }

    if (g_orch.alt_hold_request || orchestrator_alt_hold_active())
    {
        console_print(" althold=");
        console_print(orchestrator_alt_hold_active() ? "on" : "wait");
        if (orchestrator_alt_hold_active())
        {
            console_print(" target=");
            console_i32(alt_hold_target_cm(&g_orch.alt_hold));
            console_print("cm thr=");
            console_fix2(alt_hold_output_throttle(&g_orch.alt_hold));
        }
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
    load_default_settings();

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
    g_orch.last_alt_sample_us = 0;
    g_orch.last_imu_retry_us = now;
    g_orch.last_compass_us = now;
    g_orch.last_control_us = 0;
    g_orch.last_esc_us = 0;
    g_orch.next_tick_us = now;

    (void)ads1015_init(&g_orch.adc, 0x01, now);
    g_orch.batt_start_ms = (uint32_t)hal_time_ms();
    baro_try_init();
    gps_take_over();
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

    /* Barometer first: continuous poll and estimator update, so altitude hold
     * has a fresh sample before the state machine/controller run this tick. */
    baro_service(now_us);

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

            alt_hold_service(now_us);
            fs_service(now_us);
            nav_service();      /* watches only: nothing uses its answer yet */

            if (new_sample)
            {
                uint32_t dt_us = (g_orch.last_control_us == 0)
                    ? ORCH_CONTROL_PERIOD_US
                    : (now_us - g_orch.last_control_us);

                control_update(dt_us);
                g_orch.last_control_us = now_us;
                g_orch.control_time_us = now_us;
                g_orch.control_count++;

                if (g_orch.level_active)
                    level_cal_feed();
            }
        }
    }

    esc_service(now_us);
    gps_service();
    compass_service(now_us);
    battery_service(now_us);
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

    /* How late this tick starts = time the rest of the main loop (GCS and
     * tuner links) took beyond the tick period. */
    uint32_t late = now - g_orch.next_tick_us;
    if (late > g_orch.late_us_max)
        g_orch.late_us_max = late;

    g_orch.slow_ran = false;
    orchestrator_tick(now);

    uint32_t took = hal_time_us() - now;

    /* Blocking barometer re-initialisation (~15 ms) and the 2 Hz console
     * status line (~13 ms) run only while NOT armed, where a long tick is
     * harmless: leave such ticks out of the loop-time figure and the overrun
     * warning, so they do not fill the event log and a real overrun stays
     * visible.  Continuous barometer polling is non-blocking. */
    bool expected = g_orch.slow_ran && g_orch.state != ORCH_STATE_ARMED;
    if (!expected && took > g_orch.tick_us_max)
        g_orch.tick_us_max = took;

    /* Loop overrun: a tick took too long, or started late because the rest
     * of the main loop did.  At most one event per second. */
    bool running = g_orch.state == ORCH_STATE_DISARMED || g_orch.state == ORCH_STATE_ARMED;
    if (running && !expected && (took > ORCH_OVERRUN_TICK_US || late > ORCH_OVERRUN_LATE_US))
    {
        uint32_t ms = (uint32_t)hal_time_ms();
        if ((uint32_t)(ms - g_orch.last_overrun_event_ms) >= 1000U || g_orch.last_overrun_event_ms == 0U)
        {
            g_orch.last_overrun_event_ms = ms | 1U;
            events_post(EV_WARNING, EV_LOOP_OVERRUN,
                        late > 65535U ? 65535U : (uint16_t)late, (int32_t)took);
        }
    }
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
    battery_get(&g_orch.batt, &status->battery);
    status->compass_ok = g_orch.compass_ok;
    status->compass_off_armed = g_orch.compass_found && !g_orch.compass_bg && g_orch.state == ORCH_STATE_ARMED;
    status->compass_valid = g_orch.compass_valid;
    status->compass_heading_cdeg = g_orch.compass.heading_cdeg;
    for (uint32_t axis = 0; axis < 3; axis++)
        status->compass_mag_mg[axis] = g_orch.compass.mag_mg[axis];

    status->roll_deg = level_roll();
    status->pitch_deg = level_pitch();
    status->roll_rate_sp_dps = g_orch.roll_rate_sp;
    status->pitch_rate_sp_dps = g_orch.pitch_rate_sp;
    status->yaw_rate_sp_dps = g_orch.setpoint_yaw_dps;
    status->throttle = g_orch.throttle;

    status->alt_hold = orchestrator_alt_hold_active();
    status->altitude_cm = alt_hold_altitude_cm(&g_orch.alt_hold);
    status->alt_target_cm = alt_hold_target_cm(&g_orch.alt_hold);
    status->vertical_speed_cm_s = alt_hold_vertical_speed_cm_s(&g_orch.alt_hold);
    status->alt_hold_throttle = alt_hold_output_throttle(&g_orch.alt_hold);

    for (uint32_t motor = 0; motor < MIXER_MOTORS; motor++)
    {
        status->motor_us[motor] = g_orch.motor_us[motor];
        status->applied_us[motor] = g_orch.applied_us[motor];
    }

    status->imu_name = imu_device_name();
}

/* ============================================================================
 * TUNING API (see orchestrator.h)
 * ========================================================================== */

void orchestrator_get_rate_pid(orch_axis_t axis, pid_params_t *params)
{
    if (params != NULL && (uint32_t)axis < ORCH_AXIS_COUNT)
        *params = g_orch.rate_params[axis];
}

void orchestrator_set_rate_pid(orch_axis_t axis, const pid_params_t *params)
{
    if (params == NULL || (uint32_t)axis >= ORCH_AXIS_COUNT)
        return;

    g_orch.rate_params[axis] = *params;
    pid_set_params(rate_pid(axis), params, nominal_dt());
}

fix16_t orchestrator_get_angle_kp(void)       { return g_orch.angle_kp; }
fix16_t orchestrator_get_angle_max_rate(void) { return g_orch.angle_max_rate; }
fix16_t orchestrator_get_gyro_lpf_hz(void)    { return g_orch.gyro_lpf_hz; }

void orchestrator_set_angle(fix16_t kp, fix16_t max_rate_dps)
{
    g_orch.angle_kp = kp;
    g_orch.angle_max_rate = max_rate_dps;
    angle_init(&g_orch.angle_roll, kp, max_rate_dps);
    angle_init(&g_orch.angle_pitch, kp, max_rate_dps);
}

void orchestrator_set_gyro_lpf_hz(fix16_t hz)
{
    g_orch.gyro_lpf_hz = hz;
    for (uint32_t axis = 0; axis < 3; axis++)
        pt1_set_cutoff(&g_orch.gyro_lpf[axis], hz, nominal_dt());
}

void orchestrator_get_alt_hold_config(alt_hold_config_t *config)
{
    if (config != NULL)
        *config = g_orch.alt_hold_cfg;
}

void orchestrator_set_alt_hold_config(const alt_hold_config_t *config)
{
    if (config == NULL)
        return;

    g_orch.alt_hold_cfg = *config;
    alt_hold_set_config(&g_orch.alt_hold, config);
}

void orchestrator_get_tuning(orchestrator_tuning_t *t)
{
    if (t == NULL)
        return;

    const fix16_t sp[3] = { g_orch.roll_rate_sp, g_orch.pitch_rate_sp,
                            g_orch.setpoint_yaw_dps };

    t->count   = g_orch.control_count;
    t->time_us = g_orch.control_time_us;

    for (uint32_t axis = 0; axis < ORCH_AXIS_COUNT; axis++)
    {
        const pid_ctrl_t *pid = rate_pid((orch_axis_t)axis);
        t->rate_sp[axis] = sp[axis];
        t->gyro[axis]    = g_orch.gyro_filt[axis];
        t->p[axis]       = pid->p_term;
        t->i[axis]       = pid->i_term;
        t->d[axis]       = pid->d_term;
        t->out[axis]     = pid->output;
    }

    t->roll_deg  = level_roll();
    t->pitch_deg = level_pitch();
    t->throttle  = (g_orch.state == ORCH_STATE_ARMED) ? g_orch.throttle : 0;

    for (uint32_t motor = 0; motor < MIXER_MOTORS; motor++)
        t->motor_us[motor] = g_orch.applied_us[motor];
}

void orchestrator_take_loop_stats(uint32_t *tick_us_max, uint32_t *late_us_max)
{
    if (tick_us_max != NULL)
        *tick_us_max = g_orch.tick_us_max;
    if (late_us_max != NULL)
        *late_us_max = g_orch.late_us_max;
    g_orch.tick_us_max = 0;
    g_orch.late_us_max = 0;
}

fix16_t orchestrator_get_batt_divider(void) { return g_orch.batt.cfg.divider_ratio; }

void orchestrator_set_batt_divider(fix16_t ratio, bool loading)
{
    battery_config_t cfg = g_orch.batt.cfg;
    if (g_orch.state == ORCH_STATE_ARMED || ratio == cfg.divider_ratio)
        return;
    cfg.divider_ratio = ratio;
    if (battery_set_config(&g_orch.batt, &cfg) && !loading)
        g_orch.batt_action = false;         /* the voltage must be checked again */
}

bool orchestrator_get_batt_action(void) { return g_orch.batt_action; }

void orchestrator_set_batt_action(bool on, bool loading)
{
    battery_status_t st;
    battery_get(&g_orch.batt, &st);
    if (g_orch.state == ORCH_STATE_ARMED || (on && !loading && !st.voltage_valid))
        return;
    g_orch.batt_action = on;
}

fix16_t orchestrator_get_iterm_takeoff(void) { return g_orch.iterm_takeoff; }
void    orchestrator_set_iterm_takeoff(fix16_t throttle) { g_orch.iterm_takeoff = throttle; }

void orchestrator_get_level_trim(fix16_t *roll_deg, fix16_t *pitch_deg)
{
    if (roll_deg != NULL)  *roll_deg  = g_orch.trim_roll;
    if (pitch_deg != NULL) *pitch_deg = g_orch.trim_pitch;
}

void orchestrator_set_level_trim(fix16_t roll_deg, fix16_t pitch_deg)
{
    g_orch.trim_roll  = roll_deg;
    g_orch.trim_pitch = pitch_deg;
}

bool orchestrator_is_airborne(void)
{
    return g_orch.state == ORCH_STATE_ARMED && g_orch.airborne;
}

int orchestrator_level_cal_start(void)
{
    if (g_orch.state != ORCH_STATE_DISARMED)
        return -1;
    if (!g_orch.imu_ok)
        return -2;

    /* The event tells a pilot who used the sticks; the app also gets the ACK. */
    att_check_t att = attitude_check();
    if (att != ATT_OK)
    {
        bool not_1g = att == ATT_NOT_1G;
        events_post(EV_WARNING, EV_LEVEL_CAL,
                    not_1g ? EV_LEVEL_NOT_1G : EV_LEVEL_UNSETTLED, 0);
        console_print("[ORCH] level calibration refused: ");
        console_print(not_1g ? ATT_NOT_1G_TEXT : ATT_UNSETTLED_TEXT);
        console_print("\r\n");
        return not_1g ? -4 : -3;
    }

    g_orch.level_active = true;
    g_orch.level_n = 0;
    g_orch.level_sum_roll = 0;
    g_orch.level_sum_pitch = 0;
    g_orch.level_result = ORCH_LEVEL_RUNNING;
    console_print("[ORCH] level calibration: keep the drone still on a level surface\r\n");
    return 0;
}

bool orchestrator_level_cal_active(void)
{
    return g_orch.level_active;
}

orchestrator_level_result_t orchestrator_level_cal_result(uint32_t *seq)
{
    if (seq != NULL)
        *seq = g_orch.level_seq;
    return g_orch.level_result;
}
