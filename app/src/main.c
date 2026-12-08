/***********************************************************************************
 * FILE ID         : main.c
 * VERSION         : 2.1.0 (HW bring-up test)
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Physical-hardware bring-up test for the modules ported from
 *                   the sitl branch onto main.
 *
 *   This is NOT the flight orchestrator.  It is a standalone superloop test that
 *   exercises each new driver on real THEJAS32 hardware:
 *
 *     * esc        - four ESCs on PWM CH0..CH3 (1000 us disarmed at boot,
 *                    refreshed at 50 Hz / 20 ms, NOT every control tick)
 *     * ibus       - FlySky iBUS RC receiver on UART1
 *     * imu        - auto-detect LSM6DSO (SPI1) / MPU6050 (I2C0), with calibration
 *     * attitude   - complementary filter (FRD body frame)
 *     * angle/pid  - cascade: angle P loop -> rate PIDs
 *     * mixer      - Quad-X mixer -> esc_write()
 *     * hal_uart   - UART0 console (left running from the bootloader)
 *     * hal_gpio   - heartbeat LED
 *     * hal_timer  - loop pacing
 *
 *   Safety: motors are held at 1000 us (disarmed) until an explicit arm request
 *   through the iBUS AUX1 switch with throttle at minimum.  The AUX1 switch must
 *   be seen LOW at least once after boot before arming is allowed.  Link loss or
 *   throttle at minimum immediately disarms.
 *
 *   NOTE: arming is deliberately NOT gated on a healthy IMU yet (left for a
 *   later change).  IMU-fault failsafe is likewise not implemented here.
 *
 *   >>> PROPS OFF UNTIL STICK DIRECTIONS AND GAINS ARE VERIFIED <<<
 ***********************************************************************************/

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "board.h"
#include "hal_gpio.h"
#include "hal_timer.h"
#include "hal_uart.h"

#include "esc.h"
#include "ibus.h"
#include "imu.h"

#include "barometer.h"

#include "attitude.h"
#include "angle.h"
#include "mixer.h"
#include "pid.h"

#include "fix16.h"

/* ============================================================================
 * CONFIGURATION
 * ========================================================================== */

#define APP_VERSION            "2.1.0 (HW bring-up test)"

#define LED_PIN                BOARD_LED_RED_PIN
#define LED_PERIOD_MS          500U

#define CTRL_HZ                250U                 /* 4 ms control tick   */
#define CTRL_PERIOD_US         (1000000U / CTRL_HZ)

/* ESCs expect a 20 ms / 50 Hz frame.  Only push a new frame this often; the
 * PWMC HAL restarts the controller on every write, so writing every 4 ms tick
 * would drive the ESCs at 250 Hz instead of the required 50 Hz. */
#define ESC_WRITE_PERIOD_US    ESC_PWM_PERIOD_US    /* 20000 us            */

#define DT_MIN_US              500U                 /* clamp measured dt   */
#define DT_MAX_US              20000U

/* iBUS wiring (FlySky AETR).  Channel indices are 0-based. */
#define RC_CH_ROLL             IBUS_CH_ROLL         /* 0  CH1 aileron    */
#define RC_CH_PITCH            IBUS_CH_PITCH        /* 1  CH2 elevator   */
#define RC_CH_THROTTLE         IBUS_CH_THROTTLE     /* 2  CH3 throttle   */
#define RC_CH_YAW              IBUS_CH_YAW          /* 3  CH4 rudder     */
#define RC_CH_AUX1             IBUS_CH_AUX1         /* 4  CH5 arm switch */

/* Arm / disarm thresholds (microseconds). */
#define RC_ARM_AUX1_US         1500U                /* AUX1 above = arm  */
#define RC_ARM_THROTTLE_MAX_US 1100U                /* throttle must be  */
                                                    /* at/below this to  */
                                                    /* be allowed to arm */
#define RC_DISARM_THROTTLE_US  1050U                /* throttle at/below */
                                                    /* this = disarm     */

/* Stick -> control ranges.  Edit these to match your frame / transmitter. */
#define ROLL_PITCH_SP_DEG      45.0                 /* full stick = 45 deg */
#define YAW_RATE_SP_DPS        120.0                /* full stick = 120 dps*/

#define ROLL_PITCH_KP          2.0                  /* deg/s per deg error */
#define ROLL_PITCH_MAX_RATE    60.0                 /* deg/s rate limit    */

#define RATE_KP                0.006
#define RATE_KI                0.003
#define RATE_KD                0.0002
#define RATE_I_LIMIT           0.30
#define RATE_OUT_LIMIT         0.50

#define YAW_KP                 0.008
#define YAW_KI                 0.004
#define YAW_KD                 0.0001
#define YAW_I_LIMIT            0.30
#define YAW_OUT_LIMIT          0.50

#define MIXER_IDLE             0.05                 /* 1050 us at zero     */
#define TELEMETRY_PERIOD_MS    500U

/* ============================================================================
 * FIX16 HELPERS (integer-only, no runtime float)
 * ========================================================================== */

static fix16_t s32_to_fix16(int32_t x)
{
    return (fix16_t)((int64_t)x * 65536LL);
}

static fix16_t mdps_to_fix16(int32_t mdps)    /* milli-deg/s -> deg/s */
{
    return (fix16_t)((int64_t)mdps * 65536LL / 1000LL);
}

static fix16_t mg_to_fix16(int32_t mg)        /* milli-g -> g         */
{
    return (fix16_t)((int64_t)mg * 65536LL / 1000LL);
}

/* Microseconds -> seconds in fix16 (no float, avoids large intermediate). */
static fix16_t us_to_dt_fix16(uint32_t us)
{
    return (fix16_t)(((int64_t)us * 65536LL) / 1000000LL);
}

/* Map an iBUS channel (1000..2000 us) to a signed fix16 in [-range, +range],
 * with a deadband around mid-stick. */
static fix16_t rc_to_signed(uint16_t us, fix16_t range)
{
    int32_t d = (int32_t)us - (int32_t)IBUS_US_MID;
    if (d >= -8 && d <= 8) d = 0;   /* deadband around mid-stick, in us */

    /* (d / 500) * range */
    return fix16_mul(fix16_div(s32_to_fix16(d), s32_to_fix16(500)), range);
}

/* Map throttle channel (1000..2000 us) to fix16 in [0, 1]. */
static fix16_t rc_to_throttle(uint16_t us)
{
    int32_t d = (int32_t)us - (int32_t)ESC_MIN_US;
    if (d < 0)   d = 0;
    if (d > 1000) d = 1000;
    return fix16_div(s32_to_fix16(d), s32_to_fix16(1000));
}

/* ============================================================================
 * UART CONSOLE HELPERS (UART0 = console, already running from bootloader)
 * ========================================================================== */

static void uart_print(const char *s)
{
    hal_uart_write(HAL_UART_0, (const uint8_t *)s, strlen(s));
}

static void uart_print_u32(uint32_t v)
{
    char buf[12];
    int i = 0;
    do { buf[i++] = (char)('0' + v % 10); v /= 10; } while (v > 0);
    while (i--) hal_uart_write(HAL_UART_0, (const uint8_t *)&buf[i], 1);
}

static void uart_print_i32(int32_t v)
{
    uint32_t mag;
    if (v < 0) { uart_print("-"); mag = (uint32_t)(-(int64_t)v); }
    else         mag = (uint32_t)v;
    uart_print_u32(mag);
}

static void uart_print_fix16(const char *label, fix16_t v)
{
    int32_t whole = (int32_t)v >> 16;
    uint32_t frac = (uint32_t)(v & 0xFFFF) * 1000U / 65536U;
    if (v < 0 && whole == 0) { uart_print("-"); }
    uart_print(label);
    uart_print_i32(whole);
    uart_print(".");
    if (frac < 100U) uart_print("0");
    if (frac < 10U)  uart_print("0");
    uart_print_u32(frac);
}

/* ============================================================================
 * STATE
 * ========================================================================== */

static bool           g_armed        = false;
static bool           g_imu_ok       = false;
static bool           g_baro_ok      = false;
static bool           g_rc_link_ok   = false;
static bool           g_arm_sw_low   = false;   /* AUX1 seen low since boot */
static imu_device_t   g_imu_device   = IMU_DEVICE_NONE;

static attitude_t     g_att;
static angle_ctrl_t   g_angle_roll;
static angle_ctrl_t   g_angle_pitch;
static pid_ctrl_t     g_pid_roll;
static pid_ctrl_t     g_pid_pitch;
static pid_ctrl_t     g_pid_yaw;
static mixer_t        g_mixer;

/* ============================================================================
 * INIT
 * ========================================================================== */

static void print_banner(void)
{
    uart_print("\r\n========================================\r\n");
    uart_print("Lattice HW bring-up test ");
    uart_print(APP_VERSION);
    uart_print("\r\n");
    uart_print("THEJAS32  |  props MUST be OFF\r\n");
    uart_print("========================================\r\n");
}

static void print_imu_diagnostic(void)
{
    uart_print("IMU: ");
    uart_print(imu_device_name());
    uart_print(" (WHO_AM_I 0x");
    uart_print_u32(imu_last_device_id());
    uart_print(")\r\n");
}

static void pid_params_default(pid_params_t *p, double kp, double ki, double kd,
                               double i_limit, double out_limit)
{
    p->kp = F16(kp);
    p->ki = F16(ki);
    p->kd = F16(kd);
    p->i_limit = F16(i_limit);
    p->out_limit = F16(out_limit);
    p->dterm_cutoff_hz = F16(40.0);
}

static void control_init(void)
{
    /* Attitude complementary filter (FRD). */
    attitude_init(&g_att, F16(0.98), F16(20.0), us_to_dt_fix16(CTRL_PERIOD_US));

    /* Outer angle loops: angle error -> rate setpoint. */
    angle_init(&g_angle_roll,  F16(ROLL_PITCH_KP),  F16(ROLL_PITCH_MAX_RATE));
    angle_init(&g_angle_pitch, F16(ROLL_PITCH_KP),  F16(ROLL_PITCH_MAX_RATE));

    pid_params_t pr;
    pid_params_default(&pr, RATE_KP, RATE_KI, RATE_KD, RATE_I_LIMIT, RATE_OUT_LIMIT);
    pid_init(&g_pid_roll,  &pr, us_to_dt_fix16(CTRL_PERIOD_US));
    pid_init(&g_pid_pitch, &pr, us_to_dt_fix16(CTRL_PERIOD_US));

    pid_params_t py;
    pid_params_default(&py, YAW_KP, YAW_KI, YAW_KD, YAW_I_LIMIT, YAW_OUT_LIMIT);
    pid_init(&g_pid_yaw, &py, us_to_dt_fix16(CTRL_PERIOD_US));

    mixer_init_quadx(&g_mixer, F16(MIXER_IDLE));
}

static void reset_rate_pids(void)
{
    /* Re-initialise to clear integral/derivative state, keeping the gains. */
    pid_params_t pr;
    pid_params_default(&pr, RATE_KP, RATE_KI, RATE_KD, RATE_I_LIMIT, RATE_OUT_LIMIT);
    pid_init(&g_pid_roll,  &pr, us_to_dt_fix16(CTRL_PERIOD_US));
    pid_init(&g_pid_pitch, &pr, us_to_dt_fix16(CTRL_PERIOD_US));

    pid_params_t py;
    pid_params_default(&py, YAW_KP, YAW_KI, YAW_KD, YAW_I_LIMIT, YAW_OUT_LIMIT);
    pid_init(&g_pid_yaw, &py, us_to_dt_fix16(CTRL_PERIOD_US));
}

static int system_init(void)
{
    int ret;

    /* 1. ESCs FIRST: stable 1000 us before anything slow, so they arm. */
    ret = esc_init();
    if (ret != 0) {
        uart_print("ERROR: esc_init() failed\r\n");
        return ret;
    }
    uart_print("ESC: initialised, all motors 1000 us (disarmed)\r\n");

    /* 2. Board GPIO + sensor SPI buses (SPI1 IMU, SPI2 barometer) + I2C0. */
    ret = board_init();
    if (ret != 0) {
        uart_print("ERROR: board_init() failed\r\n");
        return ret;
    }
    uart_print("Board: GPIO + sensor buses up\r\n");

    /* 3. UART0 console (already live from bootloader at 115200 8N1;
     *    hal_uart_init only applies the software config). */
    {
        hal_uart_config_t ucfg = {
            .baud_rate = 115200,
            .data_bits = 8,
            .stop_bits = 1,
            .parity = false,
        };
        hal_uart_init(HAL_UART_0, &ucfg);
    }
    print_banner();

    /* 4. iBUS RC receiver on UART1 (console stays on UART0). */
    ret = ibus_init(HAL_UART_1);
    if (ret != IBUS_OK) {
        uart_print("WARNING: ibus_init() failed, RC link will be down\r\n");
    } else {
        uart_print("iBUS: started on UART1\r\n");
    }

    /* 5. IMU: auto-detect LSM6DSO (SPI) then MPU6050 (I2C). */
    ret = imu_init();
    if (ret != 0) {
        uart_print("ERROR: imu_init() failed, IMU unavailable\r\n");
    } else {
        g_imu_ok = true;
        g_imu_device = imu_device_selected();
        print_imu_diagnostic();

        /* MPU6050 needs a gyro/accel bias calibration with the board flat. */
        if (g_imu_device == IMU_DEVICE_MPU6050) {
            uart_print("MPU6050: calibrating - KEEP BOARD FLAT AND STILL\r\n");
            ret = imu_calibrate();
            if (ret != 0)
                uart_print("WARNING: imu_calibrate() returned error, using zero offsets\r\n");
            else
                uart_print("MPU6050: calibration done\r\n");
        }
    }

    /* 6. Barometer (BMP280) - non-fatal, telemetry only. */
    ret = barometer_init();
    if (ret != 0) {
        uart_print("WARNING: barometer_init() failed, baro telemetry off\r\n");
    } else {
        g_baro_ok = true;
        uart_print("Barometer: up\r\n");
    }

    /* 7. Control law initialisation. */
    control_init();
    uart_print("Control: angle + rate PIDs + Quad-X mixer ready\r\n");

    return 0;
}

/* ============================================================================
 * ARM / DISARM STATE MACHINE
 *
 * (IMU-gated arming is intentionally NOT implemented yet.)
 * ========================================================================== */

static void update_arm_state(uint16_t throttle_us, uint16_t aux1_us, bool link_ok)
{
    if (!link_ok) {
        if (g_armed) {
            uart_print("SAFE: RC link lost, disarming\r\n");
            g_armed = false;
            reset_rate_pids();
            esc_disarm();
        }
        return;
    }

    /* Latch "switch has been seen low" so a switch that powers up high cannot
     * arm the copter until the pilot deliberately cycles it low first. */
    if (aux1_us <= RC_ARM_AUX1_US)
        g_arm_sw_low = true;

    if (!g_armed) {
        /* Arm: switch was seen low, now high, AND throttle at minimum. */
        if (g_arm_sw_low && aux1_us > RC_ARM_AUX1_US &&
            throttle_us <= RC_ARM_THROTTLE_MAX_US) {
            uart_print("ARMED\r\n");
            g_armed = true;
            reset_rate_pids();
        }
    } else {
        /* Disarm: throttle at minimum or AUX1 low. */
        if (throttle_us <= RC_DISARM_THROTTLE_US || aux1_us <= RC_ARM_AUX1_US) {
            uart_print("SAFE: disarmed\r\n");
            g_armed = false;
            reset_rate_pids();
            esc_disarm();
        }
    }
}

/* ============================================================================
 * CONTROL TICK (runs at CTRL_HZ)
 * ========================================================================== */

static void control_tick(uint32_t now_ms)
{
    static fix16_t g_roll_sp     = 0;
    static fix16_t g_pitch_sp    = 0;
    static fix16_t g_yaw_rate_sp = 0;
    static uint32_t g_last_telem = 0;
    static uint32_t g_last_ctrl_us = 0;
    static uint32_t g_next_esc_us  = 0;
    static bool     g_esc_err_warned = false;

    int ret;
    imu_data_t imu;
    uint16_t ch[6];
    bool link_ok;

    uint32_t now_us = hal_time_us();

    /* Measured dt, clamped so a hiccup cannot blow up the filters. */
    uint32_t dt_us = (uint32_t)(now_us - g_last_ctrl_us);
    g_last_ctrl_us = now_us;
    if (dt_us < DT_MIN_US) dt_us = DT_MIN_US;
    if (dt_us > DT_MAX_US) dt_us = DT_MAX_US;
    fix16_t dt = us_to_dt_fix16(dt_us);

    /* --- RC input -------------------------------------------------------- */
    ret = ibus_update();                 /* never blocks (zero timeout) */
    if (ret < 0)
        uart_print("WARNING: ibus_update() error\r\n");

    link_ok = ibus_link_ok(now_ms);
    for (int i = 0; i < 6; i++)
        ch[i] = ibus_read_channel((uint8_t)i);

    g_rc_link_ok = link_ok;

    uint16_t throttle_us = ch[RC_CH_THROTTLE];
    uint16_t aux1_us     = ch[RC_CH_AUX1];

    update_arm_state(throttle_us, aux1_us, link_ok);

    /* --- Sensors ---------------------------------------------------------- */
    fix16_t gx = 0, gy = 0, gz = 0;
    fix16_t ax = 0, ay = 0, az = 0;

    if (g_imu_ok) {
        ret = imu_update();
        if (ret >= 0) {   /* 0 = new data, positive = no new data, <0 = error */
            if (imu_get_latest(&imu) && imu.valid) {
                gx = mdps_to_fix16(imu.gyro_mdps[0]);
                gy = mdps_to_fix16(imu.gyro_mdps[1]);
                gz = mdps_to_fix16(imu.gyro_mdps[2]);
                ax = mg_to_fix16(imu.accel_mg[0]);
                ay = mg_to_fix16(imu.accel_mg[1]);
                az = mg_to_fix16(imu.accel_mg[2]);
            }
        }
    }

    /* attitude_update takes roll/pitch gyro only (gz drives the yaw PID). */
    attitude_update(&g_att, gx, gy, ax, ay, az, dt);

    /* --- Setpoints from sticks ------------------------------------------ */
    g_roll_sp     = rc_to_signed(ch[RC_CH_ROLL],  F16(ROLL_PITCH_SP_DEG));
    g_pitch_sp    = rc_to_signed(ch[RC_CH_PITCH], F16(ROLL_PITCH_SP_DEG));
    g_yaw_rate_sp = rc_to_signed(ch[RC_CH_YAW],   F16(YAW_RATE_SP_DPS));

    /* --- Cascade: angle -> rate ----------------------------------------- */
    fix16_t roll_rate_sp  = angle_update(&g_angle_roll,  g_roll_sp,  g_att.roll);
    fix16_t pitch_rate_sp = angle_update(&g_angle_pitch, g_pitch_sp, g_att.pitch);
    fix16_t yaw_rate_sp   = g_yaw_rate_sp;   /* direct yaw-rate command */

    /* --- Rate PIDs: rate error -> torque command (-1..+1) -------------- */
    fix16_t roll_cmd  = pid_update(&g_pid_roll,  roll_rate_sp,  gx, dt);
    fix16_t pitch_cmd = pid_update(&g_pid_pitch, pitch_rate_sp, gy, dt);
    fix16_t yaw_cmd   = pid_update(&g_pid_yaw,   yaw_rate_sp,   gz, dt);

    /* --- Mixer + ESC output (50 Hz, not every control tick) ------------- */
    fix16_t throttle = g_armed ? rc_to_throttle(throttle_us) : 0;
    fix16_t out[MIXER_MOTORS];

    mixer_update(&g_mixer, throttle, roll_cmd, pitch_cmd, yaw_cmd, out);

    uint16_t motor_us[ESC_MOTOR_COUNT];
    for (int i = 0; i < MIXER_MOTORS; i++) {
        int32_t us = mixer_to_us(out[i]);
        if (us < (int32_t)ESC_MIN_US) us = (int32_t)ESC_MIN_US;
        if (us > (int32_t)ESC_MAX_US) us = (int32_t)ESC_MAX_US;
        motor_us[i] = (uint16_t)us;
    }

    if ((uint32_t)(now_us - g_next_esc_us) >= ESC_WRITE_PERIOD_US) {
        g_next_esc_us = now_us;   /* one frame per 20 ms, no catch-up bursts */

        int eret = (g_armed && g_rc_link_ok) ? esc_write(motor_us)
                                             : esc_write_all(ESC_MIN_US);
        if (eret != ESC_OK && !g_esc_err_warned) {
            g_esc_err_warned = true;
            uart_print("WARNING: ESC write failed\r\n");
        }
    }

    /* --- Telemetry ------------------------------------------------------- */
    if ((uint32_t)(now_us - g_last_telem) >= (uint32_t)TELEMETRY_PERIOD_MS * 1000U) {
        g_last_telem = now_us;

        uart_print("rc[roll=");
        uart_print_u32(ch[RC_CH_ROLL]);
        uart_print(" pitch=");
        uart_print_u32(ch[RC_CH_PITCH]);
        uart_print(" thr=");
        uart_print_u32(ch[RC_CH_THROTTLE]);
        uart_print(" yaw=");
        uart_print_u32(ch[RC_CH_YAW]);
        uart_print(" aux1=");
        uart_print_u32(ch[RC_CH_AUX1]);
        uart_print("] ");

        uart_print("att ");
        uart_print_fix16("roll=", g_att.roll);
        uart_print(" ");
        uart_print_fix16("pitch=", g_att.pitch);
        uart_print(" ");

        uart_print("imu=");
        uart_print(imu_device_name());
        uart_print(" armed=");
        uart_print(g_armed ? "1" : "0");
        uart_print(" link=");
        uart_print(g_rc_link_ok ? "1" : "0");
        uart_print("\r\n");

        if (g_baro_ok) {
            if (barometer_update() == 0) {
                barometer_data_t baro;
                if (barometer_get_latest(&baro)) {
                    uart_print("baro temp=");
                    uart_print_i32(baro.temperature_centi_c);
                    uart_print(" cPa press=");
                    uart_print_u32(baro.pressure_pa);
                    uart_print(" Pa alt=");
                    uart_print_i32(baro.altitude_cm);
                    uart_print(" cm\r\n");
                }
            }
        }
    }
}

/* ============================================================================
 * MAIN
 * ========================================================================== */

int main(void)
{
    bool led_on = false;
    uint32_t last_led_ms;
    uint32_t next_tick_us;

    /* System initialisation (ESCs first, then sensors, then control laws). */
    if (system_init() != 0) {
        uart_print("FATAL: system_init() failed, halting with motors disarmed\r\n");
        esc_disarm();
        for (;;) {
            hal_gpio_write(LED_PIN, led_on ? HAL_GPIO_LEVEL_HIGH
                                           : HAL_GPIO_LEVEL_LOW);
            hal_timer_delay_ms(200);
            led_on = !led_on;
        }
    }

    uart_print("Entering control loop (4 ms tick, 50 Hz ESC).  "
               "Arm: cycle AUX1 low->high with throttle down.\r\n");

    last_led_ms = (uint32_t)hal_time_ms();
    next_tick_us = hal_time_us();

    for (;;)
    {
        /* Fixed-rate control tick.  Spin until the next tick is due so the
         * loop runs at CTRL_HZ regardless of how long the tick takes. */
        uint32_t now_us = hal_time_us();
        if ((uint32_t)(now_us - next_tick_us) < CTRL_PERIOD_US)
            continue;

        next_tick_us += CTRL_PERIOD_US;

        control_tick((uint32_t)hal_time_ms());

        /* --- Heartbeat LED --------------------------------------------- */
        uint32_t now_ms = (uint32_t)hal_time_ms();
        if ((uint32_t)(now_ms - last_led_ms) >= LED_PERIOD_MS) {
            last_led_ms = now_ms;
            led_on = !led_on;
            hal_gpio_write(LED_PIN,
                           led_on ? HAL_GPIO_LEVEL_HIGH
                                  : HAL_GPIO_LEVEL_LOW);
        }
    }

    return 0;
}

/* ============================================================================
 * FREERTOS HOOKS
 *
 * Required by FreeRTOSConfig.h (configUSE_IDLE_HOOK and
 * configUSE_MALLOC_FAILED_HOOK are 1).  Without these the FreeRTOS build fails
 * to link with undefined references.  vApplicationStackOverflowHook is provided
 * by platform/thejas32/board/board.c.
 * ========================================================================== */

void vApplicationMallocFailedHook(void) { for (;;) { } }
void vApplicationIdleHook(void) { }
void vApplicationTickHook(void) { }
