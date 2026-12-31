/*
 * sitl_main.c - run the real Lattice flight code on the laptop.
 *
 * The orchestrator, control code, ESC and iBUS drivers are the SAME files
 * that go on the board. Only the bottom layer is swapped:
 *   hardware HAL       -> sitl_hal.c (fake clock, console, PWM)
 *   LSM6DSO / BMP280   -> sim/sitl/sim_lsm6dso.c, sim_bmp280.c
 *   the real drone     -> sim/sitl/sim_plant.c (6-DOF physics + sensor noise)
 *
 * Every 1 ms of simulated time:
 *   1. physics steps 1 ms, using the last motor pulses
 *   2. every 2nd step (500 Hz, as on the board) the orchestrator runs one tick
 *      (reads fake sensors, runs PID, mixer)
 *   3. the motor pulses it wrote to the "ESCs" go back into the physics
 *
 * Scripts:
 *   default    wait for calibration, arm, climb at a fixed throttle, then at
 *              t=6 s ask for 10 deg of roll for 1 s, then back to level.
 *   althold    take off on the ground, engage altitude hold at 4 s, command a
 *              small climb with the throttle stick at 8 s, disengage at 12 s.
 *   barofault  same take-off and hold, then freeze the barometer at 10 s to
 *              check that the stale-sample timeout aborts the hold.
 *   rollhold   hold 10 deg of roll for 3 s and compare the true roll with the
 *              estimate (attitude filter check, sticks through the API).
 *   yawhold_right, yawhold_left   the same roll while yawing at 60 deg/s: a
 *              tilt must move between roll and pitch as the nose turns.
 *   crash1219  the stick commands of the last 2 s before the 19 Dec 2026 crash,
 *              on a drone that hovers at 57% throttle.  Prints what happened;
 *              it has no pass limits.  crash1219:curve: thrust grows with
 *              throttle squared.
 *   linklost*, linkback*   radio-link scenarios, see sitl_rc.c.
 *   nav:*      position hold, mission, return and landing, see sitl_nav.c.
 * rollhold, yawhold_* and the radio-link scenarios print PASS/FAIL lines on stderr and
 * exit non-zero on a failure.  All of them: sh sim/sitl/run/run_checks.sh
 * Output: CSV on stdout (truth vs what the flight code estimated),
 *         flight code console messages on stderr.
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include "sitl.h"
#include "orchestrator.h"
#include "sim_plant.h"
#include "imu.h"
#include "barometer.h"
#include "m10q.h"
#include "fix16.h"
#include "fs_descent.h"
#include "hal_i2c.h"
#include "hal_spi.h"
#include "hal_timer.h"

static uint32_t sim_now_us;

/* ---- the real device driver names, pointed at the simulated sensors ----
 * (sim/sitl/sim_lsm6dso.c and sim_bmp280.c probe the plant with a NULL
 *  buffer in init, which sim_plant_read_*() rejects, so init always fails.
 *  These shims read the plant directly instead.) */
static bool imu_ready, baro_ready;
static bool baro_continuous;
bool baro_freeze;                        /* see sitl.h */
bool baro_stuck;
bool baro_dead;
static uint32_t baro_last_poll_ms;
/* Default script (kept identical to the original SITL run). */
double sim_acc_gain = 1.0;               /* see sitl.h */
double sim_acc_shift;
static bool motors_turn;
static double motor_level;               /* mean throttle now, 0..1 */
double sim_vib, sim_gyro_vib, sim_acc_dc, sim_beat, sim_beat_hz = 1.0;
double sim_learn = 1.0;

/* Vibration as the IMU sees it at its 500 Hz sampling, unfiltered: four motors
 * at slightly different speeds (85 Hz at hover), their blades at twice that,
 * and the harmonic above, which 500 Hz sampling folds down to other
 * frequencies.  The amplitudes are a guess, not measured on our drone. */
static void add_vibration(imu_data_t *d)
{
    static double phase[4];
    static const double detune[4] = { 1.00, 1.013, 0.988, 1.027 };
    static uint32_t last_us;
    double dt = (sim_now_us - last_us) / 1e6;
    double k = motor_level / sim_hover_throttle();      /* 1 at hover */
    double wave[2] = { 0, 0 };

    last_us = sim_now_us;
    for (int i = 0; i < 4; i++) {
        phase[i] += 6.283185307 * 85.0 * detune[i] * sqrt(k) * dt;
        double a = phase[i] + i * 1.7;
        wave[0] += (sin(a) + 0.5 * sin(2 * a + 1) + 0.25 * sin(6 * a + 2)) / 4;
        wave[1] += (cos(a) + 0.5 * cos(2 * a + 1) + 0.25 * cos(6 * a + 2)) / 4;
    }
    d->accel_mg[2] += (int32_t)lround(1000 * sim_vib * k * wave[0]);
    d->accel_mg[0] += (int32_t)lround(500 * sim_vib * k * wave[1]);
    d->accel_mg[1] += (int32_t)lround(500 * sim_vib * k * wave[0]);
    d->gyro_mdps[0] += (int32_t)lround(1000 * sim_gyro_vib * k * wave[1]);
    d->gyro_mdps[1] += (int32_t)lround(1000 * sim_gyro_vib * k * wave[0]);

    const char *seed = getenv("SITL_SEED");
    double slow = sin(6.283185307 * sim_beat_hz * sim_now_us / 1e6 +
                      (seed ? atof(seed) * 0.7 : 0.0));
    d->accel_mg[2] -= (int32_t)lround(1000 * k * (sim_acc_dc + sim_beat * slow));
}

int lsm6dso_init(hal_spi_bus_t bus)   { (void)bus; imu_ready = true; return 0; }
int lsm6dso_update(void)
{
    imu_data_t d;
    if (!imu_ready || !sim_plant_read_imu(&d)) return -1;
    for (int i = 0; i < 3; i++) d.accel_mg[i] = (int32_t)lround(d.accel_mg[i] * sim_acc_gain);
    if (motors_turn) d.accel_mg[2] -= (int32_t)lround(1000.0 * sim_acc_shift);
    if (motors_turn) add_vibration(&d);
    d.timestamp_ms = (uint32_t)(sim_now_us / 1000U);
    d.valid = true;
    imu_publish(&d);
    return 0;
}
uint8_t lsm6dso_last_who_am_i(void)   { return 0x6C; }
int bmp280_init(hal_spi_bus_t bus)
{
    (void)bus;
    if (baro_dead) return -3;
    baro_ready = true;
    baro_continuous = false;
    baro_last_poll_ms = 0;
    return 0;
}
int bmp280_update(void)
{
    barometer_data_t d;
    baro_continuous = false;
    if (!baro_ready || !sim_plant_read_baro(&d)) return -1;
    d.timestamp_ms = (uint32_t)hal_time_ms();
    d.valid = true;
    barometer_publish(&d);
    return 0;
}
int bmp280_start_continuous(void)
{
    if (!baro_ready) return -1;
    baro_continuous = true;
    baro_last_poll_ms = (uint32_t)hal_time_ms();
    return 0;
}
int bmp280_poll(void)
{
    if (!baro_ready || !baro_continuous) return -1;
    if (baro_dead) return -3;
    if (baro_freeze) return 1;              /* no new sample (stale timeout test) */
    uint32_t now_ms = (uint32_t)hal_time_ms();
    if ((uint32_t)(now_ms - baro_last_poll_ms) < 45U) return 1;
    baro_last_poll_ms = now_ms;
    barometer_data_t d;
    static barometer_data_t held;
    if (!sim_plant_read_baro(&d)) return -1;
    if (baro_stuck) d = held; else held = d;
    d.timestamp_ms = now_ms;
    d.valid = true;
    barometer_publish(&d);
    return 0;
}
uint8_t bmp280_last_chip_id(void)     { return 0x58; }
/* No GPS in the simulation: report "no answer" immediately. */
int m10q_init(hal_uart_t port)        { (void)port; return M10Q_ERR_NO_ANSWER; }
int m10q_update(void)                 { return M10Q_ERR_NOT_READY; }
uint32_t m10q_baud(void)              { return 0; }
uint32_t m10q_nmea_sentences(void)    { return 0; }
uint32_t m10q_bad_checksums(void)     { return 0; }
/* No MPU6050 in the simulation: always "not found". */
int mpu6050_init(hal_i2c_bus_t bus)   { (void)bus; return -1; }
int mpu6050_update(void)              { return -1; }
int mpu6050_calibrate(void)           { return -1; }
uint8_t mpu6050_last_who_am_i(void)   { return 0; }
/* No I2C devices in the simulation (compass probes find nothing). */
int hal_i2c_init(hal_i2c_bus_t bus, uint32_t freq_hz)
{ (void)bus; (void)freq_hz; return 0; }
int hal_i2c_deinit(hal_i2c_bus_t bus) { (void)bus; return 0; }
void hal_i2c_set_limit_us(uint32_t us) { (void)us; }
int hal_i2c_xfer_start(hal_i2c_bus_t b, uint8_t a, const uint8_t *t, uint8_t *r, uint32_t n)
{ (void)b; (void)a; (void)t; (void)r; (void)n; return -1; }
int hal_i2c_xfer_result(hal_i2c_bus_t b) { (void)b; return -1; }
int hal_i2c_write(hal_i2c_bus_t bus, uint8_t addr, const uint8_t *d, uint32_t n)
{ (void)bus; (void)addr; (void)d; (void)n; return -1; }
int hal_i2c_read(hal_i2c_bus_t bus, uint8_t addr, uint8_t *d, uint32_t n)
{ (void)bus; (void)addr; (void)d; (void)n; return -1; }
int hal_i2c_write_read(hal_i2c_bus_t bus, uint8_t addr, const uint8_t *w, uint32_t wn,
                       uint8_t *r, uint32_t rn)
{ (void)bus; (void)addr; (void)w; (void)wn; (void)r; (void)rn; return -1; }
int board_init(void)                  { return 0; }

static void drain_console(void) { }   /* console already goes to stderr */

#define F(x) ((fix16_t)((x) * 65536.0))
#define YAWHOLD_RATE_DPS     60.0
#define ROLLHOLD_MAX_ERR_DEG 5.0      /* 4.2 with alpha 0.9995, 42 with 0.98 */

/* The linker sends the flight code's fs_descent_start() here (build.sh, --wrap),
 * so a wrong learned hover can be tried without test code in the firmware. */
void __real_fs_descent_start(fs_descent_t *fd, uint32_t now_ms, fix16_t throttle,
                             fix16_t vs_cm_s, bool baro_fresh);
void __wrap_fs_descent_start(fs_descent_t *fd, uint32_t now_ms, fix16_t throttle,
                             fix16_t vs_cm_s, bool baro_fresh);
void __wrap_fs_descent_start(fs_descent_t *fd, uint32_t now_ms, fix16_t throttle,
                             fix16_t vs_cm_s, bool baro_fresh)
{
    fd->hover_q32 = (int64_t)((double)fd->hover_q32 * sim_learn);
    __real_fs_descent_start(fd, now_ms, throttle, vs_cm_s, baro_fresh);
}

/* ============================================================================
 * CHECKS
 * ========================================================================== */
static int g_failed;

void check(bool ok, const char *what, double got, const char *limit)
{
    fprintf(stderr, "  %s  %-44s %8.3f  (%s)\n", ok ? "PASS" : "FAIL", what, got, limit);
    if (!ok) g_failed++;
}

int check_result(void) { return g_failed ? 1 : 0; }

void csv_header(void)
{
    printf("t_s,state,alt_m,roll_true,roll_est,pitch_true,pitch_est,"
           "roll_sp,m1,m2,m3,m4,alt_est_cm,alt_target_cm,vs_cm_s,"
           "alt_hold,alt_thr\n");
}

void csv_row(double t, double roll_sp)
{
    sim_truth_t tr;
    orchestrator_status_t st;
    sim_plant_truth(&tr);
    orchestrator_get_status(&st);
    printf("%.3f,%s,%.3f,%.2f,%.2f,%.2f,%.2f,%.1f,%u,%u,%u,%u,"
           "%d,%d,%.2f,%d,%.3f\n",
           t, orchestrator_state_name(), -tr.pos_ned_m[2],
           tr.euler_deg[0], st.roll_deg / 65536.0,
           tr.euler_deg[1], st.pitch_deg / 65536.0, roll_sp,
           st.applied_us[0], st.applied_us[1], st.applied_us[2], st.applied_us[3],
           st.altitude_cm, st.alt_target_cm, st.vertical_speed_cm_s / 65536.0,
           st.alt_hold ? 1 : 0, st.alt_hold_throttle / 65536.0);
}

/* One millisecond: physics, then the flight code on every 2nd call (500 Hz). */
double sim_time_s(void) { return sim_now_us / 1e6; }

void sim_ms(void)
{
    static uint32_t n;
    uint16_t motors[4];
    sim_now_us += 1000;
    sitl_set_time_us(sim_now_us);
    sitl_get_motors(motors);
    motors_turn = motors[0] + motors[1] + motors[2] + motors[3] > 4 * 1100;
    motor_level = (motors[0] + motors[1] + motors[2] + motors[3] - 4000) / 4000.0;
    for (int i = 0; sim_curve && i < 4; i++) {
        double u = (motors[i] - 1000) / 1000.0;
        motors[i] = (uint16_t)lround(1000.0 + 1000.0 * u * u);
    }
    sim_plant_set_motors(motors);
    sim_plant_step(0.001);
    if ((n++ & 1U) == 1U) orchestrator_tick(sim_now_us);
}

double sim_hover;
bool sim_curve;
double sim_yaw_deg;

double sim_hover_throttle(void)
{
    return sim_hover > 0 ? sim_hover : sim_plant_hover_throttle();
}

void sim_start(double alt_m)
{
    sim_plant_config_t cfg;
    sim_plant_default_config(&cfg);
    cfg.initial_alt_m = alt_m;
    cfg.initial_euler_deg[2] = sim_yaw_deg;
    if (sim_hover > 0)      /* stronger or weaker motors, same weight */
        cfg.max_thrust_n = cfg.mass_kg * cfg.gravity_mps2 /
                           (4.0 * sim_hover * (sim_curve ? sim_hover : 1.0));
    const char *seed = getenv("SITL_SEED");     /* another sensor-noise pattern */
    if (seed) cfg.seed = (uint32_t)strtoul(seed, NULL, 0) * 2654435761U;
    sim_plant_init(&cfg);
    sitl_set_time_us(0);
    orchestrator_init();
    /* The default trim is the real airframe's IMU mounting offset; the
     * simulated IMU is mounted perfectly. */
    orchestrator_set_level_trim(0, 0);
}

/* ============================================================================
 * ROLL HOLD: does the estimate stay true during a long tilt, also in a turn?
 * yaw_dps: 0, or the yaw rate held from 1 s before the tilt to its end.
 * ========================================================================== */
static int run_rollhold(const char *name, double yaw_dps)
{
    double worst_err = 0, worst_roll = 0;
    double worst_pitch_err = 0, worst_pitch = 0, yaw_sum = 0;
    int samples = 0;
    const double hover = sim_plant_hover_throttle();
    bool armed = false;
    int disarmed_ms = 0;            /* the first attitude updates come after the state */
    csv_header();
    for (int step = 0; step < 8000; step++) {
        double t = (sim_now_us + 1000) / 1e6;
        double sp = (t > 3.0 && t <= 6.0) ? 10.0 : 0.0;
        double yaw_sp = (t > 2.0 && t <= 6.0) ? yaw_dps : 0.0;
        if (!armed && orchestrator_state() == ORCH_STATE_DISARMED && ++disarmed_ms > 100) {
            orchestrator_set_throttle(0);
            orchestrator_request_arm(true);
            armed = true;
        }
        if (orchestrator_is_armed()) {
            orchestrator_set_throttle(F(hover + 0.05));
            orchestrator_set_attitude_setpoint(F(sp), 0, F(yaw_sp));
        }
        sim_ms();
        sim_truth_t tr;
        orchestrator_status_t st;
        sim_plant_truth(&tr);
        orchestrator_get_status(&st);
        if (sp > 0) {
            double err = fabs(tr.euler_deg[0] - st.roll_deg / 65536.0);
            double pitch_err = fabs(tr.euler_deg[1] - st.pitch_deg / 65536.0);
            worst_err = fmax(worst_err, err);
            worst_pitch_err = fmax(worst_pitch_err, pitch_err);
            worst_roll = fmax(worst_roll, fabs(tr.euler_deg[0]));
            worst_pitch = fmax(worst_pitch, fabs(tr.euler_deg[1]));
            yaw_sum += tr.omega_dps[2];
            samples++;
        }
        if (step % 10 == 0) csv_row(t, sp);
    }
    fprintf(stderr, "[CHECK] %s: 10 deg for 3 s\n", name);
    check(orchestrator_is_armed(), "still armed", orchestrator_is_armed(), "1");
    check(worst_err < ROLLHOLD_MAX_ERR_DEG, "largest true - estimated roll, deg", worst_err, "< 5");
    check(worst_roll < 10.0 + ROLLHOLD_MAX_ERR_DEG, "largest true roll, deg", worst_roll, "< 15");
    if (yaw_dps != 0) {
        double yaw = yaw_sum / samples;
        check(fabs(yaw - yaw_dps) < 6.0, "average yaw rate, deg/s", yaw,
              yaw_dps > 0 ? "60 +- 6" : "-60 +- 6");
        check(worst_pitch_err < ROLLHOLD_MAX_ERR_DEG,
              "largest true - estimated pitch, deg", worst_pitch_err, "< 5");
        check(worst_pitch < ROLLHOLD_MAX_ERR_DEG, "largest true pitch, deg", worst_pitch, "< 5");
    }
    return check_result();
}

/* ============================================================================
 * 19 DEC CRASH: the pilot's sticks from 184 to 186 s of the log
 * flight_test_20261219_195112, at the logged throttle.
 * The log has no stick columns; they follow from the angle loop, which was not
 * at its rate limit:  stick = rate setpoint / 3 + estimated angle.
 * The real drone was knocked out of control at 186.08 s.
 * ========================================================================== */
#define CRASH_THROTTLE   0.597
#define CRASH_IMPACT_S   2.08
#define CRASH_STEP_S     0.05
static const double CRASH_ROLL[] = {
    7.8, 9.2, 9.7, 11.3, 12.4, 13.7, 14.8, 16.0, 17.4, 19.3, 20.3, 20.9, 21.4, 23.0,
    24.5, 25.6, 28.2, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0,
    27.8, 17.6, 7.8, 1.6, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
static const double CRASH_PITCH[] = {
    -5.0, -6.2, -6.4, -7.0, -7.3, -7.7, -8.7, -9.2, -10.6, -11.5, -11.9, -12.6, -13.5, -14.3,
    -14.8, -14.9, -15.7, -16.3, -16.2, -17.2, -17.3, -17.5, -17.5, -17.6, -17.5, -17.5, -17.5, -17.5,
    -14.1, -8.4, -4.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
#define CRASH_POINTS     ((int)(sizeof(CRASH_ROLL) / sizeof(CRASH_ROLL[0])))

static double crash_stick(const double *v, double s)
{
    int i = (int)(s / CRASH_STEP_S);
    if (s < 0 || i >= CRASH_POINTS - 1) return 0;
    double f = s / CRASH_STEP_S - i;
    return v[i] + f * (v[i + 1] - v[i]);
}

/* "Down" seen from the drone, for one roll and pitch in deg. */
static void down_vector(double roll, double pitch, double v[3])
{
    const double rad = 3.14159265358979 / 180.0;
    v[0] = -sin(pitch * rad);
    v[1] = sin(roll * rad) * cos(pitch * rad);
    v[2] = cos(roll * rad) * cos(pitch * rad);
}

static double angle_between(const double a[3], const double b[3])
{
    double c = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    return acos(fmax(-1.0, fmin(1.0, c))) * 180.0 / 3.14159265358979;
}

static int run_crash(void)
{
    const double start_s = 25.0, end_s = 5.0, height_m = 40.0;
    double lean = 0, error = 0, lost = 0;           /* until the impact time */
    double lean_all = 0, error_all = 0, lost_all = 0;       /* whole run     */
    double alt0 = 0, sink0 = 0, error0 = 0, sink = 0;
    bool armed = false;
    int disarmed_ms = 0;            /* the first attitude updates come after the state */

    csv_header();
    for (int step = 0; ; step++) {
        double s = sim_time_s() + 0.001 - start_s;      /* 0 = 184 s in the log */
        if (s > end_s) break;
        sim_truth_t tr;
        orchestrator_status_t st;
        sim_plant_truth(&tr);
        double alt = -tr.pos_ned_m[2], up = -tr.vel_ned_m[2], h = sim_hover_throttle();

        if (!armed && orchestrator_state() == ORCH_STATE_DISARMED && ++disarmed_ms > 100) {
            orchestrator_set_throttle(0);
            orchestrator_request_arm(true);
            armed = true;
        }
        double roll_sp = crash_stick(CRASH_ROLL, s), pitch_sp = crash_stick(CRASH_PITCH, s);
        if (orchestrator_is_armed()) {
            double thr = h + h * (0.05 * (height_m - alt) - 0.15 * up);
            thr = fmax(0.8 * h, fmin(1.3 * h, thr));
            orchestrator_set_throttle(F(s >= 0 ? CRASH_THROTTLE : thr));
            orchestrator_set_attitude_setpoint(F(roll_sp), F(pitch_sp), 0);
        }
        sim_ms();

        sim_plant_truth(&tr);
        orchestrator_get_status(&st);
        alt = -tr.pos_ned_m[2];
        double level[3] = { 0, 0, 1 }, real[3], est[3];
        down_vector(tr.euler_deg[0], tr.euler_deg[1], real);
        down_vector(st.roll_deg / 65536.0, st.pitch_deg / 65536.0, est);
        double e = angle_between(real, est), l = angle_between(real, level);
        if (s < 0) { alt0 = alt; sink0 = tr.vel_ned_m[2]; error0 = e; continue; }
        lean_all = fmax(lean_all, l);
        error_all = fmax(error_all, e);
        lost_all = fmax(lost_all, alt0 - alt);
        if (s <= CRASH_IMPACT_S) {
            lean = lean_all; error = error_all; lost = lost_all;
            sink = tr.vel_ned_m[2];
        }
        if (step % 10 == 0) csv_row(s + 184.0, roll_sp);
    }
    fprintf(stderr, "[CHECK] crash1219: angles in deg, heights in m\n"
            "  to the impact time: lean %.1f  estimate error %.1f  height lost %.2f  sinking %.2f m/s\n"
            "  3 s longer:         lean %.1f  estimate error %.1f  height lost %.2f\n",
            lean, error, lost, sink, lean_all, error_all, lost_all);
    check(orchestrator_is_armed(), "still armed", orchestrator_is_armed(), "1");
    check(fabs(alt0 - height_m) < 0.5, "height at the start, m", alt0, "40 +- 0.5");
    check(fabs(sink0) < 0.1, "vertical speed at the start, m/s", sink0, "0 +- 0.1");
    check(error0 < 1.0, "estimate error at the start, deg", error0, "< 1");
    return check_result();
}

int main(int argc, char **argv)
{
    const char *scenario = (argc > 1) ? argv[1] : "default";
    int exit_code;
    if (strncmp(scenario, "crash1219", 9) == 0) {
        sim_hover = 0.57;
        sim_curve = strcmp(scenario, "crash1219:curve") == 0;
        sim_start(0.0);
        return run_crash();
    }
    double hold_yaw = strcmp(scenario, "yawhold_right") == 0 ?  YAWHOLD_RATE_DPS :
                      strcmp(scenario, "yawhold_left") == 0  ? -YAWHOLD_RATE_DPS : 0.0;
    if (hold_yaw != 0 || strcmp(scenario, "rollhold") == 0) {
        sim_start(1.0);
        return run_rollhold(scenario, hold_yaw);
    }
    if (sitl_rc_run(scenario, &exit_code)) return exit_code;
    if (sitl_nav_run(scenario, &exit_code)) return exit_code;
    bool alt_scenario = (strcmp(scenario, "althold") == 0 ||
                         strcmp(scenario, "barofault") == 0);
    bool fault_scenario = (strcmp(scenario, "barofault") == 0);

    sim_plant_config_t cfg;
    sim_plant_default_config(&cfg);
    if (alt_scenario)
        cfg.initial_alt_m = 0.0;          /* take off from the ground */
    sim_plant_init(&cfg);

    uint32_t t_us = 0;
    sitl_set_time_us(t_us);
    orchestrator_init();
    orchestrator_set_level_trim(0, 0);  /* see sim_start() */
    drain_console();

    const double hover = sim_plant_hover_throttle();
    fprintf(stderr, "[SITL] scenario=%s plant hover throttle = %.3f\n",
            scenario, hover);

    csv_header();

    bool armed_once = false;
    int disarmed_ms = 0;
    bool alt_started = false;
    bool alt_released = false;
    int steps = alt_scenario ? 18000 : 12000;     /* 18 s / 12 s at 1 kHz */
    for (int step = 0; step < steps; step++) {
        t_us += 1000;
        sitl_set_time_us(t_us);
        sim_now_us = t_us;

        uint16_t motors[4];
        sitl_get_motors(motors);
        sim_plant_set_motors(motors);
        sim_plant_step(0.001);

        double t = t_us / 1e6;
        /* the state is set before the first attitude update: wait 0.1 s for it */
        if (!armed_once && orchestrator_state() == ORCH_STATE_DISARMED && ++disarmed_ms > 100) {
            orchestrator_set_throttle(0);
            orchestrator_request_arm(true);
            armed_once = true;
            fprintf(stderr, "[SITL] arming at %.3f s\n", t);
        }
        if (orchestrator_is_armed()) {
            if (!alt_scenario) {
                orchestrator_set_throttle(F(hover + 0.05));  /* gentle climb */
                double roll_sp = (t > 6.0 && t < 7.0) ? 10.0 : 0.0;
                orchestrator_set_attitude_setpoint(F(roll_sp), 0, 0);
            } else {
                double thr = hover;
                double roll_sp = 0.0;
                if (t < 4.0) {
                    thr = hover + 0.03;          /* manual climb */
                } else if (t >= 8.0 && t < 9.0) {
                    thr = hover + 0.10;          /* ask for +10 cm/s for 1 s */
                }
                if (!alt_started && t >= 4.0) {
                    orchestrator_set_throttle(F(thr));
                    orchestrator_set_alt_hold(true);
                    alt_started = true;
                    fprintf(stderr, "[SITL] alt hold requested at %.3f s\n", t);
                }
                if (!fault_scenario && t >= 12.0 && !alt_released) {
                    orchestrator_set_alt_hold(false);
                    alt_released = true;
                    fprintf(stderr, "[SITL] alt hold released at %.3f s\n", t);
                }
                if (fault_scenario && t >= 10.0 && !baro_freeze) {
                    baro_freeze = true;
                    fprintf(stderr, "[SITL] barometer frozen at %.3f s\n", t);
                }
                orchestrator_set_throttle(F(thr));
                orchestrator_set_attitude_setpoint(F(roll_sp), 0, 0);
            }
        }

        if (step & 1) orchestrator_tick(t_us);     /* 500 Hz, as on the board */
        drain_console();

        if (step % 10 == 0)
            csv_row(t, (t > 6.0 && t < 7.0 && !alt_scenario &&
                        orchestrator_is_armed()) ? 10.0 : 0.0);
    }
    drain_console();
    return 0;
}
