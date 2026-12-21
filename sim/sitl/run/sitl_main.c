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
 *   2. the orchestrator runs one tick (reads fake sensors, runs PID, mixer)
 *   3. the motor pulses it wrote to the "ESCs" go back into the physics
 *
 * Scripts:
 *   default    wait for calibration, arm, climb at a fixed throttle, then at
 *              t=6 s ask for 10 deg of roll for 1 s, then back to level.
 *   althold    take off on the ground, engage altitude hold at 4 s, command a
 *              small climb with the throttle stick at 8 s, disengage at 12 s.
 *   barofault  same take-off and hold, then freeze the barometer at 10 s to
 *              check that the stale-sample timeout aborts the hold.
 * Output: CSV on stdout (truth vs what the flight code estimated),
 *         flight code console messages on stderr.
 */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "orchestrator.h"
#include "sim_plant.h"
#include "imu.h"
#include "barometer.h"
#include "m10q.h"
#include "fix16.h"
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
static bool baro_freeze;
static uint32_t baro_last_poll_ms;
/* Default script (kept identical to the original SITL run). */
int lsm6dso_init(hal_spi_bus_t bus)   { (void)bus; imu_ready = true; return 0; }
int lsm6dso_update(void)
{
    imu_data_t d;
    if (!imu_ready || !sim_plant_read_imu(&d)) return -1;
    d.timestamp_ms = (uint32_t)(sim_now_us / 1000U);
    d.valid = true;
    imu_publish(&d);
    return 0;
}
uint8_t lsm6dso_last_who_am_i(void)   { return 0x6C; }
int bmp280_init(hal_spi_bus_t bus)
{
    (void)bus;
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
    if (baro_freeze) return 1;              /* no new sample (stale timeout test) */
    uint32_t now_ms = (uint32_t)hal_time_ms();
    if ((uint32_t)(now_ms - baro_last_poll_ms) < 45U) return 1;
    baro_last_poll_ms = now_ms;
    barometer_data_t d;
    if (!sim_plant_read_baro(&d)) return -1;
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
int hal_i2c_write(hal_i2c_bus_t bus, uint8_t addr, const uint8_t *d, uint32_t n)
{ (void)bus; (void)addr; (void)d; (void)n; return -1; }
int hal_i2c_read(hal_i2c_bus_t bus, uint8_t addr, uint8_t *d, uint32_t n)
{ (void)bus; (void)addr; (void)d; (void)n; return -1; }
int hal_i2c_write_read(hal_i2c_bus_t bus, uint8_t addr, const uint8_t *w, uint32_t wn,
                       uint8_t *r, uint32_t rn)
{ (void)bus; (void)addr; (void)w; (void)wn; (void)r; (void)rn; return -1; }
int board_init(void)                  { return 0; }

void sitl_set_time_us(uint32_t t);
void sitl_get_motors(uint16_t m[4]);
static void drain_console(void) { }   /* console already goes to stderr */

#define F(x) ((fix16_t)((x) * 65536.0))

int main(int argc, char **argv)
{
    const char *scenario = (argc > 1) ? argv[1] : "default";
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
    drain_console();

    const double hover = sim_plant_hover_throttle();
    fprintf(stderr, "[SITL] scenario=%s plant hover throttle = %.3f\n",
            scenario, hover);

    printf("t_s,state,alt_m,roll_true,roll_est,pitch_true,pitch_est,"
           "roll_sp,m1,m2,m3,m4,alt_est_cm,alt_target_cm,vs_cm_s,"
           "alt_hold,alt_thr\n");

    bool armed_once = false;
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
        if (!armed_once && orchestrator_state() == ORCH_STATE_DISARMED) {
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

        orchestrator_tick(t_us);
        drain_console();

        if (step % 10 == 0) {
            sim_truth_t tr;
            orchestrator_status_t st;
            sim_plant_truth(&tr);
            orchestrator_get_status(&st);
            printf("%.3f,%s,%.3f,%.2f,%.2f,%.2f,%.2f,%.1f,%u,%u,%u,%u,"
                   "%d,%d,%.2f,%d,%.3f\n",
                   t, orchestrator_state_name(), -tr.pos_ned_m[2],
                   tr.euler_deg[0], st.roll_deg / 65536.0,
                   tr.euler_deg[1], st.pitch_deg / 65536.0,
                   (t > 6.0 && t < 7.0 && !alt_scenario && st.armed) ? 10.0 : 0.0,
                   st.applied_us[0], st.applied_us[1],
                   st.applied_us[2], st.applied_us[3],
                   st.altitude_cm, st.alt_target_cm,
                   st.vertical_speed_cm_s / 65536.0,
                   st.alt_hold ? 1 : 0,
                   st.alt_hold_throttle / 65536.0);
        }
    }
    drain_console();
    return 0;
}
