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
 * Script: wait for calibration, arm, climb at a fixed throttle, then at
 * t=6 s ask for 10 deg of roll for 1 s, then back to level.
 * Output: CSV on stdout (truth vs what the flight code estimated),
 *         flight code console messages on stderr.
 */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include "orchestrator.h"
#include "sim_plant.h"
#include "imu.h"
#include "barometer.h"
#include "fix16.h"
#include "hal_i2c.h"
#include "hal_spi.h"

static uint32_t sim_now_us;

/* ---- the real device driver names, pointed at the simulated sensors ----
 * (sim/sitl/sim_lsm6dso.c and sim_bmp280.c probe the plant with a NULL
 *  buffer in init, which sim_plant_read_*() rejects, so init always fails.
 *  These shims read the plant directly instead.) */
static bool imu_ready, baro_ready;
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
int bmp280_init(hal_spi_bus_t bus)    { (void)bus; baro_ready = true; return 0; }
int bmp280_update(void)
{
    barometer_data_t d;
    if (!baro_ready || !sim_plant_read_baro(&d)) return -1;
    d.valid = true;
    barometer_publish(&d);
    return 0;
}
uint8_t bmp280_last_chip_id(void)     { return 0x58; }
/* No MPU6050 in the simulation: always "not found". */
int mpu6050_init(hal_i2c_bus_t bus)   { (void)bus; return -1; }
int mpu6050_update(void)              { return -1; }
int mpu6050_calibrate(void)           { return -1; }
uint8_t mpu6050_last_who_am_i(void)   { return 0; }
int board_init(void)                  { return 0; }

void sitl_set_time_us(uint32_t t);
void sitl_get_motors(uint16_t m[4]);
static void drain_console(void) { }   /* console already goes to stderr */

#define F(x) ((fix16_t)((x) * 65536.0))

int main(void)
{
    sim_plant_config_t cfg;
    sim_plant_default_config(&cfg);
    sim_plant_init(&cfg);

    uint32_t t_us = 0;
    sitl_set_time_us(t_us);
    orchestrator_init();
    drain_console();

    const double hover = sim_plant_hover_throttle();
    fprintf(stderr, "[SITL] plant hover throttle = %.3f\n", hover);

    printf("t_s,state,alt_m,roll_true,roll_est,pitch_true,pitch_est,"
           "roll_sp,m1,m2,m3,m4\n");

    bool armed_once = false;
    int disarmed_ms = 0;
    for (int step = 0; step < 12000; step++) {          /* 12 s at 1 kHz */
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
            orchestrator_set_throttle(F(hover + 0.05));  /* gentle climb */
            double roll_sp = (t > 6.0 && t < 7.0) ? 10.0 : 0.0;
            orchestrator_set_attitude_setpoint(F(roll_sp), 0, 0);
        }

        orchestrator_tick(t_us);
        drain_console();

        if (step % 10 == 0) {
            sim_truth_t tr;
            orchestrator_status_t st;
            sim_plant_truth(&tr);
            orchestrator_get_status(&st);
            printf("%.3f,%s,%.3f,%.2f,%.2f,%.2f,%.2f,%.1f,%u,%u,%u,%u\n",
                   t, orchestrator_state_name(), -tr.pos_ned_m[2],
                   tr.euler_deg[0], st.roll_deg / 65536.0,
                   tr.euler_deg[1], st.pitch_deg / 65536.0,
                   (t > 6.0 && t < 7.0 && st.armed) ? 10.0 : 0.0,
                   st.applied_us[0], st.applied_us[1],
                   st.applied_us[2], st.applied_us[3]);
        }
    }
    drain_console();
    return 0;
}
