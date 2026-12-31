/*
 * preflight_sim.c - run the start-up self test (app/src/preflight.c) on the
 * laptop, against the simulated drone AND a simulated FlySky transmitter.
 *
 * The self test uses blocking waits, so here the clock moves forward by
 * itself every time the code reads it (2 us per read), the physics steps
 * every 1 ms, and an iBUS frame arrives on "UART1" every 7 ms.
 *
 * Scenarios (argument 1):
 *   ok        transmitter on; sticks swept to both ends; motor test requested
 *   armon     arm switch left ON at power-up, turned off at t=8 s
 *   norc      transmitter off
 *   noimu     IMU not answering
 *   nobaro    barometer not answering: starts, but says that arming is refused
 *   zup       IMU reports Z up (+1 g flat) like a raw chip: must FAIL
 */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "hal_timer.h"
#include "hal_uart.h"
#include "hal_pwm.h"
#include "hal_spi.h"
#include "hal_i2c.h"
#include "imu.h"
#include "barometer.h"
#include "sim_plant.h"
#include "preflight.h"
#include "esc.h"

static const char *scenario = "ok";

/* ---------------- clock, physics, transmitter ---------------- */
static uint64_t now_us;
static uint64_t last_plant_us, last_frame_us;
static uint16_t motor_us[4] = { 1000, 1000, 1000, 1000 };
static uint8_t  rx[4096];
static uint32_t rx_head, rx_tail;
static uint16_t last_motor_seen[4];

static void rc_channels(uint16_t ch[14])
{
    double t = now_us / 1e6;
    for (int i = 0; i < 14; i++) ch[i] = 1500;
    ch[2] = 1000;                                  /* throttle down   */
    ch[4] = 1000;                                  /* AUX1 arm off    */
    ch[5] = 1000;                                  /* AUX2 off        */
    if (!strcmp(scenario, "armon") && t < 8.0) ch[4] = 2000;
    /* a person moving each stick to both ends, one after the other, 6.5-14.5 s */
    double k = t - 6.5;
    if (k > 0 && k < 8.0) {
        int which = (int)(k / 2.0);                 /* 0 roll,1 pitch,2 thr,3 yaw */
        double ph = (k - which * 2.0) / 2.0;        /* 0..1 within this stick     */
        int v = ph < 0.25 ? 1500 - (int)(ph * 4 * 500)
              : ph < 0.75 ? 1000 + (int)((ph - 0.25) * 2 * 1000)
              : 2000 - (int)((ph - 0.75) * 4 * 500);
        if (which == 2) v = ph < 0.5 ? 1000 + (int)(ph * 2 * 1000) : 2000 - (int)((ph - 0.5) * 2 * 1000);
        ch[which] = (uint16_t)v;
        if (k > 3.0 && k < 3.5) ch[4] = 2000;        /* flick the arm switch once */
    }
    if (!strcmp(scenario, "ok") && t > 16.0) ch[5] = 2000;  /* request motor test */
}

static void push_frame(void)
{
    uint16_t ch[14];
    uint8_t f[32];
    rc_channels(ch);
    f[0] = 0x20; f[1] = 0x40;
    for (int i = 0; i < 14; i++) { f[2 + 2*i] = ch[i] & 0xFF; f[3 + 2*i] = ch[i] >> 8; }
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < 30; i++) sum -= f[i];
    f[30] = sum & 0xFF; f[31] = sum >> 8;
    for (int i = 0; i < 32; i++) rx[(rx_head++) & 4095] = f[i];
}

static void advance(void)
{
    now_us += 2;
    while (now_us - last_plant_us >= 1000) {
        last_plant_us += 1000;
        sim_plant_set_motors(motor_us);
        sim_plant_step(0.001);
    }
    if (strcmp(scenario, "norc") && now_us - last_frame_us >= 7000) {
        last_frame_us = now_us;
        push_frame();
    }
}

/* ---------------- HAL ---------------- */
uint32_t hal_time_us(void) { advance(); return (uint32_t)now_us; }
uint64_t hal_time_ms(void) { advance(); return now_us / 1000U; }
int hal_timer_delay_ms(uint32_t ms) { uint64_t e = now_us + ms * 1000ULL; while (now_us < e) advance(); return 0; }
int hal_timer_delay_us(uint32_t us) { uint64_t e = now_us + us; while (now_us < e) advance(); return 0; }

int hal_uart_init(hal_uart_t u, const hal_uart_config_t *c) { (void)u; (void)c; return 0; }
int hal_uart_deinit(hal_uart_t u) { (void)u; return 0; }
int hal_uart_write(hal_uart_t u, const uint8_t *d, uint32_t n)
{ if (u == HAL_UART_0) fwrite(d, 1, n, stdout); return 0; }
int hal_uart_write_nb(hal_uart_t u, const uint8_t *d, uint32_t n)
{ (void)u; (void)d; return (int)n; }
uint32_t hal_uart_tx_pending(hal_uart_t u) { (void)u; return 0; }
int hal_uart_read(hal_uart_t u, uint8_t *d, uint32_t n, uint32_t t)
{
    (void)t;
    if (u != HAL_UART_1) return 0;
    uint32_t c = 0;
    while (c < n && rx_tail != rx_head) d[c++] = rx[(rx_tail++) & 4095];
    return (int)c;
}

int hal_pwm_init(hal_pwm_ch_t ch, const hal_pwm_config_t *c) { (void)ch; (void)c; return 0; }
int hal_pwm_deinit(hal_pwm_ch_t ch) { (void)ch; return 0; }
int hal_pwm_write(const uint32_t *p, uint32_t count)
{
    for (uint32_t i = 0; i < count && i < 4; i++) {
        motor_us[i] = (uint16_t)p[i];
        if (motor_us[i] != last_motor_seen[i]) {
            printf("      {sim: t=%.2fs motor %u -> %u us}\n", now_us / 1e6, i + 1, motor_us[i]);
            last_motor_seen[i] = motor_us[i];
        }
    }
    return 0;
}
int hal_pwm_set_auto_stop(uint32_t frames) { (void)frames; return 0; }
int hal_gpio_write(uint16_t pin, int level) { (void)pin; (void)level; return 0; }
int board_init(void) { return 0; }

/* ---------------- simulated sensors under the real driver names ---------------- */
int lsm6dso_init(hal_spi_bus_t b) { (void)b; return strcmp(scenario, "noimu") ? 0 : -3; }
int lsm6dso_update(void)
{
    imu_data_t d;
    if (!sim_plant_read_imu(&d)) return -1;
    if (!strcmp(scenario, "zup")) {          /* raw chip, z up, not mapped */
        d.accel_mg[1] = -d.accel_mg[1];   d.accel_mg[2] = -d.accel_mg[2];
        d.gyro_mdps[1] = -d.gyro_mdps[1]; d.gyro_mdps[2] = -d.gyro_mdps[2];
    }
    d.accel_raw[0] = (int16_t)(d.accel_mg[0] * 2);   /* plant leaves raw at 0 */
    d.timestamp_ms = (uint32_t)(now_us / 1000);
    d.valid = true;
    imu_publish(&d);
    return 0;
}
uint8_t lsm6dso_last_who_am_i(void) { return strcmp(scenario, "noimu") ? 0x6C : 0xFF; }
int mpu6050_init(hal_i2c_bus_t b) { (void)b; return -1; }
int mpu6050_update(void) { return -1; }
int mpu6050_calibrate(void) { return -1; }
uint8_t mpu6050_last_who_am_i(void) { return 0xFF; }
/* No I2C devices in the simulation (compass probes find nothing). */
int hal_i2c_init(hal_i2c_bus_t b, uint32_t f) { (void)b; (void)f; return 0; }
int hal_i2c_deinit(hal_i2c_bus_t b) { (void)b; return 0; }
void hal_i2c_set_limit_us(uint32_t us) { (void)us; }
int hal_i2c_xfer_start(hal_i2c_bus_t b, uint8_t a, const uint8_t *t, uint8_t *r, uint32_t n)
{ (void)b; (void)a; (void)t; (void)r; (void)n; return -1; }
int hal_i2c_xfer_result(hal_i2c_bus_t b) { (void)b; return -1; }
int hal_i2c_write(hal_i2c_bus_t b, uint8_t a, const uint8_t *d, uint32_t n)
{ (void)b; (void)a; (void)d; (void)n; return -1; }
int hal_i2c_read(hal_i2c_bus_t b, uint8_t a, uint8_t *d, uint32_t n)
{ (void)b; (void)a; (void)d; (void)n; return -1; }
int hal_i2c_write_read(hal_i2c_bus_t b, uint8_t a, const uint8_t *w, uint32_t wn,
                       uint8_t *r, uint32_t rn)
{ (void)b; (void)a; (void)w; (void)wn; (void)r; (void)rn; return -1; }
static bool sim_baro_ready, sim_baro_continuous;
static uint32_t sim_baro_last_poll_ms;
int bmp280_init(hal_spi_bus_t b)
{
    (void)b;
    if (!strcmp(scenario, "nobaro")) return -3;
    sim_baro_ready = true;
    sim_baro_continuous = false;
    sim_baro_last_poll_ms = 0;
    return 0;
}
int bmp280_update(void)
{
    barometer_data_t d;
    sim_baro_continuous = false;
    if (!sim_baro_ready || !sim_plant_read_baro(&d)) return -1;
    d.timestamp_ms = (uint32_t)hal_time_ms();
    d.valid = true;
    barometer_publish(&d);
    return 0;
}
int bmp280_start_continuous(void)
{
    if (!sim_baro_ready) return -1;
    sim_baro_continuous = true;
    sim_baro_last_poll_ms = (uint32_t)hal_time_ms();
    return 0;
}
int bmp280_poll(void)
{
    if (!sim_baro_ready || !sim_baro_continuous) return -1;
    uint32_t now_ms = (uint32_t)hal_time_ms();
    if ((uint32_t)(now_ms - sim_baro_last_poll_ms) < 45U) return 1;
    sim_baro_last_poll_ms = now_ms;
    barometer_data_t d;
    if (!sim_plant_read_baro(&d)) return -1;
    d.timestamp_ms = now_ms;
    d.valid = true;
    barometer_publish(&d);
    return 0;
}
uint8_t bmp280_last_chip_id(void) { return 0x58; }
bool bmp280_is_bme280(void) { return false; }
int hal_flash_read_id(uint8_t id[3]) { (void)id; return -1; }
int hal_flash_read(uint32_t a, uint8_t *b, uint32_t n) { (void)a; (void)b; (void)n; return -1; }
int hal_flash_erase_sector(uint32_t a) { (void)a; return -1; }
int hal_flash_program(uint32_t a, const uint8_t *d, uint32_t n)
{ (void)a; (void)d; (void)n; return -1; }
bool hal_flash_writable(uint32_t a, uint32_t n) { (void)a; (void)n; return false; }

int main(int argc, char **argv)
{
    if (argc > 1) scenario = argv[1];
    sim_plant_config_t cfg;
    sim_plant_default_config(&cfg);
    cfg.initial_alt_m = 0;
    sim_plant_init(&cfg);

    printf("##### scenario: %s #####\n", scenario);
    preflight_result_t r;
    preflight_run(&r);
    printf("##### ok_to_fly=%d  (finished at t=%.1f s) #####\n", r.ok_to_fly, now_us / 1e6);
    return 0;
}
