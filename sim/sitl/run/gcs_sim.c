/*
 * gcs_sim.c - the real flight code + GCS link running on the laptop in real
 * time, with its "USB serial port" on a pseudo-terminal. Lets you try the PC
 * ground-station tool (tools/lattice_gcs.py) with no board.
 *
 *   sh sim/sitl/run/build_gcs_sim.sh
 *   ./sim/sitl/run/gcs_sim            -> prints e.g.  serial port: /dev/pts/5
 *   python3 tools/lattice_gcs.py /dev/pts/5
 *
 * Simulated: drone physics + sensors (sim/sitl/sim_plant.c) and a FlySky
 * transmitter whose sticks move slowly on their own, so the RC bars move.
 * Real: orchestrator, control code, ESC driver, iBUS decoder, gcs_link.
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include "hal_timer.h"
#include "hal_uart.h"
#include "hal_pwm.h"
#include "hal_spi.h"
#include "hal_i2c.h"
#include "imu.h"
#include "barometer.h"
#include "sim_plant.h"
#include "orchestrator.h"
#include "gcs_link.h"

static int pty_fd = -1;
static uint64_t t0_us;
static uint16_t motor_us[4] = { 1000, 1000, 1000, 1000 };

/* ---------------- clock ---------------- */
static uint64_t real_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000U;
}
uint32_t hal_time_us(void) { return (uint32_t)(real_us() - t0_us); }
uint64_t hal_time_ms(void) { return (real_us() - t0_us) / 1000U; }
int hal_timer_delay_ms(uint32_t ms) { usleep(ms * 1000U); return 0; }
int hal_timer_delay_us(uint32_t us) { usleep(us); return 0; }

/* ---------------- fake transmitter on UART1 ---------------- */
static uint8_t  rc_rx[2048];
static uint32_t rc_head, rc_tail;
static uint64_t last_frame_us;

static void rc_generate(void)
{
    uint64_t now = real_us() - t0_us;
    if (now - last_frame_us < 7000) return;
    last_frame_us = now;
    double t = now / 1e6;
    uint16_t ch[14];
    for (int i = 0; i < 14; i++) ch[i] = 1500;
    ch[0] = (uint16_t)(1500 + 400 * sin(t * 0.9));
    ch[1] = (uint16_t)(1500 + 400 * sin(t * 0.7 + 1));
    ch[2] = 1000;                                  /* throttle down */
    ch[3] = (uint16_t)(1500 + 300 * sin(t * 0.5 + 2));
    ch[4] = 1000;                                  /* arm switch off */
    ch[5] = ((int)(t / 5) % 2) ? 2000 : 1000;      /* AUX2 toggles */
    uint8_t f[32];
    f[0] = 0x20; f[1] = 0x40;
    for (int i = 0; i < 14; i++) { f[2 + 2*i] = ch[i] & 0xFF; f[3 + 2*i] = ch[i] >> 8; }
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < 30; i++) sum -= f[i];
    f[30] = sum & 0xFF; f[31] = sum >> 8;
    for (int i = 0; i < 32; i++) rc_rx[(rc_head++) & 2047] = f[i];
}

/* ---------------- UART ---------------- */
int hal_uart_init(hal_uart_t u, const hal_uart_config_t *c) { (void)u; (void)c; return 0; }
int hal_uart_deinit(hal_uart_t u) { (void)u; return 0; }
int hal_uart_write(hal_uart_t u, const uint8_t *d, uint32_t n)
{
    if (u == HAL_UART_0 && pty_fd >= 0) {
        uint32_t off = 0;
        while (off < n) {
            ssize_t w = write(pty_fd, d + off, n - off);
            if (w <= 0) break;              /* nobody reading: drop */
            off += (uint32_t)w;
        }
    }
    return 0;
}
int hal_uart_write_nb(hal_uart_t u, const uint8_t *d, uint32_t n)
{ return hal_uart_write(u, d, n) == 0 ? (int)n : -1; }
uint32_t hal_uart_tx_pending(hal_uart_t u) { (void)u; return 0; }
int hal_uart_read(hal_uart_t u, uint8_t *d, uint32_t n, uint32_t t)
{
    (void)t;
    if (u == HAL_UART_0) {
        ssize_t r = read(pty_fd, d, n);
        return r > 0 ? (int)r : 0;
    }
    if (u == HAL_UART_1) {
        rc_generate();
        uint32_t c = 0;
        while (c < n && rc_tail != rc_head) d[c++] = rc_rx[(rc_tail++) & 2047];
        return (int)c;
    }
    return 0;
}

/* ---------------- PWM / GPIO / board ---------------- */
int hal_pwm_init(hal_pwm_ch_t ch, const hal_pwm_config_t *c) { (void)ch; (void)c; return 0; }
int hal_pwm_deinit(hal_pwm_ch_t ch) { (void)ch; return 0; }
int hal_pwm_write(const uint32_t *p, uint32_t count)
{
    for (uint32_t i = 0; i < count && i < 4; i++) motor_us[i] = (uint16_t)p[i];
    return 0;
}
int hal_pwm_set_auto_stop(uint32_t frames) { (void)frames; return 0; }
int hal_gpio_write(uint16_t pin, int level) { (void)pin; (void)level; return 0; }
int board_init(void) { return 0; }

/* ---------------- sensors under the real driver names ---------------- */
int lsm6dso_init(hal_spi_bus_t b) { (void)b; return 0; }
int lsm6dso_update(void)
{
    imu_data_t d;
    if (!sim_plant_read_imu(&d)) return -1;
    d.timestamp_ms = (uint32_t)hal_time_ms();
    d.valid = true;
    imu_publish(&d);
    return 0;
}
uint8_t lsm6dso_last_who_am_i(void) { return 0x6C; }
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
int hal_flash_read_id(uint8_t id[3]) { (void)id; return -1; }
int hal_flash_read(uint32_t a, uint8_t *b, uint32_t n) { (void)a; (void)b; (void)n; return -1; }
int hal_flash_erase_sector(uint32_t a) { (void)a; return -1; }
int hal_flash_program(uint32_t a, const uint8_t *d, uint32_t n)
{ (void)a; (void)d; (void)n; return -1; }
bool hal_flash_writable(uint32_t a, uint32_t n) { (void)a; (void)n; return false; }

/* ---------------- main ---------------- */
int main(int argc, char **argv)
{
    double run_s = (argc > 1) ? atof(argv[1]) : 0;   /* 0 = forever */

    pty_fd = posix_openpt(O_RDWR | O_NOCTTY);
    if (pty_fd < 0 || grantpt(pty_fd) || unlockpt(pty_fd)) { perror("pty"); return 1; }
    struct termios tio;
    int slave = open(ptsname(pty_fd), O_RDWR | O_NOCTTY);
    tcgetattr(slave, &tio); cfmakeraw(&tio); tcsetattr(slave, TCSANOW, &tio);
    close(slave);
    fcntl(pty_fd, F_SETFL, O_NONBLOCK);
    printf("serial port: %s\n", ptsname(pty_fd));
    printf("connect with:  python3 tools/lattice_gcs.py %s\n", ptsname(pty_fd));
    fflush(stdout);

    sim_plant_config_t cfg;
    sim_plant_default_config(&cfg);
    cfg.initial_alt_m = 0;
    sim_plant_init(&cfg);

    t0_us = real_us();
    orchestrator_init();
    gcs_link_init();

    uint64_t last_plant = 0;
    for (;;) {
        orchestrator_step();
        gcs_link_service();

        uint64_t now = real_us() - t0_us;
        while (now - last_plant >= 1000) {         /* physics at 1 kHz */
            last_plant += 1000;
            sim_plant_set_motors(motor_us);
            sim_plant_step(0.001);
        }
        if (run_s > 0 && now / 1e6 > run_s) break;
    }
    return 0;
}
