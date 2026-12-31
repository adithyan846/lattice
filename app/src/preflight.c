/***********************************************************************************
 * FILE ID         : preflight.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Start-up self test (pre-flight check). See preflight.h.
 *
 * Uses only the public driver APIs (esc, imu, barometer, ibus). No floats.
 * Every wait has a time limit, so a missing part can never hang the board.
 *
 *   >>> THE MOTOR TEST SPINS MOTORS. PROPS OFF. <<<
 *   It only starts when you flip AUX2 up on the transmitter during the
 *   10 s window, with throttle at zero and the arm switch (AUX1) off.
 ***********************************************************************************/

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "preflight.h"
#include "board.h"
#include "hal_uart.h"
#include "hal_timer.h"
#include "imu.h"
#include "compass.h"
#include "barometer.h"
#include "bmp280.h"
#include "ibus.h"
#include "esc.h"
#include "gps.h"
#include "m10q.h"
#include "events.h"
#include "tune_link.h"
#include "esp_link.h"
#include "orchestrator.h"

/* ============================================================================
 * SETTINGS
 * ========================================================================== */

/* Must match ORCH_RC_UART in orchestrator.c. */
#define PF_RC_UART                  BOARD_RC_UART

/* IMU: collect for this long; the board must be still and flat. */
#define PF_IMU_TIME_MS              1000U
#define PF_IMU_MIN_SAMPLES          100U        /* < 100 Hz = too slow for 500 Hz loop */
#define PF_ACCEL_MIN_MG             850         /* |a| must be 0.85 .. 1.15 g */
#define PF_ACCEL_MAX_MG             1150
/* The flight code (control/attitude.c) works in the FRD body frame:
 * x forward, y right, z DOWN. Lying flat, an IMU in that frame reads
 * Z = -1 g. A sensor reading Z = +1 g when flat is in a z-UP frame, and
 * the attitude filter would see the drone as upside down (roll ~180 deg). */
#define PF_ACCEL_FLAT_Z_MG          800
#define PF_GYRO_STILL_MDPS          10000       /* any axis above 10 dps = moving or bad */

/* Barometer */
#define PF_BARO_TIME_MS             1000U
#define PF_BARO_MIN_SAMPLES         5U
#define PF_BARO_MIN_PA              30000U      /* ~9 km altitude */
#define PF_BARO_MAX_PA              110000U
#define PF_BARO_MIN_TEMP_CC         (-2000)     /* -20 C */
#define PF_BARO_MAX_TEMP_CC         7000        /* +70 C */
#define PF_BARO_MAX_SPREAD_CM       200         /* 2 m of noise in 1 s = bad */

/* Receiver */
#define PF_RC_WAIT_MS               10000U
#define PF_RC_LOW_THROTTLE_US       1050U
#define PF_RC_SWITCH_ON_US          1500U
/* Hands-off, roll / pitch / yaw must rest this close to 1500 us.  Off-centre
 * trims command a tilt and a yaw spin with the sticks released (bench: 1592 /
 * 1428 / 1587 us = ~6 deg roll, ~4 deg pitch, ~16 deg/s yaw). */
#define PF_RC_CENTRE_TOL_US         40

/* Live stick test: every stick must reach both ends */
#define PF_STICK_TIME_MS            30000U      /* give up after 30 s */
#define PF_STICK_LOW_US             1100U
#define PF_STICK_HIGH_US            1900U
#define PF_STICK_PRINT_MS           150U

/* ESCs need to see 1000 us for a few seconds before they arm (beeps). */
#define PF_ESC_ARM_HOLD_MS          3000U

/* Motor test */
#define PF_MOTOR_WINDOW_MS          10000U      /* time to flip AUX2 */
#define PF_MOTOR_TEST_US            1100U       /* gentle spin */
#define PF_MOTOR_TEST_MS            1500U       /* per motor */
#define PF_MOTOR_GAP_MS             700U

/* ============================================================================
 * CONSOLE
 * ========================================================================== */

/* Every console write goes here: USB text, plus TEXT frames for the app /
 * ESP32 logger so the self-test can be followed without a USB cable. */
/* Start-up text goes to the app / ESP32 only while preflight_run() runs.
 * The fault loop repeats the summary every few seconds for a plain serial
 * terminal; sending those repeats too would only fill the ESP32's start-up
 * store with copies (the app already shows NOT_SAFE and the reasons). */
static bool g_text_to_link = false;

static void con_write(const char *s, uint32_t len)
{
    hal_uart_write(HAL_UART_0, (const uint8_t *)s, len);
    if (g_text_to_link)
        tune_link_text(s, len);
}

static void pr(const char *s)
{
    con_write(s, (uint32_t)strlen(s));
}

static void pr_i32(int32_t v)
{
    char buf[12];
    int i = 0;
    uint32_t u = (v < 0) ? (uint32_t)(-(int64_t)v) : (uint32_t)v;

    if (v < 0)
        pr("-");
    do
    {
        buf[i++] = (char)('0' + (u % 10U));
        u /= 10U;
    } while (u > 0U);
    while (i > 0)
        con_write(&buf[--i], 1U);
}

static void pr_hex8(uint8_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    char t[2] = { hex[v >> 4], hex[v & 15U] };
    con_write(t, 2U);
}

static const char *status_text(preflight_status_t s)
{
    switch (s)
    {
    case PREFLIGHT_PASS: return "PASS";
    case PREFLIGHT_WARN: return "WARN";
    case PREFLIGHT_FAIL: return "FAIL";
    default:             return "skip";
    }
}

static void pr_result(const char *name, preflight_status_t s, const char *why)
{
    pr("  [");
    pr(status_text(s));
    pr("] ");
    pr(name);
    if (why != NULL && why[0] != '\0')
    {
        pr(" - ");
        pr(why);
    }
    pr("\r\n");
}

/* ============================================================================
 * TIME
 * ========================================================================== */

/* Every wait loop of the self-test reads the clock through here, so this is
 * also where the tuner link gets serviced while the checks run. */
static uint32_t now_ms(void)
{
    tune_link_startup_poll();
    return (uint32_t)hal_time_ms();
}

static bool elapsed(uint32_t start, uint32_t ms)
{
    return (uint32_t)(now_ms() - start) >= ms;
}

/* Busy wait that keeps the receiver decoder fed (iBUS bytes arrive
 * continuously and the UART only buffers a few). */
static void wait_ms(uint32_t ms, bool rc_running)
{
    uint32_t start = now_ms();
    while (!elapsed(start, ms))
    {
        if (rc_running)
            (void)ibus_update();
    }
}

/* ============================================================================
 * 1. ESC
 * ========================================================================== */

static preflight_status_t check_esc(bool init_ok)
{
    pr("\r\n[1/5] ESC outputs\r\n");

    if (!init_ok || !esc_is_ready())
    {
        pr_result("ESC", PREFLIGHT_FAIL, "PWM setup failed, motors cannot be driven");
        return PREFLIGHT_FAIL;
    }

    pr_result("ESC", PREFLIGHT_PASS, "4 outputs at 1000 us (motors stopped)");
    return PREFLIGHT_PASS;
}

/* ============================================================================
 * 2. IMU
 * ========================================================================== */

static preflight_status_t check_imu(void)
{
    pr("\r\n[2/5] IMU - keep the drone FLAT and STILL\r\n");

    if (imu_init() != 0)
    {
        pr("  last ID read: 0x");
        pr_hex8(imu_last_device_id());
        pr(" (0x00 / 0xFF usually = wiring: MISO, CS, power or GND)\r\n");
        pr_result("IMU", PREFLIGHT_FAIL, "no LSM6DSO or MPU6050 found");
        return PREFLIGHT_FAIL;
    }

    pr("  found ");
    pr(imu_device_name());
    pr(", ID 0x");
    pr_hex8(imu_last_device_id());
    pr("\r\n");

    uint32_t samples = 0;
    int64_t sum_a[3] = { 0, 0, 0 };
    int32_t max_g = 0;
    int32_t first_ax = 0;
    bool varies = false;

    uint32_t start = now_ms();
    while (!elapsed(start, PF_IMU_TIME_MS))
    {
        if (imu_update() != 0)
            continue;

        imu_data_t d;
        if (!imu_get_latest(&d) || !d.valid)
            continue;

        if (samples == 0)
            first_ax = d.accel_raw[0];
        else if (d.accel_raw[0] != first_ax)
            varies = true;

        for (int i = 0; i < 3; i++)
        {
            sum_a[i] += d.accel_mg[i];
            int32_t g = d.gyro_mdps[i] < 0 ? -d.gyro_mdps[i] : d.gyro_mdps[i];
            if (g > max_g)
                max_g = g;
        }
        samples++;
    }

    pr("  samples in 1 s: ");
    pr_i32((int32_t)samples);
    pr("\r\n");

    if (samples == 0)
    {
        pr_result("IMU", PREFLIGHT_FAIL, "found but sends no data");
        return PREFLIGHT_FAIL;
    }

    int32_t ax = (int32_t)(sum_a[0] / (int64_t)samples);
    int32_t ay = (int32_t)(sum_a[1] / (int64_t)samples);
    int32_t az = (int32_t)(sum_a[2] / (int64_t)samples);
    int64_t mag2 = (int64_t)ax * ax + (int64_t)ay * ay + (int64_t)az * az;

    pr("  accel [mg] x=");
    pr_i32(ax);
    pr(" y=");
    pr_i32(ay);
    pr(" z=");
    pr_i32(az);
    pr("   max gyro [mdps] ");
    pr_i32(max_g);
    pr("\r\n");

    if (!varies && samples > 10)
    {
        pr_result("IMU", PREFLIGHT_FAIL, "values never change (stuck sensor or bus)");
        return PREFLIGHT_FAIL;
    }
    if (mag2 < (int64_t)PF_ACCEL_MIN_MG * PF_ACCEL_MIN_MG ||
        mag2 > (int64_t)PF_ACCEL_MAX_MG * PF_ACCEL_MAX_MG)
    {
        pr_result("IMU", PREFLIGHT_FAIL, "gravity is not ~1 g (scale or sensor fault)");
        return PREFLIGHT_FAIL;
    }

    preflight_status_t s = PREFLIGHT_PASS;

    if (samples < PF_IMU_MIN_SAMPLES)
    {
        pr_result("IMU rate", PREFLIGHT_WARN, "below 100 Hz, too slow for flight");
        s = PREFLIGHT_WARN;
    }
    if (max_g > PF_GYRO_STILL_MDPS)
    {
        pr_result("IMU still", PREFLIGHT_WARN, "rotation seen: was the drone moved?");
        s = PREFLIGHT_WARN;
    }
    if (az >= PF_ACCEL_FLAT_Z_MG)
    {
        pr("  Z reads +1 g when flat, but the flight code expects Z DOWN (FRD):\r\n"
           "  attitude would read ~180 deg and the drone would flip.\r\n"
           "  Fix: map the IMU axes to FRD (x fwd, y right, z down) in imu.c.\r\n");
        pr_result("IMU axes", PREFLIGHT_FAIL, "IMU frame does not match flight code");
        return PREFLIGHT_FAIL;
    }
    if (az > -PF_ACCEL_FLAT_Z_MG)
    {
        pr_result("IMU level", PREFLIGHT_WARN,
                  "gravity not on Z: drone not flat, or IMU mounted on its side");
        s = PREFLIGHT_WARN;
    }

    if (s == PREFLIGHT_PASS)
        pr_result("IMU", PREFLIGHT_PASS, "data OK, ~1 g, still and level");
    return s;
}

/* ============================================================================
 * 3. BAROMETER
 * ========================================================================== */

static preflight_status_t check_baro(void)
{
    pr("\r\n[3/5] Barometer\r\n");

    int ret = barometer_init();
    if (ret != 0)
    {
        /* One retry: the sensor may still be powering up. */
        wait_ms(20, false);
        ret = barometer_init();
    }
    uint8_t id = bmp280_last_chip_id();
    if (ret != 0)
    {
        pr("  init code ");
        pr_i32(ret);
        pr(", chip ID read 0x");
        pr_hex8(id);
        if (id == 0x00 || id == 0xFF)
            pr(" -> nothing answering on SPI" PORT_TEXT(PORT_BARO_SPI) ": check MISO, MOSI, SCK,\r\n"
               "     CS on SPI" PORT_TEXT(PORT_BARO_SPI) "CSN, 3.3 V and GND; CSB must not be tied high\r\n"
               "     and SDO must not float\r\n");
        else if (ret == BMP280_ERR_CHIP_ID)
            pr(" -> a chip answers but it is not a BMP280/BME280\r\n");
        else
            pr(" -> chip found, but reset / calibration / setup failed\r\n");
        pr_result("Barometer", PREFLIGHT_FAIL,
                  ORCH_ARM_NEEDS_BARO
                  ? "BMP280 not working: ARMING WILL BE REFUSED until it answers"
                  : "BMP280 not working (no altitude hold; hard landing if the radio is lost)");
        return PREFLIGHT_FAIL;
    }

    pr("  found ");
    pr(bmp280_is_bme280() ? "BME280" : "BMP280");
    pr(", chip ID 0x");
    pr_hex8(id);
    pr("\r\n");

    uint32_t samples = 0;
    int32_t min_alt = 0, max_alt = 0;
    barometer_data_t last;
    memset(&last, 0, sizeof(last));

    uint32_t start = now_ms();
    uint32_t next = start;
    while (!elapsed(start, PF_BARO_TIME_MS))
    {
        if ((int32_t)(now_ms() - next) < 0)
            continue;
        next += 20U;

        if (barometer_update() != 0)
            continue;

        barometer_data_t d;
        if (!barometer_get_latest(&d) || !d.valid)
            continue;

        if (samples == 0 || d.altitude_cm < min_alt)
            min_alt = d.altitude_cm;
        if (samples == 0 || d.altitude_cm > max_alt)
            max_alt = d.altitude_cm;
        last = d;
        samples++;
    }

    if (samples < PF_BARO_MIN_SAMPLES)
    {
        pr_result("Barometer", PREFLIGHT_FAIL, "found but sends too little data");
        return PREFLIGHT_FAIL;
    }

    pr("  pressure ");
    pr_i32((int32_t)last.pressure_pa);
    pr(" Pa, temp ");
    pr_i32(last.temperature_centi_c / 100);
    pr(" C, altitude noise ");
    pr_i32(max_alt - min_alt);
    pr(" cm over 1 s\r\n");

    if (last.pressure_pa < PF_BARO_MIN_PA || last.pressure_pa > PF_BARO_MAX_PA ||
        last.temperature_centi_c < PF_BARO_MIN_TEMP_CC ||
        last.temperature_centi_c > PF_BARO_MAX_TEMP_CC)
    {
        pr_result("Barometer", PREFLIGHT_FAIL, "values out of range (calibration data?)");
        return PREFLIGHT_FAIL;
    }
    if (max_alt - min_alt > PF_BARO_MAX_SPREAD_CM)
    {
        pr_result("Barometer", PREFLIGHT_WARN, "very noisy (airflow on the sensor?)");
        return PREFLIGHT_WARN;
    }

    pr_result("Barometer", PREFLIGHT_PASS, "");
    return PREFLIGHT_PASS;
}

/* ============================================================================
 * 3b. GPS  (information only: nothing in flight control uses it yet)
 * ========================================================================== */

#define PF_GPS_WAIT_MS              2000U

static preflight_status_t check_gps(void)
{
    if (!gps_enabled())
    {
        pr("\r\n[3b] GPS\r\n");
        pr_result(PORT_ESP_UART == 2 ? "GPS off (UART2 used by ESP32)"
                                     : "GPS off (no port in board/ports.h)", PREFLIGHT_SKIP, "");
        return PREFLIGHT_SKIP;
    }

    pr("\r\n[3b] GPS (u-blox SAM-M10Q on UART" PORT_TEXT(PORT_GPS_UART) ")\r\n");

    int ret = gps_init();
    if (ret != 0)
    {
        pr("  init code ");
        pr_i32(ret);
        if (ret == M10Q_ERR_NO_ACK)
        {
            pr(" - the module sends NMEA at ");
            pr_i32((int32_t)gps_baud());
            pr(" baud but never answered our setup:\r\n"
               "     the board UART" PORT_TEXT(PORT_GPS_UART) " TX -> GPS RX wire is missing or swapped\r\n");
        }
        else if (ret == M10Q_ERR_NAK)
            pr(" - the module rejected the configuration\r\n");
        else
            pr(" - nothing at 38400/9600/115200/57600 baud: check GPS TX -> UART" PORT_TEXT(PORT_GPS_UART) " RX,\r\n"
               "     GPS RX -> UART" PORT_TEXT(PORT_GPS_UART) " TX, power (VCC) and GND\r\n");
        pr_result("GPS", PREFLIGHT_WARN, "not working (not needed to fly yet)");
        return PREFLIGHT_WARN;
    }

    pr("  found at ");
    pr_i32((int32_t)gps_baud());
    pr(" baud, configured for UBX NAV-PVT at 5 Hz\r\n");

    gps_data_t d;
    bool have = false;
    uint32_t start = now_ms();
    while (!elapsed(start, PF_GPS_WAIT_MS))
    {
        (void)gps_update();
        if (gps_get_latest(&d))
            have = true;
    }

    if (!have)
    {
        pr_result("GPS", PREFLIGHT_WARN, "configured, but no position messages arrive");
        return PREFLIGHT_WARN;
    }

    pr("  fix ");
    pr(gps_fix_name(d.fix));
    pr(", satellites ");
    pr_i32(d.num_sv);
    if (d.fix >= GPS_FIX_2D)
    {
        pr(", accuracy ");
        pr_i32((int32_t)(d.h_acc_mm / 10U));
        pr(" cm");
    }
    pr("\r\n");

    if (d.fix < GPS_FIX_3D || !d.fix_ok)
    {
        pr_result("GPS", PREFLIGHT_WARN,
                  "no 3D fix yet (needs open sky; first fix can take 30 s+)");
        return PREFLIGHT_WARN;
    }

    pr_result("GPS", PREFLIGHT_PASS, "3D fix");
    return PREFLIGHT_PASS;
}

/* ============================================================================
 * 3c. COMPASS  (magnetometer on the GPS module)
 * ========================================================================== */

#define PF_COMPASS_WAIT_MS          500U

static preflight_status_t check_compass(void)
{
    pr("\r\n[3c] Compass (magnetometer on GPS module, I2C" PORT_TEXT(PORT_COMPASS_I2C) ")\r\n");

    int ret = compass_init();
    if (ret != COMPASS_OK)
    {
        pr("  init code ");
        pr_i32(ret);
        pr(" - no IST8310 (0x0C/0x0E), QMC5883L (0x0D), HMC5883L (0x1E)\r\n"
           "     or LIS3MDL (0x1C/0x1E) answered on I2C" PORT_TEXT(PORT_COMPASS_I2C) ": check SDA/SCL wiring,\r\n"
           "     power and GND\r\n");
        pr_result("Compass", PREFLIGHT_WARN, "not found (not needed to fly yet)");
        return PREFLIGHT_WARN;
    }

    pr("  found ");
    pr(compass_device_name());
    pr(" on I2C" PORT_TEXT(PORT_COMPASS_I2C) ", ID 0x");
    pr_hex8(compass_last_device_id());
    pr("\r\n");

    compass_data_t d;
    bool have = false;
    uint32_t start = now_ms();
    while (!elapsed(start, PF_COMPASS_WAIT_MS))
    {
        int r = compass_update();
        if (r == 0 && compass_get_latest(&d) && d.valid)
            have = true;
        wait_ms(10, false);
    }

    if (!have)
    {
        pr_result("Compass", PREFLIGHT_WARN, "configured, but no data arrived");
        return PREFLIGHT_WARN;
    }

    pr("  magnetic field [mG] X=");
    pr_i32(d.mag_mg[0]);
    pr(" Y=");
    pr_i32(d.mag_mg[1]);
    pr(" Z=");
    pr_i32(d.mag_mg[2]);
    pr(", heading ");
    pr_i32(d.heading_cdeg / 100);
    pr(".");
    int32_t frac = d.heading_cdeg % 100;
    pr_i32(frac / 10);
    pr_i32(frac % 10);
    pr(" deg\r\n");

    pr_result("Compass", PREFLIGHT_PASS, "reading");
    return PREFLIGHT_PASS;
}

/* ============================================================================
 * 3d. ESP32 LINK  (Wi-Fi + flight log; the drone flies without it)
 * ========================================================================== */

#define PF_ESP_WAIT_MS              2000U

static preflight_status_t check_esp(void)
{
    pr("\r\n[3d] ESP32 link\r\n");

    if (!ESP_LINK_FITTED)
    {
        pr_result("ESP32 off (no port in board/ports.h)", PREFLIGHT_SKIP, "");
        return PREFLIGHT_SKIP;
    }
    if (PORT_ESP_I2C == PORT_NONE)
    {
        pr_result("ESP32 on UART" PORT_TEXT(PORT_ESP_UART), PREFLIGHT_SKIP,
                  "port open; this check cannot tell if it answers");
        return PREFLIGHT_SKIP;
    }

    uint32_t start = now_ms();
    while (!esp_link_up() && !elapsed(start, PF_ESP_WAIT_MS))
    {
    }
    if (!esp_link_up())
    {
        pr_result("ESP32 on I2C" PORT_TEXT(PORT_ESP_I2C), PREFLIGHT_WARN,
                  "no answer: no Wi-Fi data and no flight log (check SDA, SCL, power, GND)");
        return PREFLIGHT_WARN;
    }
    pr_result("ESP32 on I2C" PORT_TEXT(PORT_ESP_I2C), PREFLIGHT_PASS, "connected");
    return PREFLIGHT_PASS;
}

/* ============================================================================
 * 4. RECEIVER
 * ========================================================================== */

static void pr_channels(void)
{
    static const char *names[6] = { "roll", "pitch", "thr", "yaw", "aux1", "aux2" };
    pr("  ");
    for (uint8_t c = 0; c < 6; c++)
    {
        pr(names[c]);
        pr("=");
        pr_i32(ibus_read_channel(c));
        pr(" ");
    }
    pr("\r\n");
}

static bool rc_link(void)
{
    return ibus_link_ok(now_ms());
}

static bool rc_switch_on(uint8_t ch)
{
    return ibus_read_channel(ch) > PF_RC_SWITCH_ON_US;
}

static preflight_status_t check_rc(bool *rc_running)
{
    pr("\r\n[4/5] Receiver (transmitter ON, throttle DOWN, arm switch OFF)\r\n");

    *rc_running = false;
    if (ibus_init(PF_RC_UART) != IBUS_OK)
    {
        pr_result("Receiver", PREFLIGHT_FAIL, "UART for the receiver failed to start");
        return PREFLIGHT_FAIL;
    }
    *rc_running = true;

    uint32_t start = now_ms();
    while (!rc_link() && !elapsed(start, PF_RC_WAIT_MS))
        (void)ibus_update();

    if (!rc_link())
    {
        pr("  no live link in 10 s: frames ");
        pr_i32((int32_t)ibus_frame_count());
        pr(", failsafe frames ");
        pr_i32((int32_t)ibus_failsafe_frame_count());
        pr(", bad checksums ");
        pr_i32((int32_t)ibus_bad_checksum_count());
        pr("\r\n");
        if (ibus_failsafe_frame_count() > 0U)
            pr("  The receiver is in FAILSAFE: it gets no transmitter signal.\r\n"
               "  Transmitter on? Bound (receiver LED solid, not blinking)?\r\n");
        else
            pr("  Check: transmitter on, receiver bound (LED solid),\r\n"
               "  i-BUS output selected, signal wire on UART" PORT_TEXT(PORT_RC_UART) " RX, common GND.\r\n");
        pr_result("Receiver", PREFLIGHT_FAIL, "no signal");
        return PREFLIGHT_FAIL;
    }

    wait_ms(100, true);
    pr_channels();

    preflight_status_t s = PREFLIGHT_PASS;

    /* Stick centres (sticks released), averaged over 0.5 s so one bump or
     * one noisy frame does not fail the check. */
    {
        static const uint8_t ch[3] = { IBUS_CH_ROLL, IBUS_CH_PITCH, IBUS_CH_YAW };
        static const char *const nm[3] = { "roll", "pitch", "yaw" };
        int32_t sum[3] = { 0, 0, 0 };
        int32_t n = 0;
        uint32_t t0 = now_ms(), last = 0;
        while (!elapsed(t0, 500U))
        {
            (void)ibus_update();
            uint32_t f = ibus_frame_count();
            if (f != last)
            {
                last = f;
                for (int i = 0; i < 3; i++)
                    sum[i] += (int32_t)ibus_read_channel(ch[i]);
                n++;
            }
        }
        bool off = false;
        for (int i = 0; i < 3 && n > 0; i++)
        {
            int32_t avg = sum[i] / n;
            int32_t d = avg - 1500;
            if (d > PF_RC_CENTRE_TOL_US || d < -PF_RC_CENTRE_TOL_US)
            {
                pr("  ");
                pr(nm[i]);
                pr(" rests at ");
                pr_i32(avg);
                pr(" us (average over 0.5 s, should be 1500 +/- 40)\r\n");
                off = true;
            }
        }
        if (off)
        {
            pr("  Let go of the sticks and centre the transmitter TRIMS (or sub-trims)\r\n"
               "  until roll, pitch and yaw read ~1500. Off-centre = the drone leans\r\n"
               "  and spins by itself.\r\n");
            pr_result("Receiver", PREFLIGHT_FAIL, "stick centres off - fix trims");
            return PREFLIGHT_FAIL;
        }
    }

    if (ibus_read_channel(IBUS_CH_THROTTLE) > PF_RC_LOW_THROTTLE_US)
    {
        pr_result("Throttle", PREFLIGHT_WARN, "not at the bottom");
        s = PREFLIGHT_WARN;
    }

    /* Safety: never hand over to flight control with the arm switch already
     * on, or the drone would arm the moment calibration finishes. */
    if (rc_switch_on(IBUS_CH_AUX1))
    {
        pr("  ARM SWITCH (AUX1) IS ON - turn it OFF to continue...\r\n");
        uint32_t last = now_ms();
        while (rc_link() && rc_switch_on(IBUS_CH_AUX1))
        {
            (void)ibus_update();
            if (elapsed(last, 2000U))
            {
                last = now_ms();
                pr("  waiting for arm switch OFF\r\n");
            }
        }
        if (!rc_link())
        {
            pr_result("Receiver", PREFLIGHT_FAIL, "signal lost while waiting");
            return PREFLIGHT_FAIL;
        }
        pr("  arm switch OFF\r\n");
    }

    if (s == PREFLIGHT_PASS)
        pr_result("Receiver", PREFLIGHT_PASS, "link up, throttle low, arm switch off");
    return s;
}


/* ============================================================================
 * 4b. LIVE STICK TEST - move the real sticks, watch the values change
 * ========================================================================== */

/* 21-character bar: 1000 us = far left, 1500 = centre '|', 2000 = far right */
static void pr_bar(uint16_t us)
{
    char bar[24];
    int32_t pos = ((int32_t)us - 1000) / 50;          /* 0..20 */
    if (pos < 0)  pos = 0;
    if (pos > 20) pos = 20;
    bar[0] = '[';
    for (int i = 0; i < 21; i++)
        bar[1 + i] = (i == pos) ? '#' : (i == 10 ? '|' : '-');
    bar[22] = ']';
    bar[23] = '\0';
    pr(bar);
}

static void pr_us4(uint16_t us)
{
    if (us < 1000) pr(" ");
    pr_i32(us);
}

static preflight_status_t check_sticks(void)
{
    static const char *const stick_name[4] = { "ROLL ", "PITCH", "THROT", "YAW  " };
    static const char *const how[4] =
    {
        "right stick LEFT and RIGHT",
        "right stick UP and DOWN",
        "left stick UP and DOWN",
        "left stick LEFT and RIGHT",
    };

    pr("\r\n[4b] Live stick test - move every stick to BOTH ends.\r\n"
       "     The bars follow your sticks. Ends reached are ticked.\r\n"
       "     Finishes when all four sticks are done (or after 30 s).\r\n"
       "     PROPS OFF: motors are not driven during this test.\r\n");
    for (int c = 0; c < 4; c++)
    {
        pr("       ");
        pr(stick_name[c]);
        pr(": ");
        pr(how[c]);
        pr("\r\n");
    }

    bool low_seen[4]  = { false, false, false, false };
    bool high_seen[4] = { false, false, false, false };
    bool aux_prev[2];
    aux_prev[0] = rc_switch_on(IBUS_CH_AUX1);
    aux_prev[1] = rc_switch_on(IBUS_CH_AUX2);

    uint32_t start = now_ms();
    uint32_t last_print = 0;

    for (;;)
    {
        (void)ibus_update();

        if (!rc_link())
        {
            pr("\r\n");
            pr_result("Sticks", PREFLIGHT_FAIL, "receiver signal lost during the test");
            return PREFLIGHT_FAIL;
        }

        bool all_done = true;
        for (uint8_t c = 0; c < 4; c++)
        {
            uint16_t v = ibus_read_channel(c);
            if (v < PF_STICK_LOW_US)  low_seen[c]  = true;
            if (v > PF_STICK_HIGH_US) high_seen[c] = true;
            if (!low_seen[c] || !high_seen[c])
                all_done = false;
        }

        /* Switch changes get their own line, so they are easy to spot. */
        for (uint8_t a = 0; a < 2; a++)
        {
            bool on = rc_switch_on((uint8_t)(IBUS_CH_AUX1 + a));
            if (on != aux_prev[a])
            {
                aux_prev[a] = on;
                pr("\r\n  >> AUX");
                pr_i32(a + 1);
                pr(on ? " switched ON" : " switched OFF");
                pr(a == 0 ? " (arm switch)\r\n" : " (motor test switch)\r\n");
            }
        }

        if (elapsed(last_print, PF_STICK_PRINT_MS) || all_done)
        {
            last_print = now_ms();
            /* One line per update, all four sticks. \r keeps minicom tidy. */
            pr("\r");
            for (uint8_t c = 0; c < 4; c++)
            {
                uint16_t v = ibus_read_channel(c);
                pr(stick_name[c]);
                pr(" ");
                pr_us4(v);
                pr(" ");
                pr(low_seen[c]  ? "v" : ".");
                pr(high_seen[c] ? "^" : ".");
                pr("  ");
            }
            pr("AUX1 ");
            pr(rc_switch_on(IBUS_CH_AUX1) ? "ON " : "off");
            pr(" AUX2 ");
            pr(rc_switch_on(IBUS_CH_AUX2) ? "ON " : "off");
            pr("   ");
        }

        if (all_done)
        {
            pr("\r\n");
            for (uint8_t c = 0; c < 4; c++)
            {
                pr("  ");
                pr(stick_name[c]);
                pr(" ");
                pr_bar(ibus_read_channel(c));
                pr("\r\n");
            }
            pr_result("Sticks", PREFLIGHT_PASS, "all four sticks reach both ends");
            return PREFLIGHT_PASS;
        }

        if (elapsed(start, PF_STICK_TIME_MS))
        {
            pr("\r\n  not reached:");
            for (uint8_t c = 0; c < 4; c++)
            {
                if (!low_seen[c])  { pr(" "); pr(stick_name[c]); pr("-low"); }
                if (!high_seen[c]) { pr(" "); pr(stick_name[c]); pr("-high"); }
            }
            pr("\r\n  (check transmitter end points / trims, or move the sticks fully)\r\n");
            pr_result("Sticks", PREFLIGHT_WARN, "some stick ends never reached");
            return PREFLIGHT_WARN;
        }
    }
}

/* ============================================================================
 * 5. MOTOR TEST (optional, props off)
 * ========================================================================== */

/* Motor positions as the mixer expects them (control/mixer.c, Quad-X):
 * ESC output 0..3 = M1..M4. */
static const char *const motor_pos[4] =
{
    "M1 rear-right  - should spin CLOCKWISE (seen from above)",
    "M2 front-right - should spin COUNTER-clockwise",
    "M3 rear-left   - should spin COUNTER-clockwise",
    "M4 front-left  - should spin CLOCKWISE",
};

/* True if the test must stop right now. */
static bool motor_abort(void)
{
    (void)ibus_update();
    return !rc_link() ||
           !rc_switch_on(IBUS_CH_AUX2) ||
           rc_switch_on(IBUS_CH_AUX1) ||
           ibus_read_channel(IBUS_CH_THROTTLE) > PF_RC_LOW_THROTTLE_US;
}

static preflight_status_t check_motors(bool rc_ok, bool esc_ok, uint32_t esc_start_ms)
{
    pr("\r\n[5/5] Motor test (optional)\r\n");

    if (!rc_ok || !esc_ok)
    {
        pr_result("Motors", PREFLIGHT_SKIP, "needs working receiver and ESCs");
        return PREFLIGHT_SKIP;
    }

    /* AUX2 must be seen OFF first, so a switch left on cannot start it. */
    if (rc_switch_on(IBUS_CH_AUX2))
    {
        pr_result("Motors", PREFLIGHT_SKIP, "AUX2 was already on at start-up");
        return PREFLIGHT_SKIP;
    }

    pr("  *** PROPS OFF ***  Flip AUX2 ON within 10 s to spin each motor.\r\n"
       "  Flip AUX2 OFF, arm switch ON, or throttle UP stops it at once.\r\n");

    uint32_t start = now_ms();
    while (!rc_switch_on(IBUS_CH_AUX2))
    {
        (void)ibus_update();
        if (elapsed(start, PF_MOTOR_WINDOW_MS) || !rc_link())
        {
            pr_result("Motors", PREFLIGHT_SKIP, "not requested");
            return PREFLIGHT_SKIP;
        }
    }

    /* Give the ESCs their arming time at 1000 us. */
    while (!elapsed(esc_start_ms, PF_ESC_ARM_HOLD_MS))
        (void)ibus_update();

    for (uint8_t m = 0; m < ESC_MOTOR_COUNT; m++)
    {
        pr("  spinning ");
        pr(motor_pos[m]);
        pr("\r\n");

        esc_write_all(ESC_MIN_US);
        esc_set_pulse_us(m, PF_MOTOR_TEST_US);

        uint32_t t = now_ms();
        while (!elapsed(t, PF_MOTOR_TEST_MS))
        {
            if (motor_abort())
            {
                esc_disarm();
                pr_result("Motors", PREFLIGHT_WARN, "test stopped from the transmitter");
                return PREFLIGHT_WARN;
            }
        }

        esc_write_all(ESC_MIN_US);
        t = now_ms();
        while (!elapsed(t, PF_MOTOR_GAP_MS))
            (void)ibus_update();
    }

    esc_disarm();
    pr("  Check: did each motor spin at the position and direction printed?\r\n"
       "  Flip AUX2 back OFF.\r\n");
    pr_result("Motors", PREFLIGHT_PASS, "all four driven (check order/direction by eye)");
    return PREFLIGHT_PASS;
}

/* ============================================================================
 * PUBLIC
 * ========================================================================== */

void preflight_print_summary(const preflight_result_t *r)
{
    pr("\r\n========== PRE-FLIGHT SUMMARY ==========\r\n");
    pr_result("ESC outputs", r->esc, "");
    pr_result("IMU        ", r->imu, "");
    pr_result("Barometer  ", r->baro, "");
    pr_result("GPS        ", r->gps, "");
    pr_result("Compass    ", r->compass, "");
    pr_result("ESP32 link ", r->esp, "");
    pr_result("Receiver   ", r->rc, "");
    pr_result("Sticks     ", r->sticks, "");
    pr_result("Motor test ", r->motors, "");
    pr(r->ok_to_fly ? ">>> READY: starting flight control (motors stay off until armed)\r\n"
                    : ">>> NOT SAFE TO FLY: fix the FAIL items. Motors held at 1000 us.\r\n");
    if (r->ok_to_fly && r->baro == PREFLIGHT_FAIL && ORCH_ARM_NEEDS_BARO)
        pr(">>> BUT: no arming while the barometer sends no data.\r\n");
    pr("========================================\r\n");
}

/* Progress for the app: which check runs, what has FAILed so far. */
static void step(uint8_t n, const preflight_result_t *r)
{
    tune_link_startup_step(n,
        (uint8_t)((r->esc  == PREFLIGHT_FAIL ? TL_FAIL_ESC  : 0U) |
                  (r->imu  == PREFLIGHT_FAIL ? TL_FAIL_IMU  : 0U) |
                  (r->baro == PREFLIGHT_FAIL ? TL_FAIL_BARO : 0U) |
                  (r->rc   == PREFLIGHT_FAIL ? TL_FAIL_RC   : 0U)));
}

/* One event per check.  `fail_sev` is used for FAIL; WARN is a warning. */
static void report(uint8_t item, preflight_status_t st, ev_severity_t fail_sev)
{
    ev_severity_t sev = (st == PREFLIGHT_FAIL) ? (fail_sev == EV_INFO ? EV_WARNING : fail_sev)
                      : (st == PREFLIGHT_WARN) ? EV_WARNING : EV_INFO;
    events_post(sev, EV_SELFTEST_ITEM, item, (int32_t)st);
}

void preflight_run(preflight_result_t *r)
{
    memset(r, 0, sizeof(*r));

    /* Motors safe before anything else, even before the console. */
    uint32_t esc_start = now_ms();
    bool esc_early = (esc_init() == ESC_OK);

    (void)board_init();
    hal_uart_config_t cfg = { .baud_rate = 115200, .data_bits = 8,
                              .stop_bits = 1, .parity = false };
    hal_uart_init(HAL_UART_0, &cfg);
    tune_link_begin_startup();      /* app / ESP32 see the checks from here on */
    g_text_to_link = true;

    pr("\r\n========================================\r\n");
    pr("Lattice PRE-FLIGHT CHECK\r\n");
    pr("========================================\r\n");

    step(1U, r);
    r->esc = check_esc(esc_early);
    report(1U, r->esc, r->esc == PREFLIGHT_FAIL ? EV_ERROR : EV_INFO);

    step(2U, r);
    r->imu  = check_imu();
    report(2U, r->imu, r->imu == PREFLIGHT_FAIL ? EV_ERROR : EV_INFO);

    step(3U, r);
    r->baro = check_baro();
    r->gps  = check_gps();
    r->compass = check_compass();
    r->esp  = check_esp();
    report(3U, r->baro, EV_INFO);   /* flight control starts anyway; no data: no arming */

    step(4U, r);
    bool rc_running = false;
    r->rc = check_rc(&rc_running);

    if (r->rc != PREFLIGHT_FAIL)
    {
        step(5U, r);
        r->sticks = check_sticks();
        report(5U, r->sticks, r->sticks == PREFLIGHT_FAIL ? EV_ERROR : EV_INFO);
        if (r->sticks == PREFLIGHT_FAIL)
            r->rc = PREFLIGHT_FAIL;
        else
        {
            /* Leave the sticks in a safe place before going on. */
            pr("  Now: throttle DOWN, arm switch OFF, AUX2 OFF.\r\n");
            uint32_t t = now_ms();
            while (rc_link() &&
                   (ibus_read_channel(IBUS_CH_THROTTLE) > PF_RC_LOW_THROTTLE_US ||
                    rc_switch_on(IBUS_CH_AUX1) || rc_switch_on(IBUS_CH_AUX2)))
            {
                (void)ibus_update();
                if (elapsed(t, 2000U))
                {
                    t = now_ms();
                    pr("  waiting: throttle down, AUX1 off, AUX2 off\r\n");
                }
            }
            if (!rc_link())
                r->rc = PREFLIGHT_FAIL;
        }
    }
    report(4U, r->rc, r->rc == PREFLIGHT_FAIL ? EV_ERROR : EV_INFO);

    step(6U, r);
    r->motors = check_motors(r->rc != PREFLIGHT_FAIL, r->esc == PREFLIGHT_PASS, esc_start);
    report(6U, r->motors, EV_INFO);
    step(7U, r);

    r->ok_to_fly = r->esc != PREFLIGHT_FAIL &&
                   r->imu != PREFLIGHT_FAIL &&
                   r->rc  != PREFLIGHT_FAIL;

    esc_write_all(ESC_MIN_US);
    preflight_print_summary(r);
    g_text_to_link = false;         /* later repeats: serial terminal only */
}
