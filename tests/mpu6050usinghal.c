/*
 * Bare-metal MPU6050 test for VEGA THEJAS32 (ARIES v3)  -- v8
 *
 * The I2C sequence now lives in the HAL (hal_i2c.h + platform/thejas32/i2c.c),
 * which is a 1:1 port of C-DAC's own Arduino driver
 * (~/.arduino15/packages/vega/hardware/riscv/1.1.3/libraries/Wire/src/Wire.cpp),
 * known to work with MPU6050 on ARIES. This app only uses the HAL API.
 *
 * Kept from the old version:
 *   - every wait is bounded (no hangs)
 *   - errors are reported with the failing step
 *   - robust calibration (median + inlier rejection)
 *
 * Only printf comes from the SDK.
 */

#include <stdint.h>
#include "stdlib.h"          /* VEGA SDK printf */
#include "hal_i2c.h"
#include "hal_errno.h"

/* ------------------------- CONFIG ------------------------- */
#define I2C_BUS             HAL_I2C_BUS_0  /* 0 = I2C0 (found MPU here), 1 = I2C1 */
#define I2C_HZ              100000UL       /* Wire default                         */
#define MPU_ADDR            0x68           /* 0x69 if AD0 tied to VCC              */
/* ---------------------------------------------------------- */

#define F_CPU           100000000UL        /* config.h SYSTEM_FREQUENCY */

/* MPU6050 registers */
#define MPU_SMPLRT_DIV    0x19
#define MPU_CONFIG        0x1A
#define MPU_GYRO_CONFIG   0x1B
#define MPU_ACCEL_CONFIG  0x1C
#define MPU_ACCEL_XOUT_H  0x3B
#define MPU_PWR_MGMT_1    0x6B
#define MPU_WHO_AM_I      0x75

/* ---------------- error reporting ---------------- */

static const char *err_str(int code)
{
    switch (code) {
    case 0:           return "OK";
    case -ETIMEDOUT:  return "timeout";
    case -ENXIO:      return "address NACK";
    case -EIO:        return "data NACK";
    case -ENOTSUP:    return "unsupported";
    case -EINVAL:     return "invalid argument";
    case -ENODEV:     return "no device";
    default:          return "error";
    }
}

static void print_err(const char *what, int code)
{
    printf("   %s FAILED: %s (%d)\r\n", what, err_str(code), code);
}

/* ---------------- timing ---------------- */

static inline uint32_t cycles(void)
{
    uint32_t c;
    __asm__ __volatile__ ("csrr %0, mcycle" : "=r"(c));
    return c;
}

static void delay_us(uint32_t us)
{
    uint32_t start = cycles(), n = us * (F_CPU / 1000000UL);
    while ((uint32_t)(cycles() - start) < n) { }
}

static void delay_ms(uint32_t ms) { while (ms--) delay_us(1000); }

/* ---------------- HAL helpers ---------------- */

/* Address-only probe: 0 = ACK, -ENXIO = no device, -ETIMEDOUT = bus fault */
static int probe(uint8_t addr7)
{
    return hal_i2c_write(I2C_BUS, addr7, NULL, 0);
}

static int mpu_write(uint8_t reg, uint8_t val)
{
    uint8_t d[2] = { reg, val };
    return hal_i2c_write(I2C_BUS, MPU_ADDR, d, 2);
}

static int mpu_read(uint8_t reg, uint8_t *buf, uint8_t n)
{
    return hal_i2c_write_read(I2C_BUS, MPU_ADDR, &reg, 1, buf, n);
}

static int write_verify(const char *name, uint8_t reg, uint8_t val)
{
    uint8_t rb = 0;
    int r = mpu_write(reg, val);
    if (r != 0) { print_err(name, r); return r; }
    r = mpu_read(reg, &rb, 1);
    if (r != 0) { print_err(name, r); return r; }
    printf("   %-12s wrote 0x%02X read 0x%02X  %s\r\n",
           name, val, rb, rb == val ? "OK" : "MISMATCH");
    return rb == val ? 0 : -EIO;
}

/* ---------------- sample + calibration ---------------- */

typedef struct { int16_t ax, ay, az, t, gx, gy, gz; } raw_t;

static int read_raw(raw_t *s)
{
    uint8_t d[14];
    int r = mpu_read(MPU_ACCEL_XOUT_H, d, 14);
    if (r != 0) return r;
    s->ax = (int16_t)((d[0]  << 8) | d[1]);
    s->ay = (int16_t)((d[2]  << 8) | d[3]);
    s->az = (int16_t)((d[4]  << 8) | d[5]);
    s->t  = (int16_t)((d[6]  << 8) | d[7]);
    s->gx = (int16_t)((d[8]  << 8) | d[9]);
    s->gy = (int16_t)((d[10] << 8) | d[11]);
    s->gz = (int16_t)((d[12] << 8) | d[13]);
    return 0;
}

/* Calibration settings */
#define CAL_SAMPLES        400      /* ~4 s at 10 ms spacing */
#define CAL_SPACING_MS     10
#define CAL_GYRO_TOL       400      /* raw LSB from median (~3 dps) to count as "still" */
#define CAL_ACCEL_TOL      2000     /* raw LSB from median (~120 mg) */
#define CAL_MIN_GOOD_PCT   60       /* need this % of samples to be inliers */
#define CAL_ATTEMPTS       3
#define ACCEL_1G           16384    /* +-2 g range */

/* Set to 1 and paste the printed offsets here to skip calibration at boot */
#define USE_STORED_CAL     0
#define STORED_AX 0
#define STORED_AY 0
#define STORED_AZ 0
#define STORED_GX 0
#define STORED_GY 0
#define STORED_GZ 0

static int16_t off_ax, off_ay, off_az, off_gx, off_gy, off_gz;

static int16_t cal_buf[6][CAL_SAMPLES];   /* ax ay az gx gy gz */
static int16_t sort_tmp[CAL_SAMPLES];

/* median via shell sort on a copy */
static int16_t median(const int16_t *v, int n)
{
    for (int i = 0; i < n; i++) sort_tmp[i] = v[i];
    for (int gap = n / 2; gap > 0; gap /= 2)
        for (int i = gap; i < n; i++) {
            int16_t t = sort_tmp[i];
            int j = i;
            while (j >= gap && sort_tmp[j - gap] > t) { sort_tmp[j] = sort_tmp[j - gap]; j -= gap; }
            sort_tmp[j] = t;
        }
    return sort_tmp[n / 2];
}

static int iabs(int x) { return x < 0 ? -x : x; }

/* Robust calibration:
 *  1. collect samples with the board flat
 *  2. median per axis (immune to glitches and short bumps)
 *  3. keep only samples close to the median on all six axes
 *  4. offsets = mean of the kept samples
 * Gravity axis = the accel axis with the largest median; it should read +-1 g. */
static int calibrate(void)
{
    for (int attempt = 1; attempt <= CAL_ATTEMPTS; attempt++) {
        raw_t s;
        int n = 0, errs = 0;

        printf("   attempt %d: keep the board flat and still (~4 s)...\r\n", attempt);
        delay_ms(500);

        while (n < CAL_SAMPLES) {
            if (read_raw(&s) != 0) {
                if (++errs > 50) { print_err("calibration read", -ETIMEDOUT); return -1; }
                continue;
            }
            cal_buf[0][n] = s.ax; cal_buf[1][n] = s.ay; cal_buf[2][n] = s.az;
            cal_buf[3][n] = s.gx; cal_buf[4][n] = s.gy; cal_buf[5][n] = s.gz;
            n++;
            delay_ms(CAL_SPACING_MS);
        }

        int16_t med[6];
        for (int k = 0; k < 6; k++) med[k] = median(cal_buf[k], n);

        int32_t sum[6] = { 0 };
        int good = 0;
        for (int i = 0; i < n; i++) {
            int keep = 1;
            for (int k = 0; k < 6 && keep; k++) {
                int tol = (k < 3) ? CAL_ACCEL_TOL : CAL_GYRO_TOL;
                if (iabs(cal_buf[k][i] - med[k]) > tol) keep = 0;
            }
            if (!keep) continue;
            for (int k = 0; k < 6; k++) sum[k] += cal_buf[k][i];
            good++;
        }

        printf("   %d/%d samples kept (%d rejected as glitches/motion), %d read errors\r\n",
               good, n, n - good, errs);

        if (good * 100 < n * CAL_MIN_GOOD_PCT) {
            printf("   too few steady samples, retrying\r\n");
            continue;
        }

        int32_t m[6];
        for (int k = 0; k < 6; k++) m[k] = sum[k] / good;

        int up = 0;
        for (int k = 1; k < 3; k++)
            if (iabs(m[k]) > iabs(m[up])) up = k;
        int32_t ideal[3] = { 0, 0, 0 };
        ideal[up] = (m[up] >= 0) ? ACCEL_1G : -ACCEL_1G;

        off_ax = (int16_t)(m[0] - ideal[0]);
        off_ay = (int16_t)(m[1] - ideal[1]);
        off_az = (int16_t)(m[2] - ideal[2]);
        off_gx = (int16_t)m[3];
        off_gy = (int16_t)m[4];
        off_gz = (int16_t)m[5];

        printf("   OK: gravity on %c%c axis\r\n", m[up] >= 0 ? '+' : '-', "XYZ"[up]);
        printf("   gyro bias: X %d.%d  Y %d.%d  Z %d.%d dps\r\n",
               (int)(m[3] * 10 / 131) / 10, iabs((int)(m[3] * 10 / 131) % 10),
               (int)(m[4] * 10 / 131) / 10, iabs((int)(m[4] * 10 / 131) % 10),
               (int)(m[5] * 10 / 131) / 10, iabs((int)(m[5] * 10 / 131) % 10));
        printf("   Offsets (raw LSB) - paste into STORED_* to reuse:\r\n");
        printf("   #define STORED_AX %d\r\n   #define STORED_AY %d\r\n   #define STORED_AZ %d\r\n",
               off_ax, off_ay, off_az);
        printf("   #define STORED_GX %d\r\n   #define STORED_GY %d\r\n   #define STORED_GZ %d\r\n",
               off_gx, off_gy, off_gz);
        return 0;
    }

    /* Never halt on calibration: fall back to gyro-only zeroing from medians */
    printf("   calibration not clean; using median gyro bias only (accel uncorrected)\r\n");
    off_ax = off_ay = off_az = 0;
    off_gx = median(cal_buf[3], CAL_SAMPLES);
    off_gy = median(cal_buf[4], CAL_SAMPLES);
    off_gz = median(cal_buf[5], CAL_SAMPLES);
    return 0;
}

#ifdef WITH_FREERTOS
/* FreeRTOS build mode expects these hooks (see main_full.c / onlysensors.c). */
void vApplicationMallocFailedHook(void) { for (;;); }
void vApplicationIdleHook(void) { }
void vApplicationTickHook(void) { }
/* vApplicationStackOverflowHook is provided by platform/thejas32/board/board.c */
#endif

/* ---------------- main ---------------- */

int main(void)
{
    raw_t s;
    uint32_t ok = 0, bad = 0;
    int r, found = 0;

    printf("\r\n==== MPU6050 v8 (HAL I2C) I2C%d @ %u Hz ====\r\n",
           (int)I2C_BUS, (unsigned)I2C_HZ);

    r = hal_i2c_init(I2C_BUS, I2C_HZ);
    if (r != 0) { print_err("hal_i2c_init", r); goto halt; }
    printf("1. HAL I2C initialised\r\n");

    /* ---- scan ---- */
    printf("2. Scan 0x08..0x77:\r\n");
    for (uint8_t a = 0x08; a <= 0x77; a++) {
        r = probe(a);
        if (r == 0) { printf("   FOUND 0x%02X\r\n", a); found++; }
        else if (r == -ETIMEDOUT) { print_err("probe", r); break; }
    }
    printf("   %d device(s)\r\n", found);

    /* ---- WHO_AM_I ---- */
    uint8_t who = 0;
    r = mpu_read(MPU_WHO_AM_I, &who, 1);
    if (r != 0) { print_err("WHO_AM_I", r); goto halt; }
    /* 0x68 = genuine MPU6050. Anything else is usually a clone / MPU6500-family
     * part, which uses a different temperature formula. */
    int genuine = (who == 0x68);
    printf("3. WHO_AM_I = 0x%02X %s\r\n", who,
           genuine ? "(genuine MPU6050)" : "(clone / 6500-family: using its temp formula)");

    /* ---- init: reset, wake, configure ---- */
    printf("4. Init:\r\n");
    r = mpu_write(MPU_PWR_MGMT_1, 0x80);                      /* DEVICE_RESET */
    if (r != 0) { print_err("reset", r); goto halt; }
    delay_ms(100);

    if (write_verify("PWR_MGMT_1",   MPU_PWR_MGMT_1,   0x01) != 0) goto halt; /* wake, PLL X-gyro */
    delay_ms(10);
    if (write_verify("SMPLRT_DIV",   MPU_SMPLRT_DIV,   0x07) != 0) goto halt;
    if (write_verify("CONFIG",       MPU_CONFIG,       0x03) != 0) goto halt; /* DLPF ~44 Hz */
    if (write_verify("GYRO_CONFIG",  MPU_GYRO_CONFIG,  0x00) != 0) goto halt; /* +-250 dps */
    if (write_verify("ACCEL_CONFIG", MPU_ACCEL_CONFIG, 0x00) != 0) goto halt; /* +-2 g */
    delay_ms(50);

    /* ---- calibration ---- */
#if USE_STORED_CAL
    off_ax = STORED_AX; off_ay = STORED_AY; off_az = STORED_AZ;
    off_gx = STORED_GX; off_gy = STORED_GY; off_gz = STORED_GZ;
    printf("5. Calibration: using stored offsets\r\n");
#else
    printf("5. Calibration:\r\n");
    if (calibrate() != 0) goto halt;
#endif

    /* ---- stream (calibrated) ---- */
    printf("6. Calibrated data (accel mg | gyro 0.1 dps | temp C):\r\n");
    while (1) {
        r = read_raw(&s);
        if (r != 0) {
            bad++;
            print_err("data", r);
            delay_ms(200);
            continue;
        }
        ok++;

        int32_t ax = (int32_t)s.ax - off_ax;
        int32_t ay = (int32_t)s.ay - off_ay;
        int32_t az = (int32_t)s.az - off_az;
        int32_t gx = (int32_t)s.gx - off_gx;
        int32_t gy = (int32_t)s.gy - off_gy;
        int32_t gz = (int32_t)s.gz - off_gz;

        /* temperature in 0.01 C */
        int32_t tc = genuine ? ((int32_t)s.t * 100 / 340 + 3653)     /* MPU6050 */
                             : ((int32_t)s.t * 100 / 334 + 2100);    /* MPU6500 family */
        int neg = tc < 0;
        if (neg) tc = -tc;

        printf("%6d %6d %6d | %6d %6d %6d | %s%d.%02d | ok=%u bad=%u\r\n",
               (int)(ax * 1000 / ACCEL_1G),
               (int)(ay * 1000 / ACCEL_1G),
               (int)(az * 1000 / ACCEL_1G),
               (int)(gx * 10 / 131),
               (int)(gy * 10 / 131),
               (int)(gz * 10 / 131),
               neg ? "-" : "", (int)(tc / 100), (int)(tc % 100),
               (unsigned)ok, (unsigned)bad);

        delay_ms(200);
    }

halt:
    printf("HALTED. Unplug USB 5 s (power-cycles the MPU) and run again.\r\n");
    for (;;) { }
    return 0;
}
