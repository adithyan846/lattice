/*
 * Bare-metal MPU6050 test for VEGA THEJAS32 (ARIES v3)  -- v5
 *
 * The I2C sequence is a 1:1 port of C-DAC's own Arduino driver
 * (~/.arduino15/packages/vega/hardware/riscv/1.1.3/libraries/Wire/src/Wire.cpp),
 * which is known to work with MPU6050 on ARIES. Additions only:
 *   - every busy-wait has a timeout (no hangs)
 *   - every error reports the exact step + SR0/SR1
 *   - RX FIFO is drained before a read (stale bytes from older runs)
 *
 * Register/bit map (from Wire.h):
 *   0x00 CR    : bit0 START, bit1 STOP, bits[6:2] read length (max 31, FIFO=16)
 *   0x01 SR0   : 0x80 RxC  0x40 RxFFE 0x20 RxFFF 0x10 TxC
 *                0x08 TxFFE 0x04 TxFFF 0x02 STPS 0x01 STAS
 *   0x02 SR1   : 0x01 NACK
 *   0x04 TxFF, 0x05 RxFF, 0x06..0x09 clock regs, 0x0A TxCLR
 *   base = 0x10000800 + 0x100 * n
 *
 * Only printf comes from the SDK.
 */

#include <stdint.h>
#include "stdlib.h"          /* VEGA SDK printf */

/* ------------------------- CONFIG ------------------------- */
#define I2C_NUM             0              /* 0 = I2C0 (found MPU here), 1 = I2C1 */
#define I2C_HZ              100000UL       /* Wire default                         */
#define MPU_ADDR            0x68           /* 0x69 if AD0 tied to VCC              */
#define EXTRA_ACK_DELAY_US  0              /* data path: keep 0 (verified working). */
                                           /* The scan has its own delay below.     */
/* ---------------------------------------------------------- */

#define F_CPU           100000000UL        /* config.h SYSTEM_FREQUENCY */
#define I2C_BASE        (0x10000800UL + 0x100UL * I2C_NUM)

/* registers */
#define REG_CR      0x00
#define REG_SR0     0x01
#define REG_SR1     0x02
#define REG_TXFF    0x04
#define REG_RXFF    0x05
#define REG_CHL     0x06
#define REG_CHH     0x07
#define REG_CHHL    0x08
#define REG_CHHH    0x09
#define REG_TXCLR   0x0A

/* SR0 bits (Wire.h names) */
#define SR0_STAS    0x01
#define SR0_STPS    0x02
#define SR0_TXFFF   0x04
#define SR0_TXFFE   0x08
#define SR0_TXC     0x10
#define SR0_RXFFF   0x20
#define SR0_RXFFE   0x40
#define SR0_RXC     0x80
#define SR1_NACK    0x01

/* MPU6050 registers */
#define MPU_SMPLRT_DIV    0x19
#define MPU_CONFIG        0x1A
#define MPU_GYRO_CONFIG   0x1B
#define MPU_ACCEL_CONFIG  0x1C
#define MPU_ACCEL_XOUT_H  0x3B
#define MPU_PWR_MGMT_1    0x6B
#define MPU_WHO_AM_I      0x75

/* results */
#define OK            0
#define E_TIMEOUT    -1
#define E_NACK_ADDR  -2
#define E_NACK_DATA  -3

#define TIMEOUT_LOOPS 300000

/* ---------------- register access ---------------- */

#define REG(off) (*(volatile uint8_t *)(I2C_BASE + (off)))

static inline void wr(uint32_t off, uint8_t v)
{
    REG(off) = v;
    __asm__ __volatile__ ("fence");
}

/* ---------------- error reporting ---------------- */

static const char *g_step = "";
static uint8_t g_sr0, g_sr1;

static int fail(const char *step, int code)
{
    g_step = step;
    g_sr0 = REG(REG_SR0);
    g_sr1 = REG(REG_SR1);
    return code;
}

static void print_err(const char *what, int code)
{
    const char *c = code == E_TIMEOUT   ? "timeout" :
                    code == E_NACK_ADDR ? "address NACK" :
                    code == E_NACK_DATA ? "data NACK" : "error";
    printf("   %s FAILED: %s at step '%s' (SR0=0x%02X SR1=0x%02X)\r\n",
           what, c, g_step, g_sr0, g_sr1);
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

/* ---------------- bounded waits ---------------- */

static int wait_set(uint8_t mask)            /* wait until all bits in mask = 1 */
{
    for (uint32_t i = 0; i < TIMEOUT_LOOPS; i++)
        if ((REG(REG_SR0) & mask) == mask) return OK;
    return E_TIMEOUT;
}

static int wait_clear(uint8_t mask)          /* wait until all bits in mask = 0 */
{
    for (uint32_t i = 0; i < TIMEOUT_LOOPS; i++)
        if ((REG(REG_SR0) & mask) == 0) return OK;
    return E_TIMEOUT;
}

/* ---------------- Wire.cpp port ---------------- */

/* TwoWire::begin() */
static void i2c_begin(void)
{
    wr(REG_TXCLR, 0xFF);
    uint16_t ch  = (uint16_t)(F_CPU / (2 * I2C_HZ));
    uint16_t chh = (uint16_t)(F_CPU / (4 * I2C_HZ));
    wr(REG_CHL,  (uint8_t)(ch & 0xFF));
    wr(REG_CHH,  (uint8_t)(ch >> 8));
    wr(REG_CHHL, (uint8_t)(chh & 0xFF));
    wr(REG_CHHH, (uint8_t)(chh >> 8));
}

/* TwoWire::beginTransmission() */
static int i2c_begin_tx(void)
{
    wr(REG_TXCLR, 0xFF);
    if (wait_set(SR0_TXFFE | SR0_TXC) != OK) return fail("begin: wait idle", E_TIMEOUT);
    wr(REG_CR, 0x01);                                         /* START (write) */
    if (wait_set(SR0_STAS) != OK) return fail("begin: wait START", E_TIMEOUT);
    return OK;
}

/* TwoWire::endTransmission(true) */
static int i2c_end_tx(uint8_t addr7, const uint8_t *data, uint8_t n)
{
    if (wait_clear(SR0_TXFFF) != OK) return fail("end: TxFF full (addr)", E_TIMEOUT);
    wr(REG_TXFF, (uint8_t)(addr7 << 1));                      /* SLA+W */
    if (wait_set(SR0_TXC) != OK) return fail("end: wait TxC (addr)", E_TIMEOUT);
    if (EXTRA_ACK_DELAY_US) delay_us(EXTRA_ACK_DELAY_US);

    if (REG(REG_SR1) & SR1_NACK) {
        fail("end: addr NACK", E_NACK_ADDR);
        wait_set(SR0_STPS);                                   /* hw sends STOP */
        return E_NACK_ADDR;
    }

    if (wait_clear(SR0_TXFFF) != OK) return fail("end: TxFF full (data)", E_TIMEOUT);

    for (uint8_t i = 0; i < n; i++) {
        wr(REG_TXFF, data[i]);
        if (wait_set(SR0_TXC) != OK) return fail("end: wait TxC (data)", E_TIMEOUT);
        if (EXTRA_ACK_DELAY_US) delay_us(EXTRA_ACK_DELAY_US);
        if (REG(REG_SR1) & SR1_NACK) {
            fail("end: data NACK", E_NACK_DATA);
            wait_set(SR0_STPS);
            return E_NACK_DATA;
        }
    }

    wr(REG_CR, 0x02);                                         /* STOP */
    if (wait_set(SR0_STPS) != OK) return fail("end: wait STOP", E_TIMEOUT);
    return OK;
}

/* TwoWire::requestFrom(addr, n, true) */
static int i2c_request_from(uint8_t addr7, uint8_t *buf, uint8_t n)
{
    if (n == 0 || n > 16) return fail("request: bad length", E_TIMEOUT);

    /* drain stale RX bytes (not in Wire, harmless) */
    for (int i = 0; i < 32 && !(REG(REG_SR0) & SR0_RXFFE); i++)
        (void)REG(REG_RXFF);

    wr(REG_CR, (uint8_t)((n << 2) | 0x01));                   /* START + read length */

    if (wait_clear(SR0_TXFFF) != OK) return fail("request: TxFF full", E_TIMEOUT);
    wr(REG_TXFF, (uint8_t)((addr7 << 1) | 1));                /* SLA+R */
    if (wait_set(SR0_TXC) != OK) return fail("request: wait TxC (addr)", E_TIMEOUT);
    if (EXTRA_ACK_DELAY_US) delay_us(EXTRA_ACK_DELAY_US);

    if (REG(REG_SR1) & SR1_NACK) {
        fail("request: addr NACK", E_NACK_ADDR);
        wait_set(SR0_STPS);
        return E_NACK_ADDR;
    }

    if (wait_set(SR0_RXC) != OK) return fail("request: wait RxC", E_TIMEOUT);

    for (uint8_t i = 0; i < n; i++) {
        if (wait_clear(SR0_RXFFE) != OK) return fail("request: wait RX byte", E_TIMEOUT);
        buf[i] = REG(REG_RXFF);
    }

    if (wait_set(SR0_STPS) != OK) return fail("request: wait auto-STOP", E_TIMEOUT);

    wr(REG_CR, 0x02);                                         /* STOP (as Wire does) */
    if (wait_set(SR0_STPS) != OK) return fail("request: wait STOP", E_TIMEOUT);
    return OK;
}

/* ---------------- device helpers (Wire usage pattern) ---------------- */

/* Scan probe. On this controller TxC is set before the ACK bit is sampled,
 * so a probe needs a short wait before reading SR1 (otherwise every address
 * "ACKs"). Only the scan uses this; the data path stays exactly like Wire. */
#define PROBE_ACK_DELAY_US 100

static int probe(uint8_t addr7)
{
    int r = i2c_begin_tx();
    if (r != OK) return r;

    if (wait_clear(SR0_TXFFF) != OK) return fail("probe: TxFF full", E_TIMEOUT);
    wr(REG_TXFF, (uint8_t)(addr7 << 1));
    if (wait_set(SR0_TXC) != OK) return fail("probe: wait TxC", E_TIMEOUT);
    delay_us(PROBE_ACK_DELAY_US);

    if (REG(REG_SR1) & SR1_NACK) {
        wait_set(SR0_STPS);                                   /* hw sends STOP */
        return E_NACK_ADDR;
    }
    wr(REG_CR, 0x02);
    if (wait_set(SR0_STPS) != OK) return fail("probe: wait STOP", E_TIMEOUT);
    return OK;
}

static int mpu_write(uint8_t reg, uint8_t val)
{
    uint8_t d[2] = { reg, val };
    int r = i2c_begin_tx();
    if (r != OK) return r;
    return i2c_end_tx(MPU_ADDR, d, 2);
}

static int mpu_read(uint8_t reg, uint8_t *buf, uint8_t n)
{
    int r = i2c_begin_tx();
    if (r != OK) return r;
    r = i2c_end_tx(MPU_ADDR, &reg, 1);                        /* set pointer + STOP */
    if (r != OK) return r;
    return i2c_request_from(MPU_ADDR, buf, n);
}

static int write_verify(const char *name, uint8_t reg, uint8_t val)
{
    uint8_t rb = 0;
    int r = mpu_write(reg, val);
    if (r != OK) { print_err(name, r); return r; }
    r = mpu_read(reg, &rb, 1);
    if (r != OK) { print_err(name, r); return r; }
    printf("   %-12s wrote 0x%02X read 0x%02X  %s\r\n",
           name, val, rb, rb == val ? "OK" : "MISMATCH");
    return rb == val ? OK : E_NACK_DATA;
}

/* ---------------- sample + calibration ---------------- */

typedef struct { int16_t ax, ay, az, t, gx, gy, gz; } raw_t;

static int read_raw(raw_t *s)
{
    uint8_t d[14];
    int r = mpu_read(MPU_ACCEL_XOUT_H, d, 14);
    if (r != OK) return r;
    s->ax = (int16_t)((d[0]  << 8) | d[1]);
    s->ay = (int16_t)((d[2]  << 8) | d[3]);
    s->az = (int16_t)((d[4]  << 8) | d[5]);
    s->t  = (int16_t)((d[6]  << 8) | d[7]);
    s->gx = (int16_t)((d[8]  << 8) | d[9]);
    s->gy = (int16_t)((d[10] << 8) | d[11]);
    s->gz = (int16_t)((d[12] << 8) | d[13]);
    return OK;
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
            if (read_raw(&s) != OK) {
                if (++errs > 50) { print_err("calibration read", E_TIMEOUT); return -1; }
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

/* ---------------- main ---------------- */

int main(void)
{
    raw_t s;
    uint32_t ok = 0, bad = 0;
    int r, found = 0;

    printf("\r\n==== MPU6050 v7 (Wire.cpp port + robust calibration) I2C%d @ %u Hz ====\r\n",
           I2C_NUM, (unsigned)I2C_HZ);

    i2c_begin();
    printf("1. Idle SR0=0x%02X SR1=0x%02X (expect SR0 with 0x08|0x10 set)\r\n",
           REG(REG_SR0), REG(REG_SR1));

    /* ---- scan ---- */
    printf("2. Scan 0x08..0x77:\r\n");
    for (uint8_t a = 0x08; a <= 0x77; a++) {
        r = probe(a);
        if (r == OK) { printf("   FOUND 0x%02X\r\n", a); found++; }
        else if (r == E_TIMEOUT) { print_err("probe", r); break; }
    }
    printf("   %d device(s)%s\r\n", found,
           found > 5 ? "  <-- too many: raise PROBE_ACK_DELAY_US" : "");

    /* ---- WHO_AM_I ---- */
    uint8_t who = 0;
    r = mpu_read(MPU_WHO_AM_I, &who, 1);
    if (r != OK) { print_err("WHO_AM_I", r); goto halt; }
    /* 0x68 = genuine MPU6050. Anything else is usually a clone / MPU6500-family
     * part, which uses a different temperature formula. */
    int genuine = (who == 0x68);
    printf("3. WHO_AM_I = 0x%02X %s\r\n", who,
           genuine ? "(genuine MPU6050)" : "(clone / 6500-family: using its temp formula)");

    /* ---- init: reset, wake, configure ---- */
    printf("4. Init:\r\n");
    r = mpu_write(MPU_PWR_MGMT_1, 0x80);                      /* DEVICE_RESET */
    if (r != OK) { print_err("reset", r); goto halt; }
    delay_ms(100);

    if (write_verify("PWR_MGMT_1",   MPU_PWR_MGMT_1,   0x01) != OK) goto halt; /* wake, PLL X-gyro */
    delay_ms(10);
    if (write_verify("SMPLRT_DIV",   MPU_SMPLRT_DIV,   0x07) != OK) goto halt;
    if (write_verify("CONFIG",       MPU_CONFIG,       0x03) != OK) goto halt; /* DLPF ~44 Hz */
    if (write_verify("GYRO_CONFIG",  MPU_GYRO_CONFIG,  0x00) != OK) goto halt; /* +-250 dps */
    if (write_verify("ACCEL_CONFIG", MPU_ACCEL_CONFIG, 0x00) != OK) goto halt; /* +-2 g */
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
        if (r != OK) {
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

/* ============================================================================
 * FREERTOS HOOKS
 *
 * The FreeRTOS kernel is always linked, and FreeRTOSConfig.h enables the idle
 * and malloc-failed hooks, so these must be provided by the application.
 * vApplicationStackOverflowHook is provided by platform/thejas32/board/board.c.
 * ========================================================================== */

void vApplicationMallocFailedHook(void) { for (;;); }
void vApplicationIdleHook(void) { }
void vApplicationTickHook(void) { }
/* vApplicationStackOverflowHook is provided by platform/thejas32/board/board.c */
