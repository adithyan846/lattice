/***********************************************************************************
 * FILE ID         : heading_bench.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Compass axis signs, calibration and live true heading (props OFF)
 *
 * Runs control/heading.c with the real compass and IMU.  No motor output.
 * Full procedure: notes/agents/NOTE_heading.md, section 7.
 *
 *   1..6  hold a pose for 1 s (the program says which)      a  axis verdict
 *   c     calibration: start / next pass / finish           x  stop it
 *   l     live heading on / off                             h  help
 *
 * Fill in PLACE_* below first.
 * Run:  make flash TEST=heading_bench   then   make monitor.
 ***********************************************************************************/
#include "test_console.h"
#include "board.h"
#include "imu.h"
#include "compass.h"
#include "attitude.h"
#include "gyro_cal.h"
#include "heading.h"

/* The Earth's field in KOTTAYAM (WMM2025).  Elsewhere: NOAA magnetic field
 * calculator, nT / 100 = mG, inclination (down +), declination (east +).
 * PLACE_FIELD_MG 0 = not filled in: calibration and heading are refused.
 * The vertical part is only 47 mG down: too small to prove the Z sign with
 * the drone level, so every check here uses the horizontal part. */
#define PLACE_FIELD_MG          410
#define PLACE_HORIZONTAL_MG     407
#define PLACE_DIP_DEG           F16(6.7)
#define PLACE_DECLINATION_DEG   F16(-1.57)

/* Paste the calibration result here to use it again after a reset. */
static heading_cfg_t cfg =
{
    .calibrated      = true,            /* same numbers as orchestrator.c */
    .hard_iron_mg    = { -318, 149, -120 },
    .soft_iron       = { F16(0.965), F16(0.907), F16(0.971) },
    .field_mg        = PLACE_FIELD_MG,
    .dip_deg         = PLACE_DIP_DEG,
    .declination_deg = PLACE_DECLINATION_DEG,
    .mag_delay_ms    = HEADING_IST8310_DELAY_MS,
};

#define COMPASS_PERIOD_MS   50U
#define LIVE_PERIOD_MS      200U
#define POSES               6
#define POSE_SAMPLES        20
#define POSE_MIN_MG         (PLACE_HORIZONTAL_MG / 2)   /* half the difference */

static const char *const pose_text[POSES] =
{
    "level, nose to magnetic NORTH", "level, nose SOUTH",
    "level, nose EAST",              "level, nose WEST",
    "from level facing NORTH: nose straight UP (belly north)",
    "from level facing NORTH: nose straight DOWN (belly south)",
};

static const char *const result_text[HEADING_MAG_RESULTS] =
{
    "used", "waiting", "not ready", "duplicate", "stale", "bad value",
    "tilted", "STRENGTH", "DIP", "DISAGREES",
};

static heading_t heading;
static heading_cal_t cal;
static attitude_t att;
static gyro_cal_t gyro_cal[3];

static compass_data_t mag;
static heading_mag_result_t mag_result;
static bool     compass_ok;
static int32_t  accel_mg[3];
static uint32_t last_imu_us, last_compass_ms, update_us_max;

static bool     live, calibrating;
static int      pose = -1, pose_n;          /* pose being recorded */
static int32_t  pose_sum[3];
static int32_t  pose_mg[POSES][3];
static uint8_t  pose_done;

/* --- printing ------------------------------------------------------------- */
static void print_tenths(fix16_t v)
{
    int32_t t = (int32_t)(((int64_t)v * 10 + 32768) >> 16);
    if (t < 0) { tc_print("-"); t = -t; }
    tc_i32(t / 10); tc_print("."); tc_i32(t % 10);
}

static void print_vec(const int32_t v[3])
{
    for (int i = 0; i < 3; i++) { if (i) tc_print(", "); tc_i32(v[i]); }
}

static void print_help(void)
{
    tc_print("\r\n  Poses (hold still, then type the number):\r\n");
    for (int i = 0; i < POSES; i++)
    {
        tc_print("    "); tc_i32(i + 1); tc_print("  "); tc_print(pose_text[i]); tc_print("\r\n");
    }
    tc_print("  a axis verdict   c calibration   x stop it   l live   h help\r\n");
}

/* --- axis check ----------------------------------------------------------- */
static void pose_start(int p)
{
    pose = p;
    pose_n = 0;
    pose_sum[0] = pose_sum[1] = pose_sum[2] = 0;
    tc_print("  hold: "); tc_print(pose_text[p]); tc_print(" ...\r\n");
}

static void pose_feed(void)
{
    for (int i = 0; i < 3; i++)
        pose_sum[i] += mag.mag_mg[i];
    if (++pose_n < POSE_SAMPLES)
        return;

    for (int i = 0; i < 3; i++)
        pose_mg[pose][i] = pose_sum[i] / POSE_SAMPLES;
    tc_print("  mag mG: "); print_vec(pose_mg[pose]);
    tc_print("   accel mg: "); print_vec(accel_mg);
    tc_print("\r\n");

    /* level: z about -1000; nose up: x about +1000; nose down: x about -1000 */
    bool held = pose < 4  ? accel_mg[2] < -900 :
                pose == 4 ? accel_mg[0] > 900 : accel_mg[0] < -900;
    tc_result(held, "drone held in this pose", "hold it straighter and repeat");
    if (held) pose_done |= (uint8_t)(1U << pose);
    else      pose_done &= (uint8_t)~(1U << pose);
    pose = -1;
}

/* Two opposite poses: the hard iron is the same in both and drops out.  Half
 * the difference is the horizontal field along ONE true body axis.
 * Z: nose up, the belly (+z) looks north, +407 mG; nose down it looks south,
 * -407 mG.  The vertical field then lies along x and shows there as 47 mG;
 * where the dip is above 25 deg that is too much, and this check says so. */
static void axis_verdict(void)
{
    static const int plus[3]  = { 0, 3, 4 };    /* north along +x, +y, +z */
    static const int minus[3] = { 1, 2, 5 };
    static const char axis[] = "XYZ";
    int from[3], sign[3];
    bool clear = true, right = true;

    if (pose_done != 0x3F)
    {
        tc_print("  record all six poses first\r\n");
        return;
    }
    tc_print("  half the difference of opposite poses, about ");
    tc_i32(PLACE_HORIZONTAL_MG); tc_print(" mG expected on the axis itself:\r\n");
    for (int k = 0; k < 3; k++)
    {
        int32_t d[3], size[3];
        for (int i = 0; i < 3; i++)
        {
            d[i] = (pose_mg[plus[k]][i] - pose_mg[minus[k]][i]) / 2;
            size[i] = d[i] < 0 ? -d[i] : d[i];
        }
        int best = 0;
        for (int i = 1; i < 3; i++)
            if (size[i] > size[best]) best = i;
        for (int i = 0; i < 3; i++)
            if (i != best && size[i] * 2 > size[best]) clear = false;
        if (size[best] < POSE_MIN_MG) clear = false;

        from[k] = best;
        sign[k] = d[best] < 0 ? -1 : 1;
        if (best != k || sign[k] < 0) right = false;
        tc_print("  field along true body ");
        char name[3] = { axis[k], ' ', '\0' };
        tc_print(name); tc_print("reads: "); print_vec(d); tc_print("\r\n");
    }
    if (from[0] == from[1] || from[1] == from[2] || from[0] == from[2])
        clear = false;

    tc_result(clear, "each axis is clear", "poses not accurate, or iron nearby: repeat outdoors");
    if (!clear)
        return;
    tc_result(right, "compass axes match the FRD body frame", "change interfaces/compass/compass.c:");
    if (right)
        return;
    for (int k = 0; k < 3; k++)
    {
        char name[3] = { axis[k], '_', '\0' };
        tc_print("    #define COMPASS_FRD_"); tc_print(name); tc_print("FROM   "); tc_i32(from[k]);
        tc_print("\r\n    #define COMPASS_FRD_"); tc_print(name);
        tc_print(sign[k] < 0 ? "SIGN   (-1)\r\n" : "SIGN   (+1)\r\n");
    }
    tc_print("  These lines assume that compass.c still has 0,1,2 and all (+1).\r\n"
             "  IST8310 axes are left-handed: without swapped axes the number of (-1)\r\n"
             "  must be odd, with two axes swapped even. If not, a pose was mixed up.\r\n");
}

/* --- calibration ---------------------------------------------------------- */
static const char *cal_text(heading_cal_result_t r)
{
    switch (r)
    {
    case HEADING_CAL_FEW_SAMPLES: return "too short: turn for at least 10 s per pass";
    case HEADING_CAL_RADIUS:      return "an axis was not turned fully, or iron nearby, or PLACE_FIELD_MG wrong";
    case HEADING_CAL_SIDES:       return "pass 2: point all six sides to magnetic north";
    case HEADING_CAL_UNEVEN:      return "strength changes with direction: pass 1 incomplete or iron nearby";
    default:                      return "";
    }
}

static void cal_key(void)
{
    if (!calibrating)
    {
        if (cfg.field_mg == 0)
        {
            tc_print("  fill in PLACE_FIELD_MG, PLACE_DIP_DEG and PLACE_DECLINATION_DEG first\r\n");
            return;
        }
        heading_cal_start(&cal, cfg.field_mg);
        calibrating = true;
        live = false;
        tc_print("  PASS 1: point nose, tail, left, right, belly and top slowly to\r\n"
                 "          magnetic NORTH, swing 30 deg around it each time (60 s). Then c.\r\n");
        return;
    }
    if (!cal.checking)
    {
        heading_cal_result_t r = heading_cal_solve(&cal);
        calibrating = (r == HEADING_CAL_RUNNING);
        tc_result(calibrating, "pass 1", cal_text(r));
        if (calibrating)
            tc_print("  PASS 2: the same turns again, to check the result. Then c.\r\n");
        return;
    }

    heading_cal_result_t r = heading_cal_finish(&cal, &cfg);
    calibrating = false;
    tc_result(r == HEADING_CAL_OK, "pass 2", cal_text(r));
    tc_print("  strength seen "); tc_i32(cal.len_min); tc_print(".."); tc_i32(cal.len_max);
    tc_print(" mG, expected "); tc_i32(cal.field_mg); tc_print("\r\n");
    if (r != HEADING_CAL_OK)
        return;

    int32_t soft[3] = { cfg.soft_iron[0], cfg.soft_iron[1], cfg.soft_iron[2] };
    tc_print("  Copy into heading_cfg_t:\r\n    .calibrated      = true,\r\n    .hard_iron_mg    = { ");
    print_vec(cfg.hard_iron_mg);
    tc_print(" },\r\n    .soft_iron       = { ");
    print_vec(soft);
    tc_print(" },\r\n");
    tc_result(heading_init(&heading, &cfg), "heading configuration accepted", "check PLACE_*");
    live = true;
}

/* --- live ----------------------------------------------------------------- */
static void print_live(uint32_t now)
{
    if (calibrating)
    {
        tc_print(cal.checking ? "  pass 2, sides " : "  pass 1, samples ");
        if (cal.checking)
        {
            uint32_t n = 0;
            for (int i = 0; i < 6; i++) n += (cal.sides >> i) & 1U;
            tc_u32(n); tc_print(" of 6, samples ");
        }
        tc_u32(cal.count); tc_print("\r\n");
        return;
    }
    heading_output_t o;
    /* not `now`: that is older than the last update, its age would wrap */
    heading_get(&heading, (uint32_t)hal_time_ms(), &o);
    tc_print(o.valid ? "  heading " : "  (no heading) "); print_tenths(o.heading_deg);
    tc_print(" | "); tc_print(result_text[mag_result]);
    tc_print(" | roll "); print_tenths(att.roll);
    tc_print(" pitch "); print_tenths(att.pitch);
    tc_print(" | field "); tc_i32(o.field_mg);
    tc_print(" mG dip "); print_tenths(o.dip_deg);
    tc_print(" | raw "); print_vec(mag.mag_mg);
    tc_print(" | max "); tc_u32(update_us_max); tc_print(" us\r\n");
}

/* --- sensors -------------------------------------------------------------- */
static fix16_t milli(int32_t v) { return (fix16_t)((int64_t)v * 65536 / 1000); }

static void imu_service(void)
{
    /* 500 Hz like the flight loop: the attitude filter is tuned for it */
    if (hal_time_us() - last_imu_us < 2000U)
        return;

    imu_data_t d;
    if (imu_update() != 0 || !imu_get_latest(&d))
        return;

    uint32_t now_us = hal_time_us();
    uint32_t dt_us = now_us - last_imu_us;
    last_imu_us = now_us;
    if (dt_us > 100000U)
        dt_us = 100001U;            /* after a long print: heading starts again */

    fix16_t g[3], a[3];
    for (int i = 0; i < 3; i++)
    {
        accel_mg[i] = d.accel_mg[i];
        a[i] = milli(d.accel_mg[i]);
        g[i] = gyro_cal_apply(&gyro_cal[i], milli(d.gyro_mdps[i]));
    }
    attitude_update(&att, g[0], g[1], g[2], a[0], a[1], a[2],
                    (fix16_t)((int64_t)dt_us * 65536 / 1000000));

    heading_input_t in = { .gyro_dps = { g[0], g[1], g[2] },
                           .roll_deg = att.roll, .pitch_deg = att.pitch,
                           .att_valid = att.initialised != 0, .on_ground = true };
    uint32_t t0 = hal_time_us();
    heading_update(&heading, &in, dt_us, (uint32_t)hal_time_ms());
    uint32_t took = hal_time_us() - t0;
    if (took > update_us_max) update_us_max = took;
}

static void compass_service(uint32_t now)
{
    if (!compass_ok || (uint32_t)(now - last_compass_ms) < COMPASS_PERIOD_MS)
        return;
    last_compass_ms = now;
    if (compass_update() != 0 || !compass_get_latest(&mag))
        return;

    mag_result = heading_mag(&heading, mag.mag_mg, mag.timestamp_ms, (uint32_t)hal_time_ms());
    if (calibrating) heading_cal_add(&cal, mag.mag_mg);
    if (pose >= 0)   pose_feed();
}

static bool calibrate_gyro(void)
{
    for (int i = 0; i < 3; i++)
        gyro_cal_init(&gyro_cal[i], 500, F16(3.0));
    uint32_t t0 = (uint32_t)hal_time_ms();
    while ((uint32_t)hal_time_ms() - t0 < 5000U)
    {
        imu_data_t d;
        if (imu_update() != 0 || !imu_get_latest(&d))
            continue;
        for (int i = 0; i < 3; i++)
            gyro_cal_feed(&gyro_cal[i], milli(d.gyro_mdps[i]));
        if (gyro_cal[0].done && gyro_cal[1].done && gyro_cal[2].done)
            return !gyro_cal[0].failed && !gyro_cal[1].failed && !gyro_cal[2].failed;
        hal_timer_delay_ms(2);
    }
    return false;
}

int main(void)
{
    tc_init();
    hal_timer_delay_ms(300);
    tc_print("\r\n==== Lattice hardware test: compass axes, calibration, heading (props OFF) ====\r\n");
    (void)board_init();

    bool imu_ok = (imu_init() == 0);
    tc_result(imu_ok, "IMU found", "SPI1 wiring");
    int ret = compass_init();
    compass_ok = (ret == COMPASS_OK);
    tc_result(compass_ok, "compass found", "I2C0 SDA/SCL, power, GND of the GPS module");
    tc_print("  chip: "); tc_print(compass_device_name()); tc_print("\r\n");
    tc_result(compass_device_selected() == COMPASS_DEVICE_IST8310, "it is the IST8310",
              "another chip: HEADING_IST8310_DELAY_MS is wrong for it");
    if (!imu_ok || !compass_ok)
        for (;;) hal_timer_delay_ms(1000);

    tc_print("  gyro: keep the drone still ...\r\n");
    while (!calibrate_gyro())
        tc_print("  it moved (or no IMU data), again ...\r\n");
    tc_result(true, "gyro calibrated", NULL);

    attitude_init(&att, F16(0.9995), F16(20.0), F16(0.002));
    (void)heading_init(&heading, &cfg);
    last_imu_us = hal_time_us();
    print_help();

    uint32_t last_print = 0;
    for (;;)
    {
        uint32_t now = (uint32_t)hal_time_ms();
        imu_service();
        compass_service(now);

        uint8_t key;
        if (hal_uart_read(HAL_UART_0, &key, 1, 0) == 1)
        {
            if (key >= '1' && key <= '6') pose_start(key - '1');
            else if (key == 'a') axis_verdict();
            else if (key == 'c') cal_key();
            else if (key == 'x') { calibrating = false; tc_print("  calibration stopped\r\n"); }
            else if (key == 'l') live = !live;
            else if (key == 'h') print_help();
        }

        if ((live || calibrating) &&
            (uint32_t)(now - last_print) >= (calibrating ? 1000U : LIVE_PERIOD_MS))
        {
            last_print = now;
            print_live(now);
        }
    }
    return 0;
}
