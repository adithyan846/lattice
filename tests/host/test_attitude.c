/***********************************************************************************
 * FILE ID         : test_attitude.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of control/attitude.c: yaw while tilted
 *
 * Truth is the direction of gravity seen from the drone, turned with doubles in
 * 0.1 ms steps.  Except in the last test the accelerometer has no weight
 * (alpha 1), so only the gyro part is tested.
 ***********************************************************************************/
#include "test.h"
#include "attitude.h"
#include <math.h>
#include <stdlib.h>

#define DT      F16(0.002)          /* 500 Hz */
#define RAD     (3.14159265358979 / 180.0)
#define FX(x)   ((fix16_t)lround((x) * 65536.0))

static double deg(fix16_t v) { return v / 65536.0; }

/* ---- truth: gravity in body axes (FRD), length 1 ---- */
typedef struct { double x, y, z; } grav_t;

static grav_t grav(double roll, double pitch)
{
    grav_t g = { -sin(pitch * RAD), sin(roll * RAD) * cos(pitch * RAD),
                 cos(roll * RAD) * cos(pitch * RAD) };
    return g;
}
static double true_roll(grav_t g)  { return atan2(g.y, g.z) / RAD; }
static double true_pitch(grav_t g) { return atan2(-g.x, hypot(g.y, g.z)) / RAD; }

/* One 2 ms tick with constant body rates in deg/s:  g' = g x w */
static void turn(grav_t *g, double wx, double wy, double wz)
{
    const double h = 0.0001 * RAD;
    for (int i = 0; i < 20; i++) {
        grav_t o = *g;
        double mx = o.x + 0.5 * h * (o.y * wz - o.z * wy);   /* midpoint */
        double my = o.y + 0.5 * h * (o.z * wx - o.x * wz);
        double mz = o.z + 0.5 * h * (o.x * wy - o.y * wx);
        g->x = o.x + h * (my * wz - mz * wy);
        g->y = o.y + h * (mz * wx - mx * wz);
        g->z = o.z + h * (mx * wy - my * wx);
    }
}

/* Feeds the accelerometer of a drone that is not accelerating. */
static void update(attitude_t *a, double wx, double wy, double wz, grav_t g)
{
    attitude_update(a, FX(wx), FX(wy), FX(wz), FX(-g.x), FX(-g.y), FX(-g.z), DT);
}

static void start(attitude_t *a, double alpha, grav_t g)
{
    attitude_init(a, FX(alpha), F16(20.0), DT);
    update(a, 0, 0, 0, g);          /* first reading sets the angles */
}

static double wrap(double d) { return d - 360.0 * floor((d + 180.0) / 360.0); }

static double worse(double worst, double roll, double pitch, grav_t g)
{
    return fmax(worst, fmax(fabs(wrap(roll - true_roll(g))), fabs(pitch - true_pitch(g))));
}

/* Largest error in 3 s of yawing with `tilt` deg of roll.
 * level_turn: the nose goes round the horizon and the roll is held (what the
 * pilot and the angle loop do).  Otherwise the drone spins about its own z axis
 * and the tilt moves from roll to pitch and back. */
static void compare(double tilt, double yaw, bool level_turn,
                    double *none, double *small, double *full)
{
    grav_t g = grav(tilt, 0);
    double wy = level_turn ? yaw * sin(tilt * RAD) : 0;
    double wz = level_turn ? yaw * cos(tilt * RAD) : yaw;
    double sr = tilt, sp = 0;               /* small-angle formula */
    double nr = tilt, np = 0;               /* before the fix      */
    attitude_t a;

    *none = *small = *full = 0;
    start(&a, 1.0, g);
    for (int i = 0; i < 1500; i++) {
        update(&a, 0, wy, wz, g);
        turn(&g, 0, wy, wz);
        double dr = sp * RAD * wz, dp = wy - sr * RAD * wz;
        sr += dr * 0.002;
        sp += dp * 0.002;
        np += wy * 0.002;
        *none  = worse(*none, nr, np, g);
        *small = worse(*small, sr, sp, g);
        *full  = worse(*full, deg(a.roll), deg(a.pitch), g);
    }
}

static void test_yaw_while_tilted(void)
{
    static const double tilts[] = { 10, 30, 45 }, yaws[] = { 60, -60, 90, -90 };
    printf("  largest roll or pitch error in 3 s, deg (gyro only)\n"
           "  turn         roll   yaw | before  small-angle   full (attitude.c)\n");
    for (int level_turn = 1; level_turn >= 0; level_turn--)
        for (int t = 0; t < 3; t++)
            for (int y = 0; y < 4; y++) {
                double none, small, full;
                compare(tilts[t], yaws[y], level_turn, &none, &small, &full);
                printf("  %-11s  %4.0f  %+4.0f | %6.2f  %11.2f  %6.2f\n",
                       level_turn ? "roll held" : "about own z",
                       tilts[t], yaws[y], none, small, full);
                CHECK(full < 0.5);
                CHECK(none > 5.0);          /* the case is worth testing */
            }
}

/* All three rates at once.  Returns the largest error, in deg. */
static double tumble(double size, double *steepest)
{
    grav_t g = grav(0, 0);
    attitude_t a;
    double worst = 0;
    start(&a, 1.0, g);
    *steepest = 0;
    for (int i = 0; i < 5000; i++) {
        double t = i * 0.002;
        double wx = size * 80 * sin(1.3 * t), wy = size * 60 * cos(1.7 * t);
        double wz = size * 70 * sin(0.9 * t);
        update(&a, wx, wy, wz, g);
        turn(&g, wx, wy, wz);
        worst = worse(worst, deg(a.roll), deg(a.pitch), g);
        *steepest = fmax(*steepest, fabs(true_pitch(g)));
    }
    return worst;
}

static void test_combined_motion(void)
{
    double steepest, worst = tumble(0.45, &steepest);
    printf("  10 s, pitch up to %.0f deg: largest error %.2f deg\n", steepest, worst);
    CHECK(steepest > 55 && steepest < 65);
    CHECK(worst < 0.5);

    /* steeper, printed only: 2 ms steps get less exact as tan(pitch) grows */
    for (double size = 0.55; size < 0.68; size += 0.05) {
        worst = tumble(size, &steepest);
        printf("  10 s, pitch up to %.0f deg: largest error %.2f deg (not checked)\n",
               steepest, worst);
    }
}

static void test_level_yaw_changes_nothing(void)
{
    grav_t g = grav(0, 0);
    attitude_t a;
    start(&a, 1.0, g);
    for (int i = 0; i < 1500; i++) update(&a, 0, 0, 90, g);
    CHECK_EQ(a.roll, 0);
    CHECK_EQ(a.pitch, 0);
}

/* Roll 5 deg, yaw 40 deg/s, pitch up to `top` and back down at 100 deg/s. */
static double over_the_top(double top, double *fastest_roll)
{
    grav_t g = grav(5, 0);
    attitude_t a;
    int n = (int)(top / 100.0 / 0.002);
    start(&a, 1.0, g);
    *fastest_roll = 0;
    for (int i = 0; i < 2 * n; i++) {
        double s = i < n ? 1 : -1;          /* the exact way back */
        fix16_t before = a.roll;
        update(&a, 0, s * 100, s * 40, g);
        turn(&g, 0, s * 100, s * 40);
        *fastest_roll = fmax(*fastest_roll, fabs(deg(a.roll - before)) / 0.002);
    }
    return worse(0, deg(a.roll), deg(a.pitch), g);
}

/* Near 90 deg of pitch roll has no meaning; the rate must stay finite. */
static void test_near_vertical(void)
{
    static const double tops[] = { 60, 75, 85, 90, 100, 120 };
    for (int i = 0; i < 6; i++) {
        double rate, err = over_the_top(tops[i], &rate);
        printf("  %3.0f deg pitched and back: error left %6.2f deg, fastest roll rate %4.0f deg/s\n",
               tops[i], err, rate);
        CHECK(rate < 11.5 * 108.0);         /* tan limit x the size of (100, 40) */
        if (tops[i] <= 75) CHECK(err < 0.5);
    }

    /* the worst rates the gyro can report, at any angle, must not misbehave */
    attitude_t a;
    start(&a, 1.0, grav(0, 0));
    srand(1);
    for (int i = 0; i < 100000; i++) {
        double r[3];
        for (int k = 0; k < 3; k++) r[k] = (rand() % 4001) - 2000;
        update(&a, r[0], r[1], r[2], grav(0, 0));
        CHECK(a.roll != FIX16_MAX && a.roll != FIX16_MIN);
        CHECK(a.pitch != FIX16_MAX && a.pitch != FIX16_MIN);
    }
}

/* With the flight filter weight and a true accelerometer: 10 deg of roll held
 * for 10 s at 60 deg/s.  Was 38 deg of pitch error before the fix. */
static void test_with_accelerometer(void)
{
    for (int s = -1; s <= 1; s += 2) {
        grav_t g = grav(10, 0);
        attitude_t a;
        double worst = 0;
        start(&a, 0.9995, g);
        for (int i = 0; i < 5000; i++) {
            update(&a, 0, s * 60 * sin(10 * RAD), s * 60 * cos(10 * RAD), g);
            worst = worse(worst, deg(a.roll), deg(a.pitch), g);
        }
        printf("  yaw %+d deg/s: largest error %.3f deg\n", s * 60, worst);
        CHECK(worst < 0.1);
    }
}

int main(void)
{
    RUN(test_yaw_while_tilted);
    RUN(test_combined_motion);
    RUN(test_level_yaw_changes_nothing);
    RUN(test_near_vertical);
    RUN(test_with_accelerometer);
    TEST_MAIN_END();
}
