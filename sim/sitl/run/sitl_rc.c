/*
 * sitl_rc.c - what happens when the radio link is lost?
 *
 * A scripted pilot flies with real iBUS frames on UART1, so rc_service() and
 * the iBUS driver run as on the board: arm by switch, climb to 5 m, hover.
 * At RC_LOSS_S the frames stop (or become receiver failsafe frames).
 *
 * takeoff:HOVER:SECONDS[:gentle|:sit|:ground][:blind|:nobaro][:curve|:acchigh|:acclow]
 *   A drone that hovers at throttle HOVER loses the link SECONDS after it
 *   leaves the ground.  Default: the pilot pulls up fast (1.5 x hover).
 *   gentle  1.1 x hover instead
 *   sit     first 10 s on the ground at 30% (or 0.9 x hover if that is less)
 *   up=V    instead: climb steadily at V m/s until the link is lost
 *   ground  the link is lost SECONDS into that sit: it must not take off
 *   blind   the barometer stops together with the link
 *   nobaro  the barometer dies right after arming, before the takeoff
 *   alt=M   hover at M metres (default 5)
 *   learn=K the learned hover is K times the true one when the link is lost
 *   steady  the link is lost in a steady hover: it must not climb at all
 *   curve   thrust grows with throttle squared, as many real motors do
 *   acchigh, acclow   the accelerometer reads 3% too much or too little
 *   shift=G  the accelerometer reads G more (in g, may be negative) only while
 *           the motors turn, so it cannot be measured before takeoff
 *   vib=G, gvib=D  propeller vibration at hover: G g and D deg/s, before filters
 *   dc=G    average accelerometer error that grows with the throttle, G at hover
 *   beat=G, beatf=F  slow swing of G g at F Hz (aliased vibration)
 * All of them: sh sim/sitl/run/run_takeoff.sh and run_blind.sh
 *
 * arm_nobaro   no arming without a barometer.
 *
 * The other scenarios fly any drone too:  SITL_HOVER=0.57 ./sitl linklost
 * SITL_NOBARO=1: the barometer dies right after arming.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sitl.h"
#include "events.h"
#include "orchestrator.h"
#include "sim_plant.h"

#define RC_LOSS_S   14.0
#define NEVER       1e9

/* from the moment of loss, except BARO_DEAD: from arming */
enum { BARO_OK, BARO_FREEZE, BARO_STUCK, BARO_DEAD };

typedef struct {
    const char *name;
    bool   on_ground;       /* armed on the ground, throttle low            */
    bool   fs_frames;       /* receiver failsafe frames instead of silence  */
    int    baro;
    double back_s;          /* link returns this long after the loss        */
    bool   back_switch;     /* arm switch position when it returns          */
    double lost_again_s;    /* second loss, counted from the first          */
    double tilt_deg;        /* roll stick at the moment of loss             */
    double yaw_dps;         /* yaw stick from 3 s before the loss; the roll
                             * stick is then held for 1.5 s, not 0.7        */
    double tilt_s;          /* held this long before it, 0 = 0.7 s          */
    bool   climb;           /* 50% throttle in the last second              */
    bool   alt_hold;        /* altitude hold engaged before the loss        */
    double imu_fault_s;     /* the IMU dies this long after the loss        */
    double climb_mps;       /* steady climb until the loss, 0 = none          */
    double takeoff_s;       /* loss this long after leaving the ground      */
    bool   gentle, sit, ground;     /* how the pilot takes off, see the top         */
    double alt_m;           /* hover height, 0 = 5 m                        */
    bool   steady;          /* lost in a steady hover: no climb allowed     */
} rc_case_t;

static const rc_case_t RC[] = {
    /* the six from notes/agents/TASK_failsafe.md */
    { .name = "linklost" },
    { .name = "linklost_baro", .baro = BARO_FREEZE },
    { .name = "linklost_ground", .on_ground = true },
    { .name = "linkback_on", .back_s = 3.0, .back_switch = true },
    { .name = "linkback_off", .back_s = 3.0, .back_switch = false },
    { .name = "linklost_fsframes", .fs_frames = true },
    /* extra */
    { .name = "linklost_stuckbaro", .baro = BARO_STUCK },
    { .name = "linklost_tilted", .tilt_deg = 20.0 },
    { .name = "linklost_tilt30", .tilt_deg = 30.0, .tilt_s = 1.5 },
    { .name = "linklost_climb", .climb = true },
    { .name = "linklost_climb_baro", .climb = true, .baro = BARO_FREEZE },
    { .name = "linklost_althold", .alt_hold = true },
    { .name = "linklost_twice", .back_s = 2.0, .back_switch = true, .lost_again_s = 2.6 },
    { .name = "linklost_imu", .imu_fault_s = 2.0 },
    /* tilted and turning */
    { .name = "linklost_turn10_right", .tilt_deg = 10.0, .yaw_dps =  60.0 },
    { .name = "linklost_turn10_left",  .tilt_deg = 10.0, .yaw_dps = -60.0 },
    { .name = "linklost_turn30_right", .tilt_deg = 30.0, .yaw_dps =  60.0 },
    { .name = "linklost_turn30_left",  .tilt_deg = 30.0, .yaw_dps = -60.0 },
};

/* What the run measured, from the moment of loss. */
typedef struct {
    bool   armed_at_loss, armed_before_back, rearmed, runs_after_fault;
    double alt_at_loss, max_alt, end_alt;
    double t_ground, impact, t_disarm, disarm_alt;  /* times: s after loss, -1 = never */
    double max_down, max_tilt, max_step, back_roll;
    double up_detected;     /* climb speed when the loss is noticed (+0.5 s) */
    double last_up;         /* last moment it still went up                  */
    double t_peak;          /* when it was highest                           */
    double roll_at_loss, yaw_at_loss;       /* true roll, body yaw rate             */
    double low, regained;   /* lowest so far; most height won back from there */
} result_t;

/* ---------------- transmitter ---------------- */

static void push_frame(double thr, double roll_deg, double yaw_dps, bool arm, bool alt)
{
    uint16_t ch[14];
    for (int i = 0; i < 14; i++) ch[i] = 1500;
    ch[0] = (uint16_t)lround(1500.0 + roll_deg / 30.0 * 500.0);
    ch[2] = (uint16_t)lround(thr <= 0.0 ? 1000.0 : 1030.0 + thr * 970.0);
    ch[3] = (uint16_t)lround(1500.0 + yaw_dps / 90.0 * 500.0);
    ch[4] = arm ? 2000 : 1000;
    ch[5] = alt ? 2000 : 1000;

    uint8_t f[32] = { 0x20, 0x40 };
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < 14; i++) {
        f[2 + 2 * i] = (uint8_t)(ch[i] & 0xFF);
        f[3 + 2 * i] = (uint8_t)(ch[i] >> 8);
    }
    for (int i = 0; i < 30; i++) sum = (uint16_t)(sum - f[i]);
    f[30] = (uint8_t)(sum & 0xFF);
    f[31] = (uint8_t)(sum >> 8);
    sitl_uart1_push(f, 32);
}

/* First six channels as captured from the FS-iA6B in failsafe (see ibus.c). */
static void push_failsafe_frame(void)
{
    static const uint16_t raw[6] = { 0xC5DB, 0xB5DD, 0x23E8, 0xC5DC, 0xF3E8, 0x8414 };
    uint8_t f[32] = { 0x20, 0x40 };
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < 14; i++) {
        uint16_t v = i < 6 ? raw[i] : 1500;
        f[2 + 2 * i] = (uint8_t)(v & 0xFF);
        f[3 + 2 * i] = (uint8_t)(v >> 8);
    }
    for (int i = 0; i < 30; i++) sum = (uint16_t)(sum - f[i]);
    f[30] = (uint8_t)(sum & 0xFF);
    f[31] = (uint8_t)(sum >> 8);
    sitl_uart1_push(f, 32);
}

/* ---------------- pilot ---------------- */

/* Throttle and roll the pilot wants.  back = time the link returned. */
static void pilot(const rc_case_t *c, double t, double back,
                  const sim_truth_t *tr, double *thr, double *roll)
{
    double alt = -tr->pos_ned_m[2], up = -tr->vel_ned_m[2];

    *thr = 0.0;
    *roll = 0.0;
    if (c->on_ground || t < 1.5)
        return;

    if (c->takeoff_s > 0) {
        double h = sim_hover_throttle();
        if (c->ground || (c->sit && t < 11.5)) {
            *thr = fmin(0.30, 0.9 * h);
            return;
        }
        if (c->climb_mps > 0) {
            *thr = fmax(0.8 * h, fmin(1.5 * h, h + h / 0.327 * 0.25 * (c->climb_mps - up)));
            return;
        }
        double gap = fmax(-2.0, fmin(2.0, (c->alt_m > 0 ? c->alt_m : 5.0) - alt));
        if (c->alt_m <= 0) gap = 5.0 - alt;
        *thr = h + h / 0.327 * (0.06 * gap - 0.08 * up);
        *thr = fmax(0.8 * h, fmin((c->gentle ? 1.1 : 1.5) * h, *thr));
        return;
    }

    /* numbers for the standard drone, scaled to this one */
    double k = sim_hover > 0 ? sim_hover / 0.327 : 1.0;
    *thr = sim_hover_throttle() + k * (0.06 * (5.0 - alt) - 0.08 * up);
    *thr = fmax(k * 0.26, fmin(k * 0.45, *thr));
    if (t > RC_LOSS_S - 1.0 && t < back && c->climb)
        *thr = k * 0.50;
    if (t > RC_LOSS_S - (c->tilt_s > 0 ? c->tilt_s : c->yaw_dps != 0 ? 1.5 : 0.7) && t < back)
        *roll = c->tilt_deg;

    /* Link back: the stick was pulled down.  Raise it slowly from the bottom
     * until it meets the drone's own throttle, and try the roll stick. */
    if (t >= back) {
        if (t < back + 1.0)      *thr = 0.0;
        else if (t < back + 4.0) *thr = k * 0.13 * (t - back - 1.0);
        if (t > back + 0.1 && t < back + 1.1) *roll = 8.0;
    }
}

/* ---------------- one run ---------------- */

static double motor_mean(void)
{
    orchestrator_status_t st;
    orchestrator_get_status(&st);
    return (st.applied_us[0] + st.applied_us[1] + st.applied_us[2] +
            st.applied_us[3] - 4000) / 4000.0;
}

static void print_new_events(double since_loss, double alt)
{
    static uint16_t seen;
    event_t e;
    while (seen != events_latest()) {
        if (events_get(++seen, &e) && since_loss >= 0)
            fprintf(stderr, "  +%6.2f s  alt %6.2f m  event %2u aux %u value %d\n",
                    since_loss, alt, e.code, e.aux, (int)e.value);
    }
}

static void fly(const rc_case_t *c, result_t *r)
{
    const double back  = c->back_s > 0 ? RC_LOSS_S + c->back_s : NEVER;
    const double again = c->lost_again_s > 0 ? RC_LOSS_S + c->lost_again_s : NEVER;
    double loss = c->takeoff_s > 0 ? NEVER : RC_LOSS_S;    /* set at takeoff */
    double end  = (back < NEVER && again == NEVER) ? back + 14.0 : RC_LOSS_S + 65.0;
    const double level_by = c->tilt_deg > 0 ? 1.5 : 0.0;  /* 0.5 s of it: link timeout */
    double stick = 0, prev_mean = 0, prev_down = 0;

    *r = (result_t){ .t_ground = -1, .t_disarm = -1 };
    sim_start(0.0);
    csv_header();

    for (int step = 0; sim_time_s() < end; step++) {
        double t = sim_time_s() + 0.001;
        sim_truth_t tr;
        double want, roll;

        sim_plant_truth(&tr);
        if (loss == NEVER && t > 1.5 && (c->ground || !tr.on_ground)) {
            loss = t + c->takeoff_s;
            end = loss + 65.0;
        }
        bool lost = (t >= loss && t < back) || t >= again;

        /* the pilot moves the stick at a limited speed */
        pilot(c, t, back, &tr, &want, &roll);
        if (lost && t < back && t > loss + 1.0) want = 0.0;
        double slew = c->climb || (c->takeoff_s > 0 && !c->gentle) ? 0.002 : 0.0005;
        stick += fmax(-slew, fmin(slew, want - stick));

        if (step % 7 == 0) {
            bool arm = t > 1.2 && (t < back || c->back_switch);
            double yaw = t > RC_LOSS_S - 3.0 && t < back ? c->yaw_dps : 0.0;
            if (!lost)             push_frame(stick, roll, yaw, arm, c->alt_hold && t > 9.0);
            else if (c->fs_frames) push_failsafe_frame();
        }

        /* faults */
        baro_dead = baro_dead || (c->baro == BARO_DEAD && orchestrator_is_armed());
        if (t >= loss) {
            baro_freeze = c->baro == BARO_FREEZE;
            baro_stuck  = c->baro == BARO_STUCK;
        }
        bool imu_dead = c->imu_fault_s > 0 && t >= loss + c->imu_fault_s;
        sim_plant_set_imu_dropout(imu_dead);

        if (t < loss) {
            r->armed_at_loss = orchestrator_is_armed();
            r->alt_at_loss = -tr.pos_ned_m[2];
            r->roll_at_loss = tr.euler_deg[0];
            r->yaw_at_loss = tr.omega_dps[2];
        }
        if (t < back) r->armed_before_back = orchestrator_is_armed();

        sim_ms();

        /* measure */
        sim_plant_truth(&tr);
        double alt = -tr.pos_ned_m[2], down = tr.vel_ned_m[2], mean = motor_mean();
        double since = t - loss;
        double tilt = fmax(fabs(tr.euler_deg[0]), fabs(tr.euler_deg[1]));

        r->end_alt = alt;
        if (since >= 0) {
            if (since < 0.5)  r->up_detected = -down;
            if (down < -0.1)  r->last_up = since;
            if (alt > r->max_alt) { r->t_peak = since; r->low = alt; }
            r->low = fmin(r->low, alt);
            r->regained = fmax(r->regained, alt - r->low);
            if (r->t_ground < 0 && tr.on_ground) { r->t_ground = since; r->impact = prev_down; }
            if (c->ground) r->max_alt = fmax(r->max_alt, alt);
            if (r->t_ground < 0) {
                r->max_down = fmax(r->max_down, down);
                r->max_alt  = fmax(r->max_alt, alt);
                if (since > level_by && t < back) r->max_tilt = fmax(r->max_tilt, tilt);
            }
            if (!orchestrator_is_armed()) {
                if (r->t_disarm < 0) { r->t_disarm = since; r->disarm_alt = alt; }
            } else {
                if (r->t_disarm >= 0) r->rearmed = true;
                /* altitude hold makes its own steps from barometer noise until
                 * the 0.5 s link timeout: not what is tested here */
                if (!c->alt_hold || since > 0.49)
                    r->max_step = fmax(r->max_step, fabs(mean - prev_mean));
            }
            if (t >= back && t < back + 1.5) r->back_roll = fmax(r->back_roll, tr.euler_deg[0]);
            if (imu_dead && since > c->imu_fault_s + 0.05 && mean > 0) r->runs_after_fault = true;
        }
        prev_mean = mean;
        prev_down = down;
        print_new_events(since, alt);
        if (step % 10 == 0) csv_row(t, roll);
        if (r->t_disarm >= 0 && since > r->t_disarm + 6.0) break;
    }
}

/* ---------------- pass / fail ---------------- */

static void check_landing(const rc_case_t *c, const result_t *r)
{
    check(r->t_ground > 0, "reached the ground after, s", r->t_ground, "> 0");
    check(r->t_disarm > 0 && r->t_disarm < 59.0, "disarmed after (not by the time limit), s",
          r->t_disarm, "0 .. 59");
    check(r->disarm_alt < 0.05, "height when disarmed, m", r->disarm_alt, "< 0.05");
    check(r->max_step < 0.035, "largest throttle step in 2 ms", r->max_step, "< 0.035");
    if (c->back_s <= 0)
        check(r->max_tilt < 5.0, "largest tilt, deg", r->max_tilt, "< 5");
    if (c->baro == BARO_OK)
        check(r->max_down < 1.0, "fastest descent, m/s", r->max_down, "< 1");
}

/* It must never climb or stay up.  It may only coast: slowing down at 0.15 g
 * from the speed it had when the loss was noticed, plus 1 s to react; then at
 * least 0.25 m/s down on average, plus 3 s for the slow start and the landing. */
static void check_comes_down(const result_t *r)
{
    char limit[32];
    double coast = 0.5 + 1.0 + fmax(r->up_detected, 0.0) / (0.15 * 9.81);

    snprintf(limit, sizeof(limit), "< %.1f", coast);
    check(r->last_up < coast, "last moment it still went up, s", r->last_up, limit);
    check(r->t_peak < coast, "highest point after, s", r->t_peak, limit);
    check(r->regained < 0.3, "height won back on the way down, m", r->regained, "< 0.3");
    double down_by = coast + r->max_alt / 0.25 + 3.0;
    snprintf(limit, sizeof(limit), "0 .. %.1f", down_by);
    check(r->t_ground > 0 && r->t_ground < down_by, "on the ground in time, s",
          r->t_ground, limit);
}

static void check_case(const rc_case_t *c, const result_t *r)
{
    fprintf(stderr, "[CHECK] %s: lost at %.2f m, highest %.2f m, ground +%.1f s at %.2f m/s, "
            "disarmed +%.1f s\n", c->name, r->alt_at_loss, r->max_alt,
            r->t_ground, r->impact, r->t_disarm);
    check(r->armed_at_loss, "armed when the link was lost", r->armed_at_loss, "1");
    check(!r->rearmed, "armed again by itself", r->rearmed, "0");
    if (c->yaw_dps != 0)
        fprintf(stderr, "  at the loss: true roll %.1f deg, yaw rate %.1f deg/s\n",
                r->roll_at_loss, r->yaw_at_loss);

    if (c->on_ground) {
        check(r->t_disarm >= 0 && r->t_disarm < 0.6, "disarmed after, s", r->t_disarm, "0 .. 0.6");
        return;
    }
    if (c->ground) {
        check(r->max_alt < 0.05, "highest, m", r->max_alt, "< 0.05");
        check(r->t_disarm > 0 && r->t_disarm < 20.0, "disarmed after, s", r->t_disarm, "0 .. 20");
        return;
    }
    if (c->takeoff_s > 0) {
        check(r->alt_at_loss > 0.002, "height at the loss, m", r->alt_at_loss, "> 0.002");
        check_landing(c, r);
        check_comes_down(r);
        if (c->steady)
            check(r->max_alt - r->alt_at_loss < 0.10, "climbed after the loss, m",
                  r->max_alt - r->alt_at_loss, "< 0.10");
        if (c->steady)
            check(r->t_disarm < 15.0, "touchdown found before the 15 s limit, s",
                  r->t_disarm, "< 15");
        return;
    }
    check(r->alt_at_loss > 4.0, "height at the loss, m", r->alt_at_loss, "> 4");

    if (c->imu_fault_s > 0) {
        check(r->t_disarm >= c->imu_fault_s, "flew until the IMU fault, s", r->t_disarm, ">= 2");
        check(!r->runs_after_fault, "motors run 50 ms after the fault", r->runs_after_fault, "0");
        return;
    }
    if (c->back_s <= 0) {
        check_landing(c, r);
        return;
    }

    check(r->armed_before_back, "still armed just before the return", r->armed_before_back, "1");
    if (!c->back_switch) {
        double d = r->t_disarm - c->back_s;
        check(d >= 0 && d < 0.05, "disarmed after the return, s", d, "0 .. 0.05");
    } else if (c->lost_again_s > 0) {
        check_landing(c, r);
    } else {
        check(r->back_roll > 4.0, "pilot can roll the drone, deg", r->back_roll, "> 4");
        check(r->max_step < 0.035, "largest throttle step in 2 ms", r->max_step, "< 0.035");
        check(orchestrator_is_armed(), "armed at the end", orchestrator_is_armed(), "1");
        check(r->end_alt > 4.0, "pilot climbed back, m", r->end_alt, "> 4");
    }
}

/* The number after ":key=" in the options, or the default. */
static double option(const char *options, const char *key, double other)
{
    const char *at = strstr(options, key);
    return at ? atof(at + strlen(key)) : other;
}

/* The barometer is dead at start-up: no arming.  It answers from 8 s on; the
 * switch, still ON, must not arm by itself; OFF and ON again must. */
static int run_arm_nobaro(void)
{
    bool armed_early = false, motors_early = false, told = false;
    baro_dead = true;
    sim_start(0.0);
    csv_header();
    for (int step = 0; sim_time_s() < 22.0; step++) {
        double t = sim_time_s() + 0.001;
        baro_dead = t < 8.0;
        if (step % 7 == 0) push_frame(0, 0, 0, t > 3.0 && (t < 18.0 || t > 19.0), false);
        sim_ms();
        if (t < 19.0) {
            armed_early  = armed_early || orchestrator_is_armed();
            motors_early = motors_early || motor_mean() > 0;
        }
        event_t e;
        for (uint16_t i = 1; i <= events_latest(); i++)
            if (events_get(i, &e) && e.code == EV_ARM_REFUSED && e.aux == EV_ARM_NO_BARO)
                told = true;
        if (step % 10 == 0) csv_row(t, 0);
    }
    fprintf(stderr, "[CHECK] arm_nobaro (ORCH_ARM_NEEDS_BARO=%d)\n", ORCH_ARM_NEEDS_BARO);
    check(armed_early == !ORCH_ARM_NEEDS_BARO, "armed before OFF -> ON with a barometer",
          armed_early, ORCH_ARM_NEEDS_BARO ? "0" : "1");
    check(motors_early == !ORCH_ARM_NEEDS_BARO, "motors moved before that", motors_early,
          ORCH_ARM_NEEDS_BARO ? "0" : "1");
    check(told == ORCH_ARM_NEEDS_BARO, "event: refused, no barometer", told,
          ORCH_ARM_NEEDS_BARO ? "1" : "0");
    check(orchestrator_is_armed(), "armed after OFF -> ON", orchestrator_is_armed(), "1");
    return check_result();
}

static bool run_takeoff(const char *name, int *exit_code)
{
    rc_case_t c = { .name = name };
    int used = 0;
    if (sscanf(name, "takeoff:%lf:%lf%n", &sim_hover, &c.takeoff_s, &used) != 2)
        return false;

    const char *options = name + used;
    c.gentle  = strstr(options, ":gentle") != NULL;
    c.ground  = strstr(options, ":ground") != NULL;
    c.sit     = strstr(options, ":sit") != NULL;
    c.baro    = strstr(options, ":blind") ? BARO_FREEZE :
                strstr(options, ":nobaro") ? BARO_DEAD : BARO_OK;
    if (strstr(options, ":acchigh")) sim_acc_gain = 1.03;
    if (strstr(options, ":acclow"))  sim_acc_gain = 0.97;
    sim_curve = strstr(options, ":curve") != NULL;
    c.steady = strstr(options, ":steady") != NULL;
    c.climb_mps   = option(options, ":up=", 0);
    c.alt_m       = option(options, ":alt=", 0);
    sim_acc_shift = option(options, ":shift=", 0);
    sim_learn     = option(options, ":learn=", 1);
    sim_vib       = option(options, ":vib=", 0);
    sim_gyro_vib  = option(options, ":gvib=", 0);
    sim_acc_dc    = option(options, ":dc=", 0);
    sim_beat      = option(options, ":beat=", 0);
    sim_beat_hz   = option(options, ":beatf=", 1);

    result_t r;
    fly(&c, &r);
    check_case(&c, &r);
    *exit_code = check_result();
    return true;
}

bool sitl_rc_run(const char *name, int *exit_code)
{
    if (run_takeoff(name, exit_code))
        return true;
    if (strcmp(name, "arm_nobaro") == 0) {
        *exit_code = run_arm_nobaro();
        return true;
    }

    for (unsigned i = 0; i < sizeof(RC) / sizeof(RC[0]); i++) {
        if (strcmp(name, RC[i].name) != 0)
            continue;
        rc_case_t c = RC[i];
        result_t r;
        if (getenv("SITL_HOVER")) sim_hover = atof(getenv("SITL_HOVER"));
        if (getenv("SITL_NOBARO")) c.baro = BARO_DEAD;
        fly(&c, &r);
        check_case(&c, &r);
        *exit_code = check_result();
        return true;
    }
    return false;
}
