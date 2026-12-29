/*
 * sitl_nav.c - fly control/nav.c in the simulator.
 *
 * SIMULATOR ONLY.  nav.c is not connected to orchestrator.c.  The hook below
 * reads the public status of the flight code and sends its answer through the
 * public setpoint functions, the way a pilot's sticks would.
 *
 *   nav:WHAT[:option]...
 *   WHAT     hold | mission | rtl | land | althold (the flight code's own
 *            altitude hold; the pilot flies, nav is off)
 *   w3, w6   wind of 3 or 6 m/s, towards north-east
 *   gust     gusts on top, 1.5 m/s (1 sigma), up to 3.75
 *   hdg      the heading is 10 deg wrong
 *   gps, compass, baro   that sensor stops ...
 *   pilot, throttle      the pilot moves the roll / throttle stick ...
 *   jump     GPS suddenly 15 m off for 0.6 s: must not matter
 *   shift    the same for good: must be reported like a lost GPS
 *   shift8   only 8 m, for good.  KNOWN FAILURE: it passes the check in pos_est
 *            and the drone follows it
 *   link     radio lost ...
 *   andgps, andcompass, andbaro   and that sensor 0.3 s after the radio
 *   switch, stick   the pilot does this 3 s after the radio returned
 *   nogps    no GPS at all, from the start
 *   far, late       start 54 m away, with an RTL limit of 20 m / 20 s
 *   @climb @fly @wait @down @touchdown   ... 1.5 s after this step began
 *            (default for hold and land: 5 s / 1.5 s after the command)
 *   back1, back8         the sensor returns after 0.6 s / 8 s
 *   nolink   no radio during the whole automatic flight
 *   h33      a drone that hovers at throttle 0.33 instead of 0.57
 *   curve    thrust grows with throttle squared
 *
 * All of them: sh sim/sitl/run/run_nav.sh
 * The drone hovers at throttle 0.57 and starts with the nose at 70 deg.
 * Every position limit is on the TRUE position, not on the estimate.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sitl.h"
#include "barometer.h"
#include "filter.h"
#include "imu.h"
#include "nav.h"
#include "orchestrator.h"
#include "sim_gps_compass.h"
#include "sim_plant.h"

#define FX(x)       ((fix16_t)lround((x) * 65536.0))
#define D(x)        ((x) / 65536.0)
#define RAD         (3.14159265358979323846 / 180.0)
#define HOVER       C.hover
#define YAW_DEG     70.0
#define ARM_S       6.0             /* pos_est needs a few fixes first        */
#define ITEMS       5
#define ITEM_HOLD_S 5

/* Limits.  Fixed before the first run, from the task. */
#define MAX_POS_M       3.0
#define MAX_ALT_M       1.0
#define MAX_LEAN_DEG    15.0
#define MAX_IMPACT_MPS  1.0
#define MAX_THR_STEP    0.035       /* as in sitl_rc.c                        */

enum { EV_NONE, EV_GPS, EV_COMPASS, EV_BARO, EV_PILOT, EV_THROTTLE, EV_JUMP, EV_SHIFT, EV_SHIFT8, EV_LINK };

static struct
{
    nav_mode_t  what;
    double      wind, gust, heading_error;
    int         event;
    nav_step_t  at;                 /* NAV_STEP_NONE: by time                 */
    double      back;               /* sensor returns after, s; 0 = never     */
    bool        nolink;
    double      hover;
    bool        althold, nogps, far, late;
    int         also;               /* EV_ of a sensor lost with the radio    */
    int         act;                /* EV_PILOT: stick, EV_THROTTLE: switch   */
} C;

static struct
{
    pos_est_t   est;
    nav_t       nav;
    nav_output_t out;
    pt1_t       acc[3];
    double      yaw, yaw_ms;        /* heading estimate, last compass sample  */
    bool        yaw_ok;
    double      stick_roll, stick_pitch, stick_thr;     /* pilot, deg / 0..1  */
    bool        link_lost;
    uint8_t     mode_switch;
} H;

static double wrap180(double d) { return d - 360.0 * floor((d + 180.0) / 360.0); }

/* ============================================================================
 * THE HOOK: every 2 ms, after the flight code's own tick
 * ========================================================================== */

/* Stand-in for the heading module: gyro, corrected slowly by the tilt
 * compensated compass.  Floats, simulator only. */
static void heading_tick(const orchestrator_status_t *st, const orchestrator_tuning_t *tu,
                         uint32_t ms)
{
    const double r = D(st->roll_deg) * RAD, p = D(st->pitch_deg) * RAD;
    compass_data_t c;

    H.yaw += (D(tu->gyro[1]) * sin(r) + D(tu->gyro[2]) * cos(r)) / cos(p) * 0.002;
    if (sim_compass_read(&c))
    {
        double x = c.mag_mg[0], y = c.mag_mg[1], z = c.mag_mg[2];
        double t = y * sin(r) + z * cos(r);
        double mag = atan2(-(y * cos(r) - z * sin(r)), x * cos(p) + t * sin(p)) / RAD;
        if (!H.yaw_ok) H.yaw = mag;
        H.yaw += wrap180(mag - H.yaw) / 16.0;
        H.yaw_ok = true;
        H.yaw_ms = ms;
    }
    if (ms - H.yaw_ms > 500) H.yaw_ok = false;
    H.yaw = wrap180(H.yaw);
}

static void hook(void)
{
    const uint32_t ms = (uint32_t)lround(sim_time_s() * 1000);
    orchestrator_status_t st;
    orchestrator_tuning_t tu;
    imu_data_t imu;
    barometer_data_t baro;
    gps_data_t gps;
    nav_input_t in = { .now_ms = ms, .est = &H.est };

    orchestrator_get_status(&st);
    orchestrator_get_tuning(&tu);
    if (!imu_get_latest(&imu)) return;
    heading_tick(&st, &tu, ms);

    in.heading_deg = FX(H.yaw + C.heading_error);
    in.heading_valid = H.yaw_ok;
    in.heading_ms = ms;

    pos_est_input_t pi = { .roll_deg = st.roll_deg, .pitch_deg = st.pitch_deg,
                           .att_valid = true, .att_ms = ms,
                           .heading_deg = in.heading_deg, .heading_valid = in.heading_valid,
                           .heading_ms = ms };
    for (int i = 0; i < 3; i++)
    {
        pi.accel_mg[i] = imu.accel_mg[i];
        in.accel_g[i] = pt1_apply(&H.acc[i], FX(imu.accel_mg[i] / 1000.0));
        in.gyro_dps[i] = tu.gyro[i];
    }
    pos_est_predict(&H.est, &pi, 2000, ms);
    if (sim_gps_read(&gps)) pos_est_gps(&H.est, &gps, ms);

    in.armed = orchestrator_is_armed();
    in.altitude_cm = st.altitude_cm;
    in.climb_cm_s = st.vertical_speed_cm_s;
    in.altitude_valid = barometer_get_latest(&baro) && baro.valid;
    in.altitude_ms = baro.timestamp_ms;
    in.roll_deg = st.roll_deg;
    in.pitch_deg = st.pitch_deg;
    in.throttle = st.alt_hold ? st.alt_hold_throttle : st.throttle;
    in.stick_valid = !H.link_lost && !(C.nolink && H.out.mode != NAV_OFF);
    in.alt_hold = st.alt_hold;
    in.mode_switch = H.mode_switch;
    in.stick_roll_deg = FX(H.stick_roll);
    in.stick_pitch_deg = FX(H.stick_pitch);
    in.stick_throttle = FX(H.stick_thr);

    nav_update(&H.nav, &in, &H.out);

    if (H.out.stop_motors)
    {
        orchestrator_set_throttle(0);
        orchestrator_request_arm(false);
        return;
    }
    if (H.out.use_throttle)
        orchestrator_set_alt_hold(false);
    if (H.out.use_attitude)
        orchestrator_set_attitude_setpoint(H.out.roll_deg, H.out.pitch_deg, 0);
    else
        orchestrator_set_attitude_setpoint(in.stick_roll_deg, in.stick_pitch_deg, 0);
    orchestrator_set_throttle(H.out.use_throttle ? H.out.throttle : in.stick_throttle);
}

/* ============================================================================
 * PILOT BEFORE THE COMMAND: flies by sight (true position) to a place
 * ========================================================================== */
static void fly_by_hand(const sim_truth_t *tr, const double place[3])
{
    double a[2], y = tr->euler_deg[2] * RAD;
    for (int i = 0; i < 2; i++)
        a[i] = fmax(-1.5, fmin(1.5, 0.25 * (place[i] - tr->pos_ned_m[i]))) - 0.9 * tr->vel_ned_m[i]
             - 0.15 * tr->wind_ned_mps[i];
    H.stick_pitch = fmax(-12, fmin(12, -(a[0] * cos(y) + a[1] * sin(y)) / 9.81 / RAD));
    H.stick_roll  = fmax(-12, fmin(12, (-a[0] * sin(y) + a[1] * cos(y)) / 9.81 / RAD));
    double up = fmax(-1.5, fmin(1.5, 0.6 * (place[2] + tr->pos_ned_m[2])));
    H.stick_thr = HOVER * (1 + 0.16 * (up + tr->vel_ned_m[2]));
}

/* ============================================================================
 * MISSION: a small test copy of what the MAVLink agent will deliver
 * ========================================================================== */
static const double WP[ITEMS][3] = {            /* true north, east, up, m */
    { 20, 0, 10 }, { 20, 25, 14 }, { -5, 25, 8 }, { -15, 5, 12 }, { 5, -10, 10 } };

static void make_items(nav_item_t it[ITEMS])
{
    for (int i = 0; i < ITEMS; i++)
    {
        sim_ned_to_latlon(WP[i][0], WP[i][1], &it[i].lat_e7, &it[i].lon_e7);
        it[i].alt_cm = (int32_t)lround(WP[i][2] * 100);
        it[i].hold_s = ITEM_HOLD_S;
        it[i].accept_radius_cm = 200;
    }
}

/* ============================================================================
 * ONE RUN
 * ========================================================================== */
static struct
{
    double cmd_s, event_s, fault_s, takeover_s, off_s;      /* -1 = not yet */
    double max_lean, max_tilt, max_step, end_s;
    /* hold */
    double ref[3], max_pos, max_alt; bool ref_ok;
    double ref_s;
    /* mission */
    double item_pos[ITEMS], item_alt[ITEMS], item_s[ITEMS];
    double gps_err;                 /* largest error of the estimate itself   */
    double worst, worst_gps, worst_nav;     /* true miss, and its two parts    */
    /* rtl, landing */
    double top_before_leaving; bool left;
    double ground_s, impact, slide, ground_dist, disarm_s, disarm_alt, disarm_dist;
    double lean_after_fault, max_sink;
    double lean_on_ground;          /* commanded just before the motors stop  */
    double dist_max;
    double roll_after;
    nav_fault_t fault;
    double alt_end;
    /* radio lost */
    double level_lean, rtl_s, down_s, act_s;
    double turn_alt;                /* true height when it turns for home     */
} R;

static bool link_rtl(void)                  /* the lost radio must bring it home */
{
    return C.event == EV_LINK && (C.what == NAV_HOLD || C.what == NAV_MISSION || C.althold) &&
           C.also == EV_NONE && !C.nogps && !C.far && !C.late && C.act == EV_NONE;
}

static bool goes_home(void) { return C.what == NAV_RTL || link_rtl(); }

static double horiz(const double a[3], const double b[3]) { return hypot(a[0] - b[0], a[1] - b[1]); }

static void event_now(double since)
{
    bool lost = C.back <= 0 || since < C.back;
    switch (C.event)
    {
    case EV_GPS:      sim_gps_set_lost(lost); break;
    case EV_COMPASS:  sim_compass_set_lost(lost); break;
    case EV_BARO:     baro_freeze = lost; break;
    case EV_PILOT:    H.stick_roll = since < 1.5 ? 10.0 : 0.0; break;
    case EV_THROTTLE: H.stick_thr = HOVER + fmin(0.15, 0.3 * since) - 0.3 * fmax(0, fmin(since - 2, 0.5)); break;
    case EV_JUMP:     sim_gps_set_jump(since < 0.6 ? 15.0 : 0.0, 0.0); break;
    case EV_SHIFT:    sim_gps_set_jump(15.0, 0.0); break;
    case EV_SHIFT8:   sim_gps_set_jump(8.0, 0.0); break;
    case EV_LINK:
        H.link_lost = lost;
        H.stick_roll = H.stick_pitch = 0;
        H.stick_thr = HOVER;
        if (since >= 0.3 && C.also == EV_GPS)     sim_gps_set_lost(true);
        if (since >= 0.3 && C.also == EV_COMPASS) sim_compass_set_lost(true);
        if (since >= 0.3 && C.also == EV_BARO)    baro_freeze = true;
        if (C.act != EV_NONE && since >= C.back + 3)
        {
            if (R.act_s < 0) R.act_s = R.event_s + since;
            if (C.act == EV_THROTTLE) H.mode_switch = 1;
            else H.stick_roll = since < C.back + 4.5 ? 10.0 : 0.0;
        }
        break;
    default: break;
    }
    /* the pilot then looks for the throttle: from the stick towards hover */
    if (C.event == EV_PILOT)
        H.stick_thr = since < 2 ? 0.40 : fmin(0.75, 0.40 + 0.08 * (since - 2));
    if (C.event == EV_PILOT && R.off_s >= 0)    /* got it: hover by hand */
    {
        double met = fmin(0.75, 0.40 + 0.08 * (R.off_s - R.event_s - 2));
        H.stick_thr = met + fmax(-1, fmin(1, (since - (R.off_s - R.event_s)))) * (HOVER - met);
    }
}

static void measure(double t, const sim_truth_t *tr, const sim_truth_t *before, double mean_step)
{
    const double alt = -tr->pos_ned_m[2];
    const double origin[3] = { 0, 0, 0 };
    const double since_event = R.event_s >= 0 ? t - R.event_s : -1;
    int32_t lat, lon;
    const double est[3] = { D(H.nav.p.pos_m[0]), D(H.nav.p.pos_m[1]), 0 };
    double truth[3] = { 0, 0, 0 };

    /* the true position in the frame of pos_est (its zero is the first fix) */
    sim_ned_to_latlon(tr->pos_ned_m[0], tr->pos_ned_m[1], &lat, &lon);
    truth[0] = (double)(lat - H.est.home_lat_e7) * H.est.north_scale / 4294967296.0;
    truth[1] = (double)(lon - H.est.home_lon_e7) * H.est.east_scale / 4294967296.0;
    const double e_gps = horiz(est, truth);
    const double target[3] = { D(H.out.target_m[0]), D(H.out.target_m[1]), 0 };
    const double e_nav = horiz(est, target);
    if (H.out.gps_ok) R.gps_err = fmax(R.gps_err, e_gps);

    if (R.disarm_s >= 0) return;
    R.alt_end = alt;
    if (H.out.use_attitude)
        R.max_lean = fmax(R.max_lean, fmax(fabs(D(H.out.roll_deg)), fabs(D(H.out.pitch_deg))));
    R.max_tilt = fmax(R.max_tilt, fmax(fabs(tr->euler_deg[0]), fabs(tr->euler_deg[1])));
    /* The flight code's altitude hold makes steps of its own: not counted.  It
     * still drives the motors in the tick in which nav sees the radio loss;
     * from the next tick on it is nav, and the handover counts. */
    if (orchestrator_is_armed() && (!C.althold || (R.event_s >= 0 && t > R.event_s + 0.003))) R.max_step = fmax(R.max_step, mean_step);
    R.max_sink = tr->on_ground ? R.max_sink : fmax(R.max_sink, tr->vel_ned_m[2]);

    /* hold: from the moment the place was taken, for 30 s after 10 s */
    if (!R.ref_ok && H.nav.target_is_here && !H.nav.braking && H.out.use_attitude)
    {
        memcpy(R.ref, tr->pos_ned_m, sizeof(R.ref));
        R.ref_ok = true;
        R.ref_s = t;
    }
    if (R.ref_ok && C.what == NAV_HOLD && t - R.ref_s < 40.0)
    {
        if (horiz(tr->pos_ned_m, R.ref) > R.max_pos)
        {
            R.max_pos = R.worst = horiz(tr->pos_ned_m, R.ref);
            R.worst_gps = e_gps; R.worst_nav = e_nav;
        }
        R.max_alt = fmax(R.max_alt, fabs(tr->pos_ned_m[2] - R.ref[2]));
    }

    if (C.what == NAV_MISSION && H.out.mode == NAV_MISSION)
    {
        int i = H.out.item;
        if (H.out.step == NAV_STEP_WAIT)
        {
            double wp[3] = { WP[i][0], WP[i][1], -WP[i][2] };
            R.item_s[i] += 0.002;
            R.item_pos[i] = fmax(R.item_pos[i], horiz(tr->pos_ned_m, wp));
            if (horiz(tr->pos_ned_m, wp) > R.worst)
            {
                R.worst = horiz(tr->pos_ned_m, wp); R.worst_gps = e_gps; R.worst_nav = e_nav;
            }
            R.item_alt[i] = fmax(R.item_alt[i], fabs(alt - WP[i][2]));
        }
        else
            R.item_s[i] = R.item_pos[i] = R.item_alt[i] = 0;    /* wait again */
    }

    if (goes_home() && R.ref_ok && !R.left)
    {
        if (horiz(tr->pos_ned_m, R.ref) > 5.0) R.left = true;
        else R.top_before_leaving = fmax(R.top_before_leaving, alt);
    }

    if (since_event >= 0)
    {
        if (R.fault_s < 0 && H.out.fault != NAV_FAULT_NONE) { R.fault_s = t; R.fault = H.out.fault; }
        if (R.fault_s >= 0 && t > R.fault_s + 0.6 && (C.back <= 0) && H.out.use_attitude)
            R.lean_after_fault = fmax(R.lean_after_fault,
                                      fmax(fabs(D(H.out.roll_deg)), fabs(D(H.out.pitch_deg))));
        if (R.takeover_s < 0 && !H.out.use_attitude) R.takeover_s = t;
        if (R.off_s < 0 && H.out.mode == NAV_OFF && orchestrator_is_armed()) R.off_s = t;
        if (since_event > 0.45 && since_event < 0.99 && H.out.use_attitude)
            R.level_lean = fmax(R.level_lean, fmax(fabs(D(H.out.roll_deg)), fabs(D(H.out.pitch_deg))));
        if (R.rtl_s < 0 && H.out.mode == NAV_RTL && H.out.step == NAV_STEP_CLIMB) R.rtl_s = t;
        if (R.turn_alt <= 0 && H.out.mode == NAV_RTL && H.out.step == NAV_STEP_FLY) R.turn_alt = alt;
        if (R.down_s < 0 && H.out.mode == NAV_LAND) R.down_s = t;
        if (since_event < 1.5) R.roll_after = fmax(R.roll_after, tr->euler_deg[0]);
    }
    if (R.ground_s >= 0 && H.out.use_attitude && !H.out.stop_motors)
        R.lean_on_ground = fmax(fabs(D(H.out.roll_deg)), fabs(D(H.out.pitch_deg)));
    if (R.ground_s < 0 && tr->on_ground)
    {
        R.ground_s = t;
        R.impact = before->vel_ned_m[2];
        R.slide = hypot(before->vel_ned_m[0], before->vel_ned_m[1]);
        R.ground_dist = horiz(tr->pos_ned_m, goes_home() ? origin : R.ref);
        if (goes_home() || (C.what != NAV_MISSION && C.what != NAV_HOLD))
        {
            R.worst = R.ground_dist; R.worst_gps = e_gps; R.worst_nav = e_nav;
        }
    }
    if (!orchestrator_is_armed())
    {
        R.disarm_s = t;
        R.disarm_alt = alt;
    }
}

static nav_result_t command(void)
{
    nav_item_t it[ITEMS];
    if (C.althold)
    {
        orchestrator_set_alt_hold(true);
        return NAV_OK;
    }
    switch (C.what)
    {
    case NAV_HOLD:    return nav_hold(&H.nav);
    case NAV_MISSION: make_items(it); return nav_mission(&H.nav, it, ITEMS);
    case NAV_RTL:     return nav_rtl(&H.nav);
    default:          return nav_land(&H.nav);
    }
}

static double motor_mean(void)
{
    orchestrator_status_t st;
    orchestrator_get_status(&st);
    return (st.applied_us[0] + st.applied_us[1] + st.applied_us[2] + st.applied_us[3] - 4000) / 4000.0;
}

static void fly(void)
{
    const bool away = C.what == NAV_RTL || C.far || C.late || (link_rtl() && C.what != NAV_MISSION);
    const double start[3] = { away ? (C.what == NAV_RTL ? 40 : 50) : 3, away ? -20 : 2,
                              C.what == NAV_RTL ? 6 : C.what == NAV_LAND ? 14 : 10 };
    const double cmd_at = away ? 45.0 : 25.0;
    double prev_mean = 0, step_since = 0;
    nav_step_t step = NAV_STEP_NONE;
    int step_item = -1;
    bool armed = false;
    const char *seed = getenv("SITL_SEED");

    R.cmd_s = R.event_s = R.fault_s = R.takeover_s = R.off_s = R.ground_s = R.disarm_s = -1;
    R.rtl_s = R.down_s = R.act_s = -1;
    sim_hover = HOVER;
    sim_yaw_deg = YAW_DEG;
    sim_start(0.0);
    sim_plant_set_wind(0.8 * C.wind, 0.6 * C.wind, C.gust);
    sim_gps_compass_init(seed ? (uint32_t)strtoul(seed, NULL, 0) * 2654435761U : 7U);
    pos_est_init(&H.est, SIM_GPS_DELAY_MS);
    nav_config_t cfg;
    nav_default_config(&cfg);
    if (C.far)  cfg.rtl_max_m = 20;
    if (C.late) cfg.rtl_max_s = 20;
    if (C.nogps) sim_gps_set_lost(true);
    nav_init(&H.nav, &cfg);
    for (int i = 0; i < 3; i++) pt1_init(&H.acc[i], F16(20.0), F16(0.002));

    printf("t_s,mode,step,fault,item,n_true,e_true,alt_true,n_est,e_est,n_target,e_target,"
           "alt_target,vn_true,ve_true,climb_true,roll_cmd,pitch_cmd,roll_true,pitch_true,"
           "throttle,wind_n,wind_e\n");
    for (int k = 0; sim_time_s() < 400.0; k++)
    {
        sim_truth_t before, tr;
        sim_plant_truth(&before);
        double t = sim_time_s();

        if (!armed && t >= ARM_S && orchestrator_state() == ORCH_STATE_DISARMED)
        {
            orchestrator_set_throttle(0);
            orchestrator_request_arm(true);
            armed = true;
        }
        if (R.cmd_s < 0 && t > ARM_S + 1.0)
            fly_by_hand(&before, start);
        if (R.cmd_s < 0 && t >= cmd_at - 0.1)
        {
            H.stick_roll = H.stick_pitch = 0;       /* or nav refuses */
            H.stick_thr = C.event == EV_PILOT ? 0.40 : HOVER;
        }
        if (R.cmd_s < 0 && t >= cmd_at)
        {
            nav_result_t r = command();
            if (r != NAV_OK) { check(false, "command accepted", r, "0"); return; }
            R.cmd_s = t;
        }

        if (R.cmd_s >= 0)
        {
            if (H.out.step != step || H.out.item != step_item)
            {
                step = H.out.step; step_item = H.out.item; step_since = t;
            }
            bool due = C.at == NAV_STEP_NONE ? t >= R.cmd_s + (C.what == NAV_HOLD ? 5.0 : 1.5)
                                             : step == C.at && t >= step_since + 1.5;
            if (C.althold && R.event_s < 0)     /* the pilot keeps the place by sight */
            {
                fly_by_hand(&before, start);
                H.stick_thr = HOVER;
                due = t >= R.cmd_s + 5.0;
            }
            if (C.event != EV_NONE && R.event_s < 0 && due)
            {
                R.event_s = t;
                if (C.event == EV_LINK && C.what != NAV_RTL && C.what != NAV_LAND) R.ref_ok = false;
            }
            if (R.event_s >= 0) event_now(t - R.event_s);
        }

        for (int i = 0; i < 2; i++)
        {
            sim_ms();
            sim_gps_compass_step((uint32_t)lround(sim_time_s() * 1000));
        }
        hook();

        sim_plant_truth(&tr);
        double mean = motor_mean();
        if (R.cmd_s >= 0)
            measure(sim_time_s(), &tr, &before, fabs(mean - prev_mean));
        prev_mean = mean;
        if (k % 25 == 0)
            printf("%.2f,%d,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,"
                   "%.2f,%.2f,%.2f,%.2f,%.3f,%.2f,%.2f\n",
                   t, H.out.mode, H.out.step, H.out.fault, H.out.item,
                   tr.pos_ned_m[0], tr.pos_ned_m[1], -tr.pos_ned_m[2],
                   D(H.nav.p.pos_m[0]), D(H.nav.p.pos_m[1]), D(H.out.target_m[0]), D(H.out.target_m[1]),
                   (H.out.target_alt_cm - H.nav.home_alt_cm) / 100.0,
                   tr.vel_ned_m[0], tr.vel_ned_m[1], -tr.vel_ned_m[2],
                   D(H.out.roll_deg), D(H.out.pitch_deg), tr.euler_deg[0], tr.euler_deg[1],
                   mean, tr.wind_ned_mps[0], tr.wind_ned_mps[1]);

        R.end_s = sim_time_s();
        if (R.disarm_s >= 0 && R.end_s > R.disarm_s + 1.0) break;
        if (C.event == EV_NONE || C.event == EV_JUMP ||
            (C.back > 0 && C.back < 1 && C.event != EV_LINK))
        {
            if (C.what == NAV_HOLD && R.ref_ok && R.end_s > R.ref_s + 40.5) break;
            if (H.out.mission_done) break;
        }
        if ((C.event == EV_PILOT || C.event == EV_THROTTLE) &&
            R.event_s >= 0 && R.end_s > R.event_s + 8.0) break;
        if (C.event == EV_SHIFT8 && R.event_s >= 0 && R.end_s > R.event_s + 60.0) break;
        if (C.act != EV_NONE && R.act_s >= 0 && R.end_s > R.act_s + 5.0) break;
    }
}

/* ============================================================================
 * PASS / FAIL
 * ========================================================================== */
static void check_landed(bool soft, bool near)
{
    check(R.disarm_s > 0, "landed and motors stopped after, s", R.disarm_s - R.cmd_s, "> 0");
    check(R.disarm_s > 0 && R.disarm_alt < 0.05, "height when the motors stopped, m", R.disarm_alt, "< 0.05");
    check(R.lean_on_ground < 0.1, "lean still commanded on the ground, deg", R.lean_on_ground, "0");
    if (soft)
        check(R.impact < MAX_IMPACT_MPS, "vertical speed at touchdown, m/s", R.impact, "< 1");
    if (near)
        check(R.ground_dist < MAX_POS_M, goes_home() ? "touchdown to the takeoff place, m"
              : "touchdown to the commanded place, m", R.ground_dist, "< 3");
    fprintf(stderr, "  info  touchdown: %.2f m/s down, %.2f m/s sideways, %.1f m from the %s\n",
            R.impact, R.slide, R.ground_dist, goes_home() ? "takeoff place" : "last place held");
}

static void check_mission(void)
{
    check(H.out.mission_done, "all waypoints flown", H.out.mission_done, "1");
    for (int i = 0; i < ITEMS; i++)
    {
        char what[48];
        snprintf(what, sizeof(what), "waypoint %d: held, s", i + 1);
        check(R.item_s[i] > ITEM_HOLD_S - 0.05, what, R.item_s[i], ">= 5");
        snprintf(what, sizeof(what), "waypoint %d: largest distance, m", i + 1);
        check(R.item_pos[i] < MAX_POS_M, what, R.item_pos[i], "< 3");
        snprintf(what, sizeof(what), "waypoint %d: largest height error, m", i + 1);
        check(R.item_alt[i] < MAX_ALT_M, what, R.item_alt[i], "< 1");
    }
}

static void check_normal(void)
{
    if (C.what == NAV_HOLD)
    {
        check(R.ref_ok && R.end_s > R.ref_s + 40.0, "held for, s", R.end_s - R.ref_s, "> 40");
        check(R.max_pos < MAX_POS_M, "largest distance from the place, m", R.max_pos, "< 3");
        check(R.max_alt < MAX_ALT_M, "largest height error, m", R.max_alt, "< 1");
    }
    else if (C.what == NAV_MISSION)
        check_mission();
    else
    {
        if (C.what == NAV_RTL)
            check(R.left && R.top_before_leaving > 14.0 - MAX_ALT_M,
                  "height before flying home, m", R.top_before_leaving, "> 13");
        check_landed(true, true);
    }
    check(H.out.fault == NAV_FAULT_NONE, "fault reported", H.out.fault, "0");
}

static void check_lost(void)
{
    static const int code[] = { [EV_GPS] = NAV_FAULT_GPS, [EV_COMPASS] = NAV_FAULT_HEADING,
                                [EV_BARO] = NAV_FAULT_ALTITUDE, [EV_SHIFT] = NAV_FAULT_GPS,
                                [EV_SHIFT8] = NAV_FAULT_GPS };
    double after = R.fault_s - R.event_s;

    if (C.event == EV_SHIFT8)       /* only the question: does anything notice? */
    {
        check(R.fault == NAV_FAULT_GPS, "8 m GPS shift noticed", R.fault, "1");
        return;
    }
    check(R.event_s >= 0, "the sensor was lost at, s", R.event_s, ">= 0");
    check(R.fault_s >= 0 && after < 1.3, "reported after, s", R.fault_s < 0 ? -1 : after, "0 .. 1.3");
    check((int)R.fault == code[C.event], "reported fault", R.fault, "the right one");
    if ((C.event == EV_GPS || C.event == EV_COMPASS) && C.back <= 0)
        check(R.lean_after_fault < 0.01, "lean commanded without a position, deg", R.lean_after_fault, "0");
    check_landed(C.event != EV_BARO, false);
}

/* Radio lost in hold, mission or altitude hold. */
static void check_link(void)
{
    const bool sensor = C.also != EV_NONE || C.nogps;
    const int last = C.also == EV_GPS ? NAV_FAULT_GPS : C.also == EV_BARO ? NAV_FAULT_ALTITUDE : C.far ? NAV_FAULT_FAR
                   : C.late ? NAV_FAULT_SLOW : NAV_FAULT_LINK;

    check(R.event_s >= 0, "the radio was lost at, s", R.event_s, ">= 0");
    check(R.fault_s >= 0 && R.fault_s - R.event_s < 0.05, "reported after, s",
          R.fault_s - R.event_s, "< 0.05");
    check(R.fault == NAV_FAULT_LINK, "reported fault", R.fault, "4");
    check(R.level_lean < 0.01, "lean commanded in the first second, deg", R.level_lean, "0");
    if (sensor)
    {
        /* GPS counts as lost when it is 1 s old, the same 1.3 s as above: RTL
         * may begin before that, but must then stop and land. */
        const double limit = C.also == EV_GPS ? 0.3 + 1.3 : 1.1;
        if (C.also != EV_GPS)
            check(R.rtl_s < 0, "RTL began although a sensor is missing", R.rtl_s >= 0, "0");
        check(R.down_s >= 0 && R.down_s - R.event_s < limit, "landing began after, s",
              R.down_s - R.event_s, C.also == EV_GPS ? "< 1.6" : "< 1.1");
    }
    else
        check(R.rtl_s >= 0 && fabs(R.rtl_s - R.event_s - 1.0) < 0.05, "RTL began after, s",
              R.rtl_s - R.event_s, "1");
    if (C.act != EV_NONE)
    {
        check(R.takeover_s >= R.act_s && R.act_s >= 0 && R.takeover_s - R.act_s < 0.05,
              "pilot has roll and pitch after, s", R.takeover_s - R.act_s, "0 .. 0.05");
        check(H.out.mode == NAV_OFF, "nav is off at the end", H.out.mode, "0");
        check(orchestrator_is_armed(), "still armed", orchestrator_is_armed(), "1");
        return;
    }
    if (link_rtl())
        check(R.turn_alt > 14.0 - MAX_ALT_M, "height before flying home, m", R.turn_alt, "> 13");
    check((int)H.out.fault == last, "last fault", H.out.fault, "the right one");
    check_landed(C.also != EV_BARO, link_rtl());
}

static void check_pilot(void)
{
    double after = R.takeover_s - R.event_s;
    if (C.event == EV_PILOT)
    {
        check(R.takeover_s >= 0 && after < 0.05, "pilot has roll and pitch after, s", after, "< 0.05");
        check(R.roll_after > 5.0, "the drone follows the stick, deg", R.roll_after, "> 5");
    }
    else
        check(R.takeover_s >= 0 && after < 0.5, "pilot has roll and pitch after, s", after, "< 0.5");
    check(R.off_s >= 0, "pilot has the throttle after, s", R.off_s - R.event_s, ">= 0");
    check(H.out.mode == NAV_OFF, "nav is off at the end", H.out.mode, "0");
    check(orchestrator_is_armed(), "still armed", orchestrator_is_armed(), "1");
}

static bool parse(char *s)
{
    char *w = strtok(s, ":");
    w = strtok(NULL, ":");
    if (w == NULL) return false;
    C.hover = 0.57;
    C.what = !strcmp(w, "hold") ? NAV_HOLD : !strcmp(w, "mission") ? NAV_MISSION :
             !strcmp(w, "rtl") ? NAV_RTL : !strcmp(w, "land") ? NAV_LAND : NAV_OFF;
    C.althold = !strcmp(w, "althold");
    if (C.what == NAV_OFF && !C.althold) return false;
    while ((w = strtok(NULL, ":")) != NULL)
    {
        if      (!strcmp(w, "w3"))       C.wind = 3;
        else if (!strcmp(w, "w6"))       C.wind = 6;
        else if (!strcmp(w, "gust"))     C.gust = 1.5;
        else if (!strcmp(w, "hdg"))      C.heading_error = 10;
        else if (!strcmp(w, "gps"))      C.event = EV_GPS;
        else if (!strcmp(w, "compass"))  C.event = EV_COMPASS;
        else if (!strcmp(w, "baro"))     C.event = EV_BARO;
        else if (!strcmp(w, "pilot"))    C.event = EV_PILOT;
        else if (!strcmp(w, "throttle")) C.event = EV_THROTTLE;
        else if (!strcmp(w, "jump"))     C.event = EV_JUMP;
        else if (!strcmp(w, "shift"))    C.event = EV_SHIFT;
        else if (!strcmp(w, "shift8"))   C.event = EV_SHIFT8;
        else if (!strcmp(w, "link"))     C.event = EV_LINK;
        else if (!strcmp(w, "andgps"))     C.also = EV_GPS;
        else if (!strcmp(w, "andcompass")) C.also = EV_COMPASS;
        else if (!strcmp(w, "andbaro"))    C.also = EV_BARO;
        else if (!strcmp(w, "stick"))    C.act = EV_PILOT;
        else if (!strcmp(w, "switch"))   C.act = EV_THROTTLE;
        else if (!strcmp(w, "nogps"))    C.nogps = true;
        else if (!strcmp(w, "far"))      C.far = true;
        else if (!strcmp(w, "late"))     C.late = true;
        else if (!strcmp(w, "back1"))    C.back = 0.6;
        else if (!strcmp(w, "back8"))    C.back = 8;
        else if (!strcmp(w, "nolink"))   C.nolink = true;
        else if (!strcmp(w, "h33"))      C.hover = 0.33;
        else if (!strcmp(w, "curve"))    sim_curve = true;
        else if (!strcmp(w, "@climb"))   C.at = NAV_STEP_CLIMB;
        else if (!strcmp(w, "@fly"))     C.at = NAV_STEP_FLY;
        else if (!strcmp(w, "@wait"))    C.at = NAV_STEP_WAIT;
        else if (!strcmp(w, "@down"))    C.at = NAV_STEP_DOWN;
        else if (!strcmp(w, "@touchdown")) C.at = NAV_STEP_TOUCHDOWN;
        else return false;
    }
    return true;
}

bool sitl_nav_run(const char *name, int *exit_code)
{
    char copy[128];

    if (strncmp(name, "nav:", 4) != 0) return false;
    snprintf(copy, sizeof(copy), "%s", name);
    if (!parse(copy))
    {
        fprintf(stderr, "bad scenario: %s\n", name);
        *exit_code = 2;
        return true;
    }
    fly();
    fprintf(stderr, "[CHECK] %s\n", name);
    if (C.event == EV_PILOT || C.event == EV_THROTTLE)          check_pilot();
    else if (C.event == EV_LINK && C.what != NAV_RTL && C.what != NAV_LAND) check_link();
    else if (C.event == EV_NONE || C.event == EV_JUMP || C.event == EV_LINK ||
             (C.back > 0 && C.back < 1))                        check_normal();
    else                                                        check_lost();
    fprintf(stderr, "  info  largest miss %.2f m; at that moment GPS estimate off by %.2f m, "
            "nav off its target by %.2f m\n", R.worst, R.worst_gps, R.worst_nav);
    fprintf(stderr, "  info  largest error of the position estimate %.2f m, largest true tilt %.1f deg\n",
            R.gps_err, R.max_tilt);
    check(R.max_lean < MAX_LEAN_DEG + 0.01, "largest lean commanded, deg", R.max_lean, "<= 15");
    check(R.max_step < MAX_THR_STEP, "largest throttle step in 2 ms", R.max_step, "< 0.035");
    if (H.out.fault == NAV_FAULT_NONE || (C.event != EV_BARO && C.also != EV_BARO))
        check(R.max_sink < 1.5, "fastest descent, m/s", R.max_sink, "< 1.5");
    *exit_code = check_result();
    return true;
}
