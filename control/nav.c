#include "nav.h"

#include <stddef.h>

/* ============================================================================
 * TUNING (starting values from the simulator, never flown)
 * ========================================================================== */
#define CTRL_PERIOD_MS      10U             /* 100 Hz is plenty for this       */
#define DT_MAX_MS           50U             /* clamp after a stall             */

/* Horizontal */
#define POS_P               F16(0.5)        /* m/s per m                       */
#define VEL_P               F16(1.4)        /* m/s^2 per m/s                   */
#define VEL_I               F16(0.25)       /* m/s^2 per (m/s)*s               */
#define ACC_AHEAD           F16(0.8)        /* part of the planned acceleration */
#define ACC_I_MAX           F16(1.8)        /* m/s^2                           */
#define BRAKE_ACC           F16(0.5)        /* m/s^2: planned slowing down      */
#define SPEED_SLEW          F16(0.8)        /* m/s^2: change of the speed target.
                                             * Gentle, because attitude.c takes a
                                             * long push for a tilt             */
#define LEAN_SLEW           F16(40.0)       /* deg/s                           */
#define HOLD_SPEED          F16(2.0)        /* m/s, when going back to a point */
#define GRAVITY             F16(9.80665)
#define STOPPED_SPEED       F16(0.5)        /* m/s: braking is over            */
#define BRAKE_MAX_MS        6000U

/* Vertical.  Gains are per unit of hover throttle: with weak motors the same
 * climb error needs more throttle. */
#define ALT_P               F16(0.6)        /* cm/s per cm                     */
#define CLIMB_P             F16(0.0016)     /* x hover, per cm/s               */
#define CLIMB_I             F16(0.0004)     /* x hover, per (cm/s)*s           */
#define THR_I_MAX           F16(0.15)       /* x hover                         */
#define CLIMB_UP            F16(150.0)      /* cm/s                            */
#define CLIMB_DOWN          F16(-100.0)
#define CLIMB_SLEW          F16(100.0)      /* cm/s per s                      */
#define THR_LO              F16(0.70)       /* x hover                         */
#define THR_HI              F16(1.35)       /* x hover                         */
#define THR_MAX             F16(0.90)       /* leaves room to steer            */
#define THR_SLEW            F16(0.5)        /* per s                           */
#define HOVER_LO            F16(0.10)
#define HOVER_HI            F16(0.80)

/* How old an input may be.  Older is never used. */
#define GPS_MAX_AGE_MS      1000U
#define HEADING_MAX_AGE_MS  200U
#define ALT_MAX_AGE_MS      500U
#define ALT_LIMIT_CM        1000000         /* 10 km: beyond is nonsense       */
#define ACC_LIMIT_G         F16(32.0)       /* the same                        */

/* Pilot */
#define STICK_DEG           F16(3.0)        /* 10% of full stick               */
#define STICK_THR_MOVED     F16(0.10)
#define STICK_THR_MEETS     F16(0.03)

/* Mission, RTL, landing */
#define RADIUS_DEFAULT_CM   200U
#define RADIUS_MIN_CM       50U
#define RADIUS_MAX_CM       5000U
#define ITEM_ALT_MIN_CM     100
#define ITEM_ALT_MAX_CM     12000
#define ITEM_ALT_NEAR_CM    100
#define RANGE_MAX_M         2000
#define RTL_SPARE_M         20              /* GPS error, blown away a little  */
#define LINK_WAIT_MS        1000U           /* radio lost: level, then RTL     */
#define HOME_NEAR_M         F16(2.0)
#define LEG_EXTRA_MS        60000U          /* time limit of a leg: this, plus */
#define LEG_MS_PER_M        1000            /* the distance at 1 m/s, plus the */
#define LEG_MS_PER_CM       20              /* height at 0.5 m/s               */
#define FAULT_WAIT_MS       5000U           /* level, then land                */
#define TOUCHDOWN_CM        1000            /* above home: fs_descent takes    */
                                            /* over (it has a 60 s limit)      */
#define BLIND_LEAN_DEG      F16(5.0)        /* no barometer: it may stand on
                                             * the ground for 30 s unnoticed    */
#define DOWN_BLOCKED_CM_S   F16(-20.0)
#define DOWN_BLOCKED_MS     2000U

/* ============================================================================
 * HELPERS
 * ========================================================================== */
static fix16_t clampf(fix16_t v, fix16_t lo, fix16_t hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

static fix16_t absf(fix16_t v) { return v == FIX16_MIN ? FIX16_MAX : v < 0 ? -v : v; }

static fix16_t slewf(fix16_t from, fix16_t to, fix16_t step)
{
    return fix16_add(from, clampf(fix16_sub(to, from), -step, step));
}

static int32_t clampi(int32_t v, int32_t lo, int32_t hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

static uint32_t since(uint32_t now_ms, uint32_t then_ms) { return now_ms - then_ms; }

/* Age of a timestamp.  Up to 50 ms in the future is age 0 (a sensor may stamp
 * after `now` was read); more is nonsense: infinitely old. */
static uint32_t age_ms(uint32_t now_ms, uint32_t then_ms)
{
    int32_t d = (int32_t)(now_ms - then_ms);
    return d >= 0 ? (uint32_t)d : d >= -50 ? 0U : UINT32_MAX;
}

/* Length of a 2D vector.  The squares do not fit Q16.16 beyond 181 m, so this
 * works in 64 bits.  Shifts and additions only. */
static fix16_t length(const fix16_t v[2])
{
    uint64_t num = (uint64_t)((int64_t)v[0] * v[0]) + (uint64_t)((int64_t)v[1] * v[1]);
    uint64_t res = 0, bit = (uint64_t)1 << 62;

    while (bit > num) bit >>= 2;
    for (; bit != 0; bit >>= 2)
    {
        if (num >= res + bit)
        {
            num -= res + bit;
            res = (res >> 1) + bit;
        }
        else
            res >>= 1;
    }
    return res > FIX16_MAX ? FIX16_MAX : (fix16_t)res;
}

/* Shorten a vector to max, same direction.  true if it was longer. */
static bool limit_length(fix16_t v[2], fix16_t max)
{
    fix16_t len = length(v);
    if (len <= max)
        return false;
    fix16_t k = fix16_div(max, len);
    v[0] = fix16_mul(v[0], k);
    v[1] = fix16_mul(v[1], k);
    return true;
}

/* Speed for this distance: in proportion when close, further away what still
 * can be stopped with BRAKE_ACC.  The two parts meet without a corner. */
static fix16_t approach_speed(fix16_t dist, fix16_t fastest)
{
    const fix16_t near_speed = fix16_div(BRAKE_ACC, POS_P);
    const fix16_t near_dist = fix16_div(near_speed, POS_P);
    fix16_t v = fix16_mul(POS_P, dist);
    if (dist > near_dist)
        v = dist > F16(200.0) ? fastest
            : fix16_sqrt(fix16_mul(2 * BRAKE_ACC, dist - near_dist / 2));
    return v < fastest ? v : fastest;
}

static fix16_t distance(const fix16_t a[2], const fix16_t b[2])
{
    fix16_t d[2] = { fix16_sub(a[0], b[0]), fix16_sub(a[1], b[1]) };
    return length(d);
}

static fix16_t hover(const nav_t *n)
{
    return clampf((fix16_t)(n->fs.hover_q32 / 65536), HOVER_LO, HOVER_HI);
}

static bool horiz_ok(const nav_t *n) { return n->out.gps_ok && n->out.heading_ok; }

static bool steering(const nav_t *n)        /* nav, not the pilot, steers */
{
    return n->out.mode != NAV_OFF && n->out.mode != NAV_RELEASE;
}

/* ============================================================================
 * STEPS
 * ========================================================================== */
static bool link_wait(const nav_t *n)       /* radio just lost: level */
{
    return n->out.mode == NAV_RTL && n->out.step == NAV_STEP_WAIT;
}

static bool too_far(const nav_t *n)
{
    return distance(n->home_m, n->p.pos_m) > (n->cfg.rtl_max_m + RTL_SPARE_M) * FIX16_ONE;
}

static void set_step(nav_t *n, nav_step_t step)
{
    n->out.step = step;
    n->step_ms = n->last_ms;
    n->blocked = false;
}

/* Hold here: stop first, then remember the place. */
static void target_here(nav_t *n)
{
    n->braking = true;
    n->target_is_here = true;
    n->target_m[0] = n->p.pos_m[0];
    n->target_m[1] = n->p.pos_m[1];
}

static void target_place(nav_t *n, const fix16_t pos_m[2])
{
    n->braking = false;
    n->target_is_here = false;
    n->target_m[0] = pos_m[0];
    n->target_m[1] = pos_m[1];
}

static void start_leg(nav_t *n, const fix16_t to_m[2], uint32_t extra_ms)
{
    int32_t dalt = clampi(n->target_alt_cm - n->alt_cm, -100000, 100000);
    if (dalt < 0) dalt = -dalt;
    int32_t metres = distance(to_m, n->p.pos_m) >> 16;
    n->leg_ms = n->last_ms;
    n->leg_limit_ms = LEG_EXTRA_MS + (uint32_t)(metres * LEG_MS_PER_M) +
                      (uint32_t)(dalt * LEG_MS_PER_CM) + extra_ms;
}

/* Take over from the pilot: go on from what the drone does now. */
static void take_steering(nav_t *n)
{
    n->vel_target[0] = n->p.vel_mps[0];
    n->vel_target[1] = n->p.vel_mps[1];
    n->acc_i[0] = n->acc_i[1] = 0;
    n->lean[0] = n->att_roll;
    n->lean[1] = n->att_pitch;
    n->thr_to_stick = false;
}

static void take_all(nav_t *n)
{
    take_steering(n);
    n->climb_target = clampf(n->fs.up_cm_s, CLIMB_DOWN, CLIMB_UP);
    n->thr = n->thr_now;
    n->thr_i_q32 = 0;
    n->stick_seen = false;
}

static void begin(nav_t *n)
{
    if (!steering(n))
        take_all(n);
    n->levelling = false;
    n->switch_seen = false;                 /* it may have been the command */
    n->pilot_alt_hold = false;
    fs_descent_stop(&n->fs);
    n->out.fault = NAV_FAULT_NONE;
    n->out.mission_done = false;
    n->out.item = 0;
    n->at_item = false;
}

static void start_touchdown(nav_t *n)
{
    fs_descent_start(&n->fs, n->last_ms, n->thr, n->fs.up_cm_s, n->out.altitude_ok);
    set_step(n, NAV_STEP_TOUCHDOWN);
}

static void start_rtl(nav_t *n)
{
    n->out.mode = NAV_RTL;
    target_here(n);
    n->target_alt_cm = n->home_alt_cm + n->cfg.rtl_alt_cm;
    if (n->target_alt_cm < n->alt_cm)
        n->target_alt_cm = n->alt_cm;       /* already higher: stay up there */
    set_step(n, NAV_STEP_CLIMB);
    start_leg(n, n->home_m, 0);             /* one limit for climb and flight */
    if (n->leg_limit_ms > (uint32_t)n->cfg.rtl_max_s * 1000U)
        n->leg_limit_ms = (uint32_t)n->cfg.rtl_max_s * 1000U;
}

static void start_item(nav_t *n, uint8_t i)
{
    n->out.item = i;
    n->at_item = false;
    target_place(n, n->item[i].pos_m);
    n->target_alt_cm = n->home_alt_cm + n->item[i].alt_cm;
    set_step(n, NAV_STEP_FLY);
    start_leg(n, n->target_m, n->item[i].hold_s * 1000U);
}

/* Something is wrong: get down.  A landing that already runs goes on. */
static void land_because(nav_t *n, nav_fault_t fault)
{
    bool landing = n->out.step == NAV_STEP_DOWN || n->out.step == NAV_STEP_TOUCHDOWN;
    bool was_steering = steering(n);

    if (n->out.mode != NAV_LAND || n->out.fault == NAV_FAULT_NONE)
        n->out.fault = fault;
    if (n->out.mode == NAV_LAND)
        return;
    n->out.mode = NAV_LAND;
    if (!was_steering)
        take_steering(n);
    else if (landing)
        return;
    target_here(n);
    n->target_alt_cm = n->alt_cm;
    if (fs_descent_active(&n->fs))
        set_step(n, NAV_STEP_TOUCHDOWN);
    else
        set_step(n, NAV_STEP_WAIT);
}

/* Radio lost in hold, mission or the pilot's altitude hold. */
static void link_lost(nav_t *n)
{
    if (!steering(n))
        take_all(n);
    n->out.mode = NAV_RTL;
    n->out.fault = NAV_FAULT_LINK;
    n->out.mission_done = false;
    target_here(n);
    n->target_alt_cm = n->alt_cm;
    set_step(n, NAV_STEP_WAIT);
    n->levelling = true;                    /* even if the height is lost now */
    n->levelling_ms = n->last_ms;
}

/* 1 s later.  fs_descent alone would stop the motors after 60 s, so from high
 * up nav goes down first (level, or over this place if the position is good). */
static void link_wait_over(nav_t *n)
{
    if (horiz_ok(n) && n->out.altitude_ok && n->home_pos_ok && n->home_alt_ok)
    {
        start_rtl(n);
        return;
    }
    n->out.mode = NAV_LAND;
    target_here(n);
    set_step(n, NAV_STEP_DOWN);
}

/* ============================================================================
 * COMMANDS
 * ========================================================================== */
static nav_result_t may_start(const nav_t *n)
{
    if (!n->fs.flying || n->out.step == NAV_STEP_LANDED) return NAV_ERR_NOT_FLYING;
    if (!n->sticks_centred)     return NAV_ERR_STICKS;
    return NAV_OK;
}

static nav_result_t may_navigate(const nav_t *n)
{
    nav_result_t r = may_start(n);
    if (r != NAV_OK)            return r;
    if (!n->out.gps_ok)         return NAV_ERR_GPS;
    if (!n->out.heading_ok)     return NAV_ERR_HEADING;
    if (!n->out.altitude_ok)    return NAV_ERR_ALTITUDE;
    return NAV_OK;
}

nav_result_t nav_hold(nav_t *n)
{
    nav_result_t r = may_navigate(n);
    if (r != NAV_OK)
        return r;
    if (!n->link_ok)
        return NAV_ERR_LINK;
    begin(n);
    n->out.mode = NAV_HOLD;
    set_step(n, NAV_STEP_NONE);
    target_here(n);
    n->target_alt_cm = n->alt_cm;
    return NAV_OK;
}

nav_result_t nav_rtl(nav_t *n)
{
    nav_result_t r = may_navigate(n);
    if (r != NAV_OK)
        return r;
    if (!n->home_pos_ok || !n->home_alt_ok)
        return NAV_ERR_HOME;
    if (too_far(n))
        return NAV_ERR_FAR;
    begin(n);
    start_rtl(n);
    return NAV_OK;
}

nav_result_t nav_land(nav_t *n)
{
    nav_result_t r = may_start(n);
    if (r != NAV_OK)
        return r;
    begin(n);
    n->out.mode = NAV_LAND;
    target_here(n);
    n->target_alt_cm = n->alt_cm;
    set_step(n, NAV_STEP_DOWN);
    return NAV_OK;
}

/* Degrees -> metres in the pos_est frame.  false: too far away. */
static bool item_to_local(const nav_t *n, const nav_item_t *it, fix16_t pos_m[2])
{
    if (it->lat_e7 > 900000000 || it->lat_e7 < -900000000 ||
        it->lon_e7 > 1800000000 || it->lon_e7 < -1800000000)
        return false;

    int64_t dlat = (int64_t)it->lat_e7 - n->geo_lat_e7;
    int64_t dlon = (int64_t)it->lon_e7 - n->geo_lon_e7;
    if (dlon > 1800000000LL)  dlon -= 3600000000LL;     /* across 180 deg */
    if (dlon < -1800000000LL) dlon += 3600000000LL;

    int64_t m[2] = { (dlat * n->geo_north_scale) >> 16, (dlon * n->geo_east_scale) >> 16 };
    const int64_t range = (int64_t)RANGE_MAX_M * FIX16_ONE;
    for (int i = 0; i < 2; i++)
    {
        int64_t from_home = m[i] - n->home_m[i];
        if (from_home > range || from_home < -range)
            return false;                   /* or it does not fit fix16_t */
        pos_m[i] = (fix16_t)m[i];
    }
    return distance(pos_m, n->home_m) <= n->cfg.rtl_max_m * FIX16_ONE;
}

nav_result_t nav_mission(nav_t *n, const nav_item_t *items, uint32_t count)
{
    nav_result_t r = may_navigate(n);
    fix16_t pos_m[2];

    if (r != NAV_OK)
        return r;
    if (!n->link_ok)
        return NAV_ERR_LINK;
    if (!n->home_pos_ok || !n->home_alt_ok || !n->geo_ok)
        return NAV_ERR_HOME;
    if (items == NULL || count == 0 || count > NAV_MAX_ITEMS)
        return NAV_ERR_ITEMS;
    for (uint32_t i = 0; i < count; i++)    /* check all before changing any */
    {
        const nav_item_t *it = &items[i];
        if (!item_to_local(n, it, pos_m) ||
            it->alt_cm < ITEM_ALT_MIN_CM || it->alt_cm > ITEM_ALT_MAX_CM ||
            it->accept_radius_cm > RADIUS_MAX_CM ||
            (it->accept_radius_cm != 0 && it->accept_radius_cm < RADIUS_MIN_CM))
            return NAV_ERR_ITEMS;
    }

    begin(n);
    for (uint32_t i = 0; i < count; i++)
    {
        (void)item_to_local(n, &items[i], n->item[i].pos_m);
        n->item[i].alt_cm = items[i].alt_cm;
        n->item[i].hold_s = items[i].hold_s;
        n->item[i].radius_cm = items[i].accept_radius_cm ? items[i].accept_radius_cm
                                                         : RADIUS_DEFAULT_CM;
    }
    n->items = (uint8_t)count;
    n->out.mode = NAV_MISSION;
    start_item(n, 0);
    return NAV_OK;
}

void nav_release(nav_t *n)
{
    if (!steering(n) || n->out.step == NAV_STEP_LANDED)
        return;
    n->out.mode = NAV_RELEASE;
    n->out.step = NAV_STEP_NONE;
    n->target_alt_cm = n->alt_cm;
    n->thr_to_stick = false;
}

/* ============================================================================
 * INPUTS
 *
 *   Lost         In HOLD, MISSION, RTL        While landing
 *   GPS/heading  level, keep height 5 s,      level, go on down
 *                then land
 *   both back    stop and hold that new place, but still land
 *   radio        level 1 s, then RTL; land here if   go on
 *                anything for that is missing
 *   height       stop here; fs_descent without barometer: slow throttle ramp
 *                down, at most 5 deg of lean
 *
 * "Level" means the drone drifts with the wind.  The last known wind lean is
 * old data too, so it is not kept.
 * ========================================================================== */
static void check_inputs(nav_t *n, const nav_input_t *in)
{
    pos_est_get(in->est, in->now_ms, &n->p);
    n->out.gps_ok = n->p.horiz_valid && n->p.gps_age_ms <= GPS_MAX_AGE_MS;

    /* gps_only: pos_est had no usable heading or attitude */
    if (in->heading_valid && age_ms(in->now_ms, in->heading_ms) <= HEADING_MAX_AGE_MS &&
        !n->p.gps_only)
    {
        n->heading_deg = in->heading_deg;
        n->heading_good_ms = in->heading_ms;
        n->heading_seen = true;
    }
    n->out.heading_ok = n->heading_seen &&
                        age_ms(in->now_ms, n->heading_good_ms) <= HEADING_MAX_AGE_MS;
    if (!n->out.heading_ok)
        n->heading_seen = false;            /* or it is "new" again after 49 days */

    if (in->altitude_valid && in->altitude_cm <= ALT_LIMIT_CM && in->altitude_cm >= -ALT_LIMIT_CM &&
        age_ms(in->now_ms, in->altitude_ms) <= ALT_MAX_AGE_MS)
    {
        n->alt_cm = in->altitude_cm;
        n->alt_good_ms = in->altitude_ms;
        n->alt_seen = true;
    }
    n->out.altitude_ok = n->alt_seen &&
                         age_ms(in->now_ms, n->alt_good_ms) <= ALT_MAX_AGE_MS;
    if (!n->out.altitude_ok)
        n->alt_seen = false;

    n->att_roll = in->roll_deg;
    n->att_pitch = in->pitch_deg;
    n->thr_now = clampf(in->throttle, 0, FIX16_ONE);
    n->link_ok = in->stick_valid;
    n->sticks_centred = !in->stick_valid || (absf(in->stick_roll_deg) <= STICK_DEG &&
                                             absf(in->stick_pitch_deg) <= STICK_DEG);
    n->geo_ok = in->est->horiz.homed;
    n->geo_lat_e7 = in->est->home_lat_e7;
    n->geo_lon_e7 = in->est->home_lon_e7;
    n->geo_north_scale = in->est->north_scale;
    n->geo_east_scale = in->est->east_scale;
}

/* Armed, still on the ground: this is home. */
static void remember_home(nav_t *n)
{
    if (n->fs.flying)
        return;
    if (!n->home_pos_ok && horiz_ok(n))
    {
        n->home_m[0] = n->p.pos_m[0];
        n->home_m[1] = n->p.pos_m[1];
        n->home_pos_ok = true;
    }
    if (!n->home_alt_ok && n->out.altitude_ok)
    {
        n->home_alt_cm = n->alt_cm;
        n->home_alt_ok = true;
    }
    n->out.home_ok = n->home_pos_ok && n->home_alt_ok;
}

static void check_faults(nav_t *n)
{
    if (!steering(n))
        return;
    if (!horiz_ok(n) && !link_wait(n))      /* there: level anyway, decided soon */
        land_because(n, n->out.gps_ok ? NAV_FAULT_HEADING : NAV_FAULT_GPS);
    if (!n->out.altitude_ok)
    {
        n->out.mode = NAV_LAND;
        n->out.fault = NAV_FAULT_ALTITUDE;
        if (n->out.step != NAV_STEP_TOUCHDOWN)  /* else fs_descent notices itself */
        {
            target_here(n);                 /* not on to home or a waypoint */
            start_touchdown(n);
        }
    }
}

/* fs_descent learns the hover throttle while flying, and lands when active.
 * It takes body z as "up", which is wrong when leaning: 15 deg would look like
 * 0.35 m/s^2 of climb.  So it gets the true vertical part instead. */
static fs_descent_result_t run_fs(nav_t *n, const nav_input_t *in, fix16_t dt, bool new_alt)
{
    fix16_t cr = fix16_cos(in->roll_deg), cp = fix16_cos(in->pitch_deg);
    fix16_t sr = fix16_sin(in->roll_deg), sp = fix16_sin(in->pitch_deg);
    fix16_t a[3];
    for (int i = 0; i < 3; i++)
        a[i] = clampf(in->accel_g[i], -ACC_LIMIT_G, ACC_LIMIT_G);
    fix16_t side = fix16_add(fix16_mul(a[1], sr), fix16_mul(a[2], cr));
    fs_descent_input_t f =
    {
        .now_ms = in->now_ms,
        .dt_s = dt,
        .baro_fresh = n->out.altitude_ok,
        .baro_new = new_alt,
        .vs_cm_s = in->climb_cm_s,
        /* fs_descent scales these by hover / 0.33 itself */
        .vel_p = fix16_mul(CLIMB_P, F16(0.33)),
        .vel_i = fix16_mul(CLIMB_I, F16(0.33)),
        .roll_deg = in->roll_deg,
        .pitch_deg = in->pitch_deg,
        .throttle = in->armed ? n->thr_now : 0,
        .altitude_cm = n->alt_cm,
    };
    f.accel_g[2] = fix16_sub(fix16_mul(side, cp), fix16_mul(a[0], sp));
    for (int i = 0; i < 3; i++)
        f.gyro_dps[i] = in->gyro_dps[i];

    if (fs_descent_active(&n->fs))
        return fs_descent_update(&n->fs, &f);
    fs_descent_learn(&n->fs, &f);
    return FS_DESCENT_RUNNING;
}

/* ============================================================================
 * PILOT
 * ========================================================================== */
static fix16_t stick_throttle(const nav_input_t *in)
{
    return clampf(in->stick_throttle, 0, FIX16_ONE);
}

static void watch_link(nav_t *n, const nav_input_t *in)
{
    nav_mode_t mode = n->out.mode;

    if (in->stick_valid)
    {
        if (mode == NAV_OFF)
        {
            n->pilot_alt_hold = in->alt_hold;
            n->switch_ref = in->mode_switch;
            n->switch_seen = true;
        }
        return;
    }
    if (mode == NAV_HOLD || mode == NAV_MISSION ||
        (mode == NAV_OFF && n->pilot_alt_hold && n->fs.flying))
        link_lost(n);                       /* RTL and landing go on */
    n->pilot_alt_hold = false;
}

static void watch_sticks(nav_t *n, const nav_input_t *in)
{
    if (n->out.mode == NAV_OFF || n->out.step == NAV_STEP_LANDED)
        return;
    if (!in->stick_valid)
    {
        n->stick_seen = false;
        if (n->out.mode == NAV_RELEASE)     /* nobody steers any more */
            land_because(n, NAV_FAULT_LINK);
        return;
    }
    if (!n->stick_seen)                     /* also after the link came back */
    {
        n->stick_seen = true;
        n->stick_ref = n->stick_prev = stick_throttle(in);
    }
    if (!n->switch_seen)                    /* not after a lost link: turned */
    {                                       /* meanwhile counts as turned    */
        n->switch_seen = true;
        n->switch_ref = in->mode_switch;
    }
    if (steering(n) && (!n->sticks_centred || in->mode_switch != n->switch_ref ||
                        absf(fix16_sub(stick_throttle(in), n->stick_ref)) > STICK_THR_MOVED))
        nav_release(n);
}

/* NAV_RELEASE: give the throttle back without a jump. */
static void release_throttle(nav_t *n, const nav_input_t *in, fix16_t dt)
{
    fix16_t stick = stick_throttle(in), prev = n->stick_prev;
    bool crossed = (prev < n->thr && stick >= n->thr) || (prev > n->thr && stick <= n->thr);

    if (absf(fix16_sub(stick, n->thr)) <= STICK_THR_MEETS)
    {
        fs_descent_stop(&n->fs);
        n->out.mode = NAV_OFF;
        return;
    }
    fix16_t moved = fix16_sub(stick, n->stick_ref);
    if ((stick < n->thr && moved < -STICK_THR_MOVED) ||
        (stick > n->thr && moved > STICK_THR_MOVED) ||
        crossed ||                          /* so fast that they never met */
        (!n->out.altitude_ok && !fs_descent_active(&n->fs)))
        n->thr_to_stick = true;
    if (n->thr_to_stick)
    {
        fs_descent_stop(&n->fs);
        n->thr = slewf(n->thr, stick, fix16_mul(THR_SLEW, dt));
    }
}

/* ============================================================================
 * WHAT TO DO NEXT
 * ========================================================================== */
static bool leg_too_long(const nav_t *n)
{
    return since(n->last_ms, n->leg_ms) >= n->leg_limit_ms;
}

static void run_mission(nav_t *n)
{
    int32_t off_alt = n->target_alt_cm - n->alt_cm;
    int32_t off_cm = (int32_t)(((int64_t)distance(n->target_m, n->p.pos_m) * 100) >> 16);
    int32_t radius = n->item[n->out.item].radius_cm;

    if (off_alt < 0) off_alt = -off_alt;
    int32_t inside = radius / 4 > (int32_t)RADIUS_MIN_CM ? radius / 4 : (int32_t)RADIUS_MIN_CM;

    /* Well inside and slow: at the edge of the circle it is still flying in,
     * and a gust would push it out again at once. */
    if (!n->at_item && off_cm <= inside && off_alt <= ITEM_ALT_NEAR_CM &&
        length(n->p.vel_mps) <= STOPPED_SPEED)
    {
        n->at_item = true;
        n->at_item_ms = n->last_ms;
        set_step(n, NAV_STEP_WAIT);
    }
    else if (n->at_item && (off_cm > radius || off_alt > 2 * ITEM_ALT_NEAR_CM))
    {
        n->at_item = false;                 /* blown away: come back, wait again */
        set_step(n, NAV_STEP_FLY);
    }

    if (n->at_item && since(n->last_ms, n->at_item_ms) >= n->item[n->out.item].hold_s * 1000U)
    {
        if (n->out.item + 1U < n->items)
        {
            start_item(n, (uint8_t)(n->out.item + 1U));
            return;
        }
        n->out.mission_done = true;
        n->out.mode = NAV_HOLD;             /* stay at the last one */
        set_step(n, NAV_STEP_NONE);
        return;
    }
    if (leg_too_long(n))
    {
        start_rtl(n);
        n->out.fault = NAV_FAULT_SLOW;
    }
}

static void run_rtl(nav_t *n)
{
    if (link_wait(n))
    {
        if (!n->levelling)
            link_wait_over(n);
        return;
    }
    if (n->out.step == NAV_STEP_CLIMB &&
        n->alt_cm >= n->target_alt_cm - ITEM_ALT_NEAR_CM)
    {
        target_place(n, n->home_m);
        set_step(n, NAV_STEP_FLY);
    }
    else if (n->out.step == NAV_STEP_FLY &&
             distance(n->target_m, n->p.pos_m) <= HOME_NEAR_M &&
             length(n->p.vel_mps) <= FIX16_ONE)
        set_step(n, NAV_STEP_DOWN);

    if (n->out.step != NAV_STEP_CLIMB && n->out.step != NAV_STEP_FLY)
        return;
    if (too_far(n))
        land_because(n, NAV_FAULT_FAR);
    else if (leg_too_long(n))
        land_because(n, NAV_FAULT_SLOW);
}

static void run_landing(nav_t *n)
{
    if (n->out.step == NAV_STEP_WAIT)
    {
        if (since(n->last_ms, n->step_ms) >= FAULT_WAIT_MS)
            set_step(n, NAV_STEP_DOWN);
        return;
    }
    if (n->out.step != NAV_STEP_DOWN)
        return;

    n->target_alt_cm = n->alt_cm - 1000;    /* as fast as CLIMB_DOWN allows */

    /* Not going down although asked to: the ground is higher than home. */
    bool stuck = n->climb_target <= CLIMB_DOWN && n->fs.up_cm_s > DOWN_BLOCKED_CM_S;
    if (stuck && !n->blocked)
        n->blocked_ms = n->last_ms;
    n->blocked = stuck;

    if ((n->home_alt_ok && n->alt_cm - n->home_alt_cm <= TOUCHDOWN_CM) ||
        (stuck && since(n->last_ms, n->blocked_ms) >= DOWN_BLOCKED_MS))
        start_touchdown(n);
}

/* ============================================================================
 * CONTROL
 * ========================================================================== */
static void set_lean(nav_t *n, fix16_t roll, fix16_t pitch, fix16_t dt)
{
    fix16_t step = fix16_mul(LEAN_SLEW, dt), max = n->cfg.max_lean_deg;
    if (n->fs.mode == FS_DESCENT_BLIND)     /* by slew, so that it does not jump */
    {
        roll = clampf(roll, -BLIND_LEAN_DEG, BLIND_LEAN_DEG);
        pitch = clampf(pitch, -BLIND_LEAN_DEG, BLIND_LEAN_DEG);
    }
    n->lean[0] = clampf(slewf(n->lean[0], roll, step), -max, max);
    n->lean[1] = clampf(slewf(n->lean[1], pitch, step), -max, max);
}

static void control_position(nav_t *n, fix16_t dt, bool was_ok)
{
    const fix16_t *pos = n->p.pos_m, *vel = n->p.vel_mps;

    if (!horiz_ok(n))
    {
        /* forget everything that came from the lost sensor */
        n->acc_i[0] = n->acc_i[1] = 0;
        n->vel_target[0] = n->vel_target[1] = 0;
        set_lean(n, 0, 0, dt);
        return;
    }
    if (!was_ok)                            /* back: only landing gets here */
    {
        target_here(n);
        n->step_ms = n->out.step == NAV_STEP_WAIT ? n->step_ms : n->last_ms;
        n->vel_target[0] = vel[0];
        n->vel_target[1] = vel[1];
    }
    else if (n->p.horiz_resets != n->resets_seen && n->target_is_here)
    {
        /* the estimate jumped, not the drone: take the target along */
        for (int i = 0; i < 2; i++)
            n->target_m[i] = fix16_add(n->target_m[i], fix16_sub(pos[i], n->last_pos[i]));
    }

    if (n->levelling)                       /* keep acc_i: the wind is still there */
    {
        n->vel_target[0] = vel[0];
        n->vel_target[1] = vel[1];
        set_lean(n, 0, 0, dt);
        return;
    }

    fix16_t want[2] = { 0, 0 };
    if (n->braking)
    {
        n->target_m[0] = pos[0];
        n->target_m[1] = pos[1];
        if (length(vel) <= STOPPED_SPEED || since(n->last_ms, n->step_ms) >= BRAKE_MAX_MS)
            n->braking = false;
    }
    else
    {
        fix16_t fastest = n->out.step == NAV_STEP_FLY ? n->cfg.speed_mps : HOLD_SPEED;
        fix16_t dist = distance(n->target_m, pos);
        fix16_t k = dist > F16(0.01) ? fix16_div(approach_speed(dist, fastest), dist) : 0;
        for (int i = 0; i < 2; i++)
            want[i] = fix16_mul(k, fix16_sub(n->target_m[i], pos[i]));
    }

    fix16_t change[2] = { fix16_sub(want[0], n->vel_target[0]),
                          fix16_sub(want[1], n->vel_target[1]) };
    limit_length(change, fix16_mul(SPEED_SLEW, dt));

    fix16_t acc[2], err[2];
    for (int i = 0; i < 2; i++)
    {
        n->vel_target[i] = fix16_add(n->vel_target[i], change[i]);
        err[i] = fix16_sub(n->vel_target[i], vel[i]);
        /* the change of the speed target is known: ask for it directly */
        acc[i] = fix16_add(fix16_add(fix16_mul(VEL_P, err[i]), n->acc_i[i]),
                           fix16_mul(ACC_AHEAD, fix16_div(change[i], dt)));
    }
    bool full = limit_length(acc, n->acc_max);
    bool pushes = (int64_t)err[0] * acc[0] + (int64_t)err[1] * acc[1] > 0;
    if (!(full && pushes))                  /* no wind-up at the lean limit */
    {
        for (int i = 0; i < 2; i++)
            n->acc_i[i] = fix16_add(n->acc_i[i], fix16_mul(fix16_mul(VEL_I, dt), err[i]));
        limit_length(n->acc_i, ACC_I_MAX);
    }

    if (fs_descent_active(&n->fs) && (n->fs.testing || n->fs.ground_timing))
    {
        set_lean(n, 0, 0, dt);              /* probably on the ground */
        return;
    }

    /* north / east -> forward / right, then the lean that gives this push */
    fix16_t s = fix16_sin(n->heading_deg), c = fix16_cos(n->heading_deg);
    fix16_t fwd   = fix16_add(fix16_mul(acc[0], c), fix16_mul(acc[1], s));
    fix16_t right = fix16_sub(fix16_mul(acc[1], c), fix16_mul(acc[0], s));
    fix16_t pitch = fix16_sub(0, fix16_atan2(fwd, GRAVITY));
    fix16_t roll  = fix16_atan2(fix16_mul(right, fix16_cos(pitch)), GRAVITY);
    set_lean(n, roll, pitch, dt);
}

static void control_height(nav_t *n, fix16_t dt)
{
    fix16_t h = hover(n);
    int32_t off = clampi(n->target_alt_cm - n->alt_cm, -10000, 10000);
    fix16_t want = clampf(fix16_mul(ALT_P, off * FIX16_ONE), CLIMB_DOWN, CLIMB_UP);
    n->climb_target = slewf(n->climb_target, want, fix16_mul(CLIMB_SLEW, dt));

    fix16_t err = fix16_sub(n->climb_target, n->fs.up_cm_s);
    fix16_t lo = fix16_mul(h, THR_LO), hi = fix16_mul(h, THR_HI);
    if (hi > THR_MAX) hi = THR_MAX;
    fix16_t thr = fix16_add(fix16_add(h, (fix16_t)(n->thr_i_q32 / 65536)),
                            fix16_mul(fix16_mul(CLIMB_P, h), err));

    if ((thr > lo || err > 0) && (thr < hi || err < 0))     /* no wind-up */
    {
        /* one step is below one Q16.16 count, so the sum is kept in Q32.32 */
        int64_t most = (int64_t)h * THR_I_MAX;
        n->thr_i_q32 += (int64_t)fix16_mul(CLIMB_I * 64, h) * fix16_mul(err, dt) / 64;
        if (n->thr_i_q32 > most)  n->thr_i_q32 = most;
        if (n->thr_i_q32 < -most) n->thr_i_q32 = -most;
    }
    n->thr = slewf(n->thr, clampf(thr, lo, hi), fix16_mul(THR_SLEW, dt));
}

/* ============================================================================
 * PUBLIC
 * ========================================================================== */
void nav_default_config(nav_config_t *cfg)
{
    cfg->max_lean_deg = F16(15.0);
    cfg->speed_mps = F16(3.0);
    cfg->rtl_alt_cm = 1500;
    cfg->rtl_max_s = 300;
    cfg->rtl_max_m = 100;       /* for the first flights */
}

void nav_init(nav_t *n, const nav_config_t *cfg)
{
    *n = (nav_t){0};
    n->cfg.max_lean_deg = clampf(cfg->max_lean_deg, F16(5.0), F16(25.0));
    n->cfg.speed_mps = clampf(cfg->speed_mps, F16(0.5), F16(8.0));
    n->cfg.rtl_alt_cm = clampi(cfg->rtl_alt_cm, 300, 10000);
    n->cfg.rtl_max_s = clampi(cfg->rtl_max_s, 20, 900);
    n->cfg.rtl_max_m = clampi(cfg->rtl_max_m, 20, RANGE_MAX_M);
    n->acc_max = fix16_mul(GRAVITY, fix16_div(fix16_sin(n->cfg.max_lean_deg),
                                              fix16_cos(n->cfg.max_lean_deg)));
    fs_descent_init(&n->fs);
}

static void fill_output(nav_t *n)
{
    nav_output_t *o = &n->out;
    o->use_attitude = steering(n);
    o->use_throttle = o->mode != NAV_OFF;
    o->roll_deg = n->lean[0];
    o->pitch_deg = n->lean[1];
    o->throttle = n->thr;
    o->target_m[0] = n->target_m[0];
    o->target_m[1] = n->target_m[1];
    o->target_alt_cm = n->target_alt_cm;
}

static void disarmed(nav_t *n)
{
    n->out.mode = NAV_OFF;
    n->out.step = NAV_STEP_NONE;
    n->out.stop_motors = false;
    n->out.home_ok = false;
    n->home_pos_ok = n->home_alt_ok = false;
    n->thr = 0;
    n->lean[0] = n->lean[1] = 0;
    n->pilot_alt_hold = n->levelling = false;
    fs_descent_stop(&n->fs);
}

void nav_update(nav_t *n, const nav_input_t *in, nav_output_t *out)
{
    uint32_t ms = n->started ? since(in->now_ms, n->last_ms) : CTRL_PERIOD_MS;
    if (ms < CTRL_PERIOD_MS)
    {
        *out = n->out;
        return;
    }
    n->started = true;
    n->last_ms = in->now_ms;
    fix16_t dt = (fix16_t)((ms > DT_MAX_MS ? DT_MAX_MS : ms) * 65536U / 1000U);

    bool was_ok = horiz_ok(n);
    bool new_alt = in->altitude_ms != n->alt_sample_ms;
    n->alt_sample_ms = in->altitude_ms;
    check_inputs(n, in);

    if (!in->armed)
        disarmed(n);
    else
        remember_home(n);

    fs_descent_result_t fs = run_fs(n, in, dt, new_alt);
    if (fs_descent_active(&n->fs))
        n->thr = fs_descent_throttle(&n->fs);
    if (fs != FS_DESCENT_RUNNING)
    {
        if (fs != FS_DESCENT_TOUCHDOWN)
            n->out.fault = fs == FS_DESCENT_TILT ? NAV_FAULT_TILT : NAV_FAULT_TIME_LIMIT;
        fs_descent_stop(&n->fs);
        n->out.mode = NAV_LAND;
        n->out.step = NAV_STEP_LANDED;
        n->out.stop_motors = true;
        n->thr = 0;
        n->lean[0] = n->lean[1] = 0;
    }

    if (in->armed && n->out.step != NAV_STEP_LANDED)
        watch_link(n, in);
    if (n->levelling && since(n->last_ms, n->levelling_ms) >= LINK_WAIT_MS)
        n->levelling = false;
    if (n->out.step != NAV_STEP_LANDED && n->out.mode != NAV_OFF)
    {
        watch_sticks(n, in);
        check_faults(n);

        if (n->out.mode == NAV_MISSION)     run_mission(n);
        else if (n->out.mode == NAV_RTL)    run_rtl(n);
        if (n->out.mode == NAV_RTL || n->out.mode == NAV_LAND)
            run_landing(n);

        if (steering(n))
            control_position(n, dt, was_ok);
        if (n->out.mode == NAV_RELEASE)
            release_throttle(n, in, dt);
        if (n->out.mode != NAV_OFF && !fs_descent_active(&n->fs) && !n->thr_to_stick)
            control_height(n, dt);
        n->stick_prev = stick_throttle(in);
    }

    n->resets_seen = n->p.horiz_resets;
    n->last_pos[0] = n->p.pos_m[0];
    n->last_pos[1] = n->p.pos_m[1];
    fill_output(n);
    *out = n->out;
}
