#include "heading.h"

#include <string.h>

/* ============================================================================
 * TUNING (starting values from the host tests, not flight-tuned)
 * ========================================================================== */
#define CORRECT_DIV         16              /* part of the error removed per  */
                                            /* sample: 0.8 s time constant    */
#define GATE_DEG            F16(15.0)       /* compass against gyro           */
#define GATE_DIP_DEG        F16(25.0)       /* dip against the configuration: */
                                            /* ArduPilot allows 200 mG vertical */
#define GATE_STRENGTH_DIV   4               /* strength within 1/4            */
#define MAX_TILT_DEG        F16(45.0)
#define MIN_COS_PITCH       F16(0.0871557)  /* 85 deg: yaw has no meaning     */

#define RUN_SAMPLES         16U             /* needed to start: 0.8 s         */
#define RUN_SPREAD_DEG      F16(10.0)
#define RUN_GAP_MS          500U

#define HIST_PERIOD_MS      10U
#define SAMPLE_STALE_MS     50U
#define COASTING_MS         500U
#define COAST_MAX_MS        5000U
#define GAP_MAX_US          100000U         /* attitude lost: start again     */
#define GAP_MAX_MS          100U

/* Limits in mG.  The Earth's field is about 220..670 everywhere. */
#define RAW_MAX_MG          16000           /* IST8310 x/y range (1600 uT)    */
#define CORRECTED_MAX_MG    4000            /* keeps the maths inside 32 bits */
#define FIELD_MIN_MG        200
#define FIELD_MAX_MG        700
#define HORIZ_MIN           F16(0.1)        /* Gauss: no heading near a pole  */

#define CAL_MIN_SAMPLES     200U
#define CAL_LEN_DIV         12              /* pass 2: strength within 8 %    */

/* ============================================================================
 * HELPERS
 * ========================================================================== */
static fix16_t abs16(fix16_t v) { return v < 0 ? fix16_sub(0, v) : v; }

/* Full turn = 2^32, so any angle wraps by itself. */
static uint32_t angle_from_deg(fix16_t deg)
{
    return (uint32_t)(((int64_t)deg * 11930465) >> 16);         /* 2^32 / 360 */
}

/* deg/s for some microseconds.  781875 = 2^32/360 / 65536 / 1e6 * 2^32 */
static uint32_t angle_from_rate(fix16_t dps, uint32_t us)
{
    return (uint32_t)(((((int64_t)dps * us) >> 8) * 781875) >> 24);
}

/* A sensor may stamp its data a moment after `now` was read: age 0. */
static uint32_t age_ms(uint32_t now_ms, uint32_t then_ms)
{
    int32_t d = (int32_t)(now_ms - then_ms);
    if (d >= 0)   return (uint32_t)d;
    if (d >= -50) return 0;
    return UINT32_MAX;
}

static bool raw_ok(const int32_t mag_mg[3])
{
    for (int i = 0; i < 3; i++)
        if (mag_mg[i] > RAW_MAX_MG || mag_mg[i] < -RAW_MAX_MG)
            return false;
    return mag_mg[0] != 0 || mag_mg[1] != 0 || mag_mg[2] != 0;
}

/* (raw - hard iron) * soft iron, in Gauss */
static bool correct(const int32_t mag_mg[3], const int32_t hard_iron_mg[3],
                    const fix16_t soft_iron[3], fix16_t out[3])
{
    if (!raw_ok(mag_mg))
        return false;
    for (int i = 0; i < 3; i++)
    {
        int32_t d = mag_mg[i] - hard_iron_mg[i];
        if (d > CORRECTED_MAX_MG || d < -CORRECTED_MAX_MG)
            return false;
        out[i] = d * soft_iron[i] / 1000;
    }
    return true;
}

static fix16_t length2(fix16_t a, fix16_t b)
{
    return fix16_sqrt(fix16_add(fix16_mul(a, a), fix16_mul(b, b)));
}

static int32_t gauss_to_mg(fix16_t g)
{
    return (int32_t)(((int64_t)g * 1000 + 32768) >> 16);
}

/* ============================================================================
 * GYRO: every tick
 * ========================================================================== */
static bool cfg_good(const heading_cfg_t *c)
{
    if (!c->calibrated ||
        c->field_mg < FIELD_MIN_MG || c->field_mg > FIELD_MAX_MG ||
        c->dip_deg < F16(-90.0) || c->dip_deg > F16(90.0) ||
        c->declination_deg < F16(-180.0) || c->declination_deg > F16(180.0) ||
        c->mag_delay_ms > HEADING_MAX_DELAY_MS)
        return false;
    for (int i = 0; i < 3; i++)
        if (c->hard_iron_mg[i] > CORRECTED_MAX_MG ||
            c->hard_iron_mg[i] < -CORRECTED_MAX_MG ||
            c->soft_iron[i] < F16(0.5) || c->soft_iron[i] > F16(2.0))
            return false;
    /* enough of the field must be horizontal */
    return (int64_t)c->field_mg * fix16_cos(c->dip_deg) >= (int64_t)HORIZ_MIN * 1000;
}

bool heading_init(heading_t *h, const heading_cfg_t *cfg)
{
    memset(h, 0, sizeof(*h));
    h->cfg = *cfg;
    h->cfg_ok = cfg_good(cfg);
    return h->cfg_ok;
}

/* The yaw angle is unknown from here on: a new start is needed. */
static void lose(heading_t *h)
{
    h->running = false;
    h->locked = false;
    h->valid = false;
    h->hist_count = 0;
    h->cand_n = 0;
    h->pending_us = 0;
}

static void hist_push(heading_t *h, fix16_t roll, fix16_t pitch, uint32_t now_ms)
{
    if (h->hist_count > 0)
    {
        uint32_t last = (h->hist_next + HEADING_HIST_LEN - 1U) % HEADING_HIST_LEN;
        if ((uint32_t)(now_ms - h->hist[last].t_ms) < HIST_PERIOD_MS)
            return;
    }
    h->hist[h->hist_next] = (heading_hist_t){ now_ms, h->yaw, roll, pitch };
    h->hist_next = (h->hist_next + 1U) % HEADING_HIST_LEN;
    if (h->hist_count < HEADING_HIST_LEN)
        h->hist_count++;
}

/* Attitude at t_ms, between two stored ones.  False if it is too long ago. */
static bool hist_at(const heading_t *h, uint32_t t_ms, heading_hist_t *out)
{
    const heading_hist_t *newer = NULL;

    for (uint32_t n = 1; n <= h->hist_count; n++)       /* newest first */
    {
        const heading_hist_t *e =
            &h->hist[(h->hist_next + HEADING_HIST_LEN - n) % HEADING_HIST_LEN];
        int32_t after = (int32_t)(t_ms - e->t_ms);
        if (after >= 0)
        {
            *out = *e;
            if (newer != NULL)
            {
                /* 0..1 in Q16, both times are below 0.2 s */
                int32_t part = after * 65536 / (int32_t)(newer->t_ms - e->t_ms);
                int32_t turn = (int32_t)(newer->yaw - e->yaw);
                out->yaw  += (uint32_t)(int32_t)(((int64_t)turn * part) >> 16);
                out->roll  = fix16_add(e->roll,
                    fix16_mul(fix16_sub(newer->roll, e->roll), part));
                out->pitch = fix16_add(e->pitch,
                    fix16_mul(fix16_sub(newer->pitch, e->pitch), part));
            }
            return true;
        }
        newer = e;
    }
    return false;
}

void heading_update(heading_t *h, const heading_input_t *in,
                    uint32_t dt_us, uint32_t now_ms)
{
    h->on_ground = in->on_ground;

    if (h->valid && (uint32_t)(now_ms - h->last_good_ms) > COAST_MAX_MS)
    {
        h->valid = false;
        h->cand_n = 0;
    }

    /* A tick or two without attitude: catch up afterwards.  Longer: lost. */
    if (dt_us > GAP_MAX_US || h->pending_us + dt_us > GAP_MAX_US ||
        (h->running && (uint32_t)(now_ms - h->last_tick_ms) > GAP_MAX_MS))
    {
        lose(h);
        dt_us = 0;
    }
    if (!in->att_valid)
    {
        h->pending_us += dt_us;
        return;
    }

    fix16_t cp = fix16_cos(in->pitch_deg);
    if (cp < MIN_COS_PITCH)
    {
        lose(h);
        return;
    }

    /* The gyro measures turns about the drone's own axes; the heading changes
     * about the vertical.  When tilted the pitch gyro sees part of a turn. */
    fix16_t rate = fix16_div(
        fix16_add(fix16_mul(in->gyro_dps[1], fix16_sin(in->roll_deg)),
                  fix16_mul(in->gyro_dps[2], fix16_cos(in->roll_deg))), cp);

    if (h->running)
        h->yaw += angle_from_rate(rate, h->pending_us + dt_us);
    h->running = true;
    h->pending_us = 0;
    h->last_tick_ms = now_ms;
    hist_push(h, in->roll_deg, in->pitch_deg, now_ms);
}

/* ============================================================================
 * COMPASS: every sample
 * ========================================================================== */

/* Checks one sample and turns it into the offset that it asks for. */
static heading_mag_result_t measure(heading_t *h, const int32_t mag_mg[3],
                                    uint32_t sample_ms, uint32_t *offset)
{
    fix16_t m[3];
    if (!correct(mag_mg, h->cfg.hard_iron_mg, h->cfg.soft_iron, m))
        return HEADING_MAG_RANGE;

    /* where the drone was when the field was measured, not where it is now */
    heading_hist_t past;
    if (!hist_at(h, sample_ms - h->cfg.mag_delay_ms, &past))
        return HEADING_MAG_NOT_READY;
    if (abs16(past.roll) > MAX_TILT_DEG || abs16(past.pitch) > MAX_TILT_DEG)
        return HEADING_MAG_TILT;

    /* turn the field back to level: undo roll, then pitch */
    fix16_t sr = fix16_sin(past.roll),  cr = fix16_cos(past.roll);
    fix16_t sp = fix16_sin(past.pitch), cp = fix16_cos(past.pitch);
    fix16_t t     = fix16_add(fix16_mul(m[1], sr), fix16_mul(m[2], cr));
    fix16_t fwd   = fix16_add(fix16_mul(m[0], cp), fix16_mul(t, sp));
    fix16_t right = fix16_sub(fix16_mul(m[1], cr), fix16_mul(m[2], sr));
    fix16_t down  = fix16_sub(fix16_mul(t, cp), fix16_mul(m[0], sp));

    fix16_t horiz = length2(fwd, right);
    h->field_mg = gauss_to_mg(length2(horiz, down));
    h->dip_deg = fix16_atan2(down, horiz);

    int32_t strength_err = h->field_mg - h->cfg.field_mg;
    if (strength_err < 0)
        strength_err = -strength_err;
    if (strength_err * GATE_STRENGTH_DIV > h->cfg.field_mg)
        return HEADING_MAG_STRENGTH;
    if (horiz < HORIZ_MIN ||
        abs16(fix16_sub(h->dip_deg, h->cfg.dip_deg)) > GATE_DIP_DEG)
        return HEADING_MAG_DIP;

    /* nose east: north is on the left (-right), and the heading is +90 */
    fix16_t magnetic = fix16_atan2(fix16_sub(0, right), fwd);
    *offset = angle_from_deg(fix16_add(magnetic, h->cfg.declination_deg)) - past.yaw;
    return HEADING_MAG_USED;
}

heading_mag_result_t heading_mag(heading_t *h, const int32_t mag_mg[3],
                                 uint32_t sample_ms, uint32_t now_ms)
{
    if (!h->cfg_ok || !h->running ||
        (uint32_t)(now_ms - h->last_tick_ms) > GAP_MAX_MS)
        return HEADING_MAG_NOT_READY;
    if (h->sample_seen && sample_ms == h->last_sample_ms)
        return HEADING_MAG_DUPLICATE;
    if (age_ms(now_ms, sample_ms) > SAMPLE_STALE_MS)
        return HEADING_MAG_STALE;

    if ((uint32_t)(sample_ms - h->last_sample_ms) > RUN_GAP_MS)
        h->cand_n = 0;
    h->last_sample_ms = sample_ms;
    h->sample_seen = true;

    uint32_t offset;
    heading_mag_result_t result = measure(h, mag_mg, sample_ms, &offset);
    if (result != HEADING_MAG_USED)
    {
        h->cand_n = 0;
        return result;
    }

    const int32_t gate = (int32_t)angle_from_deg(GATE_DEG);
    const int32_t spread = (int32_t)angle_from_deg(RUN_SPREAD_DEG);
    int32_t err = (int32_t)(offset - h->offset);
    bool fits = h->locked && err <= gate && err >= -gate;

    if (h->valid)
    {
        if (!fits)
            return HEADING_MAG_DISAGREES;
        h->offset += (uint32_t)(err / CORRECT_DIV);
        h->last_good_ms = now_ms;
        return HEADING_MAG_USED;
    }

    /* Not valid.  In flight only a compass that still fits the gyro may bring
     * the heading back: the motors may be what disturbs it. */
    if (!fits && !h->on_ground)
    {
        h->cand_n = 0;
        return HEADING_MAG_DISAGREES;
    }

    int32_t diff = (int32_t)(offset - h->cand_ref);
    if (h->cand_n == 0 || diff > spread || diff < -spread)
    {
        h->cand_ref = offset;
        h->cand_sum = 0;
        h->cand_n = 0;
        diff = 0;
    }
    h->cand_sum += diff;
    if (++h->cand_n < RUN_SAMPLES)
        return HEADING_MAG_WAITING;

    h->offset = h->cand_ref + (uint32_t)(int32_t)(h->cand_sum / (int64_t)RUN_SAMPLES);
    h->locked = true;
    h->valid = true;
    h->last_good_ms = now_ms;
    h->cand_n = 0;
    h->resets++;
    return HEADING_MAG_USED;
}

void heading_get(const heading_t *h, uint32_t now_ms, heading_output_t *out)
{
    uint32_t age = now_ms - h->last_good_ms;

    out->heading_deg = (fix16_t)(((uint64_t)(h->yaw + h->offset) * 360U) >> 16);
    out->valid = h->valid && age <= COAST_MAX_MS &&
                 (uint32_t)(now_ms - h->last_tick_ms) <= GAP_MAX_MS;
    out->coasting = out->valid && age > COASTING_MS;
    out->mag_age_ms = h->locked ? age : UINT32_MAX;
    out->resets = h->resets;
    out->field_mg = h->field_mg;
    out->dip_deg = h->dip_deg;
}

/* ============================================================================
 * CALIBRATION
 * ========================================================================== */
static void cal_clear(heading_cal_t *c)
{
    for (int i = 0; i < 3; i++)
    {
        c->min[i] = INT32_MAX;
        c->max[i] = INT32_MIN;
    }
    c->count = 0;
    c->len_min = INT32_MAX;
    c->len_max = 0;
    c->sides = 0;
}

void heading_cal_start(heading_cal_t *c, int32_t field_mg)
{
    memset(c, 0, sizeof(*c));
    c->field_mg = field_mg;
    cal_clear(c);
}

void heading_cal_add(heading_cal_t *c, const int32_t mag_mg[3])
{
    if (!raw_ok(mag_mg))
        return;

    if (!c->checking)
    {
        c->count++;
        for (int i = 0; i < 3; i++)
        {
            if (mag_mg[i] < c->min[i]) c->min[i] = mag_mg[i];
            if (mag_mg[i] > c->max[i]) c->max[i] = mag_mg[i];
        }
        return;
    }

    fix16_t m[3];
    c->count++;
    if (!correct(mag_mg, c->hard_iron_mg, c->soft_iron, m))
    {
        c->len_max = RAW_MAX_MG;            /* far off: must fail the check */
        return;
    }
    fix16_t len = length2(length2(m[0], m[1]), m[2]);
    int32_t mg = gauss_to_mg(len);
    if (mg < c->len_min) c->len_min = mg;
    if (mg > c->len_max) c->len_max = mg;

    /* within 25 deg of the field direction: 0.9 = cos(25 deg) */
    fix16_t near = fix16_mul(len, F16(0.9));
    for (int i = 0; i < 3; i++)
    {
        if (m[i] > near)                c->sides |= (uint8_t)(1U << (2 * i));
        if (m[i] < fix16_sub(0, near))  c->sides |= (uint8_t)(2U << (2 * i));
    }
}

heading_cal_result_t heading_cal_solve(heading_cal_t *c)
{
    if (c->count < CAL_MIN_SAMPLES)
        return HEADING_CAL_FEW_SAMPLES;
    if (c->field_mg < FIELD_MIN_MG || c->field_mg > FIELD_MAX_MG)
        return HEADING_CAL_RADIUS;

    for (int i = 0; i < 3; i++)
    {
        int32_t radius = (c->max[i] - c->min[i]) / 2;
        int32_t centre = (c->max[i] + c->min[i]) / 2;
        if (radius * 4 < c->field_mg * 3 || radius * 4 > c->field_mg * 5 ||
            centre > CORRECTED_MAX_MG || centre < -CORRECTED_MAX_MG)
            return HEADING_CAL_RADIUS;
        c->hard_iron_mg[i] = centre;
        c->soft_iron[i] = c->field_mg * FIX16_ONE / radius;
    }
    cal_clear(c);
    c->checking = true;
    return HEADING_CAL_RUNNING;
}

heading_cal_result_t heading_cal_finish(const heading_cal_t *c, heading_cfg_t *cfg)
{
    if (!c->checking || c->count < CAL_MIN_SAMPLES)
        return HEADING_CAL_FEW_SAMPLES;
    if (c->sides != 0x3F)
        return HEADING_CAL_SIDES;
    if ((c->field_mg - c->len_min) * CAL_LEN_DIV > c->field_mg ||
        (c->len_max - c->field_mg) * CAL_LEN_DIV > c->field_mg)
        return HEADING_CAL_UNEVEN;

    for (int i = 0; i < 3; i++)
    {
        cfg->hard_iron_mg[i] = c->hard_iron_mg[i];
        cfg->soft_iron[i] = c->soft_iron[i];
    }
    cfg->field_mg = c->field_mg;
    cfg->calibrated = true;
    return HEADING_CAL_OK;
}
