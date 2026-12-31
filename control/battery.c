#include "battery.h"

#include <stddef.h>

/* The ADC input may not go above its 3.3 V supply (TI SBAS473F, table 6.3). */
#define PIN_LIMIT_MV            3300

/* A pack outside this range is not a pack: wire off, wrong divider setting. */
#define CELL_MIN_MV             2000
#define CELL_MAX_MV             4500

#define FAST_TAU_MS             500U
#define SLOW_TAU_MS             5000U
#define DIP_CELL_MV             100         /* a drop this big is a dip ...  */
#define DIP_MAX_MS              5000U       /* ... until it lasts this long  */
#define GOOD_READINGS           5U          /* in a row, before it counts    */
#define PACK_GONE_MS            2000U
#define LOW_PERCENT             20          /* by used charge                */

#define DT_MAX_MS               1000U
#define CURRENT_MAX_MA          200000
#define MA_MS_PER_MAH           3600000U

#define RATIO_MIN               F16(1.0)
#define RATIO_MAX               F16(30.0)
#define AMPS_PER_VOLT_MAX       F16(1000.0)

/* LiPo cell at rest: voltage -> charge left.  A typical curve, not measured on
 * this pack.  Under load the voltage is lower, so this reads low, never high. */
static const struct { uint16_t mv; uint8_t pct; } g_curve[] =
{
    { 3270,   0 }, { 3610,   5 }, { 3690,  10 }, { 3710,  15 }, { 3730,  20 },
    { 3750,  25 }, { 3770,  30 }, { 3790,  35 }, { 3800,  40 }, { 3820,  45 },
    { 3840,  50 }, { 3850,  55 }, { 3870,  60 }, { 3910,  65 }, { 3950,  70 },
    { 3980,  75 }, { 4020,  80 }, { 4080,  85 }, { 4110,  90 }, { 4150,  95 },
    { 4200, 100 },
};
#define CURVE_POINTS    (sizeof(g_curve) / sizeof(g_curve[0]))

static int32_t curve_percent(int32_t cell_mv)
{
    if (cell_mv <= g_curve[0].mv)
        return 0;
    for (uint32_t i = 1; i < CURVE_POINTS; i++)
    {
        if (cell_mv < g_curve[i].mv)
        {
            int32_t mv0 = g_curve[i - 1U].mv, p0 = g_curve[i - 1U].pct;
            return p0 + (cell_mv - mv0) * (g_curve[i].pct - p0) / (g_curve[i].mv - mv0);
        }
    }
    return 100;
}

/* mV x Q16.16 -> mV.  A 64-bit product and a shift: no 64-bit division. */
static int32_t scale(int32_t mv, fix16_t k)
{
    return (int32_t)(((int64_t)mv * k + 32768) >> 16);
}

/* First-order low-pass on a Q8 value. */
static int32_t low_pass(int32_t y_q8, int32_t x_mv, uint32_t dt_ms, uint32_t tau_ms)
{
    int32_t alpha_q16 = (int32_t)((dt_ms << 16) / (tau_ms + dt_ms));
    int64_t diff = (int64_t)x_mv * 256 - y_q8;
    return y_q8 + (int32_t)(diff * alpha_q16 / 65536);
}

static uint32_t capped_dt(uint32_t now_ms, uint32_t then_ms)
{
    uint32_t dt = now_ms - then_ms;
    return dt > DT_MAX_MS ? DT_MAX_MS : dt;
}

/* ============================================================================
 * CONFIG
 * ========================================================================== */

void battery_default_config(battery_config_t *cfg)
{
    *cfg = (battery_config_t){
        .divider_ratio   = F16(6.6),        /* 56k over 10k: 16.8 V -> 2.55 V */
        .cells           = 4,
        .capacity_mah    = 4200,
        .low_cell_mv     = 3500,            /* 14.0 V */
        .crit_cell_mv    = 3300,            /* 13.2 V */
        .low_hold_ms     = 5000,
        .crit_hold_ms    = 3000,
        .timeout_ms      = 1000,
        .has_current     = false,
        .amps_per_volt   = 0,
        .current_zero_mv = 0,
    };
}

static bool config_ok(const battery_config_t *c)
{
    return c->divider_ratio >= RATIO_MIN && c->divider_ratio <= RATIO_MAX &&
           c->cells >= 1U && c->cells <= 6U &&
           c->capacity_mah >= 100U &&
           c->crit_cell_mv >= 3000U && c->low_cell_mv <= 4000U &&
           c->crit_cell_mv < c->low_cell_mv &&
           c->low_hold_ms <= 30000U && c->crit_hold_ms <= 30000U &&
           c->timeout_ms >= 200U && c->timeout_ms <= 10000U &&
           (!c->has_current ||
            (c->amps_per_volt > 0 && c->amps_per_volt <= AMPS_PER_VOLT_MAX &&
             c->current_zero_mv >= 0 && c->current_zero_mv <= PIN_LIMIT_MV));
}

void battery_reset(battery_t *b)
{
    battery_config_t cfg = b->cfg;
    *b = (battery_t){ .cfg = cfg, .latched = BATTERY_OK, .count_ok = true,
                      .start_percent = -1 };
}

bool battery_init(battery_t *b, const battery_config_t *cfg)
{
    if (!config_ok(cfg))
        return false;
    b->cfg = *cfg;
    battery_reset(b);
    return true;
}

bool battery_set_config(battery_t *b, const battery_config_t *cfg)
{
    if (!config_ok(cfg))
        return false;
    b->cfg = *cfg;
    /* old filter values were made with the old scale */
    b->valid = false;
    b->good_count = 0;
    b->low_timing = b->crit_timing = false;
    return true;
}

/* ============================================================================
 * UPDATE
 * ========================================================================== */

/* True once `under` has held without a break for hold_ms. */
static bool held(bool under, bool *timing, uint32_t *since_ms,
                 uint32_t now_ms, uint32_t hold_ms)
{
    if (!under)
    {
        *timing = false;
        return false;
    }
    if (!*timing)
    {
        *timing = true;
        *since_ms = now_ms;
    }
    return (uint32_t)(now_ms - *since_ms) >= hold_ms;
}

static void raise_state(battery_t *b, battery_state_t s)
{
    if (s > b->latched)
        b->latched = s;
}

static void voltage_reading(battery_t *b, int32_t pin_mv, bool armed, uint32_t now_ms)
{
    int32_t cells = b->cfg.cells;
    int32_t pack_mv = scale(pin_mv, b->cfg.divider_ratio);

    if (pin_mv > PIN_LIMIT_MV)
        b->pin_over_limit = true;           /* stays until reset: may be damage */

    /* Unplugged while disarmed: the next pack starts clean.  While armed this
     * can only be a broken wire, so the state is kept. */
    if (held(!armed && pack_mv < cells * CELL_MIN_MV, &b->gone_timing,
             &b->gone_since_ms, now_ms, PACK_GONE_MS))
    {
        bool over = b->pin_over_limit;
        battery_reset(b);
        b->pin_over_limit = over;
        return;
    }

    if (pin_mv > PIN_LIMIT_MV || pack_mv < cells * CELL_MIN_MV ||
        pack_mv > cells * CELL_MAX_MV)
    {
        if (!b->valid)
            b->good_count = 0;
        return;                             /* not usable: the timeout decides */
    }

    if (b->good_count == 0U)
    {
        b->fast_q8 = pack_mv * 256;
        b->slow_q8 = b->fast_q8;
        b->dip_timing = false;
    }
    else
    {
        uint32_t dt = capped_dt(now_ms, b->last_good_ms);
        b->fast_q8 = low_pass(b->fast_q8, pack_mv, dt, FAST_TAU_MS);
        /* Percent skips throttle punches.  Averaging them in would pull it
         * down on every punch.  A drop that lasts is followed. */
        bool dip = pack_mv < b->slow_q8 / 256 - cells * DIP_CELL_MV;
        if (held(dip, &b->dip_timing, &b->dip_since_ms, now_ms, DIP_MAX_MS) || !dip)
            b->slow_q8 = low_pass(b->slow_q8, pack_mv, dt, SLOW_TAU_MS);
    }
    b->last_good_ms = now_ms;

    if (b->good_count < GOOD_READINGS)
        b->good_count++;
    if (b->good_count < GOOD_READINGS)
        return;
    b->valid = true;

    if (b->start_percent < 0)
    {
        b->start_percent = curve_percent(b->slow_q8 / 256 / cells);
        b->start_ms = now_ms;
    }

    int32_t mv = b->fast_q8 / 256;
    if (held(mv < cells * b->cfg.low_cell_mv, &b->low_timing, &b->low_since_ms,
             now_ms, b->cfg.low_hold_ms))
        raise_state(b, BATTERY_LOW);
    if (held(mv < cells * b->cfg.crit_cell_mv, &b->crit_timing, &b->crit_since_ms,
             now_ms, b->cfg.crit_hold_ms))
        raise_state(b, BATTERY_CRITICAL);
}

static void current_reading(battery_t *b, int32_t pin_mv, uint32_t now_ms)
{
    if (pin_mv > PIN_LIMIT_MV)
    {
        b->pin_over_limit = true;
        return;
    }

    /* A/V is the same number as mA/mV */
    int64_t ma = (((int64_t)pin_mv - b->cfg.current_zero_mv) * b->cfg.amps_per_volt) >> 16;
    if (ma < 0)
        ma = 0;
    if (ma > CURRENT_MAX_MA)
        ma = CURRENT_MAX_MA;

    if (b->curr_seen)
    {
        /* at most 200000 mA x 1000 ms + a rest of 3600000: fits 32 bits */
        b->used_ma_ms += (uint32_t)ma * capped_dt(now_ms, b->last_curr_ms);
        b->used_mah += (int32_t)(b->used_ma_ms / MA_MS_PER_MAH);
        b->used_ma_ms %= MA_MS_PER_MAH;
    }
    else if (b->start_percent >= 0 &&
             (uint32_t)(now_ms - b->start_ms) > b->cfg.timeout_ms)
        b->count_ok = false;                /* came up late: charge went unseen */
    b->current_ma = (int32_t)ma;
    b->last_curr_ms = now_ms;
    b->curr_seen = true;
    b->curr_valid = true;
}

/* Charge left by counting what was used, or -1. */
static int32_t counted_percent(const battery_t *b)
{
    if (!b->cfg.has_current || !b->curr_valid || !b->count_ok || b->start_percent < 0)
        return -1;
    int32_t used_pct = b->used_mah >= b->cfg.capacity_mah
                           ? 100 : b->used_mah * 100 / b->cfg.capacity_mah;
    int32_t left = b->start_percent - used_pct;
    return left < 0 ? 0 : left;
}

void battery_update(battery_t *b, const battery_input_t *in, uint32_t now_ms)
{
    /* Before the new reading, so that a gap ends the old run of readings. */
    if (b->good_count > 0U &&
        (uint32_t)(now_ms - b->last_good_ms) > b->cfg.timeout_ms)
    {
        b->valid = false;
        b->good_count = 0;
        b->low_timing = b->crit_timing = false;
    }
    if (b->curr_valid && (uint32_t)(now_ms - b->last_curr_ms) > b->cfg.timeout_ms)
    {
        b->curr_valid = false;
        b->count_ok = false;    /* charge was used unseen: count is too low */
    }

    if (in->volt_new)
        voltage_reading(b, in->volt_pin_mv, in->armed, now_ms);
    if (in->curr_new && b->cfg.has_current)
        current_reading(b, in->curr_pin_mv, now_ms);

    /* Counting may warn, but only the voltage may say CRITICAL: a badly
     * scaled current sensor must not force a landing. */
    int32_t left = counted_percent(b);
    if (left >= 0 && left <= LOW_PERCENT)
        raise_state(b, BATTERY_LOW);
}

void battery_get(const battery_t *b, battery_status_t *out)
{
    *out = (battery_status_t){ .percent = -1, .current_ma = -1, .used_mah = -1 };

    out->state = (b->valid || b->latched > BATTERY_OK) ? b->latched : BATTERY_UNKNOWN;
    out->pin_over_limit = b->pin_over_limit;

    if (b->valid)
    {
        int32_t counted = counted_percent(b);
        out->voltage_valid = true;
        out->voltage_mv = b->fast_q8 / 256;
        out->cell_mv = out->voltage_mv / b->cfg.cells;
        out->percent = (int8_t)(counted >= 0 ? counted
                                : curve_percent(b->slow_q8 / 256 / b->cfg.cells));
    }
    if (b->cfg.has_current && b->curr_valid)
    {
        out->current_valid = true;
        out->current_ma = b->current_ma;
        out->used_mah = b->used_mah;
    }
}
