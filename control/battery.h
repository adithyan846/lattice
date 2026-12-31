#ifndef BATTERY_H
#define BATTERY_H

#include <stdint.h>
#include <stdbool.h>

#include "fix16.h"

/* ============================================================================
 * BATTERY MONITOR
 *
 * Turns ADC pin voltages into pack voltage, current, percent and a state.
 * No hardware access and no waiting: the caller feeds readings when it has
 * them and calls battery_update() every tick.  Integers and Q16.16 only.
 *
 *   pin mV x divider ratio -> pack mV -> fast filter (0.5 s) -> state
 *                                     -> slow filter (5 s)   -> percent
 *
 * DIPS.  Full throttle pulls the voltage down for a moment.  The state changes
 * only after the filtered voltage has stayed under a limit for a set time.
 * Percent skips a sudden drop until it has lasted 5 s.
 *
 * STATES ONLY GET WORSE.  A tired pack recovers when the motors stop; if that
 * brought back OK, the drone could take off again on an empty pack.  The state
 * is cleared by battery_reset(), or when the pack is unplugged while disarmed.
 *
 * NO SENSOR.  With no usable reading for timeout_ms the state is UNKNOWN,
 * never OK.  A LOW or CRITICAL seen before is kept.
 * ========================================================================== */

typedef enum
{
    BATTERY_UNKNOWN = 0,        /* no usable reading: do not trust as OK */
    BATTERY_OK,
    BATTERY_LOW,                /* land soon                             */
    BATTERY_CRITICAL,           /* land now                              */
} battery_state_t;

typedef struct
{
    fix16_t  divider_ratio;     /* pack volts / pin volts = (Rtop + Rbot) / Rbot */
    uint8_t  cells;
    uint16_t capacity_mah;
    uint16_t low_cell_mv;       /* per cell, under load                  */
    uint16_t crit_cell_mv;
    uint16_t low_hold_ms;       /* this long under the limit             */
    uint16_t crit_hold_ms;
    uint16_t timeout_ms;        /* no usable reading for this long       */

    bool     has_current;       /* false: no current sensor fitted       */
    fix16_t  amps_per_volt;     /* current sensor scale at the ADC pin   */
    int32_t  current_zero_mv;   /* pin voltage at 0 A                    */
} battery_config_t;

/* One call's worth of input.  *_new = a new ADC reading arrived. */
typedef struct
{
    bool     volt_new;
    int32_t  volt_pin_mv;
    bool     curr_new;
    int32_t  curr_pin_mv;
    bool     armed;
} battery_input_t;

typedef struct
{
    battery_state_t state;
    bool     voltage_valid;     /* false: voltage_mv, cell_mv, percent mean nothing */
    int32_t  voltage_mv;        /* pack, filtered                        */
    int32_t  cell_mv;           /* average per cell                      */
    int8_t   percent;           /* 0..100, -1 = unknown                  */
    bool     current_valid;
    int32_t  current_ma;        /* -1 = unknown                          */
    int32_t  used_mah;          /* -1 = unknown                          */
    bool     pin_over_limit;    /* ADC pin was above 3.3 V: unplug, check the divider */
} battery_status_t;

typedef struct
{
    battery_config_t cfg;

    /* voltage */
    bool     valid;
    uint8_t  good_count;        /* usable readings in a row, up to the limit */
    uint32_t last_good_ms;
    int32_t  fast_q8;           /* pack mV, Q8 */
    int32_t  slow_q8;
    bool     dip_timing;        /* percent waits for a sudden drop to end */
    uint32_t dip_since_ms;
    bool     pin_over_limit;

    /* state */
    battery_state_t latched;    /* OK, LOW or CRITICAL */
    bool     low_timing;
    bool     crit_timing;
    uint32_t low_since_ms;
    uint32_t crit_since_ms;
    bool     gone_timing;       /* the sensor works, but sees no pack */
    uint32_t gone_since_ms;

    /* current */
    bool     curr_seen;
    bool     curr_valid;
    bool     count_ok;          /* no gap in the current since the start */
    uint32_t last_curr_ms;
    int32_t  current_ma;
    uint32_t used_ma_ms;        /* part of a mAh */
    int32_t  used_mah;
    int32_t  start_percent;     /* -1 until the first valid voltage */
    uint32_t start_ms;
} battery_t;

/* 4S 4200 mAh LiPo, 56k / 10k divider, no current sensor. */
void battery_default_config(battery_config_t *cfg);

/* False = a value makes no sense, and nothing was changed.  The set version
 * keeps the state; call it only while disarmed. */
bool battery_init(battery_t *b, const battery_config_t *cfg);
bool battery_set_config(battery_t *b, const battery_config_t *cfg);

/* Forget the state and the used charge: a fresh pack was fitted. */
void battery_reset(battery_t *b);

void battery_update(battery_t *b, const battery_input_t *in, uint32_t now_ms);
void battery_get(const battery_t *b, battery_status_t *out);

#endif
