#ifndef ALT_HOLD_H
#define ALT_HOLD_H

#include <stdint.h>
#include <stdbool.h>

#include "fix16.h"

/* ============================================================================
 * ALTITUDE HOLD
 *
 * Barometer-only altitude estimator and throttle controller:
 *
 *   baro altitude (cm, 22 Hz) -> alpha-beta estimator -> altitude / climb rate
 *
 *   pilot throttle deviation -> target altitude rate -> target altitude
 *   target altitude -> P -> climb-rate setpoint -> PI -> throttle
 *
 * Everything is integer / Q16.16.  Absolute barometric altitude can exceed the
 * Q16.16 range (~327 m), so altitude is kept as int64 Q16.16 centimetres and
 * exposed as int32 centimetres.
 *
 * The controller returns a throttle command around the throttle captured at
 * engage time: returning the stick to that throttle holds the current target,
 * more commands a climb, less a descent.
 * ========================================================================== */

typedef struct
{
    fix16_t pos_p;       /* (cm/s) of climb rate per cm of altitude error */
    fix16_t vel_p;       /* throttle per (cm/s) of climb-rate error        */
    fix16_t vel_i;       /* throttle per (cm/s)*s of climb-rate error      */
    fix16_t max_vs;      /* cm/s: maximum climb/descent rate               */
    fix16_t min_thr;     /* lowest throttle the controller may command     */
    fix16_t max_thr;     /* highest throttle the controller may command    */
} alt_hold_config_t;

typedef struct
{
    alt_hold_config_t cfg;

    /* Alpha-beta estimator state. */
    bool     have_altitude;
    int64_t  altitude_q16_cm;       /* estimated altitude, Q16.16 cm */
    fix16_t  vs_cm_s;               /* estimated vertical speed, cm/s */

    /* Controller state. */
    bool     engaged;
    int64_t  engage_q16_cm;         /* altitude at engage (target clamp) */
    int64_t  target_q16_cm;         /* commanded altitude, Q16.16 cm */
    fix16_t  base_throttle;         /* pilot throttle at engage */
    fix16_t  vs_target_cm_s;        /* last climb-rate setpoint */
    fix16_t  i_term;                /* integral throttle contribution */
    fix16_t  output_throttle;       /* last commanded throttle */
} alt_hold_t;

void alt_hold_init(alt_hold_t *ah, const alt_hold_config_t *cfg);
void alt_hold_set_config(alt_hold_t *ah, const alt_hold_config_t *cfg);

/* Feed a new barometer altitude sample.  dt_s is seconds since the last
 * sample (first sample only initialises the estimate). */
void alt_hold_estimator_reset(alt_hold_t *ah);
void alt_hold_estimator_update(alt_hold_t *ah, int32_t altitude_cm, fix16_t dt_s);

/* Engage at the estimated altitude and current pilot throttle.  Fails until
 * the estimator has seen a barometer sample. */
bool alt_hold_engage(alt_hold_t *ah, fix16_t pilot_throttle);
void alt_hold_disengage(alt_hold_t *ah);
bool alt_hold_is_engaged(const alt_hold_t *ah);
bool alt_hold_has_altitude(const alt_hold_t *ah);

/* Run one controller update with the pilot throttle and elapsed time.
 * Returns the throttle command (0 when not engaged). */
fix16_t alt_hold_update(alt_hold_t *ah, fix16_t pilot_throttle, fix16_t dt_s);

int32_t alt_hold_altitude_cm(const alt_hold_t *ah);
int32_t alt_hold_target_cm(const alt_hold_t *ah);
fix16_t alt_hold_vertical_speed_cm_s(const alt_hold_t *ah);
fix16_t alt_hold_vs_target_cm_s(const alt_hold_t *ah);
fix16_t alt_hold_output_throttle(const alt_hold_t *ah);

#endif
