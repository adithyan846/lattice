/***********************************************************************************
 * FILE ID         : params.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Tunable parameters for the PID tuner (RAM only)
 *
 * Every value is a SCALED DECIMAL INTEGER: the real value times 10^decimals.
 * RATE_ROLL_P with decimals = 7 and value 12000 means 0.0012.  No floating
 * point anywhere (soft-float is unreliable on THEJAS32); the tuner app does
 * the division for display.
 *
 * Values live in RAM.  After a power cycle the board starts from the defaults
 * compiled into app/src/orchestrator.c; the app re-sends its profile.
 *
 * Safety rules (params_set):
 *   - the value is clamped to [min, max]
 *   - parameters without PARAM_F_ARMED_OK change only while disarmed
 *   - while armed a value may be lowered freely (e.g. Kd to 0 on oscillation)
 *     but raised by at most 2x per change, and not raised from 0
 *   - params_reset_defaults() only while disarmed
 ***********************************************************************************/
#ifndef LATTICE_PARAMS_H
#define LATTICE_PARAMS_H

#include <stdint.h>
#include <stdbool.h>

#define PARAM_NAME_LEN      16U         /* max characters, no terminator needed */

#define PARAM_F_ARMED_OK    0x01U       /* may change while armed */
#define PARAM_F_KEEP        0x02U       /* params_reset_defaults() leaves it alone: going
                                           back to the default PID gains must not change
                                           what the sticks do */

typedef struct
{
    uint16_t id;
    uint16_t count;                     /* number of parameters */
    int32_t  value;
    int32_t  min;
    int32_t  max;
    int32_t  def;                       /* compiled-in default */
    uint8_t  decimals;
    uint8_t  flags;
    const char *name;
} param_info_t;

typedef enum
{
    PARAM_OK = 0,
    PARAM_ERR_ID = 1,                   /* no such parameter      */
    PARAM_ERR_ARMED = 2,                /* disarm first           */
    PARAM_ERR_STEP = 3,                 /* armed: raise too large */
} param_status_t;

/* Call once after orchestrator_init(): records the defaults. */
void params_init(void);

uint16_t params_count(void);

/* Current value and description.  false for an unknown id. */
bool params_get(uint16_t id, param_info_t *info);

/* Set and apply at once.  *applied receives the value in use afterwards
 * (after clamping), also when the change was refused. */
param_status_t params_set(uint16_t id, int32_t value, int32_t *applied);

param_status_t params_reset_defaults(void);

/* Id of a parameter by name, or -1. */
int32_t params_find(const char *name);

#endif
