/***********************************************************************************
 * FILE ID         : mission.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : The waypoint mission: up to 16 checked items, in RAM
 *
 * ALL OR NOTHING.  A mission is built somewhere else (the MAVLink link collects
 * it item by item) and handed over whole to mission_replace().  Every item is
 * checked first; if one is bad, nothing changes and the old mission stays.  So
 * a reader never sees half of a new mission mixed with the old one.
 *
 * Only plain waypoints exist: fly there, wait hold_s, go on.  Takeoff, landing
 * and return-to-launch are commands, not items.
 *
 * Integers only.  Main loop only (not from an interrupt).  Lost at power-off.
 ***********************************************************************************/
#ifndef LATTICE_MISSION_H
#define LATTICE_MISSION_H

#include <stdint.h>
#include <stdbool.h>

#define MISSION_MAX_ITEMS           16U

/* Limits an item must keep (see mission_check_item). */
#define MISSION_ALT_MIN_CM          100         /* 1 m above home   */
#define MISSION_ALT_MAX_CM          12000       /* 120 m above home */
#define MISSION_HOLD_MAX_S          600U
#define MISSION_RADIUS_MIN_CM       50U
#define MISSION_RADIUS_MAX_CM       5000U
#define MISSION_RADIUS_DEFAULT_CM   200U        /* stored when 0 is asked for */

typedef struct
{
    int32_t  lat_e7;                /* 1e-7 degree */
    int32_t  lon_e7;
    int32_t  alt_cm;                /* above home, up = positive (not the FRD z axis) */
    uint16_t hold_s;                /* time to wait there */
    uint16_t accept_radius_cm;      /* closer than this = reached; never 0 when stored */
} mission_item_t;

typedef enum
{
    MISSION_OK = 0,
    MISSION_ERR_EMPTY,              /* no items: use mission_clear() */
    MISSION_ERR_COUNT,              /* more than MISSION_MAX_ITEMS   */
    MISSION_ERR_LAT,                /* out of range, or lat and lon both 0 */
    MISSION_ERR_LON,
    MISSION_ERR_ALT,
    MISSION_ERR_HOLD,
    MISSION_ERR_RADIUS,
} mission_status_t;

/* One item on its own.  accept_radius_cm = 0 is allowed (= default). */
mission_status_t mission_check_item(const mission_item_t *item);

/* Check all items, then store them and start again at item 0.  On any error the
 * old mission is unchanged and *bad (may be NULL) is the index of the bad item. */
mission_status_t mission_replace(const mission_item_t *items, uint16_t count, uint16_t *bad);

void mission_clear(void);

/* A complete, checked mission is stored. */
bool     mission_valid(void);
uint16_t mission_count(void);                               /* 0 = none */
bool     mission_get(uint16_t index, mission_item_t *item); /* false: no such item */

/* The item to fly to next, 0..count-1 (0 without a mission).  The navigation
 * moves it on; the ground station may set it while no mission is running. */
uint16_t mission_current(void);
bool     mission_set_current(uint16_t index);               /* false: no such item */

/* Goes up by one at every replace or clear: "is this still my mission?" */
uint32_t mission_revision(void);

#endif
