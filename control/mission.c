/***********************************************************************************
 * FILE ID         : mission.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : The waypoint mission (see mission.h)
 ***********************************************************************************/

#include "mission.h"

#include <stddef.h>

#define LAT_MAX_E7      900000000L
#define LON_MAX_E7      1800000000L

static struct
{
    mission_item_t item[MISSION_MAX_ITEMS];
    uint16_t       count;
    uint16_t       current;
    uint32_t       revision;
} g;

mission_status_t mission_check_item(const mission_item_t *item)
{
    if (item->lat_e7 > LAT_MAX_E7 || item->lat_e7 < -LAT_MAX_E7)
        return MISSION_ERR_LAT;
    if (item->lon_e7 > LON_MAX_E7 || item->lon_e7 < -LON_MAX_E7)
        return MISSION_ERR_LON;
    if (item->lat_e7 == 0 && item->lon_e7 == 0)
        return MISSION_ERR_LAT;             /* "not filled in", not a real place */
    if (item->alt_cm < MISSION_ALT_MIN_CM || item->alt_cm > MISSION_ALT_MAX_CM)
        return MISSION_ERR_ALT;
    if (item->hold_s > MISSION_HOLD_MAX_S)
        return MISSION_ERR_HOLD;
    if (item->accept_radius_cm != 0U &&
        (item->accept_radius_cm < MISSION_RADIUS_MIN_CM ||
         item->accept_radius_cm > MISSION_RADIUS_MAX_CM))
        return MISSION_ERR_RADIUS;
    return MISSION_OK;
}

mission_status_t mission_replace(const mission_item_t *items, uint16_t count, uint16_t *bad)
{
    if (bad != NULL)
        *bad = 0;
    if (items == NULL || count == 0U)
        return MISSION_ERR_EMPTY;
    if (count > MISSION_MAX_ITEMS)
        return MISSION_ERR_COUNT;

    for (uint16_t i = 0; i < count; i++)        /* check everything first ... */
    {
        mission_status_t s = mission_check_item(&items[i]);
        if (s != MISSION_OK)
        {
            if (bad != NULL)
                *bad = i;
            return s;
        }
    }

    for (uint16_t i = 0; i < count; i++)        /* ... then nothing can fail */
    {
        g.item[i] = items[i];
        if (g.item[i].accept_radius_cm == 0U)
            g.item[i].accept_radius_cm = MISSION_RADIUS_DEFAULT_CM;
    }
    g.count = count;
    g.current = 0;
    g.revision++;
    return MISSION_OK;
}

void mission_clear(void)
{
    g.count = 0;
    g.current = 0;
    g.revision++;
}

bool     mission_valid(void)    { return g.count > 0U; }
uint16_t mission_count(void)    { return g.count; }
uint16_t mission_current(void)  { return g.current; }
uint32_t mission_revision(void) { return g.revision; }

bool mission_get(uint16_t index, mission_item_t *item)
{
    if (item == NULL || index >= g.count)
        return false;
    *item = g.item[index];
    return true;
}

bool mission_set_current(uint16_t index)
{
    if (index >= g.count)
        return false;
    g.current = index;
    return true;
}
