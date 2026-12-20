/***********************************************************************************
 * FILE ID         : events.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Flight events ring buffer (see events.h)
 ***********************************************************************************/

#include "events.h"
#include "hal_timer.h"

static event_t  g_ring[EVENTS_RING_SIZE];
static uint16_t g_latest;           /* seq of the newest event, 0 = none */

void events_post(ev_severity_t severity, ev_code_t code, uint16_t aux, int32_t value)
{
    uint16_t seq = (uint16_t)(g_latest + 1U);
    if (seq == 0U)
        seq = 1U;                   /* 0 means "none" */

    event_t *e = &g_ring[seq % EVENTS_RING_SIZE];
    e->time_ms  = (uint32_t)hal_time_ms();
    e->seq      = seq;
    e->severity = (uint8_t)severity;
    e->code     = (uint8_t)code;
    e->aux      = aux;
    e->value    = value;
    g_latest = seq;
}

uint16_t events_latest(void)
{
    return g_latest;
}

bool events_get(uint16_t seq, event_t *e)
{
    if (seq == 0U || e == 0)
        return false;
    const event_t *r = &g_ring[seq % EVENTS_RING_SIZE];
    if (r->seq != seq)
        return false;               /* overwritten (or never written) */
    *e = *r;
    return true;
}
