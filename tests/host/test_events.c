/***********************************************************************************
 * FILE ID         : test_events.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of app/src/events.c (flight events ring buffer)
 ***********************************************************************************/
#include "test.h"
#include "fake_hal.h"
#include "events.h"

static void test_empty(void)
{
    event_t e;
    CHECK_EQ(events_latest(), 0);
    CHECK(!events_get(0, &e));
    CHECK(!events_get(1, &e));
    CHECK(!events_get(1, NULL));
}

static void test_post_and_get(void)
{
    fake_time_set_us(1234567);                     /* 1234 ms */
    events_post(EV_WARNING, EV_BARO_FAIL, 7, -3);
    CHECK_EQ(events_latest(), 1);
    event_t e;
    CHECK(events_get(1, &e));
    CHECK_EQ(e.seq, 1);
    CHECK_EQ(e.time_ms, 1234);
    CHECK_EQ(e.severity, EV_WARNING);
    CHECK_EQ(e.code, EV_BARO_FAIL);
    CHECK_EQ(e.aux, 7);
    CHECK_EQ(e.value, -3);
    CHECK(!events_get(2, &e));                     /* not written yet */
}

static void test_ring_overwrites_oldest(void)
{
    /* seq 1 already posted; post until the ring wrapped once */
    for (uint32_t i = 0; i < EVENTS_RING_SIZE + 5U; i++)
        events_post(EV_INFO, EV_STATE, (uint16_t)i, (int32_t)i);
    uint16_t latest = events_latest();
    CHECK_EQ(latest, 1 + EVENTS_RING_SIZE + 5);
    event_t e;
    CHECK(events_get(latest, &e));
    CHECK_EQ(e.aux, EVENTS_RING_SIZE + 4);
    /* the newest EVENTS_RING_SIZE events are readable, older ones are gone */
    CHECK(events_get((uint16_t)(latest - EVENTS_RING_SIZE + 1U), &e));
    CHECK(!events_get((uint16_t)(latest - EVENTS_RING_SIZE), &e));
    CHECK(!events_get(1, &e));
}

int main(void)
{
    RUN(test_empty);
    RUN(test_post_and_get);
    RUN(test_ring_overwrites_oldest);
    TEST_MAIN_END();
}
