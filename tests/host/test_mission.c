/***********************************************************************************
 * FILE ID         : test_mission.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of control/mission.c: limits, and above all that a
 *                   refused mission leaves the old one exactly as it was.
 ***********************************************************************************/
#include "test.h"
#include "mission.h"

static mission_item_t good(int i)
{
    mission_item_t m = { 85241234 + i * 1000, 769366123 - i * 1000, 1000 + i * 100,
                         (uint16_t)(5 + i), 150 };
    return m;
}

static bool same(const mission_item_t *a, const mission_item_t *b)
{
    return a->lat_e7 == b->lat_e7 && a->lon_e7 == b->lon_e7 && a->alt_cm == b->alt_cm &&
           a->hold_s == b->hold_s && a->accept_radius_cm == b->accept_radius_cm;
}

static void test_empty_at_start(void)
{
    mission_item_t m;
    CHECK(!mission_valid());
    CHECK_EQ(mission_count(), 0);
    CHECK_EQ(mission_current(), 0);
    CHECK(!mission_get(0, &m));
    CHECK(!mission_set_current(0));
}

static void test_store_full(void)
{
    mission_item_t in[MISSION_MAX_ITEMS + 1U], m;
    for (int i = 0; i <= (int)MISSION_MAX_ITEMS; i++)
        in[i] = good(i);
    uint32_t rev = mission_revision();
    CHECK_EQ(mission_replace(in, MISSION_MAX_ITEMS, NULL), MISSION_OK);
    CHECK(mission_valid());
    CHECK_EQ(mission_count(), MISSION_MAX_ITEMS);
    CHECK_EQ(mission_revision(), rev + 1U);
    for (uint16_t i = 0; i < MISSION_MAX_ITEMS; i++)
        CHECK(mission_get(i, &m) && same(&m, &in[i]));
    CHECK(!mission_get(MISSION_MAX_ITEMS, &m));
    CHECK(!mission_get(0, NULL));

    CHECK_EQ(mission_replace(in, MISSION_MAX_ITEMS + 1U, NULL), MISSION_ERR_COUNT);
    CHECK_EQ(mission_replace(in, 0, NULL), MISSION_ERR_EMPTY);
    CHECK_EQ(mission_replace(NULL, 3, NULL), MISSION_ERR_EMPTY);
    CHECK_EQ(mission_count(), MISSION_MAX_ITEMS);
    CHECK_EQ(mission_revision(), rev + 1U);
}

/* A bad item at every position: old mission, current item and revision stay. */
static void test_refused_keeps_the_old_one(void)
{
    mission_item_t old[3] = { good(0), good(1), good(2) }, m;
    CHECK_EQ(mission_replace(old, 3, NULL), MISSION_OK);
    CHECK(mission_set_current(2));
    uint32_t rev = mission_revision();

    for (uint16_t at = 0; at < 6U; at++)
    {
        mission_item_t in[6];
        for (int i = 0; i < 6; i++)
            in[i] = good(i + 20);
        in[at].alt_cm = -500;
        uint16_t bad = 99;
        CHECK_EQ(mission_replace(in, 6, &bad), MISSION_ERR_ALT);
        CHECK_EQ(bad, at);
        CHECK_EQ(mission_count(), 3);
        CHECK_EQ(mission_current(), 2);
        CHECK_EQ(mission_revision(), rev);
        for (uint16_t i = 0; i < 3U; i++)
            CHECK(mission_get(i, &m) && same(&m, &old[i]));
    }
}

static void check_field(mission_item_t m, mission_status_t want)
{
    CHECK_EQ(mission_check_item(&m), want);
}

static void test_limits(void)
{
    mission_item_t m;
    m = good(0); m.lat_e7 = 900000000;       check_field(m, MISSION_OK);
    m = good(0); m.lat_e7 = 900000001;       check_field(m, MISSION_ERR_LAT);
    m = good(0); m.lat_e7 = INT32_MIN;       check_field(m, MISSION_ERR_LAT);
    m = good(0); m.lon_e7 = -1800000000;     check_field(m, MISSION_OK);
    m = good(0); m.lon_e7 = -1800000001;     check_field(m, MISSION_ERR_LON);
    m = good(0); m.lon_e7 = INT32_MAX;       check_field(m, MISSION_ERR_LON);
    m = good(0); m.lat_e7 = m.lon_e7 = 0;    check_field(m, MISSION_ERR_LAT);
    m = good(0); m.lat_e7 = 0;               check_field(m, MISSION_OK);     /* the equator */
    m = good(0); m.alt_cm = 99;              check_field(m, MISSION_ERR_ALT);
    m = good(0); m.alt_cm = 100;             check_field(m, MISSION_OK);
    m = good(0); m.alt_cm = 12000;           check_field(m, MISSION_OK);
    m = good(0); m.alt_cm = 12001;           check_field(m, MISSION_ERR_ALT);
    m = good(0); m.hold_s = 600;             check_field(m, MISSION_OK);
    m = good(0); m.hold_s = 601;             check_field(m, MISSION_ERR_HOLD);
    m = good(0); m.accept_radius_cm = 49;    check_field(m, MISSION_ERR_RADIUS);
    m = good(0); m.accept_radius_cm = 5001;  check_field(m, MISSION_ERR_RADIUS);

    m = good(0); m.accept_radius_cm = 0;    /* 0 = default, never stored as 0 */
    CHECK_EQ(mission_replace(&m, 1, NULL), MISSION_OK);
    CHECK(mission_get(0, &m));
    CHECK_EQ(m.accept_radius_cm, MISSION_RADIUS_DEFAULT_CM);
}

static void test_current_and_clear(void)
{
    mission_item_t in[2] = { good(0), good(1) };
    CHECK_EQ(mission_replace(in, 2, NULL), MISSION_OK);
    CHECK(mission_set_current(1));
    CHECK(!mission_set_current(2));
    CHECK_EQ(mission_current(), 1);
    CHECK_EQ(mission_replace(in, 2, NULL), MISSION_OK);
    CHECK_EQ(mission_current(), 0);
    mission_clear();
    CHECK(!mission_valid());
    CHECK_EQ(mission_count(), 0);
}

int main(void)
{
    RUN(test_empty_at_start);
    RUN(test_store_full);
    RUN(test_refused_keeps_the_old_one);
    RUN(test_limits);
    RUN(test_current_and_clear);
    TEST_MAIN_END();
}
