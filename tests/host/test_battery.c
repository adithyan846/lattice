/* Host tests for control/battery.c: 4S pack, voltages given as ADC pin mV. */
#include "test.h"
#include "battery.h"

#define SAMPLE_MS   100U

static battery_t b;
static uint32_t now_ms;
static battery_status_t st;

/* pack mV -> pin mV through the real 56k / 10k resistors */
static int32_t pin(int32_t pack_mv)
{
    return (int32_t)((int64_t)pack_mv * 10 / 66);
}

static void feed(int32_t pack_mv, uint32_t ms, bool armed)
{
    for (uint32_t t = 0; t < ms; t += SAMPLE_MS)
    {
        now_ms += SAMPLE_MS;
        battery_input_t in = { .volt_new = true, .volt_pin_mv = pin(pack_mv), .armed = armed };
        battery_update(&b, &in, now_ms);
    }
    battery_get(&b, &st);
}

static void feed_amps(int32_t pack_mv, int32_t curr_pin_mv, uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += SAMPLE_MS)
    {
        now_ms += SAMPLE_MS;
        battery_input_t in = { .volt_new = true, .volt_pin_mv = pin(pack_mv),
                               .curr_new = true, .curr_pin_mv = curr_pin_mv, .armed = true };
        battery_update(&b, &in, now_ms);
    }
    battery_get(&b, &st);
}

static void silence(uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += 2)
    {
        now_ms += 2;
        battery_input_t in = { .armed = true };
        battery_update(&b, &in, now_ms);
    }
    battery_get(&b, &st);
}

static void fresh(void)
{
    battery_config_t c;
    battery_default_config(&c);
    CHECK(battery_init(&b, &c));
}

static void fresh_with_current(void)    /* 50 A/V, 100 mV at 0 A */
{
    battery_config_t c;
    battery_default_config(&c);
    c.has_current = true;
    c.amps_per_volt = F16(50.0);
    c.current_zero_mv = 100;
    CHECK(battery_init(&b, &c));
}

static void test_divider_is_safe_at_full_charge(void)
{
    battery_config_t c;
    battery_default_config(&c);
    /* 16.8 V must stay under 3.3 V at the pin, with both resistors 5% off the
     * wrong way: ratio 1 + 56*0.95 / (10*1.05) = 6.067 */
    CHECK_EQ(c.divider_ratio, F16(6.6));
    CHECK(16800 * 10 / 66 < 3300);
    CHECK(16800 * 1000 / 6067 < 3300);
}

static void test_voltage_and_ratio_setting(void)
{
    fresh();
    feed(16800, 3000, false);
    CHECK_EQ(st.state, BATTERY_OK);
    CHECK(st.voltage_valid);
    CHECK(st.voltage_mv > 16780 && st.voltage_mv < 16820);
    CHECK(st.cell_mv > 4194 && st.cell_mv < 4206);
    CHECK(st.percent >= 98);
    CHECK(!st.current_valid);
    CHECK_EQ(st.current_ma, -1);
    CHECK_EQ(st.used_mah, -1);

    /* another divider: same pin voltage, other pack voltage */
    battery_config_t c;
    battery_default_config(&c);
    c.divider_ratio = F16(5.7);
    CHECK(battery_set_config(&b, &c));
    for (int i = 0; i < 50; i++)
    {
        now_ms += SAMPLE_MS;
        battery_input_t in = { .volt_new = true, .volt_pin_mv = 2600 };
        battery_update(&b, &in, now_ms);
    }
    battery_get(&b, &st);
    CHECK(st.voltage_mv > 14810 && st.voltage_mv < 14830);
}

static void test_bad_config_refused(void)
{
    battery_config_t c;
    fresh();
#define REFUSED(change) do { battery_default_config(&c); change;                  \
        CHECK(!battery_set_config(&b, &c)); CHECK_EQ(b.cfg.divider_ratio, F16(6.6)); } while (0)
    REFUSED(c.divider_ratio = 0);
    REFUSED(c.divider_ratio = -F16(6.6));
    REFUSED(c.divider_ratio = F16(31.0));
    REFUSED(c.cells = 0);
    REFUSED(c.capacity_mah = 0);
    REFUSED(c.crit_cell_mv = 3600);         /* above LOW */
    REFUSED(c.timeout_ms = 0);
    REFUSED(c.has_current = true);          /* no scale given */
#undef REFUSED
}

static void test_percent_falls_with_voltage(void)
{
    int32_t last = 101;
    for (int32_t mv = 16800; mv >= 12800; mv -= 100)
    {
        fresh();
        feed(mv, 1000, false);
        CHECK(st.voltage_valid);
        CHECK(st.percent >= 0 && st.percent <= 100 && st.percent <= last);
        last = st.percent;
    }
    CHECK_EQ(last, 0);
    fresh();
    feed(15360, 1000, false);               /* 3.84 V per cell */
    CHECK(st.percent >= 48 && st.percent <= 51);
}

static void test_short_dips_ignored(void)
{
    fresh();
    feed(15600, 5000, true);
    int32_t before = st.percent;
    for (int i = 0; i < 20; i++)            /* 1.5 s punches to 12.4 V */
    {
        feed(12400, 1500, true);
        CHECK_EQ(st.state, BATTERY_OK);
        feed(15600, 5000, true);
        CHECK_EQ(st.state, BATTERY_OK);
    }
    CHECK(before - st.percent <= 15);       /* and percent does not collapse */
}

static void test_percent_follows_a_lasting_drop(void)
{
    fresh();
    feed(15600, 5000, true);                /* 3.90 V per cell */
    feed(14800, 40000, true);               /* 3.70 V: about 12% */
    CHECK(st.percent >= 10 && st.percent <= 14);
}

static void test_low_then_critical(void)
{
    fresh();
    feed(15600, 3000, true);
    feed(13800, 4000, true);
    CHECK_EQ(st.state, BATTERY_OK);         /* not yet */
    feed(13800, 5000, true);
    CHECK_EQ(st.state, BATTERY_LOW);
    feed(13900, 60000, true);
    CHECK_EQ(st.state, BATTERY_LOW);        /* above 13.2 V: never critical */
    feed(12800, 2000, true);
    CHECK_EQ(st.state, BATTERY_LOW);
    feed(12800, 4000, true);
    CHECK_EQ(st.state, BATTERY_CRITICAL);
}

static void test_thresholds_are_14V0_and_13V2(void)
{
    fresh();
    feed(14050, 60000, true);
    CHECK_EQ(st.state, BATTERY_OK);
    feed(13950, 60000, true);
    CHECK_EQ(st.state, BATTERY_LOW);
    feed(13250, 60000, true);
    CHECK_EQ(st.state, BATTERY_LOW);
    feed(13150, 60000, true);
    CHECK_EQ(st.state, BATTERY_CRITICAL);
}

static void test_state_never_recovers_by_itself(void)
{
    fresh();
    feed(12800, 10000, true);
    CHECK_EQ(st.state, BATTERY_CRITICAL);
    feed(15000, 60000, true);               /* throttle off */
    CHECK_EQ(st.state, BATTERY_CRITICAL);
    feed(15000, 60000, false);              /* landed, disarmed */
    CHECK_EQ(st.state, BATTERY_CRITICAL);
    battery_reset(&b);
    feed(15600, 2000, false);
    CHECK_EQ(st.state, BATTERY_OK);
}

static void test_new_pack_only_while_disarmed(void)
{
    fresh();
    feed(12800, 10000, true);
    feed(0, 10000, true);                   /* armed: a broken wire */
    CHECK_EQ(st.state, BATTERY_CRITICAL);
    CHECK(!st.voltage_valid);
    feed(16600, 5000, true);
    CHECK_EQ(st.state, BATTERY_CRITICAL);

    feed(0, 1000, false);                   /* a touch is not a swap */
    feed(16600, 5000, false);
    CHECK_EQ(st.state, BATTERY_CRITICAL);

    feed(0, 5000, false);                   /* USB power, pack unplugged */
    CHECK_EQ(st.state, BATTERY_UNKNOWN);
    feed(16600, 3000, false);
    CHECK_EQ(st.state, BATTERY_OK);
}

static void test_missing_sensor(void)
{
    fresh();
    battery_get(&b, &st);
    CHECK_EQ(st.state, BATTERY_UNKNOWN);
    silence(20000);
    CHECK_EQ(st.state, BATTERY_UNKNOWN);
    CHECK(!st.voltage_valid);
    CHECK_EQ(st.percent, -1);
}

static void test_sensor_lost_in_flight(void)
{
    fresh();
    feed(15600, 3000, true);
    silence(900);
    CHECK_EQ(st.state, BATTERY_OK);         /* a short gap is fine */
    silence(200);
    CHECK_EQ(st.state, BATTERY_UNKNOWN);    /* never a stale OK */
    CHECK(!st.voltage_valid);
    feed(15600, 2000, true);
    CHECK_EQ(st.state, BATTERY_OK);         /* and back */

    feed(13800, 10000, true);
    silence(5000);
    CHECK_EQ(st.state, BATTERY_LOW);        /* a warning is kept */
    CHECK(!st.voltage_valid);
}

static void test_gap_does_not_count_as_low_time(void)
{
    fresh();
    feed(15600, 3000, true);
    feed(13000, 2000, true);                /* below both limits, too short */
    CHECK_EQ(st.state, BATTERY_OK);
    silence(30000);
    feed(13000, 1000, true);
    CHECK_EQ(st.state, BATTERY_OK);         /* 1 s seen, not 33 s */
}

static void test_unusable_voltages(void)
{
    fresh();
    feed(5000, 10000, true);                /* USB back-feed: not a pack */
    CHECK_EQ(st.state, BATTERY_UNKNOWN);
    CHECK(!st.pin_over_limit);
    feed(19000, 10000, true);               /* more than a 4S can have */
    CHECK_EQ(st.state, BATTERY_UNKNOWN);
    CHECK(!st.pin_over_limit);
    feed(23000, 200, true);                 /* 3.48 V at the pin */
    CHECK(st.pin_over_limit);
    feed(15600, 5000, true);
    CHECK(st.pin_over_limit);               /* stays, may be damage */
}

static void test_noise_does_not_trigger(void)
{
    fresh();
    uint32_t r = 1;
    for (int i = 0; i < 6000; i++)          /* 10 min, 14.4 V +- 0.8 V */
    {
        r = r * 1103515245U + 12345U;
        feed(14400 + (int32_t)((r >> 16) % 1600U) - 800, SAMPLE_MS, true);
    }
    CHECK_EQ(st.state, BATTERY_OK);
}

static void test_current_and_used_charge(void)
{
    fresh_with_current();
    feed_amps(16600, 100, 2000);            /* 0 A */
    CHECK(st.current_valid);
    CHECK_EQ(st.current_ma, 0);
    CHECK_EQ(st.used_mah, 0);
    int32_t start = st.percent;

    feed_amps(15600, 500, 252000);          /* 400 mV = 20 A for 252 s = 1400 mAh */
    CHECK_EQ(st.current_ma, 20000);
    CHECK(st.used_mah >= 1398 && st.used_mah <= 1401);
    CHECK_EQ(st.percent, start - 33);       /* 1400 of 4200 */
    CHECK_EQ(st.state, BATTERY_OK);
}

static void test_used_charge_warns_but_not_critical(void)
{
    fresh_with_current();
    feed_amps(16600, 100, 2000);
    feed_amps(15600, 500, 900000);          /* 5000 mAh, voltage still good */
    CHECK_EQ(st.percent, 0);
    CHECK_EQ(st.state, BATTERY_LOW);
}

static void test_current_sensor_lost(void)
{
    fresh_with_current();
    feed_amps(16600, 100, 2000);
    feed_amps(15360, 500, 60000);
    feed(15360, 60000, true);               /* voltage only */
    CHECK(!st.current_valid);
    CHECK_EQ(st.current_ma, -1);
    CHECK(st.percent >= 48 && st.percent <= 51);    /* back to the voltage curve */
    feed_amps(15360, 500, 5000);
    CHECK(st.current_valid);
    CHECK(st.percent >= 48 && st.percent <= 51);    /* count has a hole: not used */
}

static void test_current_sensor_late(void)
{
    fresh_with_current();
    feed(16600, 2000, true);
    feed(15360, 60000, true);
    feed_amps(15360, 500, 5000);
    CHECK(st.current_valid);
    CHECK(st.percent >= 48 && st.percent <= 51);
}

static void test_clock_wrap(void)
{
    fresh();
    now_ms = UINT32_MAX - 4000U;
    feed(15600, 3000, true);
    feed(13800, 4000, true);                /* wraps in here */
    CHECK_EQ(st.state, BATTERY_OK);
    CHECK(st.voltage_valid);
    feed(13800, 5000, true);
    CHECK_EQ(st.state, BATTERY_LOW);
}

static void test_garbage_never_crashes(void)
{
    fresh_with_current();
    uint32_t r = 7;
    for (int i = 0; i < 200000; i++)
    {
        r = r * 1103515245U + 12345U;
        now_ms += (r >> 8) % 1500U;
        battery_input_t in = { .volt_new = r & 0x10000U, .curr_new = r & 0x20000U,
                               .armed = r & 0x40000U,
                               .volt_pin_mv = (int32_t)(r % 8192U) - 4096,
                               .curr_pin_mv = (int32_t)((r >> 5) % 8192U) - 4096 };
        if (i % 5000 == 0) { in.volt_pin_mv = INT32_MAX; in.curr_pin_mv = INT32_MIN; }
        battery_update(&b, &in, now_ms);
        battery_get(&b, &st);
        CHECK(st.percent >= -1 && st.percent <= 100);
    }
}

int main(void)
{
    RUN(test_divider_is_safe_at_full_charge);
    RUN(test_voltage_and_ratio_setting);
    RUN(test_bad_config_refused);
    RUN(test_percent_falls_with_voltage);
    RUN(test_short_dips_ignored);
    RUN(test_percent_follows_a_lasting_drop);
    RUN(test_low_then_critical);
    RUN(test_thresholds_are_14V0_and_13V2);
    RUN(test_state_never_recovers_by_itself);
    RUN(test_new_pack_only_while_disarmed);
    RUN(test_missing_sensor);
    RUN(test_sensor_lost_in_flight);
    RUN(test_gap_does_not_count_as_low_time);
    RUN(test_unusable_voltages);
    RUN(test_noise_does_not_trigger);
    RUN(test_current_and_used_charge);
    RUN(test_used_charge_warns_but_not_critical);
    RUN(test_current_sensor_lost);
    RUN(test_current_sensor_late);
    RUN(test_clock_wrap);
    RUN(test_garbage_never_crashes);
    TEST_MAIN_END();
}
