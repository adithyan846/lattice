/***********************************************************************************
 * FILE ID         : battery_adc.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Bench test of the on-board ADC (ADS1015, I2C2) and the
 *                   battery module.  No motors, no ESCs, props off anyway.
 *
 * >>> NEVER MORE THAN 3.3 V ON AN ADC PIN.  Measure the divider output with a
 * >>> multimeter BEFORE it touches the board.  Steps: notes/agents/NOTE_battery.md
 *
 * Polls every 2 ms, as the flight loop would, and prints once a second:
 *   ADC0 voltage at the pin, pack voltage (56k / 10k), percent, state,
 *   ADC1 voltage at the pin, driver errors, longest ads1015_poll() in us.
 *
 *   make flash TEST=battery_adc      (the user runs this)
 ***********************************************************************************/

#include "test_console.h"
#include "ads1015.h"
#include "battery.h"

#define TICK_US         2000U
#define ANSWER_MS       2000U

static const char *state_name(battery_state_t s)
{
    switch (s)
    {
    case BATTERY_OK:       return "OK";
    case BATTERY_LOW:      return "LOW";
    case BATTERY_CRITICAL: return "CRITICAL";
    default:               return "UNKNOWN";
    }
}

int main(void)
{
    static ads1015_t adc;
    static battery_t batt;
    battery_config_t cfg;
    int32_t pin0 = -1, pin1 = -1;
    uint32_t poll_us_max = 0, last_print_ms = 0, now_ms = 0;
    bool judged = false;

    tc_init();
    tc_print("\r\n=== ADC / battery bench test ===\r\n");
    tc_print("Max 3.3 V on any ADC pin.\r\n");

    battery_default_config(&cfg);
    tc_result(battery_init(&batt, &cfg), "battery settings", "battery_default_config()");
    tc_result(ads1015_init(&adc, 0x03, hal_time_us()) == 0, "I2C2 clock set", "adc_bus.c");

    uint32_t next = hal_time_us();
    for (;;)
    {
        while ((int32_t)(hal_time_us() - next) < 0)
            ;
        next += TICK_US;
        now_ms += TICK_US / 1000U;

        uint32_t t0 = hal_time_us();
        ads1015_poll(&adc, t0);
        uint32_t took = hal_time_us() - t0;
        if (took > poll_us_max)
            poll_us_max = took;

        battery_input_t in = { 0 };
        in.volt_new = ads1015_take(&adc, 0, &in.volt_pin_mv);
        if (in.volt_new)
            pin0 = in.volt_pin_mv;
        (void)ads1015_take(&adc, 1, &pin1);
        battery_update(&batt, &in, now_ms);

        if (!judged && now_ms >= ANSWER_MS)
        {
            judged = true;
            tc_result(ads1015_online(&adc), "ADS1015 answers at 0x48",
                      "error code below: -6 no answer, -19 other chip, -116 bus stuck");
            tc_result(poll_us_max < 50U, "ads1015_poll() under 50 us", "see max below");
        }

        if ((uint32_t)(now_ms - last_print_ms) < 1000U)
            continue;
        last_print_ms = now_ms;

        battery_status_t st;
        battery_get(&batt, &st);
        tc_print("ADC0 ");        tc_i32(pin0);
        tc_print(" mV  pack ");   tc_i32(st.voltage_mv);
        tc_print(" mV  ");        tc_i32(st.percent);
        tc_print(" %  ");         tc_print(state_name(st.state));
        tc_print(st.pin_over_limit ? "  OVER 3.3 V: UNPLUG" : "");
        tc_print("  ADC1 ");      tc_i32(pin1);
        tc_print(" mV  errors "); tc_u32(adc.error_count);
        tc_print(" (last ");      tc_i32(adc.last_error);
        tc_print(")  poll max "); tc_u32(poll_us_max);
        tc_print(" us\r\n");
        next = hal_time_us();       /* printing took longer than a tick */
    }
}
