/***********************************************************************************
 * FILE ID         : ibus_rc.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : FlySky iBUS receiver test: channels, frame/checksum counters and failsafe detection
 *
 * Tests devices/ibus/ibus.c on the board, on its own (receiver on UART1 RX):
 *   - prints CH1..CH6 every 100 ms, plus frames, bad checksums and the link
 *     state (LIVE / NO LINK / FAILSAFE)
 *   - guided checks (type the key shown in the console when asked):
 *       1. transmitter ON, sticks centred, throttle down -> frames arrive,
 *          sticks near 1500, throttle near 1000, AUX1 off
 *       2. switch the transmitter OFF -> within 1 s the link must read
 *          FAILSAFE or NO LINK, and throttle / AUX1 must never read high
 *          (the FS-iA6B sends failsafe frames with flag bits; see ibus.c)
 *       3. switch it back ON -> LIVE again
 *
 * Started from the Arduino IBusBM reference sketch (ibus_init / ibus_update /
 * ibus_read_channel replace IBus.begin / loop / readChannel).
 * Run:  make flash TEST=ibus_rc   then   make monitor.   No motors.
 ***********************************************************************************/
#include "test_console.h"
#include "ibus.h"

static const char *link_state(uint32_t now)
{
    if (ibus_in_failsafe()) return "FAILSAFE";
    return ibus_link_ok(now) ? "LIVE" : "NO LINK";
}

static void print_line(uint32_t now)
{
    static const char *const ch[6] = { "Roll", "Pitch", "Thr", "Yaw", "AUX1", "AUX2" };
    for (int i = 0; i < 6; i++)
    {
        tc_print(ch[i]); tc_print(" ");
        tc_u32(ibus_read_channel((uint8_t)i));
        tc_print("  ");
    }
    tc_print("| frames "); tc_u32(ibus_frame_count());
    tc_print(" bad "); tc_u32(ibus_bad_checksum_count());
    tc_print(" fs "); tc_u32(ibus_failsafe_frame_count());
    tc_print(" | "); tc_print(link_state(now));
    tc_print("\r\n");
}

/* Pump the parser for ms; returns true if cond held at the end.  Tracks the
 * highest throttle / AUX1 seen while not LIVE. */
static uint16_t g_max_thr_nolink, g_max_aux_nolink;

static void run_for(uint32_t ms)
{
    uint32_t t0 = (uint32_t)hal_time_ms(), last = 0;
    while ((uint32_t)hal_time_ms() - t0 < ms)
    {
        ibus_update();
        uint32_t now = (uint32_t)hal_time_ms();
        if (!ibus_link_ok(now))
        {
            uint16_t thr = ibus_read_channel(IBUS_CH_THROTTLE), aux = ibus_read_channel(IBUS_CH_AUX1);
            if (ibus_in_failsafe())        /* the value the firmware would act on */
            {
                if (thr > g_max_thr_nolink) g_max_thr_nolink = thr;
                if (aux > g_max_aux_nolink) g_max_aux_nolink = aux;
            }
        }
        if (now - last >= 100U) { last = now; print_line(now); }
    }
}

int main(void)
{
    tc_init();
    hal_timer_delay_ms(300);
    tc_print("\r\n==== Lattice hardware test: FlySky iBUS receiver (UART1) ====\r\n");

    int ret = ibus_init(HAL_UART_1);
    tc_result(ret == IBUS_OK, "ibus_init(UART1)", "UART HAL error");

    tc_print("\r\n  STEP 1: transmitter ON, sticks centred, throttle DOWN, AUX1 off. Type 1 when ready.\r\n");
    tc_wait_key('1', 0);
    uint32_t f0 = ibus_frame_count();
    run_for(2000);
    uint32_t now = (uint32_t)hal_time_ms();
    tc_result(ibus_frame_count() - f0 >= 100U, "frames arrive (~140 per second)", "no frames: receiver powered? signal wire on UART1 RX? i-BUS output selected?");
    tc_result(ibus_link_ok(now), "link LIVE", "bound? (receiver LED solid)");
    uint16_t r = ibus_read_channel(IBUS_CH_ROLL), p = ibus_read_channel(IBUS_CH_PITCH);
    uint16_t t = ibus_read_channel(IBUS_CH_THROTTLE), a = ibus_read_channel(IBUS_CH_AUX1);
    tc_result(r > 1400 && r < 1600 && p > 1400 && p < 1600, "roll/pitch near centre (1400..1600)", "trim the transmitter");
    tc_result(t < 1100, "throttle down (< 1100)", "throttle stick down / reversed channel?");
    tc_result(a < 1300, "AUX1 (arm switch) off", "arm switch on?");

    tc_print("\r\n  STEP 2: switch the transmitter OFF now. Type 2 once it is off.\r\n");
    tc_wait_key('2', 0);
    g_max_thr_nolink = g_max_aux_nolink = 0;
    run_for(1500);
    now = (uint32_t)hal_time_ms();
    tc_result(!ibus_link_ok(now), "link lost detected (FAILSAFE or NO LINK)", "the firmware would think the pilot is still there!");
    tc_result(g_max_thr_nolink < 1100 && g_max_aux_nolink < 1300,
              "failsafe frames never read as throttle up / armed", "flag bits not masked: see ibus.c");

    tc_print("\r\n  STEP 3: switch the transmitter back ON. Type 3 once it is on.\r\n");
    tc_wait_key('3', 0);
    run_for(2000);
    now = (uint32_t)hal_time_ms();
    tc_result(ibus_link_ok(now) && !ibus_in_failsafe(), "link LIVE again", "rebind?");

    tc_summary("ibus_rc");
    tc_print("  (channels keep printing; flash the firmware again with: make flash)\r\n");
    for (;;)
        run_for(1000);
    return 0;
}
