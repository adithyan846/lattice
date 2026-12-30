#include "rc_input.h"
#include "rc_config.h"
#include "board.h"

#if RC_PPM
#include "ppm.h"
#define RX_CHANNELS     PPM_CHANNELS
#else
#include "ibus.h"
#define RX_CHANNELS     IBUS_MAX_CHANNELS
#endif

/* ============================================================================
 * ORDER AND DIRECTION
 * ========================================================================== */

static const struct
{
    uint8_t rx;         /* index in the receiver's order, 0 = CH1 */
    uint8_t reversed;
} g_map[RC_CHANNELS] =
{
    [RC_CH_ROLL]     = { RC_MAP_ROLL - 1,     RC_REV_ROLL },
    [RC_CH_PITCH]    = { RC_MAP_PITCH - 1,    RC_REV_PITCH },
    [RC_CH_THROTTLE] = { RC_MAP_THROTTLE - 1, RC_REV_THROTTLE },
    [RC_CH_YAW]      = { RC_MAP_YAW - 1,      RC_REV_YAW },
    [RC_CH_ARM]      = { RC_MAP_ARM - 1,      RC_REV_ARM },
    [RC_CH_MODE]     = { RC_MAP_MODE - 1,     RC_REV_MODE },
    [RC_CH_MISSION]  = { RC_MAP_MISSION - 1,  RC_REV_MISSION },
    [RC_CH_RTL]      = { RC_MAP_RTL - 1,      RC_REV_RTL },
};

/* Every function on its own, existing channel: else the build stops here. */
#define IN_RANGE(ch)    ((ch) >= 1 && (ch) <= (int)RX_CHANNELS)
#define BIT(ch)         (1UL << (ch))
_Static_assert(IN_RANGE(RC_MAP_ROLL) && IN_RANGE(RC_MAP_PITCH) &&
               IN_RANGE(RC_MAP_THROTTLE) && IN_RANGE(RC_MAP_YAW) &&
               IN_RANGE(RC_MAP_ARM) && IN_RANGE(RC_MAP_MODE) &&
               IN_RANGE(RC_MAP_MISSION) && IN_RANGE(RC_MAP_RTL),
               "rc_config.h: this receiver has no such channel");
_Static_assert((BIT(RC_MAP_ROLL) ^ BIT(RC_MAP_PITCH) ^ BIT(RC_MAP_THROTTLE) ^
                BIT(RC_MAP_YAW) ^ BIT(RC_MAP_ARM) ^ BIT(RC_MAP_MODE) ^
                BIT(RC_MAP_MISSION) ^ BIT(RC_MAP_RTL)) ==
               (BIT(RC_MAP_ROLL) | BIT(RC_MAP_PITCH) | BIT(RC_MAP_THROTTLE) |
                BIT(RC_MAP_YAW) | BIT(RC_MAP_ARM) | BIT(RC_MAP_MODE) |
                BIT(RC_MAP_MISSION) | BIT(RC_MAP_RTL)),
               "rc_config.h: two functions on one channel");

/* Limits for a value that is turned round: a real pulse is inside them. */
#define REV_MIN_US      800U
#define REV_MAX_US      2200U

static uint16_t turn_round(uint16_t us)
{
    if (us == 0U)
        return 0U;                  /* never received: must not become 3000 */
    if (us < REV_MIN_US)
        us = REV_MIN_US;
    if (us > REV_MAX_US)
        us = REV_MAX_US;
    return (uint16_t)(RC_US_MIN + RC_US_MAX - us);
}

static uint16_t rx_channel(uint8_t index)
{
#if RC_PPM
    return ppm_read_channel(index);
#else
    return ibus_read_channel(index);
#endif
}

uint16_t rc_input_channel(uint8_t channel)
{
    if (channel >= RC_CHANNELS)
        return 0U;
    uint16_t us = rx_channel(g_map[channel].rx);
    return g_map[channel].reversed ? turn_round(us) : us;
}

/* ============================================================================
 * THE CHOSEN RECEIVER
 * ========================================================================== */

#if RC_PPM

int      rc_input_init(void)                    { return ppm_init(BOARD_PPM_PIN); }
int      rc_input_update(void)                  { return ppm_update(); }
bool     rc_input_link_ok(uint32_t now_ms)      { return ppm_link_ok(now_ms); }
bool     rc_input_no_signal(uint32_t now_ms)    { return ppm_pulses_alive(now_ms); }
uint32_t rc_input_last_frame_ms(void)           { return ppm_last_frame_ms(); }
uint32_t rc_input_frame_count(void)             { return ppm_frame_count(); }
uint32_t rc_input_no_signal_count(void)         { return 0U; }
uint32_t rc_input_bad_count(void)               { return ppm_bad_count(); }
const char *rc_input_name(void)                 { return "PPM on " BOARD_PPM_PIN_NAME; }
const char *rc_input_wiring_hint(void)
{
    return "  PPM output selected, signal wire on " BOARD_PPM_PIN_NAME ", common GND.\r\n"
           "  Pulses but no link: see `make flash TEST=ppm_rx`.\r\n";
}

#else

int      rc_input_init(void)                    { return ibus_init(BOARD_RC_UART); }
int      rc_input_update(void)                  { return ibus_update(); }
bool     rc_input_link_ok(uint32_t now_ms)      { return ibus_link_ok(now_ms); }
bool     rc_input_no_signal(uint32_t now_ms)    { (void)now_ms; return ibus_no_signal(); }
uint32_t rc_input_last_frame_ms(void)           { return ibus_last_frame_ms(); }
uint32_t rc_input_frame_count(void)             { return ibus_frame_count(); }
uint32_t rc_input_no_signal_count(void)         { return ibus_failsafe_frame_count(); }
uint32_t rc_input_bad_count(void)               { return ibus_bad_checksum_count(); }
const char *rc_input_name(void)                 { return "FlySky iBUS on UART1"; }
const char *rc_input_wiring_hint(void)
{
    return "  i-BUS output selected, signal wire on UART1 RX, common GND.\r\n";
}

#endif
