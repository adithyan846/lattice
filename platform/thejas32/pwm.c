/*
 * THEJAS32 PWM HAL — thin layer over the VEGA BSP PWMC driver.
 *
 * This is the only file in the project allowed to include pwmc.h/config.h.
 * The API is deliberately time-based (microseconds) instead of duty-percent:
 * the ESC bench proved that duty-percent resolution (1 % of 20 ms = 200 us)
 * cannot distinguish a disarmed 1000 us pulse from an idle 1060 us pulse.
 *
 * The sequence below is taken 1:1 from the one working motor test,
 * tests/motors_sensors.c (esc_write):
 *
 *     PWMC_Disable()
 *     per channel: PWMC_Set_OnOffTime -> PWMC_init -> PWMC_Set_Period
 *     PWMC_Enable()
 *
 * The order matters: the PWMC does not pick up an On_Off/Control change on a
 * running channel, so every update has to be a full disable/reload/enable.
 */
#include "hal_pwm.h"
#include "hal_errno.h"

#include "pwmc.h"
#include "config.h"

#define PWM_CLK_HZ       ((uint32_t)SYSTEM_FREQUENCY)   /* 100 MHz */
#define PWM_TICKS_PER_US (PWM_CLK_HZ / 1000000U)        /* 100 ticks/us */
#define PWM_MAX_US       (0xFFFFFFFFUL / PWM_TICKS_PER_US)

typedef struct {
    bool     initialized;
    uint32_t period_us;
    uint32_t pulse_us;
    bool     idle_high;
} pwm_state_t;

static pwm_state_t g_pwm[HAL_PWM_CHANNEL_COUNT];

/* 0 = continuous, else frames per write in one-shot mode (hang guard). */
static uint32_t g_auto_stop_frames = 0;

static bool pwm_ch_valid(hal_pwm_ch_t ch)
{
    return (unsigned)ch < HAL_PWM_CHANNEL_COUNT;
}

static UI us_to_ticks(uint32_t us)
{
    return (UI)(us * PWM_TICKS_PER_US);
}

/* Program one channel. The controller must be disabled by the caller. */
static void pwm_program(uint32_t ch)
{
    const pwm_state_t *s = &g_pwm[ch];

    PWMC_Set_OnOffTime((UC)ch, us_to_ticks(s->pulse_us));
    UC mode = (g_auto_stop_frames != 0U) ? PWM_ONE_SHORT_MODE : PWM_CONTINUOUS_MODE;
    PWMC_init((UC)ch, mode, PWM_LEFT_ALIGN, PWM_LOC_INTR_DIS,
              s->idle_high ? PWM_OPC_HIGH : PWM_OPC_LOW, (US)g_auto_stop_frames);
    PWMC_Set_Period((UC)ch, us_to_ticks(s->period_us));
}

/* Reload every channel in mask in one controller cycle. */
static void pwm_reload(uint32_t mask)
{
    PWMC_Disable();

    for (uint32_t ch = 0; ch < HAL_PWM_CHANNEL_COUNT; ch++) {
        if (mask & (1UL << ch)) {
            pwm_program(ch);
        }
    }

    PWMC_Enable();
}

static bool pwm_pulse_valid(uint32_t pulse_us, uint32_t period_us)
{
    return pulse_us >= 1 && pulse_us <= period_us;
}

int hal_pwm_init(hal_pwm_ch_t ch, const hal_pwm_config_t *config)
{
    if (!pwm_ch_valid(ch) || config == NULL) return -EINVAL;
    if (config->period_us < 2 || config->period_us > PWM_MAX_US) return -EINVAL;
    if (!pwm_pulse_valid(config->pulse_us, config->period_us)) return -EINVAL;

    g_pwm[ch].period_us = config->period_us;
    g_pwm[ch].pulse_us = config->pulse_us;
    g_pwm[ch].idle_high = config->idle_high;
    g_pwm[ch].initialized = true;

    pwm_reload(1UL << ch);
    return 0;
}

int hal_pwm_write(const uint32_t *pulse_us, uint32_t count)
{
    if (pulse_us == NULL || count == 0 || count > HAL_PWM_CHANNEL_COUNT) {
        return -EINVAL;
    }

    /* Validate the whole frame before touching the hardware, so a bad value
     * cannot leave some motors updated and others not. */
    for (uint32_t ch = 0; ch < count; ch++) {
        if (!g_pwm[ch].initialized) return -ENODEV;
        if (!pwm_pulse_valid(pulse_us[ch], g_pwm[ch].period_us)) return -EINVAL;
    }

    uint32_t mask = 0;
    for (uint32_t ch = 0; ch < count; ch++) {
        g_pwm[ch].pulse_us = pulse_us[ch];
        mask |= (1UL << ch);
    }

    pwm_reload(mask);
    return 0;
}

int hal_pwm_set_pulse_us(hal_pwm_ch_t ch, uint32_t pulse_us)
{
    if (!pwm_ch_valid(ch) || !g_pwm[ch].initialized) return -ENODEV;
    if (!pwm_pulse_valid(pulse_us, g_pwm[ch].period_us)) return -EINVAL;

    g_pwm[ch].pulse_us = pulse_us;
    pwm_reload(1UL << ch);
    return 0;
}

int hal_pwm_set_auto_stop(uint32_t frames)
{
    if (frames > 0xFFFFU)                       /* 16-bit RepeatCount field */
        return -EINVAL;
    g_auto_stop_frames = frames;
    return 0;
}

int hal_pwm_start(void)
{
    for (uint32_t ch = 0; ch < HAL_PWM_CHANNEL_COUNT; ch++) {
        if (g_pwm[ch].initialized) {
            PWMC_Enable();
            return 0;
        }
    }
    return -ENODEV;
}

int hal_pwm_stop(void)
{
    PWMC_Disable();
    return 0;
}

int hal_pwm_deinit(hal_pwm_ch_t ch)
{
    if (!pwm_ch_valid(ch)) return -EINVAL;

    g_pwm[ch].initialized = false;
    g_pwm[ch].period_us = 0;
    g_pwm[ch].pulse_us = 0;

    /* Stop the controller only once no channel is left configured. */
    for (uint32_t i = 0; i < HAL_PWM_CHANNEL_COUNT; i++) {
        if (g_pwm[i].initialized) return 0;
    }

    PWMC_Disable();
    return 0;
}
