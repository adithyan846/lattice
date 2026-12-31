/***********************************************************************************
 * FILE ID         : esc.c
 * VERSION         : 1.0.0
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Quad ESC output device driver
 *
 * Responsibilities:
 *   - Configure four PWM channels as ESC outputs (5 ms frame, see esc.h)
 *   - Clamp pulse widths to the safe 1000..2000 us range
 *   - Update all motors together in one controller cycle
 *   - Keep the last written pulse widths for diagnostics / control code
 *
 * Ported from tests/motors_sensors.c and app/src/main.c, with the VEGA BSP
 * pwmc calls replaced by the Lattice hal_pwm API.  The timing and channel
 * reload rules are those proven by the motor bench test.
 *
 * NOTE:
 *   hal_pwm_init()/hal_pwm_write() handle the BSP requirement that every update
 *   is disable -> reload all channels -> enable.  Do not call the BSP PWMC
 *   driver directly from the application as well.
 ***********************************************************************************/

#include "esc.h"

#include "hal_pwm.h"
#include "hal_timer.h"

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* ============================================================================
 * INTERNAL DEVICE STATE
 * ========================================================================== */

static bool esc_ready = false;
static uint16_t esc_pulse_us[ESC_MOTOR_COUNT];

static bool     guard_on;
static uint32_t guard_write_us;     /* last write (or guard switched on) */
static uint32_t guard_cut_ms;       /* 0 = not cut, else locked          */

/* ============================================================================
 * HELPERS
 * ========================================================================== */

static uint16_t esc_clamp(uint32_t pulse_us)
{
    if (pulse_us < ESC_MIN_US)
        return ESC_MIN_US;

    if (pulse_us > ESC_MAX_US)
        return ESC_MAX_US;

    return (uint16_t)pulse_us;
}

static bool esc_motor_valid(uint8_t motor)
{
    return motor < ESC_MOTOR_COUNT;
}

/* ============================================================================
 * PUBLIC DEVICE API
 * ========================================================================== */

int esc_init(void)
{
    esc_ready = false;
    guard_on = false;
    guard_cut_ms = 0;

    for (uint8_t motor = 0; motor < ESC_MOTOR_COUNT; motor++)
    {
        hal_pwm_config_t config =
        {
            .period_us = ESC_PWM_PERIOD_US,
            .pulse_us  = ESC_MIN_US,
            .idle_high = false,
        };

        int ret = hal_pwm_init((hal_pwm_ch_t)motor, &config);

        if (ret != 0)
        {
            /* Leave no half-programmed frame running. */
            for (uint8_t ch = 0; ch < motor; ch++)
                hal_pwm_deinit((hal_pwm_ch_t)ch);

            return ESC_ERR_PWM;
        }

        esc_pulse_us[motor] = ESC_MIN_US;
    }

    /* Load all four channels in one go, so the arming pulse starts together. */
    esc_ready = true;

    int ret = esc_write_all(ESC_MIN_US);
    if (ret != ESC_OK)
    {
        esc_ready = false;
        return ret;
    }

    return ESC_OK;
}

int esc_write(const uint16_t pulse_us[ESC_MOTOR_COUNT])
{
    uint32_t frame[ESC_MOTOR_COUNT];
    uint16_t clamped[ESC_MOTOR_COUNT];

    if (!esc_ready)
        return ESC_ERR_NOT_READY;

    if (pulse_us == NULL)
        return ESC_ERR_INVALID;

    bool locked = esc_guard_cut_ms() != 0U, blocked = false;

    for (uint8_t motor = 0; motor < ESC_MOTOR_COUNT; motor++)
    {
        clamped[motor] = esc_clamp(pulse_us[motor]);
        if (locked && clamped[motor] > ESC_MIN_US)
        {
            clamped[motor] = ESC_MIN_US;
            blocked = true;
        }
        frame[motor] = clamped[motor];
    }

    guard_write_us = hal_time_us();
    int ret = hal_pwm_write(frame, ESC_MOTOR_COUNT);
    if (ret != 0)
        return ESC_ERR_PWM;

    for (uint8_t motor = 0; motor < ESC_MOTOR_COUNT; motor++)
        esc_pulse_us[motor] = clamped[motor];

    return blocked ? ESC_ERR_GUARD : ESC_OK;
}

int esc_write_all(uint16_t pulse_us)
{
    uint16_t frame[ESC_MOTOR_COUNT] =
    {
        pulse_us,
        pulse_us,
        pulse_us,
        pulse_us,
    };

    return esc_write(frame);
}

int esc_set_pulse_us(uint8_t motor, uint16_t pulse_us)
{
    if (!esc_ready)
        return ESC_ERR_NOT_READY;

    if (!esc_motor_valid(motor))
        return ESC_ERR_INVALID;

    uint16_t frame[ESC_MOTOR_COUNT];

    for (uint8_t i = 0; i < ESC_MOTOR_COUNT; i++)
        frame[i] = esc_pulse_us[i];

    frame[motor] = pulse_us;

    return esc_write(frame);
}

int esc_set_hang_guard(bool on)
{
    guard_on = on;
    guard_write_us = hal_time_us();
    return hal_pwm_set_auto_stop(on ? ESC_HANG_GUARD_FRAMES : 0U) == 0
           ? ESC_OK : ESC_ERR_PWM;
}

uint32_t esc_guard_cut_ms(void)
{
    if (guard_on && guard_cut_ms == 0U)
    {
        uint32_t gap_us = hal_time_us() - guard_write_us;
        if (gap_us >= ESC_GUARD_CUT_US)
            guard_cut_ms = gap_us / 1000U;
    }
    return guard_cut_ms;
}

void esc_guard_clear(void)
{
    guard_cut_ms = 0;
}

int esc_disarm(void)
{
    return esc_write_all(ESC_MIN_US);
}

int esc_get_pulse_us(uint8_t motor, uint16_t *pulse_us)
{
    if (pulse_us == NULL || !esc_motor_valid(motor))
        return ESC_ERR_INVALID;

    *pulse_us = esc_pulse_us[motor];

    return ESC_OK;
}

bool esc_is_ready(void)
{
    return esc_ready;
}
