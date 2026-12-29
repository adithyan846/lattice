/***********************************************************************************
 * FILE ID         : fake_hal.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host fakes for the HAL (see fake_hal.h).  The flash fake
 *                   applies the same write-window rule as
 *                   platform/thejas32/flash.c and NOR semantics (programming
 *                   can only clear bits; erase sets a 4 KB sector to 0xFF).
 ***********************************************************************************/
#include "fake_hal.h"
#include "hal_timer.h"
#include "hal_uart.h"
#include "hal_flash.h"
#include "hal_pwm.h"
#include "hal_errno.h"
#include "board.h"

#include <string.h>

/* ============================================================================
 * TIME
 * ========================================================================== */
static uint64_t g_us;
static uint32_t g_auto_us;

void fake_time_set_us(uint64_t us)      { g_us = us; }
void fake_time_advance_ms(uint32_t ms)  { g_us += (uint64_t)ms * 1000U; }
void fake_time_auto_us(uint32_t us)     { g_auto_us = us; }
uint32_t hal_time_us(void)              { g_us += g_auto_us; return (uint32_t)g_us; }
uint64_t hal_time_ms(void)              { g_us += g_auto_us; return g_us / 1000U; }
int hal_timer_delay_us(uint32_t us)     { g_us += us; return 0; }
int hal_timer_delay_ms(uint32_t ms)     { g_us += (uint64_t)ms * 1000U; return 0; }

/* ============================================================================
 * UART
 * ========================================================================== */
typedef struct
{
    uint8_t  rx[FAKE_UART_BUF];
    uint32_t rx_head, rx_tail;
    uint8_t  tx[FAKE_UART_BUF];
    uint32_t tx_len;
    uint32_t nb_space;
    bool     init;
    uint32_t baud;
    uint32_t inits;
    uint32_t q_size, q_rate, q_used;
    uint64_t q_ms;
} fake_uart_t;

static fake_uart_t g_uart[3];

void fake_uart_reset(void)
{
    memset(g_uart, 0, sizeof(g_uart));
    for (int i = 0; i < 3; i++)
        g_uart[i].nb_space = FAKE_UART_BUF;
}

void fake_uart_push_rx(hal_uart_t u, const uint8_t *data, uint32_t len)
{
    for (uint32_t i = 0; i < len && g_uart[u].rx_tail < FAKE_UART_BUF; i++)
        g_uart[u].rx[g_uart[u].rx_tail++] = data[i];
}

uint32_t fake_uart_tx_len(hal_uart_t u)          { return g_uart[u].tx_len; }
const uint8_t *fake_uart_tx(hal_uart_t u)        { return g_uart[u].tx; }
void fake_uart_tx_clear(hal_uart_t u)            { g_uart[u].tx_len = 0; }
uint32_t fake_uart_baud(hal_uart_t u)            { return g_uart[u].baud; }
uint32_t fake_uart_init_count(hal_uart_t u)      { return g_uart[u].inits; }
void fake_uart_set_nb_space(hal_uart_t u, uint32_t s) { g_uart[u].nb_space = s; }

int hal_uart_init(hal_uart_t uart, const hal_uart_config_t *config)
{
    g_uart[uart].init = true;
    g_uart[uart].baud = config ? config->baud_rate : 0U;
    g_uart[uart].inits++;
    return 0;
}

int hal_uart_deinit(hal_uart_t uart) { g_uart[uart].init = false; return 0; }

static int tx_put(hal_uart_t u, const uint8_t *d, uint32_t n)
{
    uint32_t room = FAKE_UART_BUF - g_uart[u].tx_len;
    if (n > room) n = room;
    memcpy(&g_uart[u].tx[g_uart[u].tx_len], d, n);
    g_uart[u].tx_len += n;
    return (int)n;
}

int hal_uart_write(hal_uart_t uart, const uint8_t *data, uint32_t len)
{
    return tx_put(uart, data, len);
}

void fake_uart_set_queue(hal_uart_t u, uint32_t size, uint32_t bytes_per_ms)
{
    g_uart[u].q_size = size;
    g_uart[u].q_rate = bytes_per_ms;
    g_uart[u].q_used = 0;
    g_uart[u].q_ms = g_us / 1000U;
}

static uint32_t queue_used(hal_uart_t u)
{
    fake_uart_t *f = &g_uart[u];
    uint64_t now = g_us / 1000U;
    uint64_t sent = (now - f->q_ms) * f->q_rate;
    f->q_ms = now;
    f->q_used = sent >= f->q_used ? 0U : f->q_used - (uint32_t)sent;
    return f->q_used;
}

int hal_uart_write_nb(hal_uart_t uart, const uint8_t *data, uint32_t len)
{
    if (g_uart[uart].q_size != 0U)
    {
        if (len > g_uart[uart].q_size - queue_used(uart))
            return -EAGAIN;
        g_uart[uart].q_used += len;
    }
    if (len > g_uart[uart].nb_space)
        len = g_uart[uart].nb_space;
    return tx_put(uart, data, len);
}

uint32_t hal_uart_tx_pending(hal_uart_t uart)
{
    /* without fake_uart_set_queue() the fake "sends" instantly */
    return g_uart[uart].q_size != 0U ? queue_used(uart) : 0U;
}

int hal_uart_read(hal_uart_t uart, uint8_t *data, uint32_t len, uint32_t timeout_ms)
{
    (void)timeout_ms;
    uint32_t n = 0;
    while (n < len && g_uart[uart].rx_head < g_uart[uart].rx_tail)
        data[n++] = g_uart[uart].rx[g_uart[uart].rx_head++];
    return (int)n;
}

/* ============================================================================
 * FLASH
 * ========================================================================== */
static uint8_t  g_flash[FAKE_FLASH_SIZE];
static uint32_t g_outside;
static uint32_t g_erases;
static int32_t  g_fail_after = -1;
static bool     g_fail_erase;

static struct
{
    uint32_t prog_us, erase_us;
    uint64_t busy_until;
    uint32_t cut_in, seed;
    bool     off, stuck, wrong_chip;
    int32_t  bad_byte;
    uint32_t programs, erases, refused, while_busy;
} g_log;

void fake_flash_reset(void)
{
    memset(g_flash, 0xFF, sizeof(g_flash));
    /* something recognisable where the bootloader and firmware live */
    for (uint32_t i = 0; i < BOARD_FLASH_LOG_START; i++)
        g_flash[i] = (uint8_t)(i * 7U + 3U);
    memset(&g_log, 0, sizeof(g_log));
    g_log.prog_us = 700;
    g_log.erase_us = 60000;
    g_log.bad_byte = -1;
    g_outside = 0;
    g_erases = 0;
    g_fail_after = -1;
    g_fail_erase = false;
}

uint8_t *fake_flash_mem(void)                    { return g_flash; }
uint32_t fake_flash_writes_outside_window(void)  { return g_outside; }
uint32_t fake_flash_erase_count(void)            { return g_erases; }
void fake_flash_fail_after_bytes(int32_t bytes)  { g_fail_after = bytes; }
void fake_flash_fail_erase(bool fail)            { g_fail_erase = fail; }

bool hal_flash_writable(uint32_t addr, uint32_t len)
{
    return len > 0U &&
           addr >= BOARD_FLASH_WRITE_START &&
           addr < BOARD_FLASH_WRITE_END &&
           len <= BOARD_FLASH_WRITE_END - addr;
}

int hal_flash_read_id(uint8_t id[3])
{
    id[0] = 0x1F; id[1] = 0x86; id[2] = 0x01;     /* AT25SF161 */
    return 0;
}

int hal_flash_read(uint32_t addr, uint8_t *buf, uint32_t len)
{
    if (buf == NULL || addr >= FAKE_FLASH_SIZE || len > FAKE_FLASH_SIZE - addr)
        return -EINVAL;
    memcpy(buf, &g_flash[addr], len);
    return 0;
}

int hal_flash_erase_sector(uint32_t addr)
{
    if ((addr % HAL_FLASH_SECTOR_SIZE) != 0U || !hal_flash_writable(addr, HAL_FLASH_SECTOR_SIZE))
    {
        g_outside++;
        return -EINVAL;
    }
    if (g_fail_erase)
        return -EIO;
    g_erases++;
    memset(&g_flash[addr], 0xFF, HAL_FLASH_SECTOR_SIZE);
    return 0;
}

int hal_flash_program(uint32_t addr, const uint8_t *data, uint32_t len)
{
    if (data == NULL || len == 0U || len > HAL_FLASH_PAGE_SIZE ||
        (addr % HAL_FLASH_PAGE_SIZE) + len > HAL_FLASH_PAGE_SIZE ||
        !hal_flash_writable(addr, len))
    {
        g_outside++;
        return -EINVAL;
    }
    for (uint32_t i = 0; i < len; i++)
    {
        if (g_fail_after == 0)
            return -EIO;                    /* "power cut": the rest is lost */
        if (g_fail_after > 0)
            g_fail_after--;
        g_flash[addr + i] &= data[i];       /* NOR: program clears bits only */
    }
    return 0;
}

/* ---- log window ---- */
void fake_flog_set_times(uint32_t p, uint32_t e) { g_log.prog_us = p; g_log.erase_us = e; }
void fake_flog_cut_at(uint32_t n, uint32_t seed) { g_log.cut_in = n; g_log.seed = seed; }
bool fake_flog_power_is_off(void)    { return g_log.off; }
void fake_flog_power_on(void)        { g_log.off = false; g_log.cut_in = 0; g_log.busy_until = 0; }
void fake_flog_stuck_busy(bool on)   { g_log.stuck = on; }
void fake_flog_bad_bit(int32_t off)  { g_log.bad_byte = off; }
void fake_flog_wrong_chip(bool on)   { g_log.wrong_chip = on; }
uint32_t fake_flog_programs(void)    { return g_log.programs; }
uint32_t fake_flog_erases(void)      { return g_log.erases; }
uint32_t fake_flog_refused(void)     { return g_log.refused; }
uint32_t fake_flog_while_busy(void)  { return g_log.while_busy; }

static uint32_t log_rand(void)
{
    g_log.seed = g_log.seed * 1664525U + 1013904223U;
    return g_log.seed >> 8;
}

/* True when the power fails during the command that is starting now. */
static bool log_cut_now(void)
{
    if (g_log.cut_in == 0U || --g_log.cut_in != 0U)
        return false;
    g_log.off = true;
    return true;
}

int hal_flash_log_open(void)
{
    return g_log.off ? -EIO : g_log.wrong_chip ? -ENODEV : 0;
}

bool hal_flash_log_writable(uint32_t offset, uint32_t len)
{
    return len > 0U && offset < BOARD_FLASH_LOG_SIZE &&
           len <= BOARD_FLASH_LOG_SIZE - offset;
}

int hal_flash_log_busy(void)
{
    if (g_log.off)
        return -EIO;
    return (g_log.stuck || g_us < g_log.busy_until) ? 1 : 0;
}

int hal_flash_log_read(uint32_t offset, uint8_t *buf, uint32_t len)
{
    if (buf == NULL || !hal_flash_log_writable(offset, len))
    {
        g_log.refused++;
        return -EINVAL;
    }
    int busy = hal_flash_log_busy();
    if (busy != 0)
    {
        g_log.while_busy += busy > 0 ? 1U : 0U;
        return busy > 0 ? -EBUSY : busy;
    }
    memcpy(buf, &g_flash[BOARD_FLASH_LOG_START + offset], len);
    return 0;
}

int hal_flash_log_program_start(uint32_t offset, const uint8_t *data, uint32_t len)
{
    if (data == NULL || !hal_flash_log_writable(offset, len) || len > HAL_FLASH_PAGE_SIZE ||
        (offset % HAL_FLASH_PAGE_SIZE) + len > HAL_FLASH_PAGE_SIZE)
    {
        g_log.refused++;
        return -EINVAL;
    }
    int busy = hal_flash_log_busy();
    if (busy != 0)
    {
        g_log.while_busy += busy > 0 ? 1U : 0U;
        return busy > 0 ? -EBUSY : busy;
    }
    g_log.programs++;
    uint8_t *cell = &g_flash[BOARD_FLASH_LOG_START + offset];
    bool cut = log_cut_now();
    uint32_t done = log_rand() % 5U;            /* 0 = nothing ... 4 = nearly all */
    for (uint32_t i = 0; i < len; i++)
    {
        uint8_t d = data[i];
        if (cut)                                /* the bits of a page go together: */
            for (uint32_t b = 0; b < 8U; b++)   /* any of them may be missing      */
                if (log_rand() % 4U >= done)
                    d |= (uint8_t)(1U << b);
        if ((int32_t)(offset + i) == g_log.bad_byte)
            d |= 1U;
        cell[i] &= d;
    }
    g_log.busy_until = g_us + g_log.prog_us;
    return cut ? -EIO : 0;
}

int hal_flash_log_erase_start(uint32_t offset)
{
    if ((offset % HAL_FLASH_SECTOR_SIZE) != 0U ||
        !hal_flash_log_writable(offset, HAL_FLASH_SECTOR_SIZE))
    {
        g_log.refused++;
        return -EINVAL;
    }
    int busy = hal_flash_log_busy();
    if (busy != 0)
    {
        g_log.while_busy += busy > 0 ? 1U : 0U;
        return busy > 0 ? -EBUSY : busy;
    }
    g_log.erases++;
    uint8_t *cell = &g_flash[BOARD_FLASH_LOG_START + offset];
    bool cut = log_cut_now();
    uint32_t done = log_rand() % 5U;
    for (uint32_t i = 0; i < HAL_FLASH_SECTOR_SIZE; i++)
        cell[i] = !cut ? 0xFFU : log_rand() % 4U < done ? 0xFFU : (uint8_t)(cell[i] | log_rand());
    g_log.busy_until = g_us + g_log.erase_us;
    return cut ? -EIO : 0;
}

/* ============================================================================
 * PWM
 * ========================================================================== */
static uint32_t g_pulse[HAL_PWM_CHANNEL_COUNT];
static uint32_t g_pwm_writes;
static uint32_t g_auto_stop;

void fake_pwm_reset(void)
{
    memset(g_pulse, 0, sizeof(g_pulse));
    g_pwm_writes = 0;
    g_auto_stop = 0;
}
uint32_t fake_pwm_pulse(uint32_t ch)     { return g_pulse[ch]; }
uint32_t fake_pwm_write_count(void)      { return g_pwm_writes; }
uint32_t fake_pwm_auto_stop(void)        { return g_auto_stop; }

int hal_pwm_init(hal_pwm_ch_t ch, const hal_pwm_config_t *config)
{
    if (config == NULL || ch >= HAL_PWM_CHANNEL_COUNT)
        return -EINVAL;
    g_pulse[ch] = config->pulse_us;
    return 0;
}
int hal_pwm_write(const uint32_t *pulse_us, uint32_t count)
{
    for (uint32_t i = 0; i < count && i < HAL_PWM_CHANNEL_COUNT; i++)
        g_pulse[i] = pulse_us[i];
    g_pwm_writes++;
    return 0;
}
int hal_pwm_set_pulse_us(hal_pwm_ch_t ch, uint32_t pulse_us) { g_pulse[ch] = pulse_us; return 0; }
int hal_pwm_set_auto_stop(uint32_t frames) { g_auto_stop = frames; return 0; }
int hal_pwm_start(void)                    { return 0; }
int hal_pwm_stop(void)                     { return 0; }
int hal_pwm_deinit(hal_pwm_ch_t ch)        { (void)ch; return 0; }
