/***********************************************************************************
 * FILE ID         : test_flash_driver.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of the REAL flash driver, platform/thejas32/flash.c,
 *                   against a model of the AT25SF161 behind the SPI registers.
 *                   The model obeys any address it is sent, so a write outside
 *                   the two windows would show.
 ***********************************************************************************/
#include "test.h"
#include "board.h"
#include "hal_errno.h"
#include "hal_flash.h"
#include "hal_spi.h"
#include "hal_timer.h"
#include "spi.h"
#include "uart_poll.h"

/* ---- the chip ---- */
static uint8_t  m[BOARD_FLASH_SIZE], copy[BOARD_FLASH_SIZE];
static bool     cs, wel, dead_bus, refuse_wel;
static uint32_t pos, addr, busy_polls, polls, transfers;
static uint8_t  op, page[256];
static uint32_t page_len;
static uint32_t bad_opcodes;

static uint8_t chip_byte(uint8_t in)
{
    uint32_t p = pos++;
    transfers++;
    if (p == 0U)
    {
        op = in;
        addr = page_len = 0;
        if (in != 0x9F && in != 0x03 && in != 0x05 && in != 0x06 && in != 0x04 && in != 0x20 && in != 0x02)
            bad_opcodes++;
        return 0xFF;
    }
    if (op == 0x05U)
        return (uint8_t)((busy_polls ? 1U : 0U) | (wel ? 2U : 0U));
    if (op == 0x9FU)
        return p == 1U ? 0x1F : p == 2U ? 0x86 : 0x01;
    if (p <= 3U) { addr = (addr << 8) | in; return 0xFF; }
    if (op == 0x03U)
        return m[(addr + p - 4U) % BOARD_FLASH_SIZE];
    if (op == 0x02U && page_len < 256U)
        page[page_len++] = in;
    return 0xFF;
}

static void chip_select(bool on)
{
    if (cs && !on && pos > 0U)
    {
        if (op == 0x05U && busy_polls > 0U) busy_polls--;
        if (op == 0x06U) wel = !refuse_wel;
        if (op == 0x04U) wel = false;
        if ((op == 0x02U || op == 0x20U) && wel && pos >= 4U)
        {
            if (op == 0x20U)
                memset(&m[addr & ~0xFFFU & (BOARD_FLASH_SIZE - 1U)], 0xFF, 4096);
            for (uint32_t i = 0; op == 0x02U && i < page_len; i++)      /* wraps in the page */
                m[(addr & ~0xFFU) | ((addr + i) & 0xFFU)] &= page[i];
            wel = false;
            busy_polls = 5;
        }
    }
    if (on && !cs) pos = 0;
    cs = on;
}

/* ---- registers: a byte is exchanged when TxData has been written ---- */
#define TX_IDLE 0xFFFFFFFFU
static fake_spi_regs_t regs = { SPI_TX_HOLD_EMPTY_BIT, TX_IDLE, 0 };

fake_spi_regs_t *fake_spi_regs(int bus)
{
    CHECK_EQ(bus, 3);
    if (regs.TxData != TX_IDLE && !dead_bus)
    {
        regs.RxData = chip_byte((uint8_t)regs.TxData);
        regs.TxData = TX_IDLE;
        regs.Status = SPI_TX_HOLD_EMPTY_BIT | SPI_RX_COMPLETE_BIT;
    }
    if (dead_bus)
        regs.Status = SPI_TX_HOLD_EMPTY_BIT;            /* nothing ever arrives */
    return &regs;
}

void SPI_set_CSAAT_pin(unsigned char bus, unsigned char on) { CHECK_EQ(bus, 3); chip_select(on != 0); }
void thejas32_uart_poll(void) { polls++; }

/* ---- the blocking HAL, for the parameter functions ---- */
static uint64_t us;
uint64_t hal_time_ms(void) { us += 10; return us / 1000U; }
int hal_spi_init(hal_spi_bus_t bus, const hal_spi_config_t *c)
{
    CHECK_EQ(bus, 3);
    CHECK_EQ(c->mode, HAL_SPI_MODE_3);
    return 0;
}
int hal_spi_write_read(hal_spi_bus_t bus, const uint8_t *tx, uint32_t tn, uint8_t *rx, uint32_t rn, uint32_t t)
{
    (void)bus; (void)t;
    chip_select(true);
    for (uint32_t i = 0; i < tn; i++) (void)chip_byte(tx[i]);
    for (uint32_t i = 0; i < rn; i++) rx[i] = chip_byte(0xFF);
    chip_select(false);
    return 0;
}
int hal_spi_write(hal_spi_bus_t bus, const uint8_t *d, uint32_t n, uint32_t t)
{
    return hal_spi_write_read(bus, d, n, NULL, 0, t);
}

/* ============================================================================ */

static void setup(void)
{
    for (uint32_t i = 0; i < BOARD_FLASH_SIZE; i++)
        m[i] = (uint8_t)(i * 7U + (i >> 12));
    memcpy(copy, m, sizeof(m));
    dead_bus = refuse_wel = wel = false;
    busy_polls = 0;
    CHECK_EQ(hal_flash_log_open(), 0);
}

static void wait_ready(void) { while (hal_flash_log_busy() == 1) { } }

static bool same_outside(uint32_t start, uint32_t len)
{
    return memcmp(copy, m, start) == 0 &&
           memcmp(copy + start + len, m + start + len, BOARD_FLASH_SIZE - start - len) == 0;
}

static void test_program_and_erase_reach_the_right_place(void)
{
    uint8_t d[56], b[56];
    setup();
    for (uint32_t i = 0; i < sizeof(d); i++) d[i] = (uint8_t)(i ^ 0xA5U);
    CHECK_EQ(hal_flash_log_erase_start(0x3000), 0);
    CHECK_EQ(hal_flash_log_busy(), 1);                          /* returned before the end */
    CHECK_EQ(hal_flash_log_program_start(0x3000, d, 56), -EBUSY);
    wait_ready();
    CHECK(same_outside(0x083000, 4096));
    CHECK_EQ(m[0x083000], 0xFF);
    CHECK_EQ(hal_flash_log_program_start(0x3000 + 200, d, 56), 0);
    CHECK_EQ(hal_flash_log_read(0x3000, b, 8), -EBUSY);
    wait_ready();
    CHECK_EQ(hal_flash_log_read(0x3000 + 200, b, 56), 0);
    CHECK(memcmp(b, d, 56) == 0);
    CHECK(memcmp(&m[0x0830C8], d, 56) == 0);
    CHECK(same_outside(0x083000, 4096));
    CHECK_EQ(bad_opcodes, 0);
}

/* Every sector, and many hostile arguments: nothing outside the log changes. */
static void test_nothing_outside_the_log_window(void)
{
    static uint8_t zero[256];
    setup();
    uint32_t r = 12345;
    for (uint32_t i = 0; i < 300000U; i++)
    {
        r = r * 1664525U + 1013904223U;
        uint32_t off = (i % 4U == 0U) ? BOARD_FLASH_LOG_SIZE - 300U + (r >> 8) % 600U
                     : (i % 4U == 1U) ? r : (r >> 8) % 0x240000U;
        uint32_t len = (r >> 3) % 400U;
        bool ok = len > 0U && len <= 256U && off < BOARD_FLASH_LOG_SIZE &&
                  len <= BOARD_FLASH_LOG_SIZE - off && off % 256U + len <= 256U;
        busy_polls = 0;
        CHECK_EQ(hal_flash_log_program_start(off, zero, len), ok ? 0 : -EINVAL);
        busy_polls = 0;
        off &= ~0xFFFU;
        CHECK_EQ(hal_flash_log_erase_start(off), off < BOARD_FLASH_LOG_SIZE ? 0 : -EINVAL);
    }
    CHECK(same_outside(BOARD_FLASH_LOG_START, BOARD_FLASH_LOG_SIZE));
    CHECK(memcmp(copy, m, BOARD_FLASH_SIZE) != 0);              /* the log itself did change */
}

static void test_parameter_window_is_unchanged(void)
{
    uint8_t d[16] = { 1, 2, 3 };
    setup();
    CHECK_EQ(hal_flash_erase_sector(BOARD_FLASH_LOG_START), -EINVAL);
    CHECK_EQ(hal_flash_erase_sector(BOARD_FLASH_LOG_END - 4096U), -EINVAL);
    CHECK_EQ(hal_flash_program(BOARD_FLASH_LOG_END - 256U, d, 16), -EINVAL);
    CHECK(memcmp(copy, m, BOARD_FLASH_SIZE) == 0);
    CHECK_EQ(hal_flash_erase_sector(BOARD_FLASH_WRITE_START), 0);
    CHECK_EQ(hal_flash_program(BOARD_FLASH_WRITE_START, d, 16), 0);
    CHECK(same_outside(BOARD_FLASH_WRITE_START, 4096));
}

static void test_dead_bus_gives_up_quickly(void)
{
    uint8_t b[256] = { 0 };
    setup();
    dead_bus = true;
    regs.TxData = TX_IDLE;
    polls = 0;
    CHECK_EQ(hal_flash_log_busy(), -ETIMEDOUT);
    CHECK_EQ(polls, 200);                       /* one wait, not one per byte */
    polls = 0;
    CHECK_EQ(hal_flash_log_read(0, b, 256), -ETIMEDOUT);
    CHECK_EQ(polls, 200);
    polls = 0;
    CHECK_EQ(hal_flash_log_program_start(0, b, 56), -ETIMEDOUT);
    CHECK_EQ(polls, 200);
    CHECK(!cs);                                 /* chip select released */
    dead_bus = false;
    regs.TxData = TX_IDLE;
}

static void test_write_enable_refused(void)
{
    uint8_t b[16] = { 0 };
    setup();
    refuse_wel = true;
    CHECK_EQ(hal_flash_log_program_start(0, b, 16), -EIO);
    CHECK_EQ(hal_flash_log_erase_start(0), -EIO);
    CHECK(memcmp(copy, m, BOARD_FLASH_SIZE) == 0);
}

int main(void)
{
    CHECK_EQ(hal_flash_log_busy(), -ENODEV);    /* before hal_flash_log_open() */
    RUN(test_program_and_erase_reach_the_right_place);
    RUN(test_nothing_outside_the_log_window);
    RUN(test_parameter_window_is_unchanged);
    RUN(test_dead_bus_gives_up_quickly);
    RUN(test_write_enable_refused);
    TEST_MAIN_END();
}
