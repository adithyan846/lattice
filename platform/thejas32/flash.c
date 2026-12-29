/***********************************************************************************
 * FILE ID         : flash.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : AT25SF161 SPI NOR flash driver (see hal_flash.h)
 *
 * WHERE THE CHIP IS
 *   SPI3 (0x10200200), mode 3, CS0 - as in the VEGA ARIES Arduino core
 *   (libraries/EEPROM_SPI: "SPIClass SPI_3(3)", SPI_MODE3).  That core keeps
 *   the first 256 KB (0x00000-0x3FFFF) for the program and stores user data
 *   from 0x40000.  The BSP driver (bsp/drivers/at25sf161_flash) is not used:
 *   its busy-wait has no timeout and it exposes a chip erase.
 *
 * SAFETY
 *   Every erase/program is checked against BOARD_FLASH_WRITE_START/END
 *   (board.h) before any command is sent, write-enable is confirmed in the
 *   status register, and programmed bytes are read back and compared.
 *   Commands used: 0x9F ID, 0x03 read, 0x05 status, 0x06 write enable,
 *   0x04 write disable, 0x20 4 KB erase, 0x02 page program.  No 0x60/0xC7.
 *
 * TWO WINDOWS
 *   hal_flash_erase_sector/program: saved parameters only, blocking.
 *   hal_flash_log_*: flight log only, never waits for the chip (last part of
 *   this file).  Times from the AT25SF161B datasheet, DS-AT25SF161B-188 Rev. F,
 *   table 13.4: page program 0.4 ms typ, 1.8 ms max; 4 KB erase 50 ms typ,
 *   220 ms max.  Section 8.1: 1 to 256 bytes may be programmed at a time.
 ***********************************************************************************/

#include "hal_flash.h"
#include "hal_spi.h"
#include "hal_errno.h"
#include "hal_timer.h"
#include "board.h"

#include "stdlib.h"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcomment"      /* in the vendor header */
#include "spi.h"            /* SPIreg(), as in spi_baremetal.c */
#pragma GCC diagnostic pop
#include "uart_poll.h"

#include <string.h>

#define FL_CMD_READ_ID      0x9FU
#define FL_CMD_READ         0x03U
#define FL_CMD_STATUS1      0x05U
#define FL_CMD_WREN         0x06U
#define FL_CMD_WRDI         0x04U
#define FL_CMD_ERASE_4K     0x20U
#define FL_CMD_PAGE_PROG    0x02U

#define FL_SR_BUSY          0x01U
#define FL_SR_WEL           0x02U

#define FL_SPI_TIMEOUT_MS   5U
#define FL_ERASE_TIMEOUT_MS 1000U       /* datasheet max ~300 ms */
#define FL_PROG_TIMEOUT_MS  20U         /* datasheet max ~3 ms   */

static bool g_ready;

static int fl_init(void)
{
    if (g_ready)
        return 0;

    hal_spi_config_t cfg =
    {
        .mode = HAL_SPI_MODE_3,
        .bit_order = HAL_SPI_BIT_ORDER_MSB,
        .cs_mode = HAL_SPI_CS_MODE_CSAAT,
        .hw_cs = HAL_SPI_CS_HW_0,
        .freq_hz = 0,
        .baud_div = HAL_SPI_BAUD_DIV_8,     /* 12.5 MHz (the core uses /4) */
        .word_size = 8,
    };
    int ret = hal_spi_init(BOARD_SPI_FLASH_BUS, &cfg);
    if (ret == 0)
        g_ready = true;
    return ret;
}

static int fl_cmd(uint8_t cmd)
{
    return hal_spi_write(BOARD_SPI_FLASH_BUS, &cmd, 1, FL_SPI_TIMEOUT_MS);
}

static int fl_status(uint8_t *sr)
{
    uint8_t cmd = FL_CMD_STATUS1;
    return hal_spi_write_read(BOARD_SPI_FLASH_BUS, &cmd, 1, sr, 1, FL_SPI_TIMEOUT_MS);
}

static int fl_wait_ready(uint32_t timeout_ms)
{
    uint32_t start = (uint32_t)hal_time_ms();
    for (;;)
    {
        uint8_t sr = 0xFF;
        int ret = fl_status(&sr);
        if (ret != 0)
            return ret;
        if ((sr & FL_SR_BUSY) == 0U)
            return 0;
        if ((uint32_t)((uint32_t)hal_time_ms() - start) > timeout_ms)
            return -ETIMEDOUT;
    }
}

/* Write enable, and make sure the chip really accepted it. */
static int fl_write_enable(void)
{
    uint8_t sr = 0;
    int ret = fl_cmd(FL_CMD_WREN);
    if (ret == 0)
        ret = fl_status(&sr);
    if (ret == 0 && (sr & FL_SR_WEL) == 0U)
        ret = -EIO;
    return ret;
}

bool hal_flash_writable(uint32_t addr, uint32_t len)
{
    return len > 0U &&
           addr >= BOARD_FLASH_WRITE_START &&
           addr < BOARD_FLASH_WRITE_END &&
           len <= BOARD_FLASH_WRITE_END - addr;
}

int hal_flash_read_id(uint8_t id[3])
{
    int ret = fl_init();
    if (ret != 0)
        return ret;
    uint8_t cmd = FL_CMD_READ_ID;
    return hal_spi_write_read(BOARD_SPI_FLASH_BUS, &cmd, 1, id, 3, FL_SPI_TIMEOUT_MS);
}

int hal_flash_read(uint32_t addr, uint8_t *buf, uint32_t len)
{
    if (buf == NULL || addr >= BOARD_FLASH_SIZE || len > BOARD_FLASH_SIZE - addr)
        return -EINVAL;
    int ret = fl_init();
    if (ret != 0)
        return ret;
    ret = fl_wait_ready(FL_ERASE_TIMEOUT_MS);
    if (ret != 0)
        return ret;

    uint8_t cmd[4] = { FL_CMD_READ, (uint8_t)(addr >> 16), (uint8_t)(addr >> 8), (uint8_t)addr };
    return hal_spi_write_read(BOARD_SPI_FLASH_BUS, cmd, 4, buf, len, FL_SPI_TIMEOUT_MS);
}

int hal_flash_erase_sector(uint32_t addr)
{
    if ((addr % HAL_FLASH_SECTOR_SIZE) != 0U || !hal_flash_writable(addr, HAL_FLASH_SECTOR_SIZE))
        return -EINVAL;                     /* never touches the firmware area */
    int ret = fl_init();
    if (ret == 0) ret = fl_wait_ready(FL_ERASE_TIMEOUT_MS);
    if (ret == 0) ret = fl_write_enable();
    if (ret == 0)
    {
        uint8_t cmd[4] = { FL_CMD_ERASE_4K, (uint8_t)(addr >> 16), (uint8_t)(addr >> 8), (uint8_t)addr };
        ret = hal_spi_write(BOARD_SPI_FLASH_BUS, cmd, 4, FL_SPI_TIMEOUT_MS);
    }
    if (ret == 0) ret = fl_wait_ready(FL_ERASE_TIMEOUT_MS);
    (void)fl_cmd(FL_CMD_WRDI);
    return ret;
}

int hal_flash_program(uint32_t addr, const uint8_t *data, uint32_t len)
{
    if (data == NULL || len == 0U || len > HAL_FLASH_PAGE_SIZE ||
        (addr % HAL_FLASH_PAGE_SIZE) + len > HAL_FLASH_PAGE_SIZE ||
        !hal_flash_writable(addr, len))
        return -EINVAL;

    uint8_t buf[4 + HAL_FLASH_PAGE_SIZE];
    buf[0] = FL_CMD_PAGE_PROG;
    buf[1] = (uint8_t)(addr >> 16);
    buf[2] = (uint8_t)(addr >> 8);
    buf[3] = (uint8_t)addr;
    memcpy(&buf[4], data, len);

    int ret = fl_init();
    if (ret == 0) ret = fl_wait_ready(FL_ERASE_TIMEOUT_MS);
    if (ret == 0) ret = fl_write_enable();
    if (ret == 0) ret = hal_spi_write(BOARD_SPI_FLASH_BUS, buf, 4U + len, FL_SPI_TIMEOUT_MS);
    if (ret == 0) ret = fl_wait_ready(FL_PROG_TIMEOUT_MS);
    (void)fl_cmd(FL_CMD_WRDI);
    if (ret != 0)
        return ret;

    /* Read back and compare (reuses buf). */
    ret = hal_flash_read(addr, buf, len);
    if (ret == 0 && memcmp(buf, data, len) != 0)
        ret = -EIO;
    return ret;
}

/* ============================================================================
 * FLIGHT LOG WINDOW (see hal_flash.h)
 *
 * hal_spi_*() counts its timeout in units of 50000 polls per millisecond; one
 * failed wait would hold the loop for tens of milliseconds.  That is fine for
 * the parameter store (disarmed), not in flight.  So the log uses the same
 * register sequence as hal_spi_transfer() with a much smaller limit: a byte
 * takes 0.64 us at 12.5 MHz, and every poll takes longer than 0.1 us.
 * ========================================================================== */

#define FL_LOG_MAX_POLLS    200U

static int fl_log_wait(uint32_t mask, bool want_set)
{
    for (uint32_t n = 0; n < FL_LOG_MAX_POLLS; n++)
    {
        if (((SPIreg(BOARD_SPI_FLASH_BUS).Status & mask) != 0U) == want_set)
            return 0;
        thejas32_uart_poll();               /* keep the receiver UART drained */
    }
    return -ETIMEDOUT;
}

static int fl_log_byte(uint8_t out, uint8_t *in)
{
    int ret = fl_log_wait(SPI_BUSY_BIT, false);
    if (ret == 0) ret = fl_log_wait(SPI_TX_HOLD_EMPTY_BIT, true);
    if (ret != 0)
        return ret;
    SPIreg(BOARD_SPI_FLASH_BUS).TxData = out;
    ret = fl_log_wait(SPI_RX_COMPLETE_BIT, true);
    if (ret != 0)
        return ret;
    uint8_t b = (uint8_t)(SPIreg(BOARD_SPI_FLASH_BUS).RxData & 0xFFU);
    if (in != NULL)
        *in = b;
    return 0;
}

/* One transaction: command, then data out, then data in. */
static int fl_log_xfer(const uint8_t *cmd, uint32_t cmd_len,
                       const uint8_t *out, uint32_t out_len,
                       uint8_t *in, uint32_t in_len)
{
    int ret = 0;
    SPI_set_CSAAT_pin(BOARD_SPI_FLASH_BUS, HIGH);
    for (uint32_t i = 0; ret == 0 && i < cmd_len; i++)
        ret = fl_log_byte(cmd[i], NULL);
    for (uint32_t i = 0; ret == 0 && i < out_len; i++)
        ret = fl_log_byte(out[i], NULL);
    for (uint32_t i = 0; ret == 0 && i < in_len; i++)
        ret = fl_log_byte(0xFFU, &in[i]);
    SPI_set_CSAAT_pin(BOARD_SPI_FLASH_BUS, LOW);
    return ret;
}

static int fl_log_status(uint8_t *sr)
{
    const uint8_t cmd = FL_CMD_STATUS1;
    return fl_log_xfer(&cmd, 1, NULL, 0, sr, 1);
}

/* Ready and write-enabled, or an error.  Never waits for the chip. */
static int fl_log_write_enable(void)
{
    const uint8_t cmd = FL_CMD_WREN;
    uint8_t sr = 0;
    int ret = hal_flash_log_busy();
    if (ret != 0)
        return ret > 0 ? -EBUSY : ret;
    ret = fl_log_xfer(&cmd, 1, NULL, 0, NULL, 0);
    if (ret == 0) ret = fl_log_status(&sr);
    if (ret == 0 && (sr & FL_SR_WEL) == 0U)
        ret = -EIO;
    return ret;
}

static void fl_log_command(uint8_t cmd[4], uint8_t op, uint32_t offset)
{
    uint32_t addr = BOARD_FLASH_LOG_START + offset;
    cmd[0] = op;
    cmd[1] = (uint8_t)(addr >> 16);
    cmd[2] = (uint8_t)(addr >> 8);
    cmd[3] = (uint8_t)addr;
}

int hal_flash_log_open(void)
{
    uint8_t id[3] = { 0, 0, 0 };
    int ret = fl_init();
    if (ret == 0) ret = fl_wait_ready(FL_ERASE_TIMEOUT_MS);
    if (ret == 0) ret = hal_flash_read_id(id);
    if (ret == 0 && (id[0] != 0x1FU || id[1] != 0x86U || id[2] != 0x01U))
        ret = -ENODEV;
    return ret;
}

bool hal_flash_log_writable(uint32_t offset, uint32_t len)
{
    return len > 0U && offset < BOARD_FLASH_LOG_SIZE &&
           len <= BOARD_FLASH_LOG_SIZE - offset;
}

int hal_flash_log_busy(void)
{
    uint8_t sr = 0xFF;
    if (!g_ready)
        return -ENODEV;
    int ret = fl_log_status(&sr);
    if (ret != 0)
        return ret;
    return (sr & FL_SR_BUSY) != 0U ? 1 : 0;
}

int hal_flash_log_read(uint32_t offset, uint8_t *buf, uint32_t len)
{
    if (buf == NULL || !hal_flash_log_writable(offset, len))
        return -EINVAL;
    int ret = hal_flash_log_busy();
    if (ret != 0)
        return ret > 0 ? -EBUSY : ret;
    uint8_t cmd[4];
    fl_log_command(cmd, FL_CMD_READ, offset);
    return fl_log_xfer(cmd, 4, NULL, 0, buf, len);
}

int hal_flash_log_program_start(uint32_t offset, const uint8_t *data, uint32_t len)
{
    if (data == NULL || !hal_flash_log_writable(offset, len) ||
        len > HAL_FLASH_PAGE_SIZE ||
        (offset % HAL_FLASH_PAGE_SIZE) + len > HAL_FLASH_PAGE_SIZE)
        return -EINVAL;
    int ret = fl_log_write_enable();
    if (ret != 0)
        return ret;
    uint8_t cmd[4];
    fl_log_command(cmd, FL_CMD_PAGE_PROG, offset);
    return fl_log_xfer(cmd, 4, data, len, NULL, 0);
}

int hal_flash_log_erase_start(uint32_t offset)
{
    if ((offset % HAL_FLASH_SECTOR_SIZE) != 0U ||
        !hal_flash_log_writable(offset, HAL_FLASH_SECTOR_SIZE))
        return -EINVAL;
    int ret = fl_log_write_enable();
    if (ret != 0)
        return ret;
    uint8_t cmd[4];
    fl_log_command(cmd, FL_CMD_ERASE_4K, offset);
    return fl_log_xfer(cmd, 4, NULL, 0, NULL, 0);
}
