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
 ***********************************************************************************/

#include "hal_flash.h"
#include "hal_spi.h"
#include "hal_errno.h"
#include "hal_timer.h"
#include "board.h"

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
