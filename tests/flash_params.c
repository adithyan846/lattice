/***********************************************************************************
 * FILE ID         : flash_params.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Boot-flash driver test: chip ID, write window, erase/program/verify in the 8 KB parameter area
 *
 * Tests platform/thejas32/flash.c (hal_flash) on the board, on its own:
 *   1. the chip answers with the AT25SF161 ID (1F 86 01)
 *   2. hal_flash_writable() allows only 0x1FE000-0x1FFFFF
 *   3. erase / program requests outside that window are refused, and the
 *      bootloader + firmware area reads back unchanged afterwards (CRC)
 *   4. inside the window: erase gives 0xFF, page program + read back,
 *      a write across a page boundary is refused
 *   5. the 8 KB that hold the saved parameters are copied to RAM first and
 *      written back at the end, then compared
 *
 * Run:  make flash TEST=flash_params   then   make monitor  (or picocom 115200)
 * Do not power off during the test (~3 s): if you do, the saved parameters
 * may be lost - save them again from the app (Parameters -> Save to board).
 * Nothing outside the last 8 KB is ever written.
 ***********************************************************************************/
#include "test_console.h"
#include "hal_flash.h"
#include "hal_errno.h"
#include "board.h"

#define WIN_START   BOARD_FLASH_WRITE_START
#define WIN_END     BOARD_FLASH_WRITE_END
#define WIN_SIZE    (WIN_END - WIN_START)          /* 8 KB */
#define FW_CHECK_LEN 0x40000UL                     /* bootloader + firmware: first 256 KB */

static uint8_t g_backup[WIN_SIZE];
static uint8_t g_buf[HAL_FLASH_PAGE_SIZE];

static uint32_t crc32_region(uint32_t addr, uint32_t len, int *err)
{
    uint32_t crc = 0xFFFFFFFFUL;
    for (uint32_t off = 0; off < len; off += sizeof(g_buf))
    {
        uint32_t n = (len - off) < sizeof(g_buf) ? (len - off) : sizeof(g_buf);
        int r = hal_flash_read(addr + off, g_buf, n);
        if (r != 0) { *err = r; return 0; }
        for (uint32_t i = 0; i < n; i++)
        {
            crc ^= g_buf[i];
            for (int k = 0; k < 8; k++)
                crc = (crc & 1U) ? (crc >> 1) ^ 0xEDB88320UL : (crc >> 1);
        }
    }
    return ~crc;
}

static bool region_is(uint32_t addr, uint32_t len, uint8_t (*expect)(uint32_t))
{
    for (uint32_t off = 0; off < len; off += sizeof(g_buf))
    {
        uint32_t n = (len - off) < sizeof(g_buf) ? (len - off) : sizeof(g_buf);
        if (hal_flash_read(addr + off, g_buf, n) != 0)
            return false;
        for (uint32_t i = 0; i < n; i++)
            if (g_buf[i] != expect(addr + off + i))
                return false;
    }
    return true;
}

static uint8_t erased(uint32_t a) { (void)a; return 0xFF; }
static uint8_t pattern(uint32_t a) { return (uint8_t)((a * 31U) ^ (a >> 8) ^ 0x5AU); }

int main(void)
{
    tc_init();
    hal_timer_delay_ms(500);
    tc_print("\r\n==== Lattice hardware test: boot flash (AT25SF161) ====\r\n");

    /* 1. chip ID */
    uint8_t id[3] = { 0, 0, 0 };
    int r = hal_flash_read_id(id);
    tc_print("  chip ID ");
    tc_hex(id[0], 2); tc_print(" "); tc_hex(id[1], 2); tc_print(" "); tc_hex(id[2], 2);
    tc_print("\r\n");
    tc_result(r == 0 && id[0] == 0x1F && id[1] == 0x86 && id[2] == 0x01,
              "flash answers with the AT25SF161 ID 1F 86 01",
              "SPI3 to the boot flash not working (see platform/thejas32/flash.c)");

    /* 2. write window */
    tc_result(!hal_flash_writable(0x0, 16) && !hal_flash_writable(0x40080, 16) &&
              !hal_flash_writable(WIN_START - 1, 2) && !hal_flash_writable(WIN_END, 1) &&
              hal_flash_writable(WIN_START, WIN_SIZE) && !hal_flash_writable(WIN_START, WIN_SIZE + 1),
              "only 0x1FE000-0x1FFFFF is writable", "board.h BOARD_FLASH_WRITE_* changed?");

    /* 3. refused outside the window, firmware untouched */
    int err = 0;
    uint32_t fw_before = crc32_region(0, FW_CHECK_LEN, &err);
    uint8_t junk[16];
    memset(junk, 0, sizeof(junk));
    bool refused = hal_flash_erase_sector(0x0) == -EINVAL &&
                   hal_flash_erase_sector(0x40000) == -EINVAL &&
                   hal_flash_erase_sector(WIN_START - HAL_FLASH_SECTOR_SIZE) == -EINVAL &&
                   hal_flash_erase_sector(WIN_START + 16) == -EINVAL &&       /* not sector aligned */
                   hal_flash_program(0x40080, junk, sizeof(junk)) == -EINVAL &&
                   hal_flash_program(WIN_START - 8, junk, sizeof(junk)) == -EINVAL;
    tc_result(refused, "erase/program outside the window are refused", "do NOT use this build");
    uint32_t fw_after = crc32_region(0, FW_CHECK_LEN, &err);
    tc_print("  firmware area CRC-32 ");
    tc_hex(fw_before, 8); tc_print(" / "); tc_hex(fw_after, 8); tc_print("\r\n");
    tc_result(err == 0 && fw_before == fw_after, "bootloader + firmware area unchanged", "read error or changed");

    /* 4-5. inside the window, with the saved parameters backed up */
    r = hal_flash_read(WIN_START, g_backup, WIN_SIZE);
    tc_result(r == 0, "saved-parameter area copied to RAM", "read failed: stopping here, nothing written");
    if (r != 0)
    {
        tc_summary("flash_params");
        for (;;) { }
    }

    bool ok = true;
    for (uint32_t a = WIN_START; a < WIN_END; a += HAL_FLASH_SECTOR_SIZE)
        ok = ok && hal_flash_erase_sector(a) == 0;
    tc_result(ok && region_is(WIN_START, WIN_SIZE, erased), "erase: 8 KB read back as 0xFF", "erase failed");

    ok = true;
    uint32_t t0 = (uint32_t)hal_time_ms();
    for (uint32_t a = WIN_START; a < WIN_END && ok; a += HAL_FLASH_PAGE_SIZE)
    {
        for (uint32_t i = 0; i < HAL_FLASH_PAGE_SIZE; i++)
            g_buf[i] = pattern(a + i);
        ok = hal_flash_program(a, g_buf, HAL_FLASH_PAGE_SIZE) == 0;
    }
    uint32_t prog_ms = (uint32_t)hal_time_ms() - t0;
    tc_result(ok && region_is(WIN_START, WIN_SIZE, pattern), "program 32 pages + read back match", "program/verify failed");
    tc_print("  programmed 8 KB in "); tc_u32(prog_ms); tc_print(" ms\r\n");

    tc_result(hal_flash_program(WIN_START + HAL_FLASH_PAGE_SIZE - 8, junk, sizeof(junk)) == -EINVAL,
              "a write across a page boundary is refused", NULL);

    /* restore the saved parameters */
    ok = true;
    for (uint32_t a = WIN_START; a < WIN_END; a += HAL_FLASH_SECTOR_SIZE)
        ok = ok && hal_flash_erase_sector(a) == 0;
    for (uint32_t off = 0; off < WIN_SIZE && ok; off += HAL_FLASH_PAGE_SIZE)
    {
        bool blank = true;
        for (uint32_t i = 0; i < HAL_FLASH_PAGE_SIZE; i++)
            if (g_backup[off + i] != 0xFF) { blank = false; break; }
        if (!blank)
            ok = hal_flash_program(WIN_START + off, &g_backup[off], HAL_FLASH_PAGE_SIZE) == 0;
    }
    bool same = ok;
    for (uint32_t off = 0; off < WIN_SIZE && same; off += HAL_FLASH_PAGE_SIZE)
        same = hal_flash_read(WIN_START + off, g_buf, HAL_FLASH_PAGE_SIZE) == 0 &&
               memcmp(g_buf, &g_backup[off], HAL_FLASH_PAGE_SIZE) == 0;
    tc_result(same, "saved parameters written back and verified",
              "re-save them from the app (Parameters -> Save to board)");

    tc_summary("flash_params");
    tc_print("Flash the flight firmware again with: make flash\r\n");
    for (;;) { }
    return 0;
}
