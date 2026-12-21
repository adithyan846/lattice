/***********************************************************************************
 * FILE ID         : test_param_store.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of app/src/param_store.c against a 2 MB flash fake
 *                   with NOR semantics, the 8 KB write window and power cuts.
 ***********************************************************************************/
#include "test.h"
#include "fake_hal.h"
#include "fake_orchestrator.h"
#include "params.h"
#include "param_store.h"
#include "board.h"
#include "hal_flash.h"

static uint8_t g_firmware_copy[BOARD_FLASH_WRITE_START];

static void setup(void)
{
    fake_flash_reset();
    fake_orch_reset();
    params_init();
    memcpy(g_firmware_copy, fake_flash_mem(), sizeof(g_firmware_copy));
    param_store_boot_load();
}

static void set(const char *name, int32_t v)
{
    int32_t applied;
    CHECK_EQ(params_set((uint16_t)params_find(name), v, &applied), PARAM_OK);
}

static int32_t get(const char *name)
{
    param_info_t pi;
    params_get((uint16_t)params_find(name), &pi);
    return pi.value;
}

static void firmware_untouched(void)
{
    CHECK(memcmp(g_firmware_copy, fake_flash_mem(), sizeof(g_firmware_copy)) == 0);
    CHECK_EQ(fake_flash_writes_outside_window(), 0);
}

static void test_nothing_saved(void)
{
    setup();
    pstore_info_t info;
    param_store_info(&info);
    CHECK(!info.saved);
    CHECK_EQ(param_store_load(), PSTORE_ERR_NONE);
}

static void test_save_load_roundtrip(void)
{
    setup();
    set("ITERM_TAKEOFF", 40);
    set("RATE_ROLL_D", 210);
    set("ACC_TRIM_PITCH", -40);
    CHECK_EQ(param_store_save(), PSTORE_OK);
    pstore_info_t info;
    param_store_info(&info);
    CHECK(info.saved);
    CHECK_EQ(info.seq, 1);

    /* "power cycle": defaults back, then the boot load */
    fake_orch_reset();
    CHECK_EQ(get("ITERM_TAKEOFF"), 25);
    param_store_boot_load();
    param_store_info(&info);
    CHECK_EQ(info.loaded, 30);
    CHECK_EQ(info.skipped, 0);
    CHECK_EQ(get("ITERM_TAKEOFF"), 40);
    CHECK_EQ(get("RATE_ROLL_D"), 210);
    CHECK_EQ(get("ACC_TRIM_PITCH"), -40);
    firmware_untouched();
}

static void test_alternates_slots(void)
{
    setup();
    pstore_info_t info;
    for (uint32_t n = 1; n <= 5; n++)
    {
        set("ITERM_TAKEOFF", (int32_t)(30 + n));
        CHECK_EQ(param_store_save(), PSTORE_OK);
        param_store_info(&info);
        CHECK_EQ(info.seq, n);
        CHECK_EQ(info.slot, (n - 1U) % 2U);       /* never overwrites the newest copy */
    }
    fake_orch_reset();
    CHECK_EQ(param_store_load(), PSTORE_OK);
    CHECK_EQ(get("ITERM_TAKEOFF"), 35);
    firmware_untouched();
}

static void test_power_cut_keeps_previous(void)
{
    setup();
    set("ITERM_TAKEOFF", 40);
    CHECK_EQ(param_store_save(), PSTORE_OK);          /* good copy, seq 1 */
    for (int32_t cut = 0; cut < 30 * 20 + 16; cut += 37)
    {
        set("ITERM_TAKEOFF", 60);
        fake_flash_fail_after_bytes(cut);             /* power lost mid-save */
        CHECK_EQ(param_store_save(), PSTORE_ERR_FLASH);
        fake_flash_fail_after_bytes(-1);
        fake_orch_reset();
        CHECK_EQ(param_store_load(), PSTORE_OK);
        CHECK_EQ(get("ITERM_TAKEOFF"), 40);           /* the old copy wins */
    }
    firmware_untouched();
}

static void test_corruption_detected(void)
{
    setup();
    set("ITERM_TAKEOFF", 40);
    CHECK_EQ(param_store_save(), PSTORE_OK);          /* slot 0, seq 1 */
    set("ITERM_TAKEOFF", 50);
    CHECK_EQ(param_store_save(), PSTORE_OK);          /* slot 1, seq 2 */
    /* flip a bit in the newest copy's entries: its CRC fails, slot 0 is used */
    fake_flash_mem()[BOARD_FLASH_WRITE_START + HAL_FLASH_SECTOR_SIZE + 16 + 5] ^= 0x01;
    fake_orch_reset();
    CHECK_EQ(param_store_load(), PSTORE_OK);
    CHECK_EQ(get("ITERM_TAKEOFF"), 40);
    pstore_info_t info;
    param_store_info(&info);
    CHECK_EQ(info.slot, 0);
    CHECK_EQ(info.seq, 1);
}

static void test_unknown_names_skipped(void)
{
    setup();
    CHECK_EQ(param_store_save(), PSTORE_OK);
    /* A record saved by another firmware version: rename entry 0 to a name
     * this firmware does not know and give it a correct CRC. */
    uint8_t *rec = &fake_flash_mem()[BOARD_FLASH_WRITE_START];
    rec[16] = 'X';                                   /* name of entry 0 */
    /* recompute the CRC-32 over the entries (count * 20 bytes) */
    uint16_t count = (uint16_t)(rec[6] | (rec[7] << 8));
    uint32_t crc = 0xFFFFFFFFUL;
    for (uint32_t i = 0; i < (uint32_t)count * 20U; i++)
    {
        crc ^= rec[16 + i];
        for (int k = 0; k < 8; k++)
            crc = (crc & 1U) ? (crc >> 1) ^ 0xEDB88320UL : (crc >> 1);
    }
    crc = ~crc;
    rec[12] = (uint8_t)crc; rec[13] = (uint8_t)(crc >> 8);   /* edit the fake's memory directly */
    rec[14] = (uint8_t)(crc >> 16); rec[15] = (uint8_t)(crc >> 24);

    fake_orch_reset();
    CHECK_EQ(param_store_load(), PSTORE_OK);
    pstore_info_t info;
    param_store_info(&info);
    CHECK_EQ(info.loaded, 29);
    CHECK_EQ(info.skipped, 1);
}

static void test_armed_refused(void)
{
    setup();
    g_fake_orch.state = ORCH_STATE_ARMED;
    uint32_t erases = fake_flash_erase_count();
    CHECK_EQ(param_store_save(), PSTORE_ERR_ARMED);
    CHECK_EQ(param_store_load(), PSTORE_ERR_ARMED);
    CHECK_EQ(param_store_erase(), PSTORE_ERR_ARMED);
    CHECK_EQ(fake_flash_erase_count(), erases);       /* flash not touched */
}

static void test_erase(void)
{
    setup();
    CHECK_EQ(param_store_save(), PSTORE_OK);
    CHECK_EQ(param_store_save(), PSTORE_OK);
    CHECK_EQ(param_store_erase(), PSTORE_OK);
    pstore_info_t info;
    param_store_info(&info);
    CHECK(!info.saved);
    CHECK_EQ(param_store_load(), PSTORE_ERR_NONE);
    firmware_untouched();
}

static void test_erase_failure_reported(void)
{
    setup();
    fake_flash_fail_erase(true);
    CHECK_EQ(param_store_save(), PSTORE_ERR_FLASH);
    pstore_info_t info;
    param_store_info(&info);
    CHECK(info.last_error != 0);
    fake_flash_fail_erase(false);
}

int main(void)
{
    RUN(test_nothing_saved);
    RUN(test_save_load_roundtrip);
    RUN(test_alternates_slots);
    RUN(test_power_cut_keeps_previous);
    RUN(test_corruption_detected);
    RUN(test_unknown_names_skipped);
    RUN(test_armed_refused);
    RUN(test_erase);
    RUN(test_erase_failure_reported);
    TEST_MAIN_END();
}
