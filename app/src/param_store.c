/***********************************************************************************
 * FILE ID         : param_store.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Parameter store in the on-board flash (see param_store.h)
 ***********************************************************************************/

#include "param_store.h"
#include "params.h"
#include "orchestrator.h"

#include "hal_flash.h"
#include "board.h"

#include <string.h>

#define PS_MAGIC            0x3150544CUL    /* "LTP1" little-endian */
#define PS_VERSION          1U
#define PS_HDR_SIZE         16U
#define PS_ENTRY_SIZE       20U             /* name[16] + i32 */
#define PS_MAX_ENTRIES      ((HAL_FLASH_SECTOR_SIZE - PS_HDR_SIZE) / PS_ENTRY_SIZE)
#define PS_CHUNK            48U             /* bytes read at a time */

static const uint32_t g_slot_addr[2] = { BOARD_FLASH_WRITE_START,
                                         BOARD_FLASH_WRITE_START + HAL_FLASH_SECTOR_SIZE };

static pstore_info_t g_info;

/* ============================================================================
 * CRC-32 (IEEE, reflected), byte at a time
 * ========================================================================== */

static uint32_t crc32_update(uint32_t crc, const uint8_t *p, uint32_t n)
{
    crc = ~crc;
    while (n--)
    {
        crc ^= *p++;
        for (int k = 0; k < 8; k++)
            crc = (crc & 1U) ? (crc >> 1) ^ 0xEDB88320UL : (crc >> 1);
    }
    return ~crc;
}

static uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static void wr32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }

/* ============================================================================
 * READING A SLOT
 * ========================================================================== */

typedef struct
{
    bool     valid;
    uint16_t count;
    uint32_t seq;
} slot_t;

/* Check one slot: header sane and CRC-32 over the entries matches. */
static slot_t slot_check(uint8_t slot)
{
    slot_t s = { false, 0, 0 };
    uint8_t hdr[PS_HDR_SIZE];

    if (hal_flash_read(g_slot_addr[slot], hdr, sizeof(hdr)) != 0)
        return s;
    if (rd32(hdr) != PS_MAGIC || rd16(hdr + 4) != PS_VERSION)
        return s;

    uint16_t count = rd16(hdr + 6);
    if (count == 0U || count > PS_MAX_ENTRIES)
        return s;

    uint32_t len = (uint32_t)count * PS_ENTRY_SIZE;
    uint32_t crc = 0;
    uint8_t buf[PS_CHUNK];
    for (uint32_t off = 0; off < len; off += PS_CHUNK)
    {
        uint32_t n = (len - off) < PS_CHUNK ? (len - off) : PS_CHUNK;
        if (hal_flash_read(g_slot_addr[slot] + PS_HDR_SIZE + off, buf, n) != 0)
            return s;
        crc = crc32_update(crc, buf, n);
    }
    if (crc != rd32(hdr + 12))
        return s;

    s.valid = true;
    s.count = count;
    s.seq = rd32(hdr + 8);
    return s;
}

/* Index of the newest good slot, or -1. */
static int newest_slot(slot_t s[2])
{
    s[0] = slot_check(0);
    s[1] = slot_check(1);
    if (s[0].valid && s[1].valid)
        return (int32_t)(s[1].seq - s[0].seq) > 0 ? 1 : 0;   /* wrap-safe */
    if (s[0].valid) return 0;
    if (s[1].valid) return 1;
    return -1;
}

static void refresh_info(void)
{
    slot_t s[2];
    int n = newest_slot(s);
    g_info.saved = (n >= 0);
    g_info.slot  = (n >= 0) ? (uint8_t)n : 0U;
    g_info.seq   = (n >= 0) ? s[n].seq : 0U;
}

/* ============================================================================
 * PUBLIC
 * ========================================================================== */

static pstore_status_t apply_slot(uint8_t slot, uint16_t count)
{
    uint16_t loaded = 0, skipped = 0;

    for (uint16_t i = 0; i < count; i++)
    {
        uint8_t e[PS_ENTRY_SIZE];
        char name[PARAM_NAME_LEN + 1U];

        if (hal_flash_read(g_slot_addr[slot] + PS_HDR_SIZE + (uint32_t)i * PS_ENTRY_SIZE, e, sizeof(e)) != 0)
            return PSTORE_ERR_FLASH;

        memcpy(name, e, PARAM_NAME_LEN);
        name[PARAM_NAME_LEN] = '\0';
        int32_t id = params_find(name);
        if (id < 0)
        {
            skipped++;
            continue;
        }
        params_loading(true);
        (void)params_set((uint16_t)id, (int32_t)rd32(e + PARAM_NAME_LEN), NULL);  /* clamps */
        params_loading(false);
        loaded++;
    }

    g_info.loaded = loaded;
    g_info.skipped = skipped;
    return PSTORE_OK;
}

pstore_status_t param_store_load(void)
{
    if (orchestrator_is_armed())
        return PSTORE_ERR_ARMED;

    slot_t s[2];
    int n = newest_slot(s);
    refresh_info();
    if (n < 0)
        return PSTORE_ERR_NONE;
    return apply_slot((uint8_t)n, s[n].count);
}

void param_store_boot_load(void)
{
    memset(&g_info, 0, sizeof(g_info));
    (void)param_store_load();
}

pstore_status_t param_store_save(void)
{
    if (orchestrator_is_armed())
        return PSTORE_ERR_ARMED;

    slot_t s[2];
    int newest = newest_slot(s);
    uint8_t target = (newest == 0) ? 1U : 0U;       /* never the newest good copy */
    uint32_t seq = (newest >= 0) ? s[newest].seq + 1U : 1U;
    uint16_t count = params_count();
    if (count > PS_MAX_ENTRIES)
        count = (uint16_t)PS_MAX_ENTRIES;

    /* Build the entries page by page; CRC over all of them. */
    uint32_t crc = 0;
    for (uint16_t i = 0; i < count; i++)
    {
        param_info_t pi;
        uint8_t e[PS_ENTRY_SIZE];
        memset(e, 0, sizeof(e));
        (void)params_get(i, &pi);
        strncpy((char *)e, pi.name, PARAM_NAME_LEN);
        wr32(e + PARAM_NAME_LEN, (uint32_t)pi.value);
        crc = crc32_update(crc, e, sizeof(e));
    }

    int ret = hal_flash_erase_sector(g_slot_addr[target]);

    /* Entries first (header last: an interrupted save has no valid magic). */
    uint8_t page[HAL_FLASH_PAGE_SIZE];
    uint32_t len = (uint32_t)count * PS_ENTRY_SIZE;
    for (uint32_t off = 0; ret == 0 && off < len; )
    {
        uint32_t addr = g_slot_addr[target] + PS_HDR_SIZE + off;
        uint32_t room = HAL_FLASH_PAGE_SIZE - (addr % HAL_FLASH_PAGE_SIZE);
        uint32_t n = (len - off) < room ? (len - off) : room;

        for (uint32_t k = 0; k < n; k++)
        {
            uint32_t pos = off + k;                 /* byte in the entry stream */
            param_info_t pi;
            (void)params_get((uint16_t)(pos / PS_ENTRY_SIZE), &pi);
            uint32_t in = pos % PS_ENTRY_SIZE;
            if (in < PARAM_NAME_LEN)
            {
                uint32_t nl = (uint32_t)strlen(pi.name);
                page[k] = (in < nl) ? (uint8_t)pi.name[in] : 0U;
            }
            else
            {
                page[k] = (uint8_t)((uint32_t)pi.value >> (8U * (in - PARAM_NAME_LEN)));
            }
        }
        ret = hal_flash_program(addr, page, n);
        off += n;
    }

    if (ret == 0)
    {
        uint8_t hdr[PS_HDR_SIZE];
        wr32(hdr, PS_MAGIC);
        wr16(hdr + 4, PS_VERSION);
        wr16(hdr + 6, count);
        wr32(hdr + 8, seq);
        wr32(hdr + 12, crc);
        ret = hal_flash_program(g_slot_addr[target], hdr, sizeof(hdr));
    }

    g_info.last_error = (int16_t)ret;
    refresh_info();
    if (ret != 0 || !g_info.saved || g_info.seq != seq)
        return PSTORE_ERR_FLASH;
    return PSTORE_OK;
}

pstore_status_t param_store_erase(void)
{
    if (orchestrator_is_armed())
        return PSTORE_ERR_ARMED;

    int ret = hal_flash_erase_sector(g_slot_addr[0]);
    if (ret == 0)
        ret = hal_flash_erase_sector(g_slot_addr[1]);
    g_info.last_error = (int16_t)ret;
    refresh_info();
    return (ret == 0 && !g_info.saved) ? PSTORE_OK : PSTORE_ERR_FLASH;
}

void param_store_info(pstore_info_t *info)
{
    if (info != NULL)
        *info = g_info;
}
