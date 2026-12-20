/***********************************************************************************
 * FILE ID         : param_store.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Save / load the tuning parameters in the on-board flash
 *
 * Layout (proven on hardware 2026-12-18 by reading the chip back): bootloader
 * 0x000000-0x001FFF, upload header 0x040000, firmware from 0x040080.  The
 * store uses the last two 4 KB sectors, 0x1FE000 and 0x1FF000 - the only
 * addresses hal_flash will ever erase or program.
 *
 * Two slots, written alternately: a save always goes to the slot that does
 * NOT hold the newest good record, so a power cut during a save leaves the
 * previous save intact.  Each record:
 *   magic "LTP1", u16 version, u16 entry count, u32 sequence, u32 CRC-32
 *   then per parameter: char name[16], i32 value (scaled decimal, params.h)
 * Values are matched BY NAME on load: parameters added in a later firmware
 * keep their compiled-in default, removed ones are skipped, and every value
 * is clamped to the current min/max.
 *
 * Save / load / erase block for up to ~0.5 s: disarmed only.
 ***********************************************************************************/
#ifndef LATTICE_PARAM_STORE_H
#define LATTICE_PARAM_STORE_H

#include <stdint.h>
#include <stdbool.h>

typedef enum
{
    PSTORE_OK = 0,
    PSTORE_ERR_ARMED = 2,       /* same code as PARAM_ERR_ARMED     */
    PSTORE_ERR_NONE = 9,        /* nothing saved                    */
    PSTORE_ERR_FLASH = 10,      /* flash erase/program/verify failed */
} pstore_status_t;

typedef struct
{
    bool     saved;             /* a good record exists in flash    */
    uint32_t seq;               /* its sequence number (save count) */
    uint8_t  slot;              /* 0 or 1                           */
    uint16_t loaded;            /* values applied by the last load  */
    uint16_t skipped;           /* names this firmware did not know */
    int16_t  last_error;        /* hal error of the last failure, 0 */
} pstore_info_t;

/* At boot, after params_init(): apply the newest good record, if any. */
void param_store_boot_load(void);

pstore_status_t param_store_save(void);     /* current values -> flash   */
pstore_status_t param_store_load(void);     /* flash -> current values   */
pstore_status_t param_store_erase(void);    /* forget the saved values   */

void param_store_info(pstore_info_t *info);

#endif
