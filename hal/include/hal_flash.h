/***********************************************************************************
 * FILE ID         : hal_flash.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : On-board SPI NOR flash (the chip the firmware boots from)
 *
 * The same chip holds the firmware image (written by `make flash`), so the
 * implementation REFUSES every erase or program outside the board's writable
 * window (BOARD_FLASH_WRITE_START .. BOARD_FLASH_WRITE_END in board.h).  There
 * is deliberately no chip-erase function.  Reads are allowed anywhere.
 *
 * Erase and program block the caller for up to a few hundred ms: call them
 * only while the motors are disarmed.
 ***********************************************************************************/
#pragma once
#include <stdint.h>
#include <stdbool.h>

#define HAL_FLASH_SECTOR_SIZE   4096U
#define HAL_FLASH_PAGE_SIZE     256U

/* Read the 3-byte JEDEC ID (manufacturer, type, capacity). */
int hal_flash_read_id(uint8_t id[3]);

/* Read len bytes from any address. */
int hal_flash_read(uint32_t addr, uint8_t *buf, uint32_t len);

/* Erase the 4 KB sector at addr (must be sector-aligned and inside the
 * writable window).  -EINVAL outside the window, -ETIMEDOUT, -EIO. */
int hal_flash_erase_sector(uint32_t addr);

/* Program len bytes at addr (erased beforehand; must stay inside one 256-byte
 * page and inside the writable window).  Verified by reading back. */
int hal_flash_program(uint32_t addr, const uint8_t *data, uint32_t len);

/* True when [addr, addr + len) lies inside the writable window. */
bool hal_flash_writable(uint32_t addr, uint32_t len);

/* ============================================================================
 * FLIGHT LOG WINDOW (BOARD_FLASH_LOG_START .. BOARD_FLASH_LOG_END)
 *
 * Addresses here are OFFSETS into the log window, so a caller cannot even name
 * a firmware or parameter address; offsets outside the window are refused.
 *
 * These functions never wait for the chip to finish.  program_start and
 * erase_start send the command and return; ask hal_flash_log_busy() on later
 * loop passes.  Each SPI wait inside them gives up after a short fixed number
 * of polls, so a dead SPI controller cannot stop the 500 Hz loop.
 * ========================================================================== */

/* At boot only (may wait up to 1 s if the chip is still erasing after a CPU
 * reset).  -ENODEV if the chip is not the 2 MB AT25SF161 (ID 1F 86 01). */
int hal_flash_log_open(void);

/* True when [offset, offset + len) lies inside the log window. */
bool hal_flash_log_writable(uint32_t offset, uint32_t len);

/* 1 = still programming / erasing, 0 = ready, negative = error. */
int hal_flash_log_busy(void);

/* -EBUSY while the chip is busy. */
int hal_flash_log_read(uint32_t offset, uint8_t *buf, uint32_t len);

/* Start programming (inside one 256-byte page, erased beforehand).  Not
 * verified: read back once hal_flash_log_busy() returns 0. */
int hal_flash_log_program_start(uint32_t offset, const uint8_t *data, uint32_t len);

/* Start erasing one 4 KB sector.  Call only while disarmed. */
int hal_flash_log_erase_start(uint32_t offset);
