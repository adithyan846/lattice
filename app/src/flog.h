/***********************************************************************************
 * FILE ID         : flog.h
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Flight log in the free part of the boot flash
 *
 * Records 50 samples a second, and every event, from arming until 3 s after
 * disarming.  The log area (board.h, 0x080000-0x1FDFFF) holds 12.2 minutes.
 * Read it over USB with tools/flog_tool.py.
 *
 * WHY 50 Hz
 *   Area / record size: 100 Hz would last 6.1 minutes, less than the 10 needed.
 *   50 Hz shows motion up to 25 Hz: attitude, sticks, and slow rate-loop
 *   oscillation.  It does NOT show motor or prop vibration (50 Hz and above).
 *
 * RULES
 *   - flog_service() never waits for the flash.  It starts at most one flash
 *     command per call and looks at the result in a later call.
 *   - Log full or any flash error: logging stops until the next power-on (or
 *     erase).  Nothing else in the firmware looks at that, so flight goes on.
 *   - Nothing is erased except by flog_erase_all(), and only while disarmed.
 *   - A new log starts in a fresh 4 KB sector.  Sectors that hold earlier logs
 *     are never written again, so a power cut can only hurt the newest record.
 *
 * FORMAT (little-endian).  Each log is a run of 256-byte pages:
 *   page header, 16 bytes
 *     u16 magic 0x314C ("L1"), u16 log number, u16 page number in the log,
 *     u32 time of the first record (ms since power-on), i32 altitude then (cm),
 *     u16 CRC of the 14 bytes before
 *   six records, 40 bytes each, the last two bytes a CRC of the 38 before
 *   sample:  u8 0x53, u8 mode, u16 ms after the page time,
 *            i16 gyro[3] 0.1 dps (calibrated and filtered, as the PID sees it),
 *            i16 accel[3] mg (as read, unfiltered), i16 roll, pitch 0.01 deg,
 *            u16 compass heading 0.01 deg (0xFFFF = none),
 *            8 x 12 bit us: sticks roll, pitch, throttle, yaw, motors 1..4,
 *            i16 altitude minus page altitude (cm), u16 battery mV (0xFFFF = none)
 *            mode: bits 0-2 orchestrator_state_t, 3 airborne, 4 altitude hold,
 *                  5 receiver link, 6 barometer ok, 7 IMU ok
 *   events:  u8 0x45, u8 how many (1..3), then 3 x { u32 time ms, u8 code,
 *            u8 severity, u16 aux, i32 value }
 *   CRC = CRC-16/CCITT-FALSE, as in tune_link.h.
 *   Axes: FRD (x forward, y right, z down).
 ***********************************************************************************/
#ifndef LATTICE_FLOG_H
#define LATTICE_FLOG_H

#include <stdint.h>
#include <stdbool.h>

#define FLOG_RATE_HZ            50U
#define FLOG_PAGE_HEADER_SIZE   16U
#define FLOG_RECORD_SIZE        40U
#define FLOG_RECORDS_PER_PAGE   6U
#define FLOG_NO_BATTERY         0xFFFFU

typedef enum
{
    FLOG_OFF = 0,       /* flog_init() not called                 */
    FLOG_READY,         /* waiting for arming                     */
    FLOG_RECORDING,
    FLOG_FULL,          /* no room: download, then erase          */
    FLOG_FAILED,        /* flash error, see last_error            */
    FLOG_ERASING,
} flog_state_t;

typedef struct
{
    flog_state_t state;
    int          last_error;        /* negative errno of the failure, 0 = none */
    uint16_t     log_number;        /* newest log                              */
    uint32_t     free_bytes;
    uint32_t     records;           /* written and verified since power-on     */
    uint32_t     dropped;           /* records lost: flash too slow            */
    uint32_t     service_us_max;    /* longest flog_service() since power-on   */
} flog_status_t;

/* Once at boot, before the main loop, motors disarmed: finds the end of the
 * earlier logs.  Reads only, about 400 short reads. */
void flog_init(void);

/* Every main-loop pass, after orchestrator_step(). */
void flog_service(void);

/* Start erasing every log (about 40 s in the background).  False if armed,
 * recording or not initialised.  Arming stops it after the current sector. */
bool flog_erase_all(void);

/* Record while disarmed too, for bench tests. */
void flog_bench_record(bool on);

/* For a future battery sensor; until it is called the log says "none". */
void flog_set_battery_mv(uint16_t mv);

void flog_get_status(flog_status_t *status);

#endif
