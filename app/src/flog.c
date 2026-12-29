/***********************************************************************************
 * FILE ID         : flog.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Flight log in the boot flash (see flog.h)
 *
 * Two halves joined by a RAM queue:
 *   capture()     every 20 ms puts a sample in the queue, and new events
 *   write_step()  takes one record at a time to the flash:
 *                 start programming -> chip ready? -> read back and compare
 * The queue covers 0.6 s, so a slow flash command never holds up the sampling.
 ***********************************************************************************/

#include "flog.h"
#include "events.h"
#include "orchestrator.h"

#include "board.h"
#include "hal_errno.h"
#include "hal_flash.h"
#include "hal_timer.h"
#include "ibus.h"
#include "imu.h"

#include <stddef.h>
#include <string.h>

#define SECTORS             (BOARD_FLASH_LOG_SIZE / HAL_FLASH_SECTOR_SIZE)
#define PAGE_MAGIC          0x314CU
#define REC_SAMPLE          0x53U
#define REC_EVENTS          0x45U
#define EVENTS_PER_RECORD   3U

#define SAMPLE_PERIOD_US    (1000000U / FLOG_RATE_HZ)
#define TAIL_US             3000000U    /* keep recording after disarming     */
#define PROGRAM_TIMEOUT_US  20000U      /* datasheet max 1.8 ms (flash.c)     */
#define ERASE_TIMEOUT_US    1000000U    /* datasheet max 220 ms               */
#define QUEUE_LEN           32U         /* power of two                       */
#define DIRTY_SECTOR_TRIES  4U          /* bounds the reading in flog_init()  */

_Static_assert(FLOG_PAGE_HEADER_SIZE + FLOG_RECORDS_PER_PAGE * FLOG_RECORD_SIZE ==
               HAL_FLASH_PAGE_SIZE, "a page must be exactly full");

typedef struct
{
    uint32_t time_ms;
    int32_t  altitude_cm;
    uint8_t  data[FLOG_RECORD_SIZE];
} queued_t;

typedef enum { OP_NONE = 0, OP_BUSY, OP_VERIFY } op_t;

static struct
{
    flog_state_t state;
    int          last_error;
    bool         bench;
    uint16_t     battery_mv;

    /* capture */
    uint32_t     next_sample_us;
    uint32_t     last_armed_us;
    bool         closing;           /* tail over: write the queue, then stop */
    uint16_t     event_seen;        /* newest event already in a log         */
    queued_t     queue[QUEUE_LEN];
    uint32_t     head, tail;

    /* writing */
    uint32_t     offset;            /* next free byte of the log window */
    uint16_t     log_number;
    uint16_t     page_number;
    uint32_t     page_ms;
    int32_t      page_altitude_cm;
    op_t         op;
    uint32_t     op_start_us;
    uint8_t      buf[FLOG_PAGE_HEADER_SIZE + FLOG_RECORD_SIZE];
    uint32_t     buf_len;

    /* erasing, from the last sector down to the first */
    uint32_t     erase_sector;
    uint32_t     erase_checked;     /* bytes of it read back as erased */

    uint32_t     records, dropped, service_us_max;
} g;

/* ============================================================================
 * SMALL HELPERS
 * ========================================================================== */

static uint16_t crc16(const uint8_t *p, uint32_t n)
{
    uint16_t crc = 0xFFFFU;
    while (n--)
    {
        crc ^= (uint16_t)((uint16_t)*p++ << 8);
        for (int k = 0; k < 8; k++)
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
    }
    return crc;
}

static void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wr32(uint8_t *p, uint32_t v) { wr16(p, (uint16_t)v); wr16(p + 2, (uint16_t)(v >> 16)); }
static uint16_t rd16(const uint8_t *p)   { return (uint16_t)(p[0] | (p[1] << 8)); }

static int16_t sat16(int64_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (int16_t)v;
}

static int16_t fix_to_i16(fix16_t v, int32_t scale)
{
    return sat16(((int64_t)v * scale + 32768) >> 16);
}

static bool all_erased(const uint8_t *p, uint32_t n)
{
    while (n--)
        if (*p++ != 0xFFU)
            return false;
    return true;
}

/* Logging ends here; the rest of the firmware does not depend on it. */
static void stop(flog_state_t state, int error)
{
    /* The sector of a failed write may hold anything: never write there again. */
    if (state == FLOG_FAILED && g.state == FLOG_RECORDING)
        g.offset = (g.offset / HAL_FLASH_SECTOR_SIZE + 1U) * HAL_FLASH_SECTOR_SIZE;
    g.state = state;
    if (error != 0)
        g.last_error = error;
    g.op = OP_NONE;
    g.tail = g.head;
}

static void ready_or_full(void)
{
    g.op = OP_NONE;
    g.state = g.offset < BOARD_FLASH_LOG_SIZE ? FLOG_READY : FLOG_FULL;
}

/* ============================================================================
 * FINDING THE END OF THE EARLIER LOGS (boot)
 * ========================================================================== */

static int sector_is_erased(uint32_t sector, bool *erased)
{
    uint8_t b[64];
    *erased = true;
    for (uint32_t i = 0; *erased && i < HAL_FLASH_SECTOR_SIZE; i += sizeof(b))
    {
        int ret = hal_flash_log_read(sector * HAL_FLASH_SECTOR_SIZE + i, b, sizeof(b));
        if (ret != 0)
            return ret;
        *erased = all_erased(b, sizeof(b));
    }
    return 0;
}

/* Every log starts at a sector and has no holes, so a sector is in use when
 * its first bytes are not erased. */
static int find_end(void)
{
    uint32_t next = 0;
    for (uint32_t s = 0; s < SECTORS; s++)
    {
        uint8_t h[FLOG_PAGE_HEADER_SIZE];
        int ret = hal_flash_log_read(s * HAL_FLASH_SECTOR_SIZE, h, sizeof(h));
        if (ret != 0)
            return ret;
        if (all_erased(h, sizeof(h)))
            continue;
        next = s + 1U;
        if (rd16(h) == PAGE_MAGIC && rd16(h + 14) == crc16(h, 14) && rd16(h + 2) > g.log_number)
            g.log_number = rd16(h + 2);
    }

    /* A power cut during the very first write, or during an erase, can leave a
     * sector that only looks free: check all of it, else use the next one. */
    for (uint32_t tries = 0; next < SECTORS; tries++, next++)
    {
        bool erased;
        int ret = sector_is_erased(next, &erased);
        if (ret != 0)
            return ret;
        if (erased)
            break;
        if (tries + 1U >= DIRTY_SECTOR_TRIES)
            next = SECTORS - 1U;            /* unknown data: ask for an erase */
    }
    g.offset = next * HAL_FLASH_SECTOR_SIZE;
    return 0;
}

void flog_init(void)
{
    if (orchestrator_is_armed())
        return;
    memset(&g, 0, sizeof(g));
    g.battery_mv = FLOG_NO_BATTERY;

    int ret = hal_flash_log_open();
    if (ret == 0)
        ret = find_end();
    if (ret != 0)
        stop(FLOG_FAILED, ret);
    else
        ready_or_full();
}

/* ============================================================================
 * CAPTURE: flight data -> queue
 * ========================================================================== */

static queued_t *queue_slot(uint32_t time_ms, int32_t altitude_cm)
{
    if (g.head - g.tail >= QUEUE_LEN)
        return NULL;
    queued_t *q = &g.queue[g.head % QUEUE_LEN];
    memset(q, 0, sizeof(*q));
    q->time_ms = time_ms;
    q->altitude_cm = altitude_cm;
    return q;
}

/* 12-bit values, two in three bytes */
static void pack12(uint8_t *out, const uint16_t *v, uint32_t count)
{
    for (uint32_t i = 0; i < count; i += 2U, out += 3)
    {
        uint32_t a = v[i] > 4095U ? 4095U : v[i];
        uint32_t b = v[i + 1U] > 4095U ? 4095U : v[i + 1U];
        out[0] = (uint8_t)a;
        out[1] = (uint8_t)((a >> 8) | (b << 4));
        out[2] = (uint8_t)(b >> 4);
    }
}

static void capture_sample(uint32_t now_ms)
{
    static const uint8_t stick[4] = { IBUS_CH_ROLL, IBUS_CH_PITCH, IBUS_CH_THROTTLE, IBUS_CH_YAW };
    orchestrator_status_t st;
    orchestrator_tuning_t tu;
    imu_data_t imu;
    uint16_t us[8];

    orchestrator_get_status(&st);
    queued_t *q = queue_slot(now_ms, st.altitude_cm);
    if (q == NULL)
    {
        g.dropped++;
        return;
    }
    orchestrator_get_tuning(&tu);
    if (!imu_get_latest(&imu))
        memset(&imu, 0, sizeof(imu));

    uint8_t *d = q->data;
    d[0] = REC_SAMPLE;
    d[1] = (uint8_t)(((uint32_t)st.state & 7U) |
                     (orchestrator_is_airborne() ? 0x08U : 0U) |
                     (st.alt_hold ? 0x10U : 0U) |
                     (st.rc_ok    ? 0x20U : 0U) |
                     (st.baro_ok  ? 0x40U : 0U) |
                     (st.imu_ok   ? 0x80U : 0U));
    for (uint32_t a = 0; a < 3U; a++)
    {
        wr16(d + 4 + 2U * a, (uint16_t)fix_to_i16(tu.gyro[a], 10));
        wr16(d + 10 + 2U * a, (uint16_t)sat16(imu.accel_mg[a]));
    }
    wr16(d + 16, (uint16_t)fix_to_i16(st.roll_deg, 100));
    wr16(d + 18, (uint16_t)fix_to_i16(st.pitch_deg, 100));
    wr16(d + 20, st.compass_valid ? (uint16_t)st.compass_heading_cdeg : 0xFFFFU);
    for (uint32_t i = 0; i < 4U; i++)
    {
        us[i] = ibus_read_channel(stick[i]);
        us[4U + i] = st.applied_us[i];
    }
    pack12(d + 22, us, 8);
    wr16(d + 36, g.battery_mv);
    g.head++;
}

static uint16_t next_event(uint16_t seq)
{
    return seq == 0xFFFFU ? 1U : (uint16_t)(seq + 1U);     /* 0 means "none" */
}

/* Every event once, also those from before arming that are still in the ring.
 * With the queue full they stay in the ring and are taken on a later pass. */
static void capture_events(uint32_t now_ms, int32_t altitude_cm)
{
    while (g.event_seen != events_latest())
    {
        queued_t *q = queue_slot(now_ms, altitude_cm);
        if (q == NULL)
            return;
        uint8_t n = 0;
        while (n < EVENTS_PER_RECORD && g.event_seen != events_latest())
        {
            event_t e;
            g.event_seen = next_event(g.event_seen);
            if (!events_get(g.event_seen, &e))
            {
                /* overwritten: jump to the oldest one the ring still has */
                uint16_t behind = (uint16_t)(events_latest() - g.event_seen);
                if (behind >= EVENTS_RING_SIZE)
                    g.event_seen = (uint16_t)(events_latest() - EVENTS_RING_SIZE);
                continue;
            }
            uint8_t *d = q->data + 2 + 12U * n++;
            wr32(d, e.time_ms);
            d[4] = e.code;
            d[5] = e.severity;
            wr16(d + 6, e.aux);
            wr32(d + 8, (uint32_t)e.value);
        }
        if (n == 0U)
            return;
        q->data[0] = REC_EVENTS;
        q->data[1] = n;
        g.head++;
    }
}

static void capture(uint32_t now_us, bool record)
{
    if (g.state == FLOG_READY && record)
    {
        g.state = FLOG_RECORDING;
        g.log_number++;
        g.page_number = 0;
        g.closing = false;
        g.next_sample_us = now_us;
    }
    if (g.state != FLOG_RECORDING || g.closing)
        return;

    if (record)
        g.last_armed_us = now_us;
    else if ((uint32_t)(now_us - g.last_armed_us) >= TAIL_US)
    {
        g.closing = true;
        return;
    }

    if ((int32_t)(now_us - g.next_sample_us) < 0)
        return;
    g.next_sample_us += SAMPLE_PERIOD_US;
    if ((int32_t)(now_us - g.next_sample_us) >= 0)      /* was held up: no burst */
        g.next_sample_us = now_us + SAMPLE_PERIOD_US;

    uint32_t now_ms = (uint32_t)hal_time_ms();
    if (g.event_seen != events_latest())
    {
        orchestrator_status_t st;
        orchestrator_get_status(&st);
        capture_events(now_ms, st.altitude_cm);
    }
    capture_sample(now_ms);
}

/* ============================================================================
 * WRITING: queue -> flash, at most one command per call
 * ========================================================================== */

static void write_start(uint32_t now_us)
{
    if (g.offset >= BOARD_FLASH_LOG_SIZE)
    {
        stop(FLOG_FULL, 0);
        return;
    }

    queued_t *q = &g.queue[g.tail % QUEUE_LEN];
    uint8_t *rec = g.buf;
    if (g.offset % HAL_FLASH_PAGE_SIZE == 0U)
    {
        g.page_ms = q->time_ms;
        g.page_altitude_cm = q->altitude_cm;
        wr16(g.buf, PAGE_MAGIC);
        wr16(g.buf + 2, g.log_number);
        wr16(g.buf + 4, g.page_number++);
        wr32(g.buf + 6, g.page_ms);
        wr32(g.buf + 10, (uint32_t)g.page_altitude_cm);
        wr16(g.buf + 14, crc16(g.buf, 14));
        rec += FLOG_PAGE_HEADER_SIZE;
    }
    if (q->data[0] == REC_SAMPLE)
    {
        uint32_t ms = q->time_ms - g.page_ms;
        wr16(q->data + 2, ms > 0xFFFFU ? 0xFFFFU : (uint16_t)ms);
        wr16(q->data + 34, (uint16_t)sat16((int64_t)q->altitude_cm - g.page_altitude_cm));
    }
    wr16(q->data + 38, crc16(q->data, 38));
    memcpy(rec, q->data, FLOG_RECORD_SIZE);
    g.buf_len = (uint32_t)(rec - g.buf) + FLOG_RECORD_SIZE;
    g.tail++;

    int ret = hal_flash_log_program_start(g.offset, g.buf, g.buf_len);
    if (ret != 0)
    {
        stop(FLOG_FAILED, ret);
        return;
    }
    g.op = OP_BUSY;
    g.op_start_us = now_us;
}

/* True once the chip has finished; stops logging if it never does. */
static bool chip_done(uint32_t now_us, uint32_t timeout_us)
{
    int busy = hal_flash_log_busy();
    if (busy == 0)
        return true;
    if (busy < 0)
        stop(FLOG_FAILED, busy);
    else if ((uint32_t)(now_us - g.op_start_us) > timeout_us)
        stop(FLOG_FAILED, -ETIMEDOUT);
    return false;
}

static void write_step(uint32_t now_us)
{
    switch (g.op)
    {
    case OP_NONE:
        if (g.head != g.tail)
            write_start(now_us);
        else if (g.closing)
        {
            /* The next log starts in a fresh sector. */
            g.offset = (g.offset + HAL_FLASH_SECTOR_SIZE - 1U) & ~(HAL_FLASH_SECTOR_SIZE - 1U);
            ready_or_full();
        }
        break;

    case OP_BUSY:
        if (chip_done(now_us, PROGRAM_TIMEOUT_US))
            g.op = OP_VERIFY;
        break;

    case OP_VERIFY:
    {
        uint8_t back[sizeof(g.buf)];
        int ret = hal_flash_log_read(g.offset, back, g.buf_len);
        if (ret == 0 && memcmp(back, g.buf, g.buf_len) != 0)
            ret = -EIO;
        if (ret != 0)
        {
            stop(FLOG_FAILED, ret);
            break;
        }
        g.offset += g.buf_len;
        g.records++;
        g.op = OP_NONE;
        break;
    }
    }
}

/* ============================================================================
 * ERASING
 *
 * From the last sector to the first: if it is interrupted (arming, power cut),
 * the logs that are left are complete at the start of the area and everything
 * after them is free.
 * ========================================================================== */

bool flog_erase_all(void)
{
    if (orchestrator_is_armed() || g.bench ||
        (g.state != FLOG_READY && g.state != FLOG_FULL && g.state != FLOG_FAILED))
        return false;
    if (hal_flash_log_open() != 0)      /* wrong or dead chip: do not touch it */
        return false;
    g.state = FLOG_ERASING;
    g.op = OP_NONE;
    g.erase_sector = SECTORS - 1U;
    return true;
}

static void erase_step(uint32_t now_us, bool armed)
{
    uint32_t start = g.erase_sector * HAL_FLASH_SECTOR_SIZE;

    switch (g.op)
    {
    case OP_NONE:
    {
        if (armed)
        {
            /* Sectors above this one are erased and checked. */
            uint32_t free_from = start + HAL_FLASH_SECTOR_SIZE;
            if (free_from < g.offset)
                g.offset = free_from;
            ready_or_full();
            break;
        }
        int ret = hal_flash_log_erase_start(start);
        if (ret != 0)
        {
            stop(FLOG_FAILED, ret);
            break;
        }
        g.op = OP_BUSY;
        g.op_start_us = now_us;
        g.erase_checked = 0;
        break;
    }

    case OP_BUSY:
        if (chip_done(now_us, ERASE_TIMEOUT_US))
            g.op = OP_VERIFY;
        break;

    case OP_VERIFY:
    {
        uint8_t b[256];
        uint32_t n = armed ? 64U : sizeof(b);       /* short passes when armed */
        if (n > HAL_FLASH_SECTOR_SIZE - g.erase_checked)
            n = HAL_FLASH_SECTOR_SIZE - g.erase_checked;
        int ret = hal_flash_log_read(start + g.erase_checked, b, n);
        if (ret == 0 && !all_erased(b, n))
            ret = -EIO;
        if (ret != 0)
        {
            stop(FLOG_FAILED, ret);
            break;
        }
        g.erase_checked += n;
        if (g.erase_checked < HAL_FLASH_SECTOR_SIZE)
            break;
        g.op = OP_NONE;
        if (g.erase_sector > 0U)
            g.erase_sector--;
        else
        {
            g.offset = 0;
            g.log_number = 0;
            g.last_error = 0;
            ready_or_full();
        }
        break;
    }
    }
}

/* ============================================================================
 * PUBLIC
 * ========================================================================== */

void flog_service(void)
{
    if (g.state == FLOG_OFF || g.state == FLOG_FAILED)
        return;

    uint32_t now_us = hal_time_us();
    bool armed = orchestrator_is_armed();

    capture(now_us, armed || g.bench);
    if (g.state == FLOG_RECORDING)
        write_step(now_us);
    else if (g.state == FLOG_ERASING)
        erase_step(now_us, armed);

    uint32_t took = hal_time_us() - now_us;
    if (took > g.service_us_max)
        g.service_us_max = took;
}

void flog_bench_record(bool on)
{
    g.bench = on;
}

void flog_set_battery_mv(uint16_t mv)
{
    g.battery_mv = mv;
}

void flog_get_status(flog_status_t *status)
{
    if (status == NULL)
        return;
    status->state = g.state;
    status->last_error = g.last_error;
    status->log_number = g.log_number;
    status->free_bytes = BOARD_FLASH_LOG_SIZE - g.offset;
    status->records = g.records;
    status->dropped = g.dropped;
    status->service_us_max = g.service_us_max;
}
