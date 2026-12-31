/***********************************************************************************
 * FILE ID         : tune_link.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : PID tuner / ground-station link (protocol in tune_link.h)
 *
 * Everything goes out through hal_uart_write_nb(): a frame is queued whole or
 * not at all, and the UART poller sends it in the loop's idle time.  Nothing
 * here waits for the UART, so the control loop timing is unaffected.
 *
 * TWO PORTS, BOTH AT ONCE
 *   ESP  = the ESP32 Wi-Fi bridge and flight logger, on I2C or a UART
 *          (board/ports.h; esp_link.h moves the bytes).
 *          Heartbeats and events always go here (the logger must see the
 *          whole timeline); samples while it is alive (pinged in the last 3 s).
 *   USB  = UART0, 115200: the ARIES's own USB port, shared with the console
 *          and the text GCS link.  Silent until the app sends a valid frame;
 *          then heartbeats, events and samples (max 100 Hz) until it has been
 *          quiet for 3 s.  gcs_link hands over the bytes of binary frames
 *          (0xA5 never appears in its ASCII commands) and pauses its text.
 *   Replies go to the port the request came from.  Each port has its own
 *   sample rate (its own STREAM command; USB at most 100 Hz), so the ESP32
 *   logger and the app never fight over it.
 ***********************************************************************************/

#include "tune_link.h"
#include "esp_link.h"
#include "params.h"
#include "param_store.h"
#include "events.h"
#include "mavlink_out.h"
#include "orchestrator.h"

#include "hal_timer.h"
#include "hal_uart.h"
#include "hal_flash.h"
#include "board.h"

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#define TL_UART_USB             HAL_UART_0
#define TL_PROTO_VERSION        3U          /* 2: events, two ports; 3: link from power-on, TEXT */

#define TL_SYNC1                0xA5U
#define TL_SYNC2                0x5AU
#define TL_MAX_PAYLOAD          64U

#define TL_HB_PERIOD_MS         200U
#define TL_PC_TIMEOUT_MS        3000U
#define TL_LOOP_HZ              500U
#define TL_MAX_STREAM_HZ        ESP_LINK_MAX_STREAM_HZ
#define TL_USB_MAX_STREAM_HZ    100U
#define TL_EVENTS_PER_PASS      2U
#define TL_DROP_EVENT_MS        5000U

#define TL_STATE_NOT_SAFE       5U          /* after orchestrator_state_t values */
#define TL_STATUS_NOT_RUNNING   4U          /* ACK: flight control not started  */
#define TL_STATE_STARTING       6U          /* self-test running, flight control not yet */
#define TL_STATUS_STARTING      11U         /* ACK: wait, the self-test is still running */
#define TL_TEXT_MAX             60U         /* chars per TEXT frame                       */
#define TL_STARTUP_POLL_MS      1U          /* service the link this often in the self-test */

/* UART0 queue limits (bytes already waiting).  A console message on UART0
 * waits for the queue first: 160 bytes = 14 ms worst case, only right after
 * a request; telemetry is queued only when it is almost empty. */
#define TL_USB_QUEUE_REPLY      160U
#define TL_USB_QUEUE_STREAM     16U

/* MAVLink comes last on UART2: it is queued only behind at most this many
 * waiting bytes, so log and tuning data always find room for themselves. */
#define TL_MAVLINK_QUEUE        16U

/* The parameter list and events are sent again next pass when they do not
 * fit; samples and heartbeats are lost.  So on UART2 the first two wait above
 * this level: of the 1024 byte queue, 256 stay free for a sample, a heartbeat,
 * a reply and one MAVLink packet already waiting. */
#define TL_RETRY_QUEUE          768U

enum
{
    TL_HEARTBEAT    = 0x01,
    TL_SAMPLE       = 0x02,
    TL_EVENT        = 0x03,
    TL_TEXT         = 0x04,
    TL_MAVLINK      = 0x05,
    TL_PARAM        = 0x10,
    TL_ACK          = 0x11,
    TL_FLASH_INFO_R = 0x20,
    TL_FLASH_DATA   = 0x21,
    TL_STORE_STATUS = 0x22,

    TL_PING         = 0x81,
    TL_PARAM_LIST   = 0x82,
    TL_PARAM_GET    = 0x83,
    TL_PARAM_SET    = 0x84,
    TL_STREAM       = 0x85,
    TL_PARAM_RESET  = 0x86,
    TL_LEVEL_CAL    = 0x87,
    TL_PARAM_SAVE   = 0x88,
    TL_PARAM_LOAD   = 0x89,
    TL_PARAM_ERASE  = 0x8A,
    TL_STORE_GET    = 0x8B,
    TL_EVENTS_GET   = 0x8C,
    TL_MAVLINK_ON   = 0x8D,
    TL_FLASH_INFO   = 0x90,
    TL_FLASH_READ   = 0x91,
};

/* ACK status for LEVEL_CAL (id 0 = start reply, id 1 = result) */
#define TL_LEVEL_MOVED          5U
#define TL_LEVEL_TILTED         6U
#define TL_LEVEL_NO_IMU         7U
#define TL_LEVEL_ABORTED        8U

enum { P_ESP = 0, P_USB = 1, P_COUNT = 2 };

enum { RX_SYNC1, RX_SYNC2, RX_TYPE, RX_LEN, RX_PAYLOAD, RX_CRC1, RX_CRC2 };

typedef struct
{
    uint8_t  state;
    uint8_t  type;
    uint8_t  len;
    uint8_t  pos;
    uint16_t crc;
    uint8_t  buf[TL_MAX_PAYLOAD];
} rx_t;

typedef struct
{
    rx_t     rx;
    uint32_t last_rx_ms;
    bool     alive;                 /* a valid frame in the last 3 s */
    int32_t  list_next;             /* PARAM_LIST progress, -1 = idle */
    uint16_t ev_sent;               /* last event seq sent to this port */
    uint32_t last_sample_count;
    uint16_t stream_hz;             /* this port's sample rate, 0 = off */
    uint32_t stream_div;            /* control ticks per sample          */
} port_t;

static struct
{
    bool     initialised;
    bool     not_safe;              /* self-test failed: no flight control */
    bool     starting;              /* self-test still running              */
    uint8_t  startup_step;          /* which check (1 ESC .. 6 motors, 7 done) */
    uint8_t  fail_mask;             /* TL_FAIL_* of the self-test           */
    uint32_t last_poll_ms;

    /* console text -> TEXT frames */
    char     text[TL_TEXT_MAX];
    uint8_t  text_len;
    bool     text_cr;               /* a bare CR came: the next char decides */
    bool     text_open;             /* last TEXT frame said "continued"       */

    port_t   port[P_COUNT];
    uint8_t  reply;                 /* port of the request being handled    */
    uint16_t rx_bad;

    /* transmit */
    uint8_t  tx[6U + TL_MAX_PAYLOAD];
    uint8_t  tx_len;
    uint16_t tx_dropped;
    uint16_t drops_reported;
    uint32_t last_drop_event_ms;

    uint32_t last_hb_ms;
    uint16_t tick_us_max;           /* as in the last heartbeat (reading it resets it) */

    bool     mavlink_on;            /* the ESP32 asked for MAVLink in the last 3 s */
    uint32_t mavlink_ms;

    uint32_t level_seq;             /* last calibration result reported */
    uint8_t  level_pending;         /* 0 none, 1 ACK, 2 roll trim, 3 pitch trim */
    uint8_t  level_status;
    uint8_t  level_port;            /* who asked (stick command: USB if active, else ESP) */
} g;

/* ============================================================================
 * CRC-16/CCITT-FALSE
 * ========================================================================== */

static uint16_t crc_step(uint16_t crc, uint8_t b)
{
    crc ^= (uint16_t)b << 8;
    for (int i = 0; i < 8; i++)
        crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
    return crc;
}

/* ============================================================================
 * FRAME BUILDING
 * ========================================================================== */

static void tx_begin(uint8_t type)
{
    g.tx[0] = TL_SYNC1;
    g.tx[1] = TL_SYNC2;
    g.tx[2] = type;
    g.tx_len = 4U;                  /* payload starts at 4 */
}

static void put_u8(uint8_t v)
{
    if (g.tx_len < 4U + TL_MAX_PAYLOAD)
        g.tx[g.tx_len++] = v;
}

static void put_u16(uint16_t v) { put_u8((uint8_t)v); put_u8((uint8_t)(v >> 8)); }
static void put_u32(uint32_t v) { put_u16((uint16_t)v); put_u16((uint16_t)(v >> 16)); }
static void put_i16(int16_t v)  { put_u16((uint16_t)v); }
static void put_i32(int32_t v)  { put_u32((uint32_t)v); }

/* Length and CRC; the frame can then be queued to one or more ports. */
static void tx_finish(void)
{
    g.tx[3] = (uint8_t)(g.tx_len - 4U);
    uint16_t crc = 0xFFFFU;
    for (uint32_t i = 2; i < g.tx_len; i++)
        crc = crc_step(crc, g.tx[i]);
    g.tx[g.tx_len] = (uint8_t)crc;
    g.tx[g.tx_len + 1U] = (uint8_t)(crc >> 8);
}

/* Queue the finished frame whole, or not at all.  `reply` frames may use more
 * of the UART0 queue than telemetry. */
static bool tx_write(uint8_t p, bool reply)
{
    if (p == P_ESP && !ESP_LINK_FITTED)
        return true;                        /* no such port: nothing to retry */
    if (p == P_USB &&
        hal_uart_tx_pending(TL_UART_USB) > (reply ? TL_USB_QUEUE_REPLY : TL_USB_QUEUE_STREAM))
        return false;
    uint32_t n = (uint32_t)g.tx_len + 2U;
    return (p == P_ESP ? esp_link_write_nb(g.tx, n)
                       : hal_uart_write_nb(TL_UART_USB, g.tx, n)) > 0;
}

/* Reply to the port that sent the request being handled. */
static bool tx_reply(void)
{
    tx_finish();
    return tx_write(g.reply, true);
}

/* Q16.16 * scale -> int16, rounded and saturated */
static int16_t q16_i16(fix16_t v, int32_t scale)
{
    int64_t x = ((int64_t)v * scale + 32768) >> 16;
    if (x > 32767)  return 32767;
    if (x < -32768) return -32768;
    return (int16_t)x;
}

static uint16_t q16_u16(fix16_t v, int32_t scale)
{
    int64_t x = ((int64_t)v * scale + 32768) >> 16;
    if (x > 65535) return 65535;
    if (x < 0)     return 0;
    return (uint16_t)x;
}

/* Room for a frame that can wait for the next pass (see TL_RETRY_QUEUE). */
static bool retry_room(uint8_t p)
{
    return p != P_ESP || esp_link_tx_pending() <= TL_RETRY_QUEUE;
}

/* Heartbeats and events: always to the ESP32 logger, to USB while the app is
 * there. */
static bool port_listening(uint8_t p)
{
    return (p == P_ESP && ESP_LINK_FITTED) || g.port[p].alive;
}

/* ============================================================================
 * MESSAGES
 * ========================================================================== */

static bool send_ack(uint8_t cmd, uint8_t status, uint16_t id)
{
    tx_begin(TL_ACK);
    put_u8(cmd);
    put_u8(status);
    put_u16(id);
    return tx_reply();
}

static void build_param(const param_info_t *pr)
{
    tx_begin(TL_PARAM);
    put_u16(pr->id);
    put_u16(pr->count);
    put_i32(pr->value);
    put_i32(pr->min);
    put_i32(pr->max);
    put_i32(pr->def);
    put_u8(pr->decimals);
    put_u8(pr->flags);

    uint32_t n = 0;
    while (n < PARAM_NAME_LEN && pr->name[n] != '\0')
        put_u8((uint8_t)pr->name[n++]);
    while (n++ < PARAM_NAME_LEN)
        put_u8(0);
    tx_finish();
}

/* One parameter to port p.  Unknown id: ACK status 1 to the requester. */
static bool send_param_to(uint8_t p, uint16_t id, bool reply)
{
    param_info_t pr;
    if (!params_get(id, &pr))
    {
        g.reply = p;
        return send_ack(TL_PARAM_GET, PARAM_ERR_ID, id);
    }
    build_param(&pr);
    return tx_write(p, reply);
}

static void send_heartbeat(uint32_t now_ms)
{
    orchestrator_status_t st;
    uint32_t tick_max = 0, late_max = 0;

    memset(&st, 0, sizeof(st));
    if (!g.starting && !g.not_safe)         /* the orchestrator exists only after the self-test */
    {
        orchestrator_get_status(&st);
        orchestrator_take_loop_stats(&tick_max, &late_max);
    }
    g.tick_us_max = tick_max > 65535U ? 65535U : (uint16_t)tick_max;

    uint8_t flags = (uint8_t)((st.armed   ? 0x01U : 0U) |
                              (st.imu_ok  ? 0x02U : 0U) |
                              (st.rc_ok   ? 0x04U : 0U) |
                              (st.baro_ok ? 0x08U : 0U) |
                              (orchestrator_is_airborne()      ? 0x10U : 0U) |
                              (orchestrator_level_cal_active() ? 0x20U : 0U) |
                              (orchestrator_alt_hold_active()  ? 0x40U : 0U));
    if (g.not_safe || g.starting)
        flags = 0;                          /* orchestrator never started */

    tx_begin(TL_HEARTBEAT);
    put_u8(TL_PROTO_VERSION);
    put_u8(g.starting ? TL_STATE_STARTING : g.not_safe ? TL_STATE_NOT_SAFE : (uint8_t)st.state);
    put_u8(flags);
    put_u8(g.fail_mask);
    put_u32(now_ms);
    uint8_t rate_at = g.tx_len;             /* per port: its own sample rate */
    put_u16(0);
    put_u16(g.starting ? 0U : params_count());
    put_u16(g.tick_us_max);
    put_u16(late_max > 65535U ? 65535U : (uint16_t)late_max);
    put_u16(g.tx_dropped);
    put_u16(g.rx_bad);
    put_u16(events_latest());
    put_u8(g.startup_step);

    for (uint8_t p = 0; p < P_COUNT; p++)
    {
        if (!port_listening(p))
            continue;
        g.tx[rate_at]      = (uint8_t)g.port[p].stream_hz;
        g.tx[rate_at + 1U] = (uint8_t)(g.port[p].stream_hz >> 8);
        tx_finish();
        (void)tx_write(p, true);            /* 5 Hz: may use the reply room */
    }
}

static void send_samples(void)
{
    if (g.starting || g.not_safe)
        return;                             /* no control loop, nothing to sample */
    orchestrator_tuning_t t;
    bool built = false;

    for (uint8_t p = 0; p < P_COUNT; p++)
    {
        port_t *pt = &g.port[p];
        if (!pt->alive || pt->stream_hz == 0U)
            continue;

        uint32_t div = pt->stream_div;

        if (!built)
        {
            orchestrator_get_tuning(&t);
        }
        if (t.count == pt->last_sample_count || (t.count - pt->last_sample_count) < div)
            continue;
        pt->last_sample_count = t.count;

        if (!built)
        {
            built = true;
            tx_begin(TL_SAMPLE);
            put_u32(t.count);
            put_u32(t.time_us);
            for (int a = 0; a < 3; a++) put_i16(q16_i16(t.rate_sp[a], 10));
            for (int a = 0; a < 3; a++) put_i16(q16_i16(t.gyro[a], 10));
            for (int a = 0; a < 3; a++) put_i16(q16_i16(t.p[a], 10000));
            for (int a = 0; a < 3; a++) put_i16(q16_i16(t.i[a], 10000));
            for (int a = 0; a < 3; a++) put_i16(q16_i16(t.d[a], 10000));
            for (int a = 0; a < 3; a++) put_i16(q16_i16(t.out[a], 10000));
            put_i16(q16_i16(t.roll_deg, 100));
            put_i16(q16_i16(t.pitch_deg, 100));
            put_u16(q16_u16(t.throttle, 10000));
            for (int m = 0; m < 4; m++) put_u16(t.motor_us[m]);
            tx_finish();
        }
        if (!tx_write(p, false))
            g.tx_dropped++;
    }
}

/* New events (or a replay after EVENTS_GET) to every listening port. */
static void send_events(void)
{
    uint16_t latest = events_latest();

    for (uint8_t p = 0; p < P_COUNT; p++)
    {
        port_t *pt = &g.port[p];
        if (!port_listening(p))
            continue;

        for (uint32_t k = 0; k < TL_EVENTS_PER_PASS && pt->ev_sent != latest; k++)
        {
            uint16_t next = (uint16_t)(pt->ev_sent + 1U);
            if (next == 0U)
                next = 1U;
            event_t e;
            if (!events_get(next, &e))
            {
                pt->ev_sent = next;         /* overwritten: skip it */
                continue;
            }
            if (!retry_room(p))
                break;                      /* same one next pass */
            tx_begin(TL_EVENT);
            put_u32(e.time_ms);
            put_u16(e.seq);
            put_u8(e.severity);
            put_u8(e.code);
            put_u16(e.aux);
            put_i32(e.value);
            tx_finish();
            if (!tx_write(p, true))
                break;                      /* queue full: same one next pass */
            pt->ev_sent = next;
        }
    }
}

/* One MAVLink packet per pass at most, and only when nothing else needs the
 * ESP32 port.  Nothing is stored for later: when there is no room the message
 * is not built, and the next one carries newer values. */
static void send_mavlink(uint32_t now_ms)
{
    if (g.mavlink_on && (uint32_t)(now_ms - g.mavlink_ms) > TL_PC_TIMEOUT_MS)
        g.mavlink_on = false;
    if (!g.mavlink_on)
        return;

    const port_t *pt = &g.port[P_ESP];
    if (pt->list_next >= 0 || pt->ev_sent != events_latest() ||
        esp_link_tx_pending() > TL_MAVLINK_QUEUE)
        return;

    const mavlink_out_board_t board =
    {
        .starting = g.starting,
        .not_safe = g.not_safe,
        .fail_mask = g.fail_mask,
        .tick_us_max = g.tick_us_max,
    };
    uint8_t packet[MAVLINK_OUT_MAX];
    uint32_t n = mavlink_out_next(now_ms, &board, packet);
    if (n == 0U)
        return;
    tx_begin(TL_MAVLINK);
    for (uint32_t i = 0; i < n; i++)
        put_u8(packet[i]);
    tx_finish();
    (void)tx_write(P_ESP, false);
}

/* ============================================================================
 * COMMANDS
 * ========================================================================== */

static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static int32_t  get_i32(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                     ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

/* Read-only flash access (diagnostics): JEDEC ID + layout, or up to 48 bytes
 * from any address.  Writes go only through the parameter store. */
static void flash_info(void)
{
    uint8_t id[3] = { 0, 0, 0 };
    int ret = hal_flash_read_id(id);
    tx_begin(TL_FLASH_INFO_R);
    put_u8((uint8_t)(int8_t)ret);
    put_u8(id[0]);
    put_u8(id[1]);
    put_u8(id[2]);
    put_u32(BOARD_FLASH_SIZE);
    put_u32(BOARD_FLASH_WRITE_START);
    put_u32(BOARD_FLASH_WRITE_END);
    (void)tx_reply();
}

static void flash_read(const uint8_t *p, uint8_t len)
{
    if (len < 5U)
        return;
    uint32_t addr = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    uint8_t n = p[4] > 48U ? 48U : p[4];
    uint8_t data[48];
    int ret = hal_flash_read(addr, data, n);

    tx_begin(TL_FLASH_DATA);
    put_u32(addr);
    put_u8((uint8_t)(int8_t)ret);
    put_u8(ret == 0 ? n : 0U);
    for (uint8_t i = 0; ret == 0 && i < n; i++)
        put_u8(data[i]);
    (void)tx_reply();
}

static void send_store_status(void)
{
    pstore_info_t si;
    param_store_info(&si);
    tx_begin(TL_STORE_STATUS);
    put_u8(si.saved ? 1U : 0U);
    put_u32(si.seq);
    put_u8(si.slot);
    put_u16(si.loaded);
    put_u16(si.skipped);
    put_u16((uint16_t)si.last_error);
    (void)tx_reply();
}

static void handle_frame(uint8_t type, const uint8_t *p, uint8_t len)
{
    /* Flash diagnostics are read-only, but the chip can keep them waiting for up
     * to a second: never while armed.  Allowed in every other state. */
    if ((type == TL_FLASH_INFO || type == TL_FLASH_READ) && orchestrator_is_armed())
    {
        (void)send_ack(type, (uint8_t)PARAM_ERR_ARMED, 0);
        return;
    }
    if (type == TL_FLASH_INFO) { flash_info(); return; }
    if (type == TL_FLASH_READ) { flash_read(p, len); return; }

    /* Event history works in every state too (NOT_SAFE explains itself). */
    if (type == TL_EVENTS_GET && len >= 2U)
    {
        uint16_t from = get_u16(p);
        uint16_t latest = events_latest();
        uint16_t oldest = (latest > EVENTS_RING_SIZE) ? (uint16_t)(latest - EVENTS_RING_SIZE + 1U) : 1U;
        if (from < oldest) from = oldest;
        if (from > latest) from = (uint16_t)(latest + 1U);
        g.port[g.reply].ev_sent = (uint16_t)(from - 1U);    /* send_events() replays */
        return;
    }

    /* The ESP32 wants MAVLink too.  Read-only, so allowed in every state; no
     * ACK, because it comes every second. */
    if (type == TL_MAVLINK_ON)
    {
        if (g.reply == P_ESP)
        {
            if (!g.mavlink_on)
                mavlink_out_start();
            g.mavlink_on = true;
            /* the pass's own time, not a new clock read: that could lie after
             * now_ms in send_mavlink() and look like 2^32 ms of silence */
            g.mavlink_ms = g.port[P_ESP].last_rx_ms;
        }
        return;
    }

    /* Self-test still running: answer PING, ask for patience otherwise. */
    if (g.starting && type != TL_PING)
    {
        (void)send_ack(type, TL_STATUS_STARTING, 0);
        return;
    }

    /* Self-test failed: flight control and its parameters do not exist.
     * Answer so the app can say why, but change nothing. */
    if (g.not_safe && type != TL_PING)
    {
        (void)send_ack(type, TL_STATUS_NOT_RUNNING, 0);
        return;
    }

    switch (type)
    {
    case TL_PING:
        (void)send_ack(type, 0, 0);
        break;

    case TL_PARAM_LIST:
        g.port[g.reply].list_next = 0;
        break;

    case TL_PARAM_GET:
        if (len >= 2U)
            (void)send_param_to(g.reply, get_u16(p), true);
        break;

    case TL_PARAM_SET:
        if (len >= 6U)
        {
            uint16_t id = get_u16(p);
            int32_t applied = 0;
            param_status_t s = params_set(id, get_i32(p + 2), &applied);
            (void)send_ack(type, (uint8_t)s, id);
            if (s != PARAM_ERR_ID)
                (void)send_param_to(g.reply, id, true);
            if (s == PARAM_OK)
                events_post(EV_NOTICE, EV_PARAM_CHANGED, id, applied);
        }
        break;

    case TL_STREAM:
        if (len >= 2U)
        {
            uint16_t hz = get_u16(p);
            uint16_t max = (g.reply == P_USB) ? TL_USB_MAX_STREAM_HZ : TL_MAX_STREAM_HZ;
            port_t *pt = &g.port[g.reply];
            if (hz == 0U)
            {
                pt->stream_hz = 0;
                (void)send_ack(type, 0, 0);
            }
            else if (hz <= max && (TL_LOOP_HZ % hz) == 0U)
            {
                pt->stream_hz = hz;
                pt->stream_div = TL_LOOP_HZ / hz;
                (void)send_ack(type, 0, 0);
            }
            else
            {
                (void)send_ack(type, 0xFFU, hz);
            }
        }
        break;

    case TL_PARAM_RESET:
    {
        param_status_t s = params_reset_defaults();
        (void)send_ack(type, (uint8_t)s, 0);
        if (s == PARAM_OK)
            events_post(EV_NOTICE, EV_PARAMS_RESET, 0, 0);
        break;
    }

    case TL_PARAM_SAVE:
    {
        pstore_status_t s = param_store_save();
        pstore_info_t si;
        param_store_info(&si);
        (void)send_ack(type, (uint8_t)s, 0);
        send_store_status();
        if (s == PSTORE_OK)
            events_post(EV_NOTICE, EV_PARAMS_SAVED, 0, (int32_t)si.seq);
        else if (s == PSTORE_ERR_FLASH)
            events_post(EV_ERROR, EV_SAVE_FAILED, 0, si.last_error);
        break;
    }

    case TL_PARAM_LOAD:
    {
        pstore_status_t s = param_store_load();
        pstore_info_t si;
        param_store_info(&si);
        (void)send_ack(type, (uint8_t)s, 0);
        send_store_status();                /* the app then re-reads the list */
        if (s == PSTORE_OK)
            events_post(EV_NOTICE, EV_PARAMS_LOADED, si.skipped, si.loaded);
        break;
    }

    case TL_PARAM_ERASE:
    {
        pstore_status_t s = param_store_erase();
        (void)send_ack(type, (uint8_t)s, 0);
        send_store_status();
        if (s == PSTORE_OK)
            events_post(EV_NOTICE, EV_PARAMS_ERASED, 0, 0);
        break;
    }

    case TL_STORE_GET:
        send_store_status();
        break;

    case TL_LEVEL_CAL:
    {
        int r = orchestrator_level_cal_start();
        if (r == 0)
            g.level_port = g.reply;
        uint8_t status = (r == 0)  ? 0U :
                         (r == -1) ? (uint8_t)PARAM_ERR_ARMED :
                         (r == -3) ? (uint8_t)EV_LEVEL_UNSETTLED :
                         (r == -4) ? (uint8_t)EV_LEVEL_NOT_1G : TL_LEVEL_NO_IMU;
        (void)send_ack(type, status, 0);
        break;
    }

    default:
        break;
    }
}

/* A valid frame arrived on port p. */
static void app_seen(uint8_t p, uint32_t now_ms)
{
    port_t *pt = &g.port[p];
    pt->last_rx_ms = now_ms;
    if (pt->alive)
        return;

    pt->alive = true;
    pt->list_next = -1;
    pt->last_sample_count = 0;
    if (p == P_USB)
    {
        orchestrator_set_text_status(false);    /* no status lines in between */
        pt->ev_sent = events_latest();          /* history only on request */
    }
}

static void rx_byte(uint8_t p, uint8_t b, uint32_t now_ms)
{
    rx_t *r = &g.port[p].rx;

    switch (r->state)
    {
    case RX_SYNC1:
        if (b == TL_SYNC1) r->state = RX_SYNC2;
        break;
    case RX_SYNC2:
        r->state = (b == TL_SYNC2) ? RX_TYPE : (b == TL_SYNC1 ? RX_SYNC2 : RX_SYNC1);
        break;
    case RX_TYPE:
        r->type = b;
        r->crc = crc_step(0xFFFFU, b);
        r->state = RX_LEN;
        break;
    case RX_LEN:
        if (b > TL_MAX_PAYLOAD) { g.rx_bad++; r->state = RX_SYNC1; break; }
        r->len = b;
        r->pos = 0;
        r->crc = crc_step(r->crc, b);
        r->state = (b == 0U) ? RX_CRC1 : RX_PAYLOAD;
        break;
    case RX_PAYLOAD:
        r->buf[r->pos++] = b;
        r->crc = crc_step(r->crc, b);
        if (r->pos >= r->len) r->state = RX_CRC1;
        break;
    case RX_CRC1:
        if (b != (uint8_t)r->crc) { g.rx_bad++; r->state = RX_SYNC1; break; }
        r->state = RX_CRC2;
        break;
    case RX_CRC2:
        r->state = RX_SYNC1;
        if (b != (uint8_t)(r->crc >> 8)) { g.rx_bad++; break; }
        app_seen(p, now_ms);
        g.reply = p;
        handle_frame(r->type, r->buf, r->len);
        break;
    default:
        r->state = RX_SYNC1;
        break;
    }
}

/* A level calibration ended (app or stick command): ACK with the result and
 * the two trim parameters to whoever asked (events tell everyone).  Retried
 * on later passes if the queue is full. */
static void level_service(void)
{
    if (g.starting || g.not_safe)
        return;
    uint32_t seq;
    orchestrator_level_result_t r = orchestrator_level_cal_result(&seq);

    if (seq != g.level_seq)
    {
        g.level_seq = seq;
        g.level_pending = 1;
        g.level_status = (r == ORCH_LEVEL_OK)     ? 0U :
                         (r == ORCH_LEVEL_MOVED)  ? TL_LEVEL_MOVED :
                         (r == ORCH_LEVEL_TILTED) ? TL_LEVEL_TILTED : TL_LEVEL_ABORTED;
        if (g.level_port != P_USB && g.level_port != P_ESP)
            g.level_port = (g.port[P_USB].alive || !ESP_LINK_FITTED) ? P_USB : P_ESP;
        events_post(g.level_status == 0U ? EV_NOTICE : EV_WARNING, EV_LEVEL_CAL, g.level_status, 0);
    }

    if (g.level_pending == 0U)
        return;

    g.reply = g.level_port;
    if (g.level_pending == 1U && send_ack(TL_LEVEL_CAL, g.level_status, 1))
        g.level_pending = (g.level_status == 0U) ? 2U : 0U;

    if (g.level_pending == 2U || g.level_pending == 3U)
    {
        int32_t id = params_find(g.level_pending == 2U ? "ACC_TRIM_ROLL" : "ACC_TRIM_PITCH");
        if (id < 0 || send_param_to(g.level_port, (uint16_t)id, true))
            g.level_pending = (g.level_pending == 2U) ? 3U : 0U;
    }
    if (g.level_pending == 0U)
        g.level_port = 0xFFU;               /* next one: decide again */
}

/* ============================================================================
 * PUBLIC
 * ========================================================================== */

void tune_link_init(void)
{
    if (g.initialised)
        return;                             /* already up since the start of the self-test */
    memset(&g, 0, sizeof(g));
    for (uint8_t p = 0; p < P_COUNT; p++)
    {
        g.port[p].rx.state = RX_SYNC1;
        g.port[p].list_next = -1;
    }
    g.level_port = 0xFFU;

    esp_link_init();

    g.last_hb_ms = (uint32_t)hal_time_ms();
    (void)orchestrator_level_cal_result(&g.level_seq);
    g.initialised = true;
}

void tune_link_set_not_safe(uint8_t fail_mask)
{
    g.starting = false;
    g.not_safe = true;
    g.fail_mask = fail_mask;
}

void tune_link_begin_startup(void)
{
    tune_link_init();
    g.starting = true;
    g.startup_step = 0;
    g.last_hb_ms = (uint32_t)hal_time_ms();
    send_heartbeat(g.last_hb_ms);           /* before any TEXT: the ESP32 opens its log on it */
}

void tune_link_startup_step(uint8_t step, uint8_t fail_mask)
{
    g.startup_step = step;
    g.fail_mask = fail_mask;
}

void tune_link_startup_poll(void)
{
    if (!g.initialised || !g.starting)
        return;
    uint32_t now = (uint32_t)hal_time_ms();
    if ((uint32_t)(now - g.last_poll_ms) < TL_STARTUP_POLL_MS)
        return;
    g.last_poll_ms = now;

    /* Nobody else reads UART0 during the self-test: app frames from USB. */
    uint8_t buf[32];
    int n = hal_uart_read(TL_UART_USB, buf, sizeof(buf), 0);
    for (int i = 0; i < n; i++)
        (void)tune_link_feed_usb(buf[i]);
    tune_link_service();
}

void tune_link_set_running(void)
{
    tune_link_init();
    g.starting = false;
    g.startup_step = 7U;
    (void)orchestrator_level_cal_result(&g.level_seq);
}

/* One TEXT frame per console line (longer lines: several frames).
 * flags bit0: the line ended with a bare CR, so the next line redraws it
 * (the stick test's live display).  bit1: the line continues in the next
 * TEXT frame (it was longer than TL_TEXT_MAX). */
static void text_flush(uint8_t flags)
{
    /* Nothing buffered: send nothing, unless a continued line must be closed
     * (it was exactly TL_TEXT_MAX long): then an empty frame ends it. */
    if (g.text_len == 0U && (!g.text_open || (flags & 2U) != 0U))
        return;
    tx_begin(TL_TEXT);
    put_u8(flags);
    for (uint8_t i = 0; i < g.text_len; i++)
        put_u8((uint8_t)g.text[i]);
    tx_finish();
    /* Blocking write: text comes only from the self-test / fault summary
     * (no control loop running), and a dropped part would break the line. */
    for (uint8_t p = 0; p < P_COUNT; p++)
    {
        if (!port_listening(p))
            continue;
        if (p == P_ESP)
            (void)esp_link_write(g.tx, (uint32_t)g.tx_len + 2U);
        else
            (void)hal_uart_write(TL_UART_USB, g.tx, (uint32_t)g.tx_len + 2U);
    }
    g.text_len = 0;
    g.text_open = (flags & 2U) != 0U;
}

void tune_link_text(const char *s, uint32_t len)
{
    if (!g.initialised || s == NULL)
        return;
    for (uint32_t i = 0; i < len; i++)
    {
        char c = s[i];
        if (g.text_cr)
        {
            g.text_cr = false;
            if (c == '\n')
            {
                text_flush(0U);
                continue;
            }
            text_flush(1U);                 /* bare CR: a redrawn line follows */
        }
        if (c == '\r') { g.text_cr = true; continue; }
        if (c == '\n') { text_flush(0U); continue; }
        if ((uint8_t)c < 0x20U || (uint8_t)c > 0x7EU)
            continue;
        g.text[g.text_len++] = c;
        if (g.text_len >= TL_TEXT_MAX)
            text_flush(2U);                 /* continued in the next frame */
    }
}

bool tune_link_feed_usb(uint8_t b)
{
    if (!g.initialised)
        return false;
    if (g.port[P_USB].rx.state == RX_SYNC1 && b != TL_SYNC1)
        return false;                       /* ordinary text: not ours */

    rx_byte(P_USB, b, (uint32_t)hal_time_ms());
    return true;
}

bool tune_link_usb_active(void)
{
    return g.port[P_USB].alive;
}

void tune_link_service(void)
{
    uint32_t now_ms = (uint32_t)hal_time_ms();

    /* The ESP32 opens its log on the first heartbeat: that goes out before
     * anything else when it appears (or restarts). */
    if (esp_link_service(now_ms))
    {
        g.last_hb_ms = now_ms;
        send_heartbeat(now_ms);
    }

    /* Commands first, so replies go out before this pass's sample. */
    uint8_t buf[32];
    int n = esp_link_read(buf, sizeof(buf));
    for (int i = 0; i < n; i++)
        rx_byte(P_ESP, buf[i], now_ms);
    /* UART0 bytes arrive through tune_link_feed_usb() from gcs_link. */

    for (uint8_t p = 0; p < P_COUNT; p++)
    {
        port_t *pt = &g.port[p];
        if (pt->alive && (uint32_t)(now_ms - pt->last_rx_ms) > TL_PC_TIMEOUT_MS)
        {
            pt->alive = false;              /* USB: back to the console */
            pt->list_next = -1;
            pt->stream_hz = 0;              /* nobody listening there */
        }
    }

    /* PARAM_LIST: one entry per port per pass; full queue -> retry. */
    for (uint8_t p = 0; p < P_COUNT; p++)
    {
        port_t *pt = &g.port[p];
        if (pt->list_next < 0)
            continue;
        if ((uint32_t)pt->list_next >= params_count())
            pt->list_next = -1;
        else if (retry_room(p) && send_param_to(p, (uint16_t)pt->list_next, false))
            pt->list_next++;
    }

    level_service();

    /* Link drops: one event at most every 5 s. */
    if (g.tx_dropped != g.drops_reported &&
        (uint32_t)(now_ms - g.last_drop_event_ms) >= TL_DROP_EVENT_MS)
    {
        events_post(EV_WARNING, EV_LINK_DROPS, 0, (int32_t)(uint16_t)(g.tx_dropped - g.drops_reported));
        g.drops_reported = g.tx_dropped;
        g.last_drop_event_ms = now_ms;
    }

    send_events();

    if ((uint32_t)(now_ms - g.last_hb_ms) >= TL_HB_PERIOD_MS)
    {
        g.last_hb_ms = now_ms;
        send_heartbeat(now_ms);
    }

    send_samples();
    send_mavlink(now_ms);                   /* last: only what room is left */
}
