/***********************************************************************************
 * FILE ID         : tune_link.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : PID tuner link (protocol in tune_link.h)
 *
 * Everything goes out through hal_uart_write_nb(): a frame is queued whole or
 * not at all, and the UART poller sends it in the loop's idle time.  Nothing
 * here waits for the UART, so the control loop timing is unaffected.
 *
 * TWO PORTS
 *   UART2 (ESP32 bridge): heartbeats always, 250000 baud, up to 250 Hz.
 *   UART0 (ARIES USB, shared with the console and the text GCS link): silent
 *   until the app sends a valid frame there.  gcs_link hands over every byte
 *   that starts or continues a binary frame (0xA5 never appears in its ASCII
 *   commands) and stops its own text telemetry while the tuner is active.
 *   115200 baud only carries 100 Hz, and the queue is kept nearly empty so a
 *   blocking console message never waits long behind tuner frames.
 *   Replies and telemetry go to the port the app last spoke on.
 ***********************************************************************************/

#include "tune_link.h"
#include "params.h"
#include "orchestrator.h"

#include "hal_timer.h"
#include "hal_uart.h"

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#define TL_UART_ESP             HAL_UART_2
#define TL_UART_USB             HAL_UART_0
#define TL_BAUD                 250000U     /* UART2; UART0 stays at 115200 */
#define TL_PROTO_VERSION        1U

#define TL_SYNC1                0xA5U
#define TL_SYNC2                0x5AU
#define TL_MAX_PAYLOAD          64U

#define TL_HB_PERIOD_MS         200U
#define TL_PC_TIMEOUT_MS        3000U
#define TL_LOOP_HZ              500U
#define TL_MAX_STREAM_HZ        250U
#define TL_USB_MAX_STREAM_HZ    100U

#define TL_STATE_NOT_SAFE       5U          /* after orchestrator_state_t values */
#define TL_STATUS_NOT_RUNNING   4U          /* ACK: flight control not started  */

/* UART0 queue limits (bytes already waiting).  A console message on UART0
 * waits for the queue first: 160 bytes = 14 ms worst case, only right after
 * a parameter change; telemetry is queued only when it is almost empty. */
#define TL_USB_QUEUE_REPLY      160U
#define TL_USB_QUEUE_STREAM     16U

enum
{
    TL_HEARTBEAT   = 0x01,
    TL_SAMPLE      = 0x02,
    TL_PARAM       = 0x10,
    TL_ACK         = 0x11,

    TL_PING        = 0x81,
    TL_PARAM_LIST  = 0x82,
    TL_PARAM_GET   = 0x83,
    TL_PARAM_SET   = 0x84,
    TL_STREAM      = 0x85,
    TL_PARAM_RESET = 0x86,
    TL_LEVEL_CAL   = 0x87,
};

/* ACK status for LEVEL_CAL (id 0 = start reply, id 1 = result) */
#define TL_LEVEL_MOVED          5U
#define TL_LEVEL_TILTED         6U
#define TL_LEVEL_NO_IMU         7U
#define TL_LEVEL_ABORTED        8U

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

static struct
{
    bool     initialised;
    bool     not_safe;              /* self-test failed: no flight control */
    uint8_t  fail_mask;             /* TL_FAIL_* of the self-test           */

    /* receive */
    rx_t     rx_esp;
    rx_t     rx_usb;
    uint16_t rx_bad;
    uint32_t last_rx_ms;

    hal_uart_t port;                /* where replies and telemetry go */
    bool     usb_active;            /* app talking on UART0 right now */

    /* transmit */
    uint8_t  tx[6U + TL_MAX_PAYLOAD];
    uint8_t  tx_len;
    uint16_t tx_dropped;

    uint32_t last_hb_ms;
    uint16_t stream_hz;
    uint32_t stream_div;
    uint32_t last_sample_count;
    int32_t  list_next;             /* next id to send for PARAM_LIST, -1 = idle */

    uint32_t level_seq;             /* last calibration result reported */
    uint8_t  level_pending;         /* result to send: 0 none, 1 ACK, 2.. trims */
    uint8_t  level_status;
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

/* Queue the frame whole, or not at all.  `reply` frames may use more of the
 * UART0 queue than telemetry. */
static bool tx_send_ex(bool reply)
{
    uint8_t len = (uint8_t)(g.tx_len - 4U);
    g.tx[3] = len;

    uint16_t crc = 0xFFFFU;
    for (uint32_t i = 2; i < g.tx_len; i++)
        crc = crc_step(crc, g.tx[i]);
    g.tx[g.tx_len] = (uint8_t)crc;
    g.tx[g.tx_len + 1U] = (uint8_t)(crc >> 8);

    if (g.port == TL_UART_USB &&
        hal_uart_tx_pending(TL_UART_USB) > (reply ? TL_USB_QUEUE_REPLY : TL_USB_QUEUE_STREAM))
        return false;

    return hal_uart_write_nb(g.port, g.tx, (uint32_t)g.tx_len + 2U) > 0;
}

static bool tx_send(void)
{
    return tx_send_ex(false);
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

/* ============================================================================
 * MESSAGES
 * ========================================================================== */

static bool send_ack(uint8_t cmd, uint8_t status, uint16_t id)
{
    tx_begin(TL_ACK);
    put_u8(cmd);
    put_u8(status);
    put_u16(id);
    return tx_send_ex(true);
}

static bool send_param_ex(uint16_t id, bool reply)
{
    param_info_t p;
    if (!params_get(id, &p))
        return send_ack(TL_PARAM_GET, PARAM_ERR_ID, id);

    tx_begin(TL_PARAM);
    put_u16(p.id);
    put_u16(p.count);
    put_i32(p.value);
    put_i32(p.min);
    put_i32(p.max);
    put_i32(p.def);
    put_u8(p.decimals);
    put_u8(p.flags);

    uint32_t n = 0;
    while (n < PARAM_NAME_LEN && p.name[n] != '\0')
        put_u8((uint8_t)p.name[n++]);
    while (n++ < PARAM_NAME_LEN)
        put_u8(0);

    return tx_send_ex(reply);
}

static bool send_param(uint16_t id)
{
    return send_param_ex(id, true);
}

static void send_heartbeat(uint32_t now_ms)
{
    orchestrator_status_t st;
    uint32_t tick_max, late_max;

    orchestrator_get_status(&st);
    orchestrator_take_loop_stats(&tick_max, &late_max);

    uint8_t flags = (uint8_t)((st.armed   ? 0x01U : 0U) |
                              (st.imu_ok  ? 0x02U : 0U) |
                              (st.rc_ok   ? 0x04U : 0U) |
                              (st.baro_ok ? 0x08U : 0U) |
                              (orchestrator_is_airborne()     ? 0x10U : 0U) |
                              (orchestrator_level_cal_active() ? 0x20U : 0U));

    tx_begin(TL_HEARTBEAT);
    if (g.not_safe)
        flags = 0;                          /* orchestrator never started */

    put_u8(TL_PROTO_VERSION);
    put_u8(g.not_safe ? TL_STATE_NOT_SAFE : (uint8_t)st.state);
    put_u8(flags);
    put_u8(g.fail_mask);
    put_u32(now_ms);
    put_u16(g.stream_hz);
    put_u16(params_count());
    put_u16(tick_max > 65535U ? 65535U : (uint16_t)tick_max);
    put_u16(late_max > 65535U ? 65535U : (uint16_t)late_max);
    put_u16(g.tx_dropped);
    put_u16(g.rx_bad);
    (void)tx_send_ex(true);     /* 5 Hz: may use the reply room, or samples starve it */
}

static void send_sample(void)
{
    orchestrator_tuning_t t;
    orchestrator_get_tuning(&t);

    if (t.count == g.last_sample_count ||
        (t.count - g.last_sample_count) < g.stream_div)
        return;
    g.last_sample_count = t.count;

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

    if (!tx_send())
        g.tx_dropped++;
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

static void handle_frame(uint8_t type, const uint8_t *p, uint8_t len)
{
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
        g.list_next = 0;
        break;

    case TL_PARAM_GET:
        if (len >= 2U)
            (void)send_param(get_u16(p));
        break;

    case TL_PARAM_SET:
        if (len >= 6U)
        {
            uint16_t id = get_u16(p);
            param_status_t s = params_set(id, get_i32(p + 2), NULL);
            (void)send_ack(type, (uint8_t)s, id);
            if (s != PARAM_ERR_ID)
                (void)send_param(id);
        }
        break;

    case TL_STREAM:
        if (len >= 2U)
        {
            uint16_t hz = get_u16(p);
            if (hz == 0U)
            {
                g.stream_hz = 0;
                (void)send_ack(type, 0, 0);
            }
            else if (hz <= (g.port == TL_UART_USB ? TL_USB_MAX_STREAM_HZ : TL_MAX_STREAM_HZ) &&
                     (TL_LOOP_HZ % hz) == 0U)
            {
                g.stream_hz = hz;
                g.stream_div = TL_LOOP_HZ / hz;
                (void)send_ack(type, 0, 0);
            }
            else
            {
                (void)send_ack(type, 0xFFU, hz);
            }
        }
        break;

    case TL_PARAM_RESET:
        (void)send_ack(type, (uint8_t)params_reset_defaults(), 0);
        break;

    case TL_LEVEL_CAL:
    {
        int r = orchestrator_level_cal_start();
        (void)send_ack(type, r == 0 ? 0U : (r == -1 ? (uint8_t)PARAM_ERR_ARMED : TL_LEVEL_NO_IMU), 0);
        break;
    }

    default:
        break;
    }
}

/* A valid frame arrived on `port`: answer there from now on. */
static void app_seen(hal_uart_t port, uint32_t now_ms)
{
    g.last_rx_ms = now_ms;
    if (port == g.port)
        return;

    g.port = port;
    g.list_next = -1;
    g.usb_active = (port == TL_UART_USB);
    if (g.usb_active)
    {
        orchestrator_set_text_status(false);    /* no status lines in between */
        if (g.stream_hz > TL_USB_MAX_STREAM_HZ)
        {
            g.stream_hz = TL_USB_MAX_STREAM_HZ;
            g.stream_div = TL_LOOP_HZ / TL_USB_MAX_STREAM_HZ;
        }
    }
}

static void rx_byte(rx_t *r, hal_uart_t port, uint8_t b, uint32_t now_ms)
{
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
        app_seen(port, now_ms);
        handle_frame(r->type, r->buf, r->len);
        break;
    default:
        r->state = RX_SYNC1;
        break;
    }
}

/* A level calibration ended (app or stick command): report the result, then
 * the two trim parameters.  Retried on later passes if the queue is full. */
static void level_service(void)
{
    uint32_t seq;
    orchestrator_level_result_t r = orchestrator_level_cal_result(&seq);

    if (seq != g.level_seq)
    {
        g.level_seq = seq;
        g.level_pending = 1;
        g.level_status = (r == ORCH_LEVEL_OK)     ? 0U :
                         (r == ORCH_LEVEL_MOVED)  ? TL_LEVEL_MOVED :
                         (r == ORCH_LEVEL_TILTED) ? TL_LEVEL_TILTED : TL_LEVEL_ABORTED;
    }

    if (g.level_pending == 1 && send_ack(TL_LEVEL_CAL, g.level_status, 1))
        g.level_pending = (g.level_status == 0U) ? 2 : 0;

    if (g.level_pending == 2 || g.level_pending == 3)
    {
        int32_t id = params_find(g.level_pending == 2 ? "ACC_TRIM_ROLL" : "ACC_TRIM_PITCH");
        if (id < 0 || send_param((uint16_t)id))
            g.level_pending = (g.level_pending == 2) ? 3 : 0;
    }
}

/* ============================================================================
 * PUBLIC
 * ========================================================================== */

void tune_link_init(void)
{
    memset(&g, 0, sizeof(g));
    g.list_next = -1;
    g.rx_esp.state = RX_SYNC1;
    g.rx_usb.state = RX_SYNC1;
    g.port = TL_UART_ESP;

    hal_uart_config_t cfg =
    {
        .baud_rate = TL_BAUD,
        .data_bits = 8,
        .stop_bits = 1,
        .parity = false,
    };
    (void)hal_uart_init(TL_UART_ESP, &cfg);

    g.last_hb_ms = (uint32_t)hal_time_ms();
    (void)orchestrator_level_cal_result(&g.level_seq);
    g.initialised = true;
}

void tune_link_set_not_safe(uint8_t fail_mask)
{
    g.not_safe = true;
    g.fail_mask = fail_mask;
    g.stream_hz = 0;
}

bool tune_link_feed_usb(uint8_t b)
{
    if (!g.initialised)
        return false;
    if (g.rx_usb.state == RX_SYNC1 && b != TL_SYNC1)
        return false;                       /* ordinary text: not ours */

    rx_byte(&g.rx_usb, TL_UART_USB, b, (uint32_t)hal_time_ms());
    return true;
}

bool tune_link_usb_active(void)
{
    return g.usb_active;
}

void tune_link_service(void)
{
    uint32_t now_ms = (uint32_t)hal_time_ms();

    /* Commands first, so replies go out before this pass's sample. */
    uint8_t buf[32];
    int n = hal_uart_read(TL_UART_ESP, buf, sizeof(buf), 0);
    for (int i = 0; i < n; i++)
        rx_byte(&g.rx_esp, TL_UART_ESP, buf[i], now_ms);
    /* UART0 bytes arrive through tune_link_feed_usb() from gcs_link. */

    if ((uint32_t)(now_ms - g.last_rx_ms) > TL_PC_TIMEOUT_MS)
    {
        g.stream_hz = 0;                    /* app gone: stop streaming */
        if (g.port == TL_UART_USB)
        {
            g.port = TL_UART_ESP;           /* UART0 back to the console */
            g.usb_active = false;
            g.list_next = -1;
        }
    }

    /* PARAM_LIST: one entry per pass; on a full queue retry next pass. */
    if (g.list_next >= 0)
    {
        if ((uint32_t)g.list_next >= params_count())
            g.list_next = -1;
        else if (send_param_ex((uint16_t)g.list_next, false))
            g.list_next++;
    }

    /* Heartbeats always on UART2; on UART0 only while the app is there. */
    level_service();

    if ((uint32_t)(now_ms - g.last_hb_ms) >= TL_HB_PERIOD_MS &&
        (g.port == TL_UART_ESP || g.usb_active))
    {
        g.last_hb_ms = now_ms;
        send_heartbeat(now_ms);
    }

    if (g.stream_hz != 0U)
        send_sample();
}
