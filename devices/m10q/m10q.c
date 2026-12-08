/***********************************************************************************
 * FILE ID         : m10q.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : u-blox SAM-M10Q GNSS receiver, UBX protocol.  See m10q.h.
 *
 * UBX frame:  B5 62 | class | id | len (LE16) | payload | CK_A CK_B
 *   CK_A/CK_B = 8-bit Fletcher over class, id, len and payload.
 *
 * Only what the flight code needs is handled:
 *   UBX-CFG-VALSET (06 8A) out, UBX-ACK-ACK/NAK (05 01 / 05 00) in,
 *   UBX-NAV-PVT (01 07, 92 bytes) in.
 * NMEA is not decoded; '$G' starts are only counted, so the pre-flight check
 * can tell "module talks but did not take our configuration" apart from
 * "nothing connected".
 ***********************************************************************************/

#include "m10q.h"
#include "gps.h"
#include "hal_timer.h"

#include <stddef.h>
#include <string.h>

/* ============================================================================
 * UBX CONSTANTS
 * ========================================================================== */

#define UBX_SYNC1               0xB5U
#define UBX_SYNC2               0x62U

#define UBX_CLS_NAV             0x01U
#define UBX_ID_NAV_PVT          0x07U
#define UBX_NAV_PVT_LEN         92U

#define UBX_CLS_ACK             0x05U
#define UBX_ID_ACK_NAK          0x00U
#define UBX_ID_ACK_ACK          0x01U

#define UBX_CLS_CFG             0x06U
#define UBX_ID_CFG_VALSET       0x8AU

#define UBX_PAYLOAD_MAX         100U        /* largest message we keep */

/* Configuration keys (u-blox M10 interface description).  Bits 28..30 of a
 * key give its value size: 1 = bit (sent as 1 byte), 2 = 1, 3 = 2, 4 = 4. */
#define KEY_UART1INPROT_UBX     0x10730001UL
#define KEY_UART1OUTPROT_UBX    0x10740001UL
#define KEY_UART1OUTPROT_NMEA   0x10740002UL
#define KEY_MSGOUT_NAV_PVT_UART1 0x20910007UL
#define KEY_RATE_MEAS           0x30210001UL
#define KEY_RATE_NAV            0x30210002UL
#define KEY_NAVSPG_DYNMODEL     0x20110021UL

#define M10Q_RATE_MS            200U        /* 5 Hz */
#define M10Q_DYNMODEL_AIR4G     8U

#define M10Q_ACK_WAIT_MS        300U
#define M10Q_MAX_BYTES_PER_UPDATE 256U

static const uint32_t m10q_bauds[] = { 38400U, 9600U, 115200U, 57600U };

/* ============================================================================
 * STATE
 * ========================================================================== */

typedef enum
{
    ST_SYNC1 = 0, ST_SYNC2, ST_CLASS, ST_ID, ST_LEN1, ST_LEN2,
    ST_PAYLOAD, ST_CK_A, ST_CK_B,
} ubx_state_t;

static struct
{
    bool        ready;
    hal_uart_t  port;
    uint32_t    baud;

    ubx_state_t state;
    uint8_t     cls, id;
    uint16_t    len, idx;
    uint8_t     ck_a, ck_b;
    uint8_t     payload[UBX_PAYLOAD_MAX];

    int         ack;                /* 0 waiting, 1 ACK, -1 NAK */
    uint32_t    solutions;
    uint32_t    bad_ck;
    uint32_t    nmea;
    uint8_t     prev;
} g;

/* ============================================================================
 * HELPERS
 * ========================================================================== */

static uint16_t u16le(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t u32le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static int32_t i32le(const uint8_t *p) { return (int32_t)u32le(p); }

static void ck_add(uint8_t b)
{
    g.ck_a = (uint8_t)(g.ck_a + b);
    g.ck_b = (uint8_t)(g.ck_b + g.ck_a);
}

/* ============================================================================
 * MESSAGE HANDLING
 * ========================================================================== */

static void handle_nav_pvt(const uint8_t *p)
{
    gps_data_t d;
    memset(&d, 0, sizeof(d));

    d.itow_ms          = u32le(&p[0]);
    d.fix              = (gps_fix_t)p[20];
    d.fix_ok           = (p[21] & 0x01U) != 0U;      /* flags.gnssFixOK */
    d.num_sv           = p[23];
    d.lon_e7           = i32le(&p[24]);
    d.lat_e7           = i32le(&p[28]);
    d.alt_msl_mm       = i32le(&p[36]);
    d.h_acc_mm         = u32le(&p[40]);
    d.v_acc_mm         = u32le(&p[44]);
    d.vel_n_mms        = i32le(&p[48]);
    d.vel_e_mms        = i32le(&p[52]);
    d.vel_d_mms        = i32le(&p[56]);
    d.ground_speed_mms = i32le(&p[60]);
    d.heading_e5       = i32le(&p[64]);
    d.pdop_e2          = u16le(&p[76]);
    d.timestamp_ms     = (uint32_t)hal_time_ms();
    d.valid            = true;

    gps_publish(&d);
    g.solutions++;
}

static void handle_message(void)
{
    if (g.cls == UBX_CLS_NAV && g.id == UBX_ID_NAV_PVT && g.len == UBX_NAV_PVT_LEN)
    {
        handle_nav_pvt(g.payload);
    }
    else if (g.cls == UBX_CLS_ACK && g.len == 2U &&
             g.payload[0] == UBX_CLS_CFG && g.payload[1] == UBX_ID_CFG_VALSET)
    {
        g.ack = (g.id == UBX_ID_ACK_ACK) ? 1 : -1;
    }
}

static void feed(uint8_t b)
{
    if (g.prev == '$' && b == 'G')
        g.nmea++;
    g.prev = b;

    switch (g.state)
    {
    case ST_SYNC1:
        if (b == UBX_SYNC1)
            g.state = ST_SYNC2;
        break;

    case ST_SYNC2:
        if (b == UBX_SYNC2)
            g.state = ST_CLASS;
        else if (b != UBX_SYNC1)
            g.state = ST_SYNC1;
        break;

    case ST_CLASS:
        g.ck_a = 0;
        g.ck_b = 0;
        ck_add(b);
        g.cls = b;
        g.state = ST_ID;
        break;

    case ST_ID:
        ck_add(b);
        g.id = b;
        g.state = ST_LEN1;
        break;

    case ST_LEN1:
        ck_add(b);
        g.len = b;
        g.state = ST_LEN2;
        break;

    case ST_LEN2:
        ck_add(b);
        g.len = (uint16_t)(g.len | ((uint16_t)b << 8));
        g.idx = 0;
        /* Only NAV-PVT (92) and ACK (2) are expected.  A longer length is
         * far more likely a false B5 62 inside other data or a frame cut
         * short; skipping it would swallow the next good frames, so look
         * for the next sync instead. */
        if (g.len > UBX_PAYLOAD_MAX)
            g.state = ST_SYNC1;
        else
            g.state = (g.len == 0U) ? ST_CK_A : ST_PAYLOAD;
        break;

    case ST_PAYLOAD:
        ck_add(b);
        g.payload[g.idx++] = b;            /* len <= UBX_PAYLOAD_MAX */
        if (g.idx >= g.len)
            g.state = ST_CK_A;
        break;

    case ST_CK_A:
        if (b == g.ck_a)
            g.state = ST_CK_B;
        else
        {
            g.bad_ck++;
            g.state = ST_SYNC1;
        }
        break;

    case ST_CK_B:
        if (b == g.ck_b)
            handle_message();
        else
            g.bad_ck++;
        g.state = ST_SYNC1;
        break;

    default:
        g.state = ST_SYNC1;
        break;
    }
}

/* Read and decode what has arrived; never blocks. */
static int pump(void)
{
    uint8_t buf[32];
    uint32_t total = 0;

    while (total < M10Q_MAX_BYTES_PER_UPDATE)
    {
        int n = hal_uart_read(g.port, buf, sizeof(buf), 0);
        if (n < 0)
            return M10Q_ERR_UART;
        if (n == 0)
            break;
        for (int i = 0; i < n; i++)
            feed(buf[i]);
        total += (uint32_t)n;
    }
    return M10Q_OK;
}

/* ============================================================================
 * CONFIGURATION
 * ========================================================================== */

static uint32_t key_size(uint32_t key)
{
    switch ((key >> 28) & 0x7U)
    {
    case 1: case 2: return 1U;
    case 3:         return 2U;
    case 4:         return 4U;
    default:        return 0U;
    }
}

static void put_kv(uint8_t *p, uint32_t *n, uint32_t key, uint32_t value)
{
    for (uint32_t i = 0; i < 4U; i++)
        p[(*n)++] = (uint8_t)(key >> (8U * i));
    uint32_t sz = key_size(key);
    for (uint32_t i = 0; i < sz; i++)
        p[(*n)++] = (uint8_t)(value >> (8U * i));
}

static int send_config(void)
{
    uint8_t msg[8 + 4 + 7 * 8];
    uint32_t n = 6;                         /* payload starts after the header */

    msg[n++] = 0x00;                        /* version                    */
    msg[n++] = 0x01;                        /* layers: RAM                */
    msg[n++] = 0x00;                        /* reserved                   */
    msg[n++] = 0x00;

    put_kv(msg, &n, KEY_UART1INPROT_UBX,      1U);
    put_kv(msg, &n, KEY_UART1OUTPROT_UBX,     1U);
    put_kv(msg, &n, KEY_UART1OUTPROT_NMEA,    0U);
    put_kv(msg, &n, KEY_MSGOUT_NAV_PVT_UART1, 1U);
    put_kv(msg, &n, KEY_RATE_MEAS,            M10Q_RATE_MS);
    put_kv(msg, &n, KEY_RATE_NAV,             1U);
    put_kv(msg, &n, KEY_NAVSPG_DYNMODEL,      M10Q_DYNMODEL_AIR4G);

    uint16_t len = (uint16_t)(n - 6U);
    msg[0] = UBX_SYNC1;
    msg[1] = UBX_SYNC2;
    msg[2] = UBX_CLS_CFG;
    msg[3] = UBX_ID_CFG_VALSET;
    msg[4] = (uint8_t)(len & 0xFFU);
    msg[5] = (uint8_t)(len >> 8);

    uint8_t a = 0, b = 0;
    for (uint32_t i = 2; i < n; i++)
    {
        a = (uint8_t)(a + msg[i]);
        b = (uint8_t)(b + a);
    }
    msg[n++] = a;
    msg[n++] = b;

    return hal_uart_write(g.port, msg, n) == 0 ? M10Q_OK : M10Q_ERR_UART;
}

/* ============================================================================
 * PUBLIC
 * ========================================================================== */

int m10q_init(hal_uart_t port)
{
    memset(&g, 0, sizeof(g));
    g.port = port;

    bool nmea_seen = false;
    bool nak_seen = false;

    for (uint32_t i = 0; i < sizeof(m10q_bauds) / sizeof(m10q_bauds[0]); i++)
    {
        const hal_uart_config_t cfg =
        {
            .baud_rate = m10q_bauds[i],
            .data_bits = 8,
            .stop_bits = 1,
            .parity    = false,
        };
        if (hal_uart_init(port, &cfg) != 0)
            return M10Q_ERR_UART;

        g.state = ST_SYNC1;
        g.ack = 0;
        uint32_t nmea_before = g.nmea;

        if (send_config() != M10Q_OK)
            return M10Q_ERR_UART;

        uint32_t start = (uint32_t)hal_time_ms();
        while (g.ack == 0 &&
               (uint32_t)((uint32_t)hal_time_ms() - start) < M10Q_ACK_WAIT_MS)
        {
            if (pump() != M10Q_OK)
                return M10Q_ERR_UART;
        }

        if (g.ack > 0)
        {
            g.baud = m10q_bauds[i];
            g.ready = true;
            return M10Q_OK;
        }
        if (g.ack < 0)
        {
            nak_seen = true;
            g.baud = m10q_bauds[i];
        }
        if (g.nmea != nmea_before)
        {
            nmea_seen = true;
            if (g.baud == 0U)
                g.baud = m10q_bauds[i];
        }
    }

    if (nak_seen)
        return M10Q_ERR_NAK;
    if (nmea_seen)
    {
        /* It talks NMEA at g.baud but never acknowledged: keep the port at
         * that rate so the counters stay meaningful, but no PVT will come. */
        const hal_uart_config_t cfg =
            { .baud_rate = g.baud, .data_bits = 8, .stop_bits = 1, .parity = false };
        (void)hal_uart_init(port, &cfg);
        return M10Q_ERR_NO_ACK;
    }
    return M10Q_ERR_NO_ANSWER;
}

int m10q_update(void)
{
    if (!g.ready)
        return M10Q_ERR_NOT_READY;

    uint32_t before = g.solutions;
    int ret = pump();
    if (ret != M10Q_OK)
        return ret;
    return (int)(g.solutions - before);
}

uint32_t m10q_baud(void)           { return g.baud; }
uint32_t m10q_nmea_sentences(void) { return g.nmea; }
uint32_t m10q_bad_checksums(void)  { return g.bad_ck; }
