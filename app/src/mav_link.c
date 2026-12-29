/***********************************************************************************
 * FILE ID         : mav_link.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Two-way MAVLink v2 radio link (see mav_link.h)
 ***********************************************************************************/

#include "mav_link.h"
#include "mavlink_out.h"
#include "tune_link.h"
#include "mission.h"
#include "orchestrator.h"
#include "board.h"
#include "hal_timer.h"
#include "hal_uart.h"

#include <stddef.h>
#include <string.h>

#include "mavlink_lib.h"
#include "common/mavlink_msg_set_mode.h"
#include "common/mavlink_msg_param_request_read.h"
#include "common/mavlink_msg_param_request_list.h"
#include "common/mavlink_msg_param_value.h"
#include "common/mavlink_msg_param_set.h"
#include "common/mavlink_msg_mission_request.h"
#include "common/mavlink_msg_mission_request_int.h"
#include "common/mavlink_msg_mission_request_list.h"
#include "common/mavlink_msg_mission_set_current.h"
#include "common/mavlink_msg_mission_count.h"
#include "common/mavlink_msg_mission_clear_all.h"
#include "common/mavlink_msg_mission_item_reached.h"
#include "common/mavlink_msg_mission_item_int.h"
#include "common/mavlink_msg_mission_ack.h"
#include "common/mavlink_msg_command_int.h"
#include "common/mavlink_msg_command_long.h"
#include "common/mavlink_msg_command_ack.h"
#include "common/mavlink_msg_statustext.h"
#include "standard/mavlink_msg_autopilot_version.h"
#include "ardupilotmega/mavlink_msg_autopilot_version_request.h"

/* The table in mavlink_lib.h against the official headers. */
#define ML_CHECK(name, id, crc, shortest, longest)                             \
    _Static_assert(MAVLINK_MSG_ID_##name == (id) &&                            \
                   MAVLINK_MSG_ID_##name##_CRC == (crc) &&                     \
                   MAVLINK_MSG_ID_##name##_MIN_LEN == (shortest) &&            \
                   MAVLINK_MSG_ID_##name##_LEN == (longest), #name);
MAVLINK_LIB_RX(ML_CHECK)

#define ML_UART                 BOARD_RADIO_UART
#define ML_BAUD                 57600U
#define ML_SYSTEM               1U
#define ML_COMPONENT            1U          /* MAV_COMP_ID_AUTOPILOT1 */

#define ML_RX_PER_PASS          32U
#define ML_RX_BREAK_MS          100U        /* silence inside a packet: give it up */
#define ML_LISTEN_MS            10U         /* quiet this long before we talk      */
#define ML_LISTEN_MAX_MS        300U        /* but never silent longer than this   */
#define ML_GAP_MS               60U         /* after each of our packets: time to answer */
#define ML_SLOT_MIN_MS          10U         /* + 0..63 ms random, see transmit()   */
#define ML_TRANSFER_MS          1000U       /* quiet telemetry after a request     */

#define ML_FLUSH                270U        /* longest packet, rounded up (46 ms)  */

#define ML_ITEM_RETRY_MS        1000U
#define ML_ITEM_TRIES           8U
#define ML_REPEAT_MS            200U        /* do not ask twice for one duplicate  */
#define ML_DONE_MS              10000U      /* repeat the last answer this long    */

#define ML_BATTERY_MS           3000U
#define ML_REPLIES              8U
#define ML_WIRE_MAX             (MISSION_MAX_ITEMS + 1U)    /* + home */

/* Values from common.xml and ardupilotmega.xml (the pymavlink test compares
 * them with the official definitions). */
enum { ACK_OK = 0, ACK_FRAME = 2, ACK_UNSUPPORTED = 3, ACK_NO_SPACE = 4, ACK_INVALID = 5,
       ACK_PARAM1 = 6, ACK_PARAM2 = 7, ACK_PARAM3 = 8, ACK_LAT = 10, ACK_LON = 11,
       ACK_ALT = 12, ACK_SEQUENCE = 13, ACK_DENIED = 14, ACK_CANCELLED = 15 };
enum { RES_ACCEPTED = 0, RES_REJECTED = 1, RES_DENIED = 2, RES_UNSUPPORTED = 3 };
enum { CMD_WAYPOINT = 16, CMD_RTL = 20, CMD_LAND = 21, CMD_SET_MODE = 176, CMD_PAUSE = 193,
       CMD_MOTOR_TEST = 209, CMD_SET_CURRENT = 224, CMD_MISSION_START = 300, CMD_ARM = 400,
       CMD_REQUEST_MESSAGE = 512, CMD_REQUEST_VERSION = 520 };
enum { FRAME_GLOBAL = 0, FRAME_REL_ALT = 3, FRAME_REL_ALT_INT = 6 };
enum { STATE_NO_MISSION = 1, STATE_NOT_STARTED = 2, STATE_ACTIVE = 3, STATE_PAUSED = 4,
       STATE_COMPLETE = 5 };
enum { SAY_WARNING = 4, SAY_INFO = 6 };       /* MAV_SEVERITY */
#define PARAM_TYPE_INT32        6U
#define CAPABILITIES            (0x4U /* MISSION_INT */ | 0x8U /* COMMAND_INT */ | \
                                 0x2000U /* MAVLINK2 */)
#define FIRMWARE_VERSION        0x00010000U     /* 0.1.0, development */

typedef struct { uint8_t sys, comp; } peer_t;

static struct
{
    bool     up;
    bool     heard;                         /* a byte has ever arrived */
    bool     answered;                      /* ... since our last packet */
    uint32_t last_rx_ms, last_tx_ms;
    uint32_t slot_ms, slot_wait_ms;         /* telemetry: last look, wait until the next */
    uint32_t random;

    /* answers waiting for a quiet moment */
    uint8_t  reply[ML_REPLIES][MAVLINK_OUT_MAX];
    uint8_t  reply_len[ML_REPLIES];
    uint8_t  reply_head, reply_count;
    bool     flush;                         /* the other side seems deaf, see heard_before */
    uint8_t  last[MAVLINK_OUT_MAX];         /* its last message */
    uint8_t  last_len;
    uint32_t last_id;
    uint8_t  param_next;                    /* list position, PARAMS = idle */

    /* a mission being received */
    bool           loading;
    peer_t         from;
    uint16_t       total, next;             /* wire numbers, with home */
    uint8_t        tries;
    uint32_t       asked_ms;
    mission_item_t item[MISSION_MAX_ITEMS];
    int32_t        new_home_lat, new_home_lon;
    uint32_t       new_home_alt;            /* float bits */

    /* how the last upload ended, for a ground station that missed it */
    bool     done;
    peer_t   done_for;
    uint8_t  done_ack;
    uint32_t done_ms;

    int32_t  home_lat, home_lon;            /* item 0 of the stored mission */
    uint32_t home_alt;

    bool     transfer;
    uint32_t transfer_ms;

    mav_link_handler_t handler;
    mav_link_nav_t     nav;
    bool     battery;
    uint32_t battery_ms;
    uint16_t battery_mv;
    int16_t  battery_ca;
    int8_t   battery_pct;
} g;

static mavlink_message_t g_rx, g_tx;

/* ============================================================================
 * NUMBERS (float fields as bits: no FPU, soft float gives wrong results)
 * ========================================================================== */

static uint32_t bits_of(const void *field)
{
    uint32_t b;
    memcpy(&b, field, sizeof(b));
    return b;
}

/* float bits x scale -> nearest integer.  false: NaN, infinite or too large. */
static bool float_to_int(uint32_t bits, uint32_t scale, int32_t *out)
{
    int32_t  exponent = (int32_t)((bits >> 23) & 0xFFU);
    uint64_t v = (uint64_t)((bits & 0x007FFFFFUL) | 0x00800000UL) * scale;

    if (exponent == 255)
        return false;
    int32_t shift = exponent - 150;
    if (exponent == 0 || shift < -60)
        v = 0;                              /* zero, or far below one unit */
    else if (shift > 8)
        return false;                       /* 2^32 and more */
    else if (shift >= 0)
        v <<= (uint32_t)shift;
    else
        v = (v + ((uint64_t)1 << (uint32_t)(-shift - 1))) >> (uint32_t)(-shift);
    if (v > (uint64_t)INT32_MAX)
        return false;
    *out = (bits & 0x80000000UL) ? -(int32_t)v : (int32_t)v;
    return true;
}

/* ============================================================================
 * SENDING
 * ========================================================================== */

/* Queue g_tx.  Full queue: dropped, the ground station asks again. */
static void reply(void)
{
    if (g.reply_count >= ML_REPLIES || (uint32_t)g_tx.len + 12U > MAVLINK_OUT_MAX)
        return;
    uint8_t i = (uint8_t)((g.reply_head + g.reply_count) % ML_REPLIES);
    g.reply_len[i] = (uint8_t)mavlink_msg_to_send_buffer(g.reply[i], &g_tx);
    g.reply_count++;
}

static char *put_text(char *p, const char *end, const char *s)
{
    while (*s != '\0' && p < end)
        *p++ = *s++;
    return p;
}

/* "<a><number><b>"; number < 0: left out */
static void say(uint8_t severity, const char *a, int32_t number, const char *b)
{
    mavlink_statustext_t m;
    memset(&m, 0, sizeof(m));
    m.severity = severity;
    char *p = m.text;
    const char *end = m.text + sizeof(m.text);
    p = put_text(p, end, a);
    if (number >= 0)
    {
        char d[11];
        uint32_t i = sizeof(d) - 1U;
        d[i] = '\0';
        do { d[--i] = (char)('0' + number % 10); number /= 10; } while (number > 0);
        p = put_text(p, end, &d[i]);
    }
    (void)put_text(p, end, b);
    (void)mavlink_msg_statustext_encode(ML_SYSTEM, ML_COMPONENT, &g_tx, &m);
    reply();
}

static void send_mission_ack(peer_t to, uint8_t result, uint8_t mission_type)
{
    mavlink_mission_ack_t m;
    memset(&m, 0, sizeof(m));
    m.target_system = to.sys;
    m.target_component = to.comp;
    m.type = result;
    m.mission_type = mission_type;
    (void)mavlink_msg_mission_ack_encode(ML_SYSTEM, ML_COMPONENT, &g_tx, &m);
    reply();
}

/* The two parameter values that never change, and the mission length. */
static const char *const PARAM_NAME[] = { "FRAME_CLASS", "MIS_TOTAL", "SYSID_THISMAV" };
#define PARAMS  ((uint8_t)(sizeof(PARAM_NAME) / sizeof(PARAM_NAME[0])))

static void send_param(uint8_t i)
{
    const int32_t value = (i == 0U) ? 1 /* quad */ : (i == 1U) ? (int32_t)mission_count()
                                                               : (int32_t)ML_SYSTEM;
    mavlink_param_value_t m;
    memset(&m, 0, sizeof(m));
    uint32_t bits = mavlink_out_float_bits(value, 0);
    memcpy(&m.param_value, &bits, sizeof(bits));
    m.param_count = PARAMS;
    m.param_index = i;
    (void)put_text(m.param_id, m.param_id + sizeof(m.param_id), PARAM_NAME[i]);
    m.param_type = PARAM_TYPE_INT32;
    (void)mavlink_msg_param_value_encode(ML_SYSTEM, ML_COMPONENT, &g_tx, &m);
    reply();
}

static void send_version(void)
{
    mavlink_autopilot_version_t m;
    memset(&m, 0, sizeof(m));
    m.capabilities = CAPABILITIES;
    m.flight_sw_version = FIRMWARE_VERSION;
    (void)mavlink_msg_autopilot_version_encode(ML_SYSTEM, ML_COMPONENT, &g_tx, &m);
    reply();
}

/* ============================================================================
 * MISSION
 * ========================================================================== */

static bool same_peer(peer_t a, peer_t b) { return a.sys == b.sys && a.comp == b.comp; }

static bool mission_running(void)
{
    return g.nav == MAV_LINK_NAV_MISSION && orchestrator_is_armed();
}

static void ask_item(uint32_t now_ms)
{
    mavlink_mission_request_int_t m;
    memset(&m, 0, sizeof(m));
    m.target_system = g.from.sys;
    m.target_component = g.from.comp;
    m.seq = g.next;
    (void)mavlink_msg_mission_request_int_encode(ML_SYSTEM, ML_COMPONENT, &g_tx, &m);
    reply();
    g.asked_ms = now_ms;
}

/* The upload is over, well or badly: answer, and remember the answer. */
static void upload_end(uint8_t ack, uint32_t now_ms)
{
    g.loading = false;
    g.done = true;
    g.done_for = g.from;
    g.done_ack = ack;
    g.done_ms = now_ms;
    send_mission_ack(g.from, ack, 0);
}

static void refuse_item(uint16_t seq, uint8_t ack, const char *why, uint32_t now_ms)
{
    upload_end(ack, now_ms);
    say(SAY_WARNING, "Mission refused: item ", seq, why);
}

static void on_count(peer_t from, const mavlink_mission_count_t *m, uint32_t now_ms)
{
    if (m->mission_type != 0U)              /* fence, rally points */
    {
        send_mission_ack(from, ACK_UNSUPPORTED, m->mission_type);
        return;
    }
    if (g.loading && !same_peer(from, g.from))
    {
        send_mission_ack(from, ACK_DENIED, 0);
        return;
    }
    g.from = from;
    if (mission_running())
    {
        upload_end(ACK_DENIED, now_ms);
        say(SAY_WARNING, "Mission refused: one is being flown", -1, "");
    }
    else if (m->count > ML_WIRE_MAX)
    {
        upload_end(ACK_NO_SPACE, now_ms);
        say(SAY_WARNING, "Mission refused: more than ", MISSION_MAX_ITEMS, " waypoints");
    }
    else if (m->count == 0U)                /* the standard's way to clear */
    {
        mission_clear();
        upload_end(ACK_OK, now_ms);
        mavlink_out_mission_now();
    }
    else
    {
        g.loading = true;
        g.done = false;
        g.total = m->count;
        g.next = 0;
        g.tries = 0;
        ask_item(now_ms);
    }
}

/* One waypoint from the wire.  Returns the answer code; *why says it in words. */
static uint8_t read_item(const mavlink_mission_item_int_t *m, mission_item_t *it, const char **why)
{
    int32_t hold_ms, radius_cm, pass_cm;

    *why = " is not a waypoint";
    if (m->command != CMD_WAYPOINT)
        return ACK_UNSUPPORTED;
    *why = ": height must be above home";
    if (m->frame != FRAME_REL_ALT && m->frame != FRAME_REL_ALT_INT)
        return ACK_FRAME;
    *why = ": bad hold time";
    if (!float_to_int(bits_of(&m->param1), 1000U, &hold_ms) || hold_ms < 0 ||
        hold_ms > (int32_t)MISSION_HOLD_MAX_S * 1000)
        return ACK_PARAM1;
    *why = ": bad radius";
    if (!float_to_int(bits_of(&m->param2), 100U, &radius_cm) || radius_cm < 0 ||
        radius_cm > (int32_t)MISSION_RADIUS_MAX_CM)
        return ACK_PARAM2;
    *why = ": pass-by radius not supported";
    if (!float_to_int(bits_of(&m->param3), 100U, &pass_cm) || pass_cm != 0)
        return ACK_PARAM3;
    *why = ": bad height";
    if (!float_to_int(bits_of(&m->z), 100U, &it->alt_cm))
        return ACK_ALT;

    it->lat_e7 = m->x;
    it->lon_e7 = m->y;
    it->hold_s = (uint16_t)((hold_ms + 999) / 1000);    /* never wait less than asked */
    it->accept_radius_cm = (uint16_t)radius_cm;
    switch (mission_check_item(it))
    {
        case MISSION_OK:            return ACK_OK;
        case MISSION_ERR_LAT:       *why = ": bad latitude";    return ACK_LAT;
        case MISSION_ERR_LON:       *why = ": bad longitude";   return ACK_LON;
        case MISSION_ERR_ALT:       *why = ": height not 1 to 120 m"; return ACK_ALT;
        case MISSION_ERR_RADIUS:    *why = ": radius not 0.5 to 50 m"; return ACK_PARAM2;
        default:                    *why = " is bad";           return ACK_INVALID;
    }
}

static void upload_complete(uint32_t now_ms)
{
    if (mission_running())                  /* it was started during the upload */
    {
        upload_end(ACK_DENIED, now_ms);
        return;
    }
    if (g.total == 1U)                      /* only home: an empty plan */
    {
        mission_clear();
        upload_end(ACK_OK, now_ms);
        say(SAY_INFO, "Mission cleared", -1, "");
    }
    else
    {
        uint16_t bad;
        if (mission_replace(g.item, (uint16_t)(g.total - 1U), &bad) != MISSION_OK)
        {
            refuse_item((uint16_t)(bad + 1U), ACK_INVALID, " is bad", now_ms);
            return;
        }
        g.home_lat = g.new_home_lat;
        g.home_lon = g.new_home_lon;
        g.home_alt = g.new_home_alt;
        upload_end(ACK_OK, now_ms);
        say(SAY_INFO, "Mission stored: ", mission_count(), " waypoints");
    }
    mavlink_out_mission_now();
}

static void on_item(peer_t from, const mavlink_mission_item_int_t *m, uint32_t now_ms)
{
    if (m->mission_type != 0U)
    {
        send_mission_ack(from, ACK_UNSUPPORTED, m->mission_type);
        return;
    }
    if (!g.loading)
    {
        /* Our last answer was lost, or this is the item Mission Planner sends
         * even after a refusal: say it again. */
        bool ended = g.done && same_peer(from, g.done_for) &&
                     (uint32_t)(now_ms - g.done_ms) < ML_DONE_MS;
        send_mission_ack(from, ended ? g.done_ack : ACK_SEQUENCE, 0);
        return;
    }
    if (!same_peer(from, g.from))
        return;
    if (m->seq != g.next)                   /* a repeat: our request was lost */
    {
        if ((uint32_t)(now_ms - g.asked_ms) >= ML_REPEAT_MS)
            ask_item(now_ms);
        return;
    }

    if (m->seq == 0U)
    {
        g.new_home_lat = m->x;
        g.new_home_lon = m->y;
        g.new_home_alt = bits_of(&m->z);
    }
    else
    {
        const char *why;
        uint8_t ack = read_item(m, &g.item[m->seq - 1U], &why);
        if (ack != ACK_OK)
        {
            refuse_item(m->seq, ack, why, now_ms);
            return;
        }
    }
    g.next++;
    g.tries = 0;
    if (g.next == g.total)
        upload_complete(now_ms);
    else
        ask_item(now_ms);
}

static void upload_service(uint32_t now_ms)
{
    if (!g.loading || (uint32_t)(now_ms - g.asked_ms) < ML_ITEM_RETRY_MS)
        return;
    if (++g.tries < ML_ITEM_TRIES)
        ask_item(now_ms);
    else
    {
        upload_end(ACK_CANCELLED, now_ms);
        say(SAY_WARNING, "Mission upload stopped at item ", g.next, ", old one kept");
    }
}

static void send_count(peer_t to, uint8_t mission_type)
{
    if (mission_type != 0U)
    {
        send_mission_ack(to, ACK_UNSUPPORTED, mission_type);
        return;
    }
    mavlink_mission_count_t m;
    memset(&m, 0, sizeof(m));
    m.target_system = to.sys;
    m.target_component = to.comp;
    m.count = mission_valid() ? (uint16_t)(mission_count() + 1U) : 0U;
    (void)mavlink_msg_mission_count_encode(ML_SYSTEM, ML_COMPONENT, &g_tx, &m);
    reply();
}

static void send_item(peer_t to, uint16_t seq, uint8_t mission_type)
{
    mission_item_t it;
    if (mission_type != 0U || !mission_valid() || seq > mission_count())
    {
        send_mission_ack(to, mission_type != 0U ? ACK_UNSUPPORTED : ACK_SEQUENCE, mission_type);
        return;
    }
    mavlink_mission_item_int_t m;
    memset(&m, 0, sizeof(m));
    m.target_system = to.sys;
    m.target_component = to.comp;
    m.seq = seq;
    m.command = CMD_WAYPOINT;
    m.autocontinue = 1U;
    if (seq == 0U)
    {
        m.frame = FRAME_GLOBAL;
        m.x = g.home_lat;
        m.y = g.home_lon;
        memcpy(&m.z, &g.home_alt, sizeof(g.home_alt));
    }
    else
    {
        (void)mission_get((uint16_t)(seq - 1U), &it);
        /* x / 100 without floats: x * round(2^40 / 100) / 2^40 */
        uint32_t hold = mavlink_out_float_bits(it.hold_s, 0);
        uint32_t radius = mavlink_out_float_bits((int64_t)it.accept_radius_cm * 10995116278LL, -40);
        uint32_t alt = mavlink_out_float_bits((int64_t)it.alt_cm * 10995116278LL, -40);
        memcpy(&m.param1, &hold, sizeof(hold));
        memcpy(&m.param2, &radius, sizeof(radius));
        memcpy(&m.z, &alt, sizeof(alt));
        m.frame = FRAME_REL_ALT;
        m.x = it.lat_e7;
        m.y = it.lon_e7;
        m.current = (seq == mission_current() + 1U) ? 1U : 0U;
    }
    (void)mavlink_msg_mission_item_int_encode(ML_SYSTEM, ML_COMPONENT, &g_tx, &m);
    reply();
}

static void on_clear(peer_t from, uint8_t mission_type)
{
    uint8_t ack = ACK_OK;
    if (mission_type != 0U && mission_type != 255U)     /* 255 = all types */
        ack = ACK_UNSUPPORTED;
    else if (mission_running() || g.loading)
        ack = ACK_DENIED;
    else
    {
        mission_clear();
        mavlink_out_mission_now();
    }
    send_mission_ack(from, ack, mission_type);
}

/* Wire number: 0 (home) and 1 both mean the first waypoint. */
static bool set_current(uint32_t seq)
{
    bool ok = !mission_running() && seq <= MISSION_MAX_ITEMS &&
              mission_set_current((uint16_t)(seq > 0U ? seq - 1U : 0U));
    mavlink_out_mission_now();              /* shows the item in use either way */
    return ok;
}

/* ============================================================================
 * COMMANDS
 * ========================================================================== */

static uint8_t navigate(mav_link_command_t c)
{
    static const mav_link_nav_t WANT[] =
    {
        [MAV_LINK_START] = MAV_LINK_NAV_MISSION, [MAV_LINK_RTL]   = MAV_LINK_NAV_RTL,
        [MAV_LINK_LAND]  = MAV_LINK_NAV_LAND,    [MAV_LINK_ABORT] = MAV_LINK_NAV_HOLD,
    };
    if (g.handler == NULL)
        return RES_UNSUPPORTED;             /* no navigation in this firmware */
    if (!orchestrator_is_armed() || (c == MAV_LINK_START && !mission_valid()))
        return RES_REJECTED;
    if (g.nav == WANT[c])
        return RES_ACCEPTED;                /* a repeat */
    return g.handler(c) ? RES_ACCEPTED : RES_REJECTED;
}

static uint8_t set_mode(uint32_t base_mode, int32_t mode)
{
    if ((base_mode & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED) == 0U)
        return RES_DENIED;
    switch (mode)
    {
        case MAVLINK_MODE_AUTO:     return navigate(MAV_LINK_START);
        case MAVLINK_MODE_RTL:      return navigate(MAV_LINK_RTL);
        case MAVLINK_MODE_LAND:     return navigate(MAV_LINK_LAND);
        case MAVLINK_MODE_BRAKE:
        case MAVLINK_MODE_LOITER:
        case MAVLINK_MODE_POSHOLD:  return navigate(MAV_LINK_ABORT);
        default:                    return RES_DENIED;  /* the pilot's switches choose */
    }
}

/* p1, p2: float bits */
static void on_command(peer_t from, uint16_t command, uint32_t p1_bits, uint32_t p2_bits)
{
    uint8_t result = RES_UNSUPPORTED;
    int32_t p1, p2;
    bool version = false;

    if (!float_to_int(p1_bits, 1U, &p1))
        p1 = -1;
    if (!float_to_int(p2_bits, 1U, &p2))
        p2 = -1;

    switch (command)
    {
        case CMD_ARM:
        case CMD_MOTOR_TEST:    result = RES_DENIED;    break;      /* never from here */
        case CMD_MISSION_START: /* only the whole mission, not a part of it */
            result = (p1 == 0 && p2 == 0) ? navigate(MAV_LINK_START) : RES_DENIED;
            break;
        case CMD_RTL:           result = navigate(MAV_LINK_RTL);    break;
        case CMD_LAND:          result = navigate(MAV_LINK_LAND);   break;
        case CMD_PAUSE:         /* 0 = stop here, 1 = go on (use mission start) */
            result = (p1 == 0) ? navigate(MAV_LINK_ABORT) : RES_UNSUPPORTED;
            break;
        case CMD_SET_MODE:
            result = (p1 >= 0) ? set_mode((uint32_t)p1, p2) : RES_DENIED;
            break;
        case CMD_SET_CURRENT:
            result = (p1 >= 0 && set_current((uint32_t)p1)) ? RES_ACCEPTED : RES_REJECTED;
            break;
        case CMD_REQUEST_MESSAGE:
            version = (p1 == MAVLINK_MSG_ID_AUTOPILOT_VERSION);
            result = version ? RES_ACCEPTED : RES_UNSUPPORTED;
            break;
        case CMD_REQUEST_VERSION:
            version = true;
            result = RES_ACCEPTED;
            break;
        default:
            break;
    }

    mavlink_command_ack_t m;
    memset(&m, 0, sizeof(m));
    m.command = command;
    m.result = result;
    m.target_system = from.sys;
    m.target_component = from.comp;
    (void)mavlink_msg_command_ack_encode(ML_SYSTEM, ML_COMPONENT, &g_tx, &m);
    reply();
    if (version)
        send_version();
}

/* ============================================================================
 * RECEIVING
 * ========================================================================== */

static bool for_us(uint8_t system, uint8_t component)
{
    return system == ML_SYSTEM && (component == ML_COMPONENT || component == 0U);
}

/* By index, or by name when the index is -1.  PARAMS = no such parameter. */
static uint8_t find_param(int32_t index, const char id[16])
{
    if (index >= 0)
        return index < (int32_t)PARAMS ? (uint8_t)index : PARAMS;
    uint8_t i = 0;
    while (i < PARAMS && strncmp(id, PARAM_NAME[i], 16) != 0)
        i++;
    return i;
}

/* The same message word for word again: our answer did not get through.  Often
 * the reason is a packet of ours with a damaged length byte.  The ground
 * station then waits for up to 255 more bytes and takes our answers for part of
 * that packet (Mission Planner waits 1.2 s after the LAST byte, so every
 * heartbeat makes it wait longer).  Zeros fill the false packet; a healthy
 * receiver skips them. */
static void heard_before(void)
{
    const char *payload = _MAV_PAYLOAD(&g_rx);
    uint8_t len = g_rx.len > sizeof(g.last) ? (uint8_t)sizeof(g.last) : g_rx.len;

    if (g_rx.msgid == g.last_id && len == g.last_len && memcmp(payload, g.last, len) == 0)
        g.flush = true;
    g.last_id = g_rx.msgid;
    g.last_len = len;
    memcpy(g.last, payload, len);
}

#define DECODE(name)                                                           \
    mavlink_##name##_t m;                                                      \
    mavlink_msg_##name##_decode(&g_rx, &m);                                    \
    if (!for_us(m.target_system, m.target_component))                          \
        return

static void on_message(uint32_t now_ms)
{
    if (g_rx.sysid == 0U || g_rx.sysid == ML_SYSTEM || g_rx.sysid > 255U)
        return;                             /* our own echo, or nobody */
    const peer_t from = { (uint8_t)g_rx.sysid, g_rx.compid };
    if (g_rx.msgid != MAVLINK_MSG_ID_HEARTBEAT)
        heard_before();

    switch (g_rx.msgid)
    {
        case MAVLINK_MSG_ID_MISSION_COUNT:
        {
            DECODE(mission_count);
            on_count(from, &m, now_ms);
            break;
        }
        case MAVLINK_MSG_ID_MISSION_ITEM_INT:
        {
            DECODE(mission_item_int);
            on_item(from, &m, now_ms);
            break;
        }
        case MAVLINK_MSG_ID_MISSION_REQUEST_LIST:
        {
            DECODE(mission_request_list);
            send_count(from, m.mission_type);
            break;
        }
        case MAVLINK_MSG_ID_MISSION_REQUEST_INT:
        {
            DECODE(mission_request_int);
            send_item(from, m.seq, m.mission_type);
            break;
        }
        case MAVLINK_MSG_ID_MISSION_REQUEST:    /* old form, same answer */
        {
            DECODE(mission_request);
            send_item(from, m.seq, m.mission_type);
            break;
        }
        case MAVLINK_MSG_ID_MISSION_CLEAR_ALL:
        {
            DECODE(mission_clear_all);
            on_clear(from, m.mission_type);
            return;
        }
        case MAVLINK_MSG_ID_MISSION_SET_CURRENT:
        {
            DECODE(mission_set_current);
            if (!set_current(m.seq))
                say(SAY_WARNING, "Current item not changed", -1, "");
            return;
        }
        case MAVLINK_MSG_ID_COMMAND_LONG:
        {
            DECODE(command_long);
            on_command(from, m.command, bits_of(&m.param1), bits_of(&m.param2));
            return;
        }
        case MAVLINK_MSG_ID_COMMAND_INT:
        {
            DECODE(command_int);
            on_command(from, m.command, bits_of(&m.param1), bits_of(&m.param2));
            return;
        }
        case MAVLINK_MSG_ID_SET_MODE:           /* old form, has no answer */
        {
            mavlink_set_mode_t m;
            mavlink_msg_set_mode_decode(&g_rx, &m);
            if (m.target_system == ML_SYSTEM && m.custom_mode <= 255U)
                (void)set_mode(m.base_mode, (int32_t)m.custom_mode);
            return;
        }
        case MAVLINK_MSG_ID_PARAM_REQUEST_LIST:
        {
            DECODE(param_request_list);
            g.param_next = 0;
            break;
        }
        case MAVLINK_MSG_ID_PARAM_REQUEST_READ:
        {
            DECODE(param_request_read);
            uint8_t i = find_param(m.param_index, m.param_id);
            if (i < PARAMS)
                send_param(i);
            break;
        }
        case MAVLINK_MSG_ID_PARAM_SET:          /* read-only: answer the old value */
        {
            DECODE(param_set);
            uint8_t i = find_param(-1, m.param_id);
            if (i < PARAMS)
                send_param(i);
            return;
        }
        case MAVLINK_MSG_ID_AUTOPILOT_VERSION_REQUEST:
        {
            DECODE(autopilot_version_request);
            send_version();
            return;
        }
        default:
            return;
    }
    g.transfer = true;                      /* mission or parameters: keep quiet */
    g.transfer_ms = now_ms;
}

static void receive(uint32_t now_ms)
{
    uint8_t buf[ML_RX_PER_PASS];
    mavlink_status_t status;
    int n = hal_uart_read(ML_UART, buf, sizeof(buf), 0);

    /* A damaged length byte makes the parser wait for up to 280 bytes and would
     * swallow the packets that follow.  Packets have no pauses inside, so after
     * a silence start afresh. */
    if (g.heard && (uint32_t)(now_ms - g.last_rx_ms) >= ML_RX_BREAK_MS)
        mavlink_reset_channel_status(0);
    if (n <= 0)
        return;
    g.heard = true;
    g.answered = true;
    g.last_rx_ms = now_ms;
    for (int i = 0; i < n; i++)
        if (mavlink_parse_char(0, buf[i], &g_rx, &status) != 0U)
            on_message(now_ms);
}

/* ============================================================================
 * TELEMETRY
 * ========================================================================== */

static void fill_vehicle(uint32_t now_ms, const mavlink_out_board_t *b, mavlink_out_vehicle_t *v)
{
    orchestrator_status_t st;
    memset(&st, 0, sizeof(st));
    if (!b->starting && !b->not_safe)       /* the orchestrator exists only after the self-test */
        orchestrator_get_status(&st);
    mav_link_nav_t nav = st.armed ? g.nav : MAV_LINK_NAV_OFF;

    v->mode = st.alt_hold ? MAVLINK_MODE_ALT_HOLD : MAVLINK_MODE_STABILIZE;
    if (nav == MAV_LINK_NAV_MISSION)
        v->mode = MAVLINK_MODE_AUTO;
    else if (nav == MAV_LINK_NAV_RTL)
        v->mode = MAVLINK_MODE_RTL;
    else if (nav == MAV_LINK_NAV_HOLD || nav == MAV_LINK_NAV_DONE)
        v->mode = MAVLINK_MODE_BRAKE;
    if (nav == MAV_LINK_NAV_LAND || st.fs_descent)
        v->mode = MAVLINK_MODE_LAND;

    if (g.battery && (uint32_t)(now_ms - g.battery_ms) > ML_BATTERY_MS)
        g.battery = false;
    v->battery_ok = g.battery;
    v->battery_mv = g.battery_mv;
    v->battery_ca = g.battery_ca;
    v->battery_pct = g.battery_pct;

    bool have = mission_valid();
    v->mission_seq = have ? (uint16_t)(mission_current() + 1U) : 0U;
    v->mission_total = have ? mission_count() : 0xFFFFU;
    v->mission_state = !have                       ? STATE_NO_MISSION
                     : nav == MAV_LINK_NAV_MISSION ? STATE_ACTIVE
                     : nav == MAV_LINK_NAV_DONE    ? STATE_COMPLETE
                     : nav == MAV_LINK_NAV_HOLD    ? STATE_PAUSED : STATE_NOT_STARTED;

    if (g.transfer && (uint32_t)(now_ms - g.transfer_ms) >= ML_TRANSFER_MS)
        g.transfer = false;
    v->heartbeat_only = g.loading || g.transfer;
}

/* Our turn?  The other side is not talking (or has been for so long that we
 * must), and it had time to answer our last packet, or did so already. */
static bool our_turn(uint32_t now_ms)
{
    uint32_t since_tx = (uint32_t)(now_ms - g.last_tx_ms);
    if (since_tx >= ML_LISTEN_MAX_MS)
        return true;
    if (g.heard && (uint32_t)(now_ms - g.last_rx_ms) < ML_LISTEN_MS)
        return false;
    return g.answered || since_tx >= ML_GAP_MS;
}

static bool send_now(const uint8_t *packet, uint32_t len, uint32_t now_ms)
{
    if (hal_uart_write_nb(ML_UART, packet, len) <= 0)
        return false;
    g.last_tx_ms = now_ms;
    g.answered = false;
    return true;
}

/* At most one packet per pass, and none while one is still going out. */
static void transmit(uint32_t now_ms)
{
    if (hal_uart_tx_pending(ML_UART) > 0U || !our_turn(now_ms))
        return;

    if (g.flush)
    {
        static const uint8_t zeros[ML_FLUSH];
        (void)send_now(zeros, sizeof(zeros), now_ms);
        g.flush = false;
        g.answered = true;                  /* the answer follows at once */
        return;
    }

    if (g.reply_count == 0U && g.param_next < PARAMS)
        send_param(g.param_next++);

    if (g.reply_count > 0U)
    {
        uint8_t i = g.reply_head;
        if (!send_now(g.reply[i], g.reply_len[i], now_ms))
            return;                         /* no room: next pass */
        g.reply_head = (uint8_t)((i + 1U) % ML_REPLIES);
        g.reply_count--;
        return;
    }

    /* Telemetry at slightly random times.  A ground station repeats a lost
     * request after exactly 1 or 2 s; with fixed periods here each repeat would
     * hit the same telemetry packet again, for ever. */
    if ((uint32_t)(now_ms - g.slot_ms) < g.slot_wait_ms)
        return;
    g.slot_ms = now_ms;
    g.random = g.random * 1664525U + 1013904223U;
    g.slot_wait_ms = ML_SLOT_MIN_MS + (g.random >> 26);         /* + 0..63 */

    mavlink_out_board_t board;
    mavlink_out_vehicle_t vehicle;
    uint8_t packet[MAVLINK_OUT_MAX];
    tune_link_board_state(&board);
    fill_vehicle(now_ms, &board, &vehicle);
    board.vehicle = &vehicle;
    uint32_t n = mavlink_out_next(now_ms, &board, packet);
    if (n > 0U)
        (void)send_now(packet, n, now_ms);
}

/* ============================================================================
 * INTERFACE
 * ========================================================================== */

void mav_link_init(void)
{
    if (!BOARD_UART2_RADIO || g.up)
        return;
    const hal_uart_config_t cfg =
    {
        .baud_rate = ML_BAUD, .data_bits = 8, .stop_bits = 1, .parity = false,
    };
    if (hal_uart_init(ML_UART, &cfg) < 0)
        return;
    g.param_next = PARAMS;
    mavlink_out_start();
    g.up = true;
}

void mav_link_service(void)
{
    if (!BOARD_UART2_RADIO || !g.up)        /* other builds: the code is left out */
        return;
    uint32_t now_ms = (uint32_t)hal_time_ms();
    receive(now_ms);
    upload_service(now_ms);
    transmit(now_ms);
}

void mav_link_set_handler(mav_link_handler_t handler) { g.handler = handler; }

void mav_link_set_nav(mav_link_nav_t nav)
{
    if (nav != g.nav)
        mavlink_out_mission_now();
    g.nav = nav;
}

void mav_link_mission_reached(uint16_t index)
{
    if (!BOARD_UART2_RADIO || !g.up)
        return;
    mavlink_mission_item_reached_t m;
    m.seq = (uint16_t)(index + 1U);
    (void)mavlink_msg_mission_item_reached_encode(ML_SYSTEM, ML_COMPONENT, &g_tx, &m);
    reply();
    mavlink_out_mission_now();
}

void mav_link_set_battery(uint16_t millivolt, int16_t current_ca, int8_t percent)
{
    g.battery = true;
    g.battery_ms = (uint32_t)hal_time_ms();
    g.battery_mv = millivolt;
    g.battery_ca = current_ca;
    g.battery_pct = percent;
}
