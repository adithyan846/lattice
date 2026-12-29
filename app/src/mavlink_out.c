/***********************************************************************************
 * FILE ID         : mavlink_out.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : MAVLink v2 telemetry: message builder (see mavlink_out.h)
 ***********************************************************************************/

#include "mavlink_out.h"
#include "tune_link.h"          /* TL_FAIL_* */
#include "events.h"
#include "orchestrator.h"
#include "gps.h"

#include <stddef.h>
#include <string.h>

#include "mavlink_lib.h"
#include "common/mavlink_msg_sys_status.h"
#include "common/mavlink_msg_attitude.h"
#include "common/mavlink_msg_statustext.h"
#include "common/mavlink_msg_gps_raw_int.h"
#include "common/mavlink_msg_mission_current.h"
#include "standard/mavlink_msg_global_position_int.h"

#define MO_SYSTEM_ID            1U
#define MO_FRAMING              12U     /* v2 header 10 + checksum 2 */

#define MO_HEARTBEAT_MS         1000U
#define MO_SYS_STATUS_MS        1000U
#define MO_ATTITUDE_MS          100U
#define MO_ATTITUDE_RADIO_MS    250U    /* half-duplex radio: leave room to listen */
#define MO_GPS_RAW_MS           1000U
#define MO_MISSION_MS           1000U
#define MO_POSITION_MS          500U
#define MO_TEXT_GAP_MS          200U
#define MO_TEXT_LEN             50U     /* STATUSTEXT text field */

/* From common.xml (common.h is not copied; the pymavlink test checks them). */
#define MO_SENSOR_GYRO          0x00000001UL
#define MO_SENSOR_ACCEL         0x00000002UL
#define MO_SENSOR_MAG           0x00000004UL
#define MO_SENSOR_BARO          0x00000008UL
#define MO_SENSOR_GPS           0x00000020UL
#define MO_SENSOR_RC            0x00010000UL

#define MO_LOOP_US              2000U   /* 500 Hz control loop */
#define MO_VOLTAGE_UNKNOWN      0xFFFFU
#define MO_HEADING_UNKNOWN      0xFFFFU

/* pi/180 * 2^36 and pi/18000 * 2^42: degrees -> radians without floats */
#define MO_RAD_PER_DEG_Q36      1199381129LL
#define MO_RAD_PER_CDEG_Q42     767603923LL

typedef struct
{
    uint32_t last_ms;
    bool     sent;              /* false: due at once */
} period_t;

static struct
{
    period_t heartbeat, sys_status, attitude, position, text, gps_raw, mission;
    uint16_t event_sent;        /* newest event already sent */
    int32_t  home_alt_mm;       /* GPS altitude where it was armed */
    bool     home_set;
} g;

static mavlink_message_t g_msg;

/* The one sequence counter and parser state of the link (mavlink_lib.h). */
mavlink_status_t *mavlink_get_channel_status(uint8_t chan)
{
    static mavlink_status_t status;
    (void)chan;
    return &status;
}

/* ============================================================================
 * NUMBERS
 * ========================================================================== */

uint32_t mavlink_out_float_bits(int64_t m, int32_t e)
{
    if (m == 0)
        return 0U;

    uint32_t sign = (m < 0) ? 0x80000000UL : 0U;
    uint64_t mag = (m < 0) ? (uint64_t)0 - (uint64_t)m : (uint64_t)m;

    int32_t top = 63;                       /* highest set bit */
    while ((mag >> top) == 0U)
        top--;

    uint32_t frac;                          /* 24 bits, top one always set */
    if (top > 23)
    {
        uint32_t drop = (uint32_t)(top - 23);
        uint64_t rest = mag & (((uint64_t)1 << drop) - 1U);
        uint64_t half = (uint64_t)1 << (drop - 1U);
        frac = (uint32_t)(mag >> drop);
        if (rest > half || (rest == half && (frac & 1U) != 0U))
            frac++;
        if (frac == 0x01000000UL)           /* rounded up to the next power of two */
        {
            frac >>= 1;
            top++;
        }
    }
    else
    {
        frac = (uint32_t)mag << (uint32_t)(23 - top);
    }

    int32_t exponent = top + e + 127;
    if (exponent <= 0)
        return 0U;
    if (exponent >= 255)
        return sign | 0x7F800000UL;         /* infinity */
    return sign | ((uint32_t)exponent << 23) | (frac & 0x007FFFFFUL);
}

/* Q16.16 degrees (or deg/s) -> radians as float bits */
static uint32_t rad_from_deg(fix16_t deg)
{
    return mavlink_out_float_bits((int64_t)deg * MO_RAD_PER_DEG_Q36, -52);
}

/* 0..35999 -> -pi..pi */
static uint32_t rad_from_heading(int32_t cdeg)
{
    if (cdeg > 18000)
        cdeg -= 36000;
    return mavlink_out_float_bits((int64_t)cdeg * MO_RAD_PER_CDEG_Q42, -42);
}

static int16_t clamp_i16(int32_t v)
{
    return (v > 32767) ? 32767 : (v < -32768) ? -32768 : (int16_t)v;
}

/* ============================================================================
 * TEXT
 * ========================================================================== */

typedef struct
{
    char    s[MO_TEXT_LEN];
    uint8_t n;
} text_t;

static void add(text_t *t, const char *s)
{
    while (*s != '\0' && t->n < MO_TEXT_LEN)
        t->s[t->n++] = *s++;
}

static void add_int(text_t *t, int32_t v)
{
    char buf[12];
    uint32_t i = sizeof(buf) - 1U;
    uint32_t u = (v < 0) ? 0U - (uint32_t)v : (uint32_t)v;

    buf[i] = '\0';
    do
    {
        buf[--i] = (char)('0' + (u % 10U));
        u /= 10U;
    } while (u > 0U);
    if (v < 0)
        buf[--i] = '-';
    add(t, &buf[i]);
}

/* names[i], or the number when it is not in the table */
static void add_name(text_t *t, const char *const *names, uint32_t count, int32_t i)
{
    if (i >= 0 && (uint32_t)i < count && names[i] != NULL)
        add(t, names[i]);
    else
        add_int(t, i);
}

#define COUNT(a) ((uint32_t)(sizeof(a) / sizeof((a)[0])))

/* Same meanings as tools/tuner/tune_proto.py EVENT_TEXT, but at most 50 characters. */
static void event_text(const event_t *e, text_t *t)
{
    static const char *const state[] =
        { "Starting", "Calibrating gyro", "Disarmed", "ARMED", "FAILSAFE: motors stopped" };
    static const char *const refused[] =
        { NULL, "not disarmed", "throttle not at zero", "tilted", "IMU not ready",
          "ESC not ready", "other" };
    static const char *const check[] =
        { NULL, "ESC", "IMU", "barometer", "receiver", "sticks", "motors" };
    static const char *const result[] = { "skipped", "pass", "WARN", "FAIL" };

    switch (e->code)
    {
    case EV_BOOT:           add(t, "Board started"); break;
    case EV_SELFTEST_FAIL:
        add(t, "Self-test FAILED:");
        if (e->aux & TL_FAIL_ESC)  add(t, " ESC");
        if (e->aux & TL_FAIL_IMU)  add(t, " IMU");
        if (e->aux & TL_FAIL_BARO) add(t, " baro");
        if (e->aux & TL_FAIL_RC)   add(t, " receiver");
        break;
    case EV_STATE:          add_name(t, state, COUNT(state), e->aux); break;
    case EV_ARM_REFUSED:
        add(t, "Arming refused: ");
        add_name(t, refused, COUNT(refused), e->aux);
        break;
    case EV_RC_LOST:
        add(t, e->aux == 1U ? "Receiver lost: disarmed" : "Receiver lost");
        break;
    case EV_RC_RESTORED:    add(t, "Receiver back"); break;
    case EV_IMU_ERROR:      add(t, "IMU read error ");        add_int(t, e->value); break;
    case EV_IMU_FAILSAFE:   add(t, "IMU lost: motors stopped"); break;
    case EV_IMU_RECOVERED:  add(t, "IMU recovered"); break;
    case EV_BARO_FAIL:      add(t, "Barometer error ");       add_int(t, e->value); break;
    case EV_ESC_FAIL:       add(t, "ESC write failed"); break;
    case EV_LOOP_OVERRUN:
        add(t, "Loop overrun: tick ");
        add_int(t, e->value);
        add(t, " us, late ");
        add_int(t, e->aux);
        add(t, " us");
        break;
    case EV_TAKEOFF:        add(t, "Takeoff"); break;
    case EV_LANDED:         add(t, "Throttle down"); break;
    case EV_MOTOR_SATURATION:
        add(t, "Motors at their limit for ");
        add_int(t, e->value);
        add(t, " ms");
        break;
    case EV_PARAM_CHANGED:
        add(t, "Parameter ");
        add_int(t, e->aux);
        add(t, " = ");
        add_int(t, e->value);
        add(t, " (raw)");
        break;
    case EV_PARAMS_SAVED:   add(t, "Parameters saved"); break;
    case EV_PARAMS_LOADED:  add(t, "Parameters loaded: ");    add_int(t, e->value); break;
    case EV_PARAMS_ERASED:  add(t, "Saved parameters erased"); break;
    case EV_PARAMS_RESET:   add(t, "Parameters reset to defaults"); break;
    case EV_LEVEL_CAL:
        add(t, e->aux == 0U ? "Level calibration done" : "Level calibration failed");
        break;
    case EV_LINK_DROPS:     add(t, "Link dropped samples: "); add_int(t, e->value); break;
    case EV_GYRO_CAL:
        add(t, e->aux == 0U ? "Gyro calibrated" : "Gyro calibration noisy");
        break;
    case EV_SAVE_FAILED:    add(t, "Parameter save FAILED ");  add_int(t, e->value); break;
    case EV_SELFTEST_ITEM:
        add(t, "Self-test ");
        add_name(t, check, COUNT(check), e->aux);
        add(t, ": ");
        add_name(t, result, COUNT(result), e->value);
        break;
    default:                                /* a code added later */
        add(t, "Event ");
        add_int(t, e->code);
        add(t, ": ");
        add_int(t, e->aux);
        add(t, ", ");
        add_int(t, e->value);
        break;
    }
}

/* ============================================================================
 * MESSAGES  (each fills g_msg and returns true, or false: nothing to send)
 * ========================================================================== */

static bool build_heartbeat(const mavlink_out_board_t *b)
{
    mavlink_heartbeat_t m;
    memset(&m, 0, sizeof(m));
    m.type = MAV_TYPE_QUADROTOR;
    m.autopilot = MAV_AUTOPILOT_GENERIC;
    m.mavlink_version = 3;

    if (b->not_safe)
        m.system_status = MAV_STATE_CRITICAL;
    else if (b->starting)
        m.system_status = MAV_STATE_BOOT;
    else
    {
        m.base_mode = MAV_MODE_FLAG_MANUAL_INPUT_ENABLED | MAV_MODE_FLAG_STABILIZE_ENABLED;
        switch (orchestrator_state())
        {
        case ORCH_STATE_CALIBRATING: m.system_status = MAV_STATE_CALIBRATING; break;
        case ORCH_STATE_DISARMED:    m.system_status = MAV_STATE_STANDBY;     break;
        case ORCH_STATE_ARMED:
            m.system_status = MAV_STATE_ACTIVE;
            m.base_mode |= MAV_MODE_FLAG_SAFETY_ARMED;
            break;
        case ORCH_STATE_FAILSAFE:    m.system_status = MAV_STATE_CRITICAL;    break;
        case ORCH_STATE_BOOT:
        default:                     m.system_status = MAV_STATE_BOOT;        break;
        }
    }
    if (b->vehicle != NULL)
    {
        m.autopilot = MAV_AUTOPILOT_ARDUPILOTMEGA;
        m.base_mode |= MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
        m.custom_mode = (uint32_t)b->vehicle->mode;
        if (b->vehicle->mode == MAVLINK_MODE_AUTO || b->vehicle->mode == MAVLINK_MODE_RTL ||
            b->vehicle->mode == MAVLINK_MODE_LAND)
            m.base_mode |= MAV_MODE_FLAG_GUIDED_ENABLED | MAV_MODE_FLAG_AUTO_ENABLED;
    }
    (void)mavlink_msg_heartbeat_encode(MO_SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &g_msg, &m);
    return true;
}

static bool build_sys_status(uint32_t now_ms, const mavlink_out_board_t *b)
{
    if (b->starting)
        return false;                       /* the checks are not finished */

    uint32_t present = MO_SENSOR_GYRO | MO_SENSOR_ACCEL | MO_SENSOR_BARO | MO_SENSOR_RC;
    uint32_t health = 0;

    if (b->not_safe)                        /* only the self-test result exists */
    {
        if ((b->fail_mask & TL_FAIL_IMU) == 0U)  health |= MO_SENSOR_GYRO | MO_SENSOR_ACCEL;
        if ((b->fail_mask & TL_FAIL_BARO) == 0U) health |= MO_SENSOR_BARO;
        if ((b->fail_mask & TL_FAIL_RC) == 0U)   health |= MO_SENSOR_RC;
    }
    else
    {
        orchestrator_status_t st;
        orchestrator_get_status(&st);
        if (st.imu_ok)     health |= MO_SENSOR_GYRO | MO_SENSOR_ACCEL;
        if (st.baro_ok)    health |= MO_SENSOR_BARO;
        if (st.rc_ok)      health |= MO_SENSOR_RC;
        if (st.compass_ok)
        {
            present |= MO_SENSOR_MAG;
            if (st.compass_valid)
                health |= MO_SENSOR_MAG;
        }
    }
    if (gps_enabled())
    {
        present |= MO_SENSOR_GPS;
        if (gps_alive(now_ms))
            health |= MO_SENSOR_GPS;
    }

    mavlink_sys_status_t m;
    memset(&m, 0, sizeof(m));
    m.onboard_control_sensors_present = present;
    m.onboard_control_sensors_enabled = present;
    m.onboard_control_sensors_health = health;
    uint32_t load = (uint32_t)b->tick_us_max * 1000U / MO_LOOP_US;      /* 0.1 % */
    m.load = (uint16_t)(load > 1000U ? 1000U : load);
    m.voltage_battery = MO_VOLTAGE_UNKNOWN;
    m.current_battery = -1;
    m.battery_remaining = -1;
    if (b->vehicle != NULL && b->vehicle->battery_ok)
    {
        m.voltage_battery = b->vehicle->battery_mv;
        m.current_battery = b->vehicle->battery_ca;
        m.battery_remaining = b->vehicle->battery_pct;
    }
    (void)mavlink_msg_sys_status_encode(MO_SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &g_msg, &m);
    return true;
}

static bool build_attitude(uint32_t now_ms, const mavlink_out_board_t *b)
{
    if (b->starting || b->not_safe)
        return false;                       /* no attitude estimate */

    orchestrator_status_t st;
    orchestrator_get_status(&st);
    if (!st.imu_ok)
        return false;
    orchestrator_tuning_t t;
    orchestrator_get_tuning(&t);

    /* Body axes are FRD on both sides, so no sign changes. */
    uint32_t f[6];
    f[0] = rad_from_deg(st.roll_deg);
    f[1] = rad_from_deg(st.pitch_deg);
    f[2] = (st.compass_ok && st.compass_valid) ? rad_from_heading(st.compass_heading_cdeg) : 0U;
    f[3] = rad_from_deg(t.gyro[0]);
    f[4] = rad_from_deg(t.gyro[1]);
    f[5] = rad_from_deg(t.gyro[2]);

    /* Copied as bits: roll .. yawspeed are six floats in a row. */
    _Static_assert(offsetof(mavlink_attitude_t, yawspeed) ==
                   offsetof(mavlink_attitude_t, roll) + 5U * sizeof(uint32_t),
                   "ATTITUDE float fields are not in one block");
    mavlink_attitude_t m;
    m.time_boot_ms = now_ms;
    memcpy((uint8_t *)&m + offsetof(mavlink_attitude_t, roll), f, sizeof(f));
    (void)mavlink_msg_attitude_encode(MO_SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &g_msg, &m);
    return true;
}

static bool build_position(uint32_t now_ms, const mavlink_out_board_t *b)
{
    gps_data_t p;
    if (b->starting || !gps_get_latest(&p) || !gps_alive(now_ms) || !p.fix_ok ||
        (p.fix != GPS_FIX_3D && p.fix != GPS_FIX_GNSS_DR))
        return false;

    bool running = !b->not_safe;
    bool armed = running && orchestrator_is_armed();
    if (!armed || !g.home_set)              /* height counts from where it was armed */
    {
        g.home_alt_mm = p.alt_msl_mm;
        g.home_set = true;
    }

    mavlink_global_position_int_t m;
    memset(&m, 0, sizeof(m));
    m.time_boot_ms = now_ms;
    m.lat = p.lat_e7;
    m.lon = p.lon_e7;
    m.alt = p.alt_msl_mm;
    m.relative_alt = p.alt_msl_mm - g.home_alt_mm;
    m.vx = clamp_i16(p.vel_n_mms / 10);     /* mm/s -> cm/s */
    m.vy = clamp_i16(p.vel_e_mms / 10);
    m.vz = clamp_i16(p.vel_d_mms / 10);
    m.hdg = MO_HEADING_UNKNOWN;
    if (running)
    {
        orchestrator_status_t st;
        orchestrator_get_status(&st);
        if (st.compass_ok && st.compass_valid)
            m.hdg = (uint16_t)st.compass_heading_cdeg;
    }
    (void)mavlink_msg_global_position_int_encode(MO_SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &g_msg, &m);
    return true;
}

static bool build_gps_raw(uint32_t now_ms, const mavlink_out_board_t *b)
{
    if (b->starting || !gps_enabled())
        return false;

    mavlink_gps_raw_int_t m;
    memset(&m, 0, sizeof(m));
    m.time_usec = (uint64_t)now_ms * 1000U;
    m.eph = m.epv = m.vel = m.cog = 0xFFFFU;    /* unknown: the receiver gives PDOP, not HDOP */

    gps_data_t p;
    if (gps_get_latest(&p) && gps_alive(now_ms))
    {
        m.lat = p.lat_e7;
        m.lon = p.lon_e7;
        m.alt = p.alt_msl_mm;
        m.satellites_visible = p.num_sv;
        m.h_acc = p.h_acc_mm;
        m.v_acc = p.v_acc_mm;
        m.fix_type = 1U;                        /* connected, no fix */
        if (p.fix_ok && (p.fix == GPS_FIX_3D || p.fix == GPS_FIX_GNSS_DR))
            m.fix_type = 3U;
        else if (p.fix_ok && p.fix == GPS_FIX_2D)
            m.fix_type = 2U;
    }                                           /* else 0: no GPS connected */
    (void)mavlink_msg_gps_raw_int_encode(MO_SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &g_msg, &m);
    return true;
}

static bool build_mission(const mavlink_out_board_t *b)
{
    mavlink_mission_current_t m;
    memset(&m, 0, sizeof(m));
    m.seq = b->vehicle->mission_seq;
    m.total = b->vehicle->mission_total;
    m.mission_state = b->vehicle->mission_state;
    m.mission_mode = (b->vehicle->mode == MAVLINK_MODE_AUTO) ? 1U : 2U;
    (void)mavlink_msg_mission_current_encode(MO_SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &g_msg, &m);
    return true;
}

static bool build_text(void)
{
    static const uint8_t severity[] =       /* ev_severity_t -> MAV_SEVERITY */
        { 6U /* info */, 5U /* notice */, 4U /* warning */, 3U /* error */, 2U /* critical */ };

    uint16_t latest = events_latest();
    if ((uint16_t)(latest - g.event_sent) > EVENTS_RING_SIZE)
        g.event_sent = (uint16_t)(latest - EVENTS_RING_SIZE);   /* the rest is overwritten */

    while (g.event_sent != latest)          /* at most EVENTS_RING_SIZE rounds */
    {
        g.event_sent++;
        event_t e;
        if (!events_get(g.event_sent, &e))
            continue;

        text_t t;
        memset(&t, 0, sizeof(t));
        event_text(&e, &t);

        mavlink_statustext_t m;
        memset(&m, 0, sizeof(m));
        m.severity = e.severity < COUNT(severity) ? severity[e.severity] : 4U;
        memcpy(m.text, t.s, MO_TEXT_LEN);
        (void)mavlink_msg_statustext_encode(MO_SYSTEM_ID, MAV_COMP_ID_AUTOPILOT1, &g_msg, &m);
        return true;
    }
    return false;
}

/* ============================================================================
 * SCHEDULE
 * ========================================================================== */

static bool due(const period_t *t, uint32_t now_ms, uint32_t period_ms)
{
    return !t->sent || (uint32_t)(now_ms - t->last_ms) >= period_ms;
}

static void mark(period_t *t, uint32_t now_ms)
{
    t->last_ms = now_ms;
    t->sent = true;
}

void mavlink_out_start(void)
{
    g.heartbeat.sent = g.sys_status.sent = g.attitude.sent = false;
    g.position.sent = g.text.sent = false;
    g.gps_raw.sent = g.mission.sent = false;
}

void mavlink_out_mission_now(void) { g.mission.sent = false; }

uint32_t mavlink_out_next(uint32_t now_ms, const mavlink_out_board_t *board,
                          uint8_t out[MAVLINK_OUT_MAX])
{
    bool have = false;
    const mavlink_out_vehicle_t *radio = board->vehicle;
    bool quiet = (radio != NULL && radio->heartbeat_only);  /* a transfer runs */

    /* A timer restarts even when there was nothing to send, so an unavailable
     * message costs one check per period, not one per pass. */
    if (due(&g.heartbeat, now_ms, MO_HEARTBEAT_MS))
    {
        mark(&g.heartbeat, now_ms);
        have = build_heartbeat(board);
    }
    if (quiet && !have)
        return 0U;
    if (!have && g.event_sent != events_latest() && due(&g.text, now_ms, MO_TEXT_GAP_MS))
    {
        mark(&g.text, now_ms);
        have = build_text();
    }
    if (!have && due(&g.sys_status, now_ms, MO_SYS_STATUS_MS))
    {
        mark(&g.sys_status, now_ms);
        have = build_sys_status(now_ms, board);
    }
    if (!have && due(&g.position, now_ms, MO_POSITION_MS))
    {
        mark(&g.position, now_ms);
        have = build_position(now_ms, board);
    }
    if (!have && radio != NULL && due(&g.mission, now_ms, MO_MISSION_MS))
    {
        mark(&g.mission, now_ms);
        have = build_mission(board);
    }
    if (!have && radio != NULL && due(&g.gps_raw, now_ms, MO_GPS_RAW_MS))
    {
        mark(&g.gps_raw, now_ms);
        have = build_gps_raw(now_ms, board);
    }
    if (!have && due(&g.attitude, now_ms, (radio != NULL) ? MO_ATTITUDE_RADIO_MS : MO_ATTITUDE_MS))
    {
        mark(&g.attitude, now_ms);
        have = build_attitude(now_ms, board);
    }

    if (!have || (uint32_t)g_msg.len + MO_FRAMING > MAVLINK_OUT_MAX)
        return 0U;
    return mavlink_msg_to_send_buffer(out, &g_msg);
}
