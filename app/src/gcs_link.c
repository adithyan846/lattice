/***********************************************************************************
 * FILE ID         : gcs_link.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Simple ground-station link (see gcs_link.h for the protocol)
 *
 * Motor test safety rules (all must hold, checked on every command and every
 * loop pass while a motor is spinning):
 *   - flight control is DISARMED (or still in BOOT with no IMU)
 *   - the RC arm switch is not on
 *   - pulse is limited to 1000..GCS_MOTOR_MAX_US
 *   - only one motor at a time
 *   - stops by itself if the PC goes quiet for GCS_MOTOR_TIMEOUT_MS
 *   >>> PROPS OFF <<<
 ***********************************************************************************/

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "gcs_link.h"
#include "tune_link.h"
#include "param_store.h"
#include "rc_cal.h"
#include "orchestrator.h"
#include "hal_uart.h"
#include "hal_timer.h"
#include "imu.h"
#include "barometer.h"
#include "compass.h"
#include "ibus.h"
#include "esc.h"
#include "gps.h"
#include "fix16.h"

#define GCS_VERSION             "1"
#define GCS_UART                HAL_UART_0

#define GCS_HB_PERIOD_MS        500U
#define GCS_ATT_PERIOD_MS       100U
#define GCS_RC_PERIOD_MS        100U
#define GCS_MOT_PERIOD_MS       200U
#define GCS_BAR_PERIOD_MS       500U
#define GCS_GPS_PERIOD_MS       500U
#define GCS_MAG_PERIOD_MS       500U
#define GCS_RCD_PERIOD_MS       1000U

#define GCS_MOTOR_MAX_US        1300U
#define GCS_MOTOR_TIMEOUT_MS    2000U
#define GCS_ARM_SWITCH_US       1500U

#define GCS_TX_BYTES_PER_PASS   8U      /* keeps each loop pass short */
#define GCS_TX_BUF              1024U   /* power of two */
#define GCS_RX_LINE             48U

/* ============================================================================
 * STATE
 * ========================================================================== */

static struct
{
    uint8_t  tx[GCS_TX_BUF];
    uint32_t tx_head, tx_tail;

    char     rx[GCS_RX_LINE];
    uint32_t rx_len;
    bool     rx_overflow;

    uint32_t last_hb, last_att, last_rc, last_mot, last_bar, last_gps, last_mag;

    bool     standalone;        /* flight control not running */
    bool     pc_connected;      /* HELLO received from the PC app */
    uint32_t last_baro_poll;
    uint32_t last_compass_poll;

    int8_t   test_motor;        /* -1 = none, else 0..3 */
    uint16_t test_us;
    uint32_t test_last_cmd_ms;

    uint32_t last_rcd;
    rc_cal_axis_t cal_new[RC_AXIS_COUNT];   /* received, not in use yet */
    uint32_t cal_have;                      /* bit per axis received */
} g;

/* ============================================================================
 * OUTPUT: ring buffer drained a few bytes per loop pass
 * ========================================================================== */

static uint32_t tx_free(void)
{
    return GCS_TX_BUF - (g.tx_head - g.tx_tail);
}

static void tx_push(const char *s, uint32_t n)
{
    if (n > tx_free())
        return;                         /* drop whole line rather than split it */
    for (uint32_t i = 0; i < n; i++)
        g.tx[(g.tx_head++) & (GCS_TX_BUF - 1U)] = (uint8_t)s[i];
}

/* Non-blocking: the UART0 queue is shared with the PID tuner's frames, and a
 * blocking write would wait for all of them. */
static void tx_drain(void)
{
    uint8_t chunk[GCS_TX_BYTES_PER_PASS];
    uint32_t n = 0;
    while (n < GCS_TX_BYTES_PER_PASS && (g.tx_tail + n) != g.tx_head)
    {
        chunk[n] = g.tx[(g.tx_tail + n) & (GCS_TX_BUF - 1U)];
        n++;
    }
    if (n > 0 && hal_uart_write_nb(GCS_UART, chunk, n) > 0)
        g.tx_tail += n;                 /* else: queue full, retry next pass */
}

/* Line builder: $TYPE,a,b,c*CS\r\n */
typedef struct
{
    char     buf[128];
    uint32_t len;
} line_t;

static void ln_char(line_t *l, char c)
{
    if (l->len < sizeof(l->buf) - 6U)
        l->buf[l->len++] = c;
}

static void ln_str(line_t *l, const char *s)
{
    while (s != NULL && *s)
        ln_char(l, *s++);
}

static void ln_i32(line_t *l, int32_t v)
{
    char t[12];
    int i = 0;
    uint32_t u = (v < 0) ? (uint32_t)(-(int64_t)v) : (uint32_t)v;
    if (v < 0)
        ln_char(l, '-');
    do { t[i++] = (char)('0' + (u % 10U)); u /= 10U; } while (u);
    while (i)
        ln_char(l, t[--i]);
}

static void ln_begin(line_t *l, const char *type)
{
    l->len = 0;
    ln_char(l, '$');
    ln_str(l, type);
}

static void ln_field_i(line_t *l, int32_t v)  { ln_char(l, ','); ln_i32(l, v); }
static void ln_field_s(line_t *l, const char *s) { ln_char(l, ','); ln_str(l, s); }

static void ln_send(line_t *l)
{
    static const char hex[] = "0123456789ABCDEF";
    uint8_t cs = 0;
    for (uint32_t i = 1; i < l->len; i++)
        cs ^= (uint8_t)l->buf[i];
    l->buf[l->len++] = '*';
    l->buf[l->len++] = hex[cs >> 4];
    l->buf[l->len++] = hex[cs & 15U];
    l->buf[l->len++] = '\r';
    l->buf[l->len++] = '\n';
    tx_push(l->buf, l->len);
}

static void send_ack(const char *cmd)
{
    line_t l;
    ln_begin(&l, "ACK");
    ln_field_s(&l, cmd);
    ln_send(&l);
}

static void send_nak(const char *cmd, const char *why)
{
    line_t l;
    ln_begin(&l, "NAK");
    ln_field_s(&l, cmd);
    ln_field_s(&l, why);
    ln_send(&l);
}

/* ============================================================================
 * MOTOR TEST
 * ========================================================================== */

static bool rc_arm_switch_on(void)
{
    return ibus_link_ok((uint32_t)hal_time_ms()) &&
           ibus_read_channel(IBUS_CH_AUX1) > GCS_ARM_SWITCH_US;
}

/* NULL if a motor may spin now, else the reason it may not. */
static const char *motor_block_reason(void)
{
    orchestrator_state_t s = orchestrator_state();
    if (!g.standalone && s != ORCH_STATE_DISARMED && s != ORCH_STATE_BOOT)
        return "not disarmed";
    if (rc_arm_switch_on())
        return "arm switch on";
    if (rc_cal_active((uint32_t)hal_time_ms()))
        return "calibrating the receiver";
    if (!esc_is_ready())
        return "esc not ready";
    return NULL;
}

static void motor_stop(void)
{
    if (g.test_motor >= 0)
        (void)esc_disarm();
    g.test_motor = -1;
    g.test_us = 1000U;
}

static void motor_service(uint32_t now_ms)
{
    if (g.test_motor < 0)
        return;

    if (motor_block_reason() != NULL ||
        (int32_t)(now_ms - g.test_last_cmd_ms) > (int32_t)GCS_MOTOR_TIMEOUT_MS)
        /* Signed: now_ms is read before the command that stamps
         * test_last_cmd_ms is handled, so the stamp can be 1 ms "newer" and
         * an unsigned difference wrapped to ~4e9 - the motor test stopped
         * at random (seen on the bench). */
    {
        motor_stop();
        send_nak("MOTOR", "stopped");
    }
}

/* ============================================================================
 * INPUT: commands
 * ========================================================================== */

static void upcase(char *s)
{
    for (; *s; s++)
        if (*s >= 'a' && *s <= 'z')
            *s = (char)(*s - 'a' + 'A');
}

/* Next space-separated word; returns pointer after it. */
static char *word(char *s, char **out)
{
    while (*s == ' ')
        s++;
    *out = s;
    while (*s && *s != ' ')
        s++;
    if (*s)
        *s++ = '\0';
    return s;
}

static bool parse_u32(const char *s, uint32_t *v)
{
    uint32_t r = 0;
    if (*s == '\0')
        return false;
    for (; *s; s++)
    {
        if (*s < '0' || *s > '9' || r > 100000U)
            return false;
        r = r * 10U + (uint32_t)(*s - '0');
    }
    *v = r;
    return true;
}

/* ============================================================================
 * RECEIVER CALIBRATION (protocol in gcs_link.h)
 *
 * The PC app measures, this end checks.  New values wait in g.cal_new and are
 * used only when all four sticks are there, fit together and are in flash.
 * ========================================================================== */

static const char *const g_axis_name[RC_AXIS_COUNT] = { "ROLL", "PITCH", "THROTTLE", "YAW" };

static void rccal_ack(const char *what)
{
    line_t l;
    ln_begin(&l, "ACK");
    ln_field_s(&l, "RCCAL");
    ln_field_s(&l, what);
    ln_send(&l);
}

static void rccal_send(void)
{
    for (uint32_t a = 0; a < RC_AXIS_COUNT; a++)
    {
        rc_cal_axis_t c;
        line_t l;
        rc_cal_get((rc_axis_t)a, &c);
        ln_begin(&l, "RCCAL");
        ln_field_s(&l, g_axis_name[a]);
        ln_field_i(&l, c.ch);
        ln_field_i(&l, c.min);
        ln_field_i(&l, c.mid);
        ln_field_i(&l, c.max);
        ln_field_i(&l, c.rev);
        ln_send(&l);
    }
}

/* "ROLL 1 1000 1500 2000 0": axis, channel, min, centre, max, reversed */
static const char *rccal_set(char *args)
{
    char *w;
    args = word(args, &w);

    uint32_t a = 0;
    while (a < RC_AXIS_COUNT && strcmp(w, g_axis_name[a]) != 0)
        a++;
    if (a == RC_AXIS_COUNT)
        return "unknown stick";

    uint32_t v[5];
    for (uint32_t i = 0; i < 5U; i++)
    {
        args = word(args, &w);
        if (!parse_u32(w, &v[i]) || v[i] > RC_CAL_MAX_HI)
            return "need channel min centre max reversed";
    }
    if (v[0] > RC_AXIS_COUNT || v[4] > 1U)
        return "channel must be 1..4, reversed 0 or 1";

    g.cal_new[a] = (rc_cal_axis_t){ .ch = (uint8_t)v[0], .min = (uint16_t)v[1],
                                    .mid = (uint16_t)v[2], .max = (uint16_t)v[3],
                                    .rev = (uint8_t)v[4] };
    if (a == RC_AXIS_THROTTLE)          /* no centre: keep a harmless value */
        g.cal_new[a].mid = IBUS_US_MID;
    g.cal_have |= 1U << a;
    return NULL;
}

static const char *rccal_save(void)
{
    if (g.cal_have != (1U << RC_AXIS_COUNT) - 1U)
        return "not all four sticks received";

    const char *why = rc_cal_check(g.cal_new);
    if (why != NULL)
        return why;

    rc_cal_axis_t old[RC_AXIS_COUNT];
    for (uint32_t a = 0; a < RC_AXIS_COUNT; a++)
        rc_cal_get((rc_axis_t)a, &old[a]);
    for (uint32_t a = 0; a < RC_AXIS_COUNT; a++)
        rc_cal_set((rc_axis_t)a, &g.cal_new[a]);

    if (param_store_save() != PSTORE_OK)        /* blocks up to ~0.5 s, disarmed */
    {
        for (uint32_t a = 0; a < RC_AXIS_COUNT; a++)
            rc_cal_set((rc_axis_t)a, &old[a]);
        return "could not write the flash - old values kept";
    }
    return NULL;
}

static void cmd_rccal(const char *what, char *args)
{
    uint32_t now_ms = (uint32_t)hal_time_ms();
    orchestrator_state_t s = orchestrator_state();
    const char *why = NULL;

    if (!strcmp(what, "GET"))
    {
        rccal_send();
        return;
    }
    if (!strcmp(what, "CANCEL"))
    {
        rc_cal_end();
        rccal_ack(what);
        return;
    }

    if (!g.standalone && s != ORCH_STATE_DISARMED && s != ORCH_STATE_BOOT)
        why = "not disarmed";
    else if (!strcmp(what, "START"))
    {
        if (g.test_motor >= 0)
            why = "stop the motor test first";
        else if (!ibus_link_ok(now_ms))
            why = "no receiver signal";
        else if (rc_arm_switch_on())
            why = "arm switch on";
        else
        {
            g.cal_have = 0;
            rc_cal_begin(now_ms);
        }
    }
    else if (!rc_cal_active(now_ms))
        why = "send RCCAL START first";
    else if (!strcmp(what, "KEEP"))
        rc_cal_begin(now_ms);
    else if (!strcmp(what, "SET"))
        why = rccal_set(args);
    else if (!strcmp(what, "SAVE"))
    {
        why = rccal_save();
        if (why == NULL)
            rc_cal_end();
    }
    else
        why = "use START KEEP SET SAVE CANCEL GET";

    if (why != NULL)
        send_nak("RCCAL", why);
    else
        rccal_ack(what);
}

static void cmd_help(void)
{
    static const char *const help =
        "Lattice GCS link commands:\r\n"
        "  HELLO        start link (quiet text status)\r\n"
        "  PING         check the link\r\n"
        "  MOTOR n us   spin motor n=1..4 at 1000..1300 us, PROPS OFF\r\n"
        "               (repeat within 2 s or it stops)\r\n"
        "  STOP         all motors to 1000 us\r\n"
        "  TEXT ON|OFF  orchestrator text status lines\r\n"
        "  RCCAL GET    receiver calibration in use\r\n";
    tx_push(help, (uint32_t)strlen(help));
}

static void handle_line(char *line)
{
    char *cmd, *a1, *a2;
    upcase(line);
    char *rest = word(line, &cmd);
    rest = word(rest, &a1);

    if (cmd[0] == '\0')
        return;

    if (!strcmp(cmd, "RCCAL"))          /* has more words than the others */
    {
        cmd_rccal(a1, rest);
        return;
    }
    (void)word(rest, &a2);

    if (!strcmp(cmd, "HELLO"))
    {
        orchestrator_set_text_status(false);
        g.pc_connected = true;
        send_ack("HELLO");
    }
    else if (!strcmp(cmd, "PING"))
    {
        send_ack("PING");
    }
    else if (!strcmp(cmd, "HELP"))
    {
        cmd_help();
    }
    else if (!strcmp(cmd, "TEXT"))
    {
        if (!strcmp(a1, "ON"))       { orchestrator_set_text_status(true);  send_ack("TEXT"); }
        else if (!strcmp(a1, "OFF")) { orchestrator_set_text_status(false); send_ack("TEXT"); }
        else                         send_nak("TEXT", "use ON or OFF");
    }
    else if (!strcmp(cmd, "STOP"))
    {
        motor_stop();
        (void)esc_disarm();
        send_ack("STOP");
    }
    else if (!strcmp(cmd, "MOTOR"))
    {
        uint32_t n, us;
        const char *why = motor_block_reason();

        if (!parse_u32(a1, &n) || n < 1U || n > 4U)
            send_nak("MOTOR", "motor must be 1..4");
        else if (!parse_u32(a2, &us) || us < 1000U || us > GCS_MOTOR_MAX_US)
            send_nak("MOTOR", "us must be 1000..1300");
        else if (why != NULL)
            send_nak("MOTOR", why);
        else
        {
            int8_t m = (int8_t)(n - 1U);
            if (g.test_motor >= 0 && g.test_motor != m)
                (void)esc_disarm();             /* one motor at a time */
            if (esc_set_pulse_us((uint8_t)m, (uint16_t)us) != ESC_OK)
            {
                send_nak("MOTOR", "esc write failed");
                motor_stop();
                return;
            }
            g.test_motor = (us > 1000U) ? m : -1;
            g.test_us = (uint16_t)us;
            g.test_last_cmd_ms = (uint32_t)hal_time_ms();
            send_ack("MOTOR");
        }
    }
#ifdef LATTICE_HANG_TEST
    /* Bench test of the ESC hang guard, PROPS OFF.  Only in a build made with
     * EXTRA_CFLAGS=-DLATTICE_HANG_TEST.  Freezes the firmware while armed:
     * the motors must stop within ~0.2 s + the ESC's signal-loss time. */
    else if (!strcmp(cmd, "HANGTEST"))
    {
        if (!orchestrator_is_armed())
        {
            send_nak("HANGTEST", "arm first (PROPS OFF)");
        }
        else
        {
            static const char msg[] = "\r\n[HANGTEST] firmware frozen now - motors must stop\r\n";
            hal_uart_write(GCS_UART, (const uint8_t *)msg, sizeof(msg) - 1U);
            for (;;) { }
        }
    }
#endif
    else
    {
        send_nak(cmd, "unknown, try HELP");
    }
}

static void rx_service(void)
{
    uint8_t buf[16];
    int n = hal_uart_read(GCS_UART, buf, sizeof(buf), 0);

    for (int i = 0; i < n; i++)
    {
        if (tune_link_feed_usb(buf[i]))
            continue;                   /* PID tuner frame, not a text command */

        char c = (char)buf[i];
        if (c == '\r' || c == '\n')
        {
            if (g.rx_len > 0 && !g.rx_overflow)
            {
                g.rx[g.rx_len] = '\0';
                handle_line(g.rx);
            }
            g.rx_len = 0;
            g.rx_overflow = false;
        }
        else if (g.rx_len < GCS_RX_LINE - 1U)
        {
            g.rx[g.rx_len++] = c;
        }
        else
        {
            g.rx_overflow = true;       /* ignore over-long lines */
        }
    }
}

/* ============================================================================
 * PERIODIC MESSAGES
 * ========================================================================== */

static bool due(uint32_t *last, uint32_t now, uint32_t period)
{
    if ((uint32_t)(now - *last) < period)
        return false;
    *last = now;
    return true;
}

static int32_t fix_to_centi(fix16_t v)
{
    return (int32_t)(((int64_t)v * 100) >> 16);
}

/* Standalone mode: poll the sensors ourselves and estimate tilt from
 * gravity only (no gyro fusion - enough to see the board move). */
static void standalone_poll(uint32_t now_ms, orchestrator_status_t *st)
{
    imu_data_t d;

    (void)imu_update();
    (void)ibus_update();
    (void)gps_update();
    if ((uint32_t)(now_ms - g.last_baro_poll) >= 50U)
    {
        g.last_baro_poll = now_ms;
        (void)barometer_update();
    }
    if ((uint32_t)(now_ms - g.last_compass_poll) >= 50U)
    {
        g.last_compass_poll = now_ms;
        (void)compass_update();
    }

    compass_data_t mag;
    st->compass_ok = compass_device_selected() != COMPASS_DEVICE_NONE;
    st->compass_valid = compass_get_latest(&mag) && mag.valid;
    if (st->compass_valid)
    {
        st->compass_heading_cdeg = mag.heading_cdeg;
        for (int i = 0; i < 3; i++)
            st->compass_mag_mg[i] = mag.mag_mg[i];
    }

    st->imu_ok = imu_get_latest(&d) && d.valid;
    st->imu_name = imu_device_name();
    st->roll_deg = 0;
    st->pitch_deg = 0;
    if (st->imu_ok)
    {
        fix16_t ax = (fix16_t)(((int64_t)d.accel_mg[0] << 16) / 1000);
        fix16_t ay = (fix16_t)(((int64_t)d.accel_mg[1] << 16) / 1000);
        fix16_t az = (fix16_t)(((int64_t)d.accel_mg[2] << 16) / 1000);
        fix16_t yz = fix16_sqrt(fix16_add(fix16_mul(ay, ay), fix16_mul(az, az)));
        /* same formulas as control/attitude.c (FRD, z down) */
        st->roll_deg  = fix16_atan2(fix16_sub(0, ay), fix16_sub(0, az));
        st->pitch_deg = fix16_atan2(ax, yz);
    }
    barometer_data_t b;
    st->baro_ok = barometer_get_latest(&b) && b.valid;
}

static void send_periodic(uint32_t now_ms)
{
    line_t l;
    orchestrator_status_t st;
    orchestrator_get_status(&st);
    if (g.standalone)
        standalone_poll(now_ms, &st);

    if (due(&g.last_hb, now_ms, GCS_HB_PERIOD_MS))
    {
        ln_begin(&l, "HB");
        ln_field_s(&l, g.standalone ? "NOT_SAFE" : orchestrator_state_name());
        ln_field_i(&l, (int32_t)(now_ms / 1000U));
        ln_field_s(&l, GCS_VERSION);
        ln_send(&l);

        ln_begin(&l, "SYS");
        ln_field_i(&l, esc_is_ready() ? 1 : 0);
        ln_field_i(&l, st.imu_ok ? 1 : 0);
        ln_field_s(&l, st.imu_ok ? st.imu_name : "none");
        ln_field_i(&l, st.baro_ok ? 1 : 0);
        ln_field_i(&l, ibus_link_ok(now_ms) ? 1 : 0);
        ln_field_i(&l, gps_alive(now_ms) ? 1 : 0);
        ln_field_i(&l, st.compass_off_armed ? 2 : st.compass_ok ? 1 : 0);
        ln_send(&l);
    }

    if (due(&g.last_mag, now_ms, GCS_MAG_PERIOD_MS))
    {
        compass_data_t m;
        if (st.compass_valid && !st.compass_off_armed && compass_get_latest(&m) && m.valid)
        {
            ln_begin(&l, "MAG");
            ln_field_i(&l, m.heading_cdeg);
            ln_field_i(&l, m.mag_mg[0]);
            ln_field_i(&l, m.mag_mg[1]);
            ln_field_i(&l, m.mag_mg[2]);
            ln_send(&l);
        }
    }

    if (due(&g.last_gps, now_ms, GCS_GPS_PERIOD_MS))
    {
        gps_data_t p;
        if (gps_get_latest(&p) && gps_alive(now_ms))
        {
            ln_begin(&l, "GPS");
            ln_field_i(&l, (int32_t)p.fix);
            ln_field_i(&l, p.fix_ok ? 1 : 0);
            ln_field_i(&l, p.num_sv);
            ln_field_i(&l, p.lat_e7);
            ln_field_i(&l, p.lon_e7);
            ln_field_i(&l, p.alt_msl_mm);
            ln_field_i(&l, (int32_t)p.h_acc_mm);
            ln_field_i(&l, p.ground_speed_mms);
            ln_send(&l);
        }
    }

    if (due(&g.last_att, now_ms, GCS_ATT_PERIOD_MS))
    {
        imu_data_t d;
        bool have = imu_get_latest(&d) && d.valid;
        ln_begin(&l, "ATT");
        ln_field_i(&l, fix_to_centi(st.roll_deg));
        ln_field_i(&l, fix_to_centi(st.pitch_deg));
        for (int i = 0; i < 3; i++)
            ln_field_i(&l, have ? d.gyro_mdps[i] / 100 : 0);
        for (int i = 0; i < 3; i++)
            ln_field_i(&l, have ? d.accel_mg[i] : 0);
        ln_send(&l);
    }

    if (due(&g.last_rc, now_ms, GCS_RC_PERIOD_MS))
    {
        ln_begin(&l, "RC");
        ln_field_i(&l, ibus_link_ok(now_ms) ? 1 : 0);
        for (uint8_t c = 0; c < 6; c++)
            ln_field_i(&l, ibus_read_channel(c));
        for (uint32_t a = 0; a < RC_AXIS_COUNT; a++)
            ln_field_i(&l, rc_cal_read((rc_axis_t)a));
        ln_send(&l);
    }

    if (due(&g.last_rcd, now_ms, GCS_RCD_PERIOD_MS))
    {
        ln_begin(&l, "RCD");
        ln_field_i(&l, (int32_t)(ibus_byte_count() & 0x7FFFFFFFU));
        ln_field_i(&l, (int32_t)ibus_frame_count());
        ln_field_i(&l, (int32_t)ibus_failsafe_frame_count());
        ln_field_i(&l, (int32_t)ibus_bad_checksum_count());
        ln_send(&l);
    }

    if (due(&g.last_mot, now_ms, GCS_MOT_PERIOD_MS))
    {
        ln_begin(&l, "MOT");
        for (uint8_t m = 0; m < ESC_MOTOR_COUNT; m++)
        {
            uint16_t us = 0;
            (void)esc_get_pulse_us(m, &us);
            ln_field_i(&l, us);
        }
        ln_field_i(&l, g.test_motor + 1);
        ln_send(&l);
    }

    if (due(&g.last_bar, now_ms, GCS_BAR_PERIOD_MS))
    {
        barometer_data_t b;
        if (barometer_get_latest(&b) && b.valid)
        {
            ln_begin(&l, "BAR");
            ln_field_i(&l, (int32_t)b.pressure_pa);
            ln_field_i(&l, b.temperature_centi_c);
            ln_field_i(&l, b.altitude_cm);
            ln_send(&l);
        }
    }
}

/* ============================================================================
 * PUBLIC
 * ========================================================================== */

void gcs_link_init(void)
{
    memset(&g, 0, sizeof(g));
    g.test_motor = -1;
    g.test_us = 1000U;
}

bool gcs_link_pc_connected(void)
{
    return g.pc_connected;
}

void gcs_link_set_standalone(bool on)
{
    g.standalone = on;
}

void gcs_link_service(void)
{
    uint32_t now_ms = (uint32_t)hal_time_ms();

    rx_service();
    motor_service(now_ms);
    if (!tune_link_usb_active())        /* the tuner needs UART0's bandwidth */
        send_periodic(now_ms);
    tx_drain();
}
