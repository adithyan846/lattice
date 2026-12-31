/***********************************************************************************
 * FILE ID         : test_tune_link.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of app/src/tune_link.c (protocol 3) through one
 *                   board lifetime: start-up (STARTING, TEXT lines) -> running
 *                   (params, stream, save, events, USB port).  The not-safe
 *                   path is in test_tune_link_not_safe.c.
 ***********************************************************************************/
#include "tune_link_helpers.h"
#include "fake_orchestrator.h"
#include "params.h"
#include "param_store.h"
#include "events.h"
#include "board.h"

static frame_t F[400];

/* ---- start-up ---------------------------------------------------------- */

static void test_startup_heartbeat(void)
{
    tune_link_begin_startup();
    int junk;
    int n = h_frames(UART_ESP, F, 400, &junk);
    CHECK_EQ(junk, 0);
    const frame_t *hb = h_find(F, n, T_HEARTBEAT);
    CHECK(hb != NULL);
    if (!hb) return;
    CHECK_EQ(hb->len, 23);                 /* protocol 3 heartbeat */
    CHECK_EQ(hb->p[0], 3);                 /* protocol version */
    CHECK_EQ(hb->p[1], 6);                 /* STARTING */
    CHECK_EQ(hb->p[2], 0);                 /* no flags before flight control */
    CHECK_EQ(h_u16(hb->p + 10), 0);        /* param count 0 while starting */
    CHECK_EQ(hb->p[22], 0);                /* startup step */
    CHECK_EQ(fake_uart_tx_len(UART_USB), 0);   /* USB: nobody connected yet */
}

static void test_startup_step_in_heartbeat(void)
{
    tune_link_startup_step(2, 0x04);       /* IMU check, baro failed so far */
    h_pump(250);
    int n = h_frames(UART_ESP, F, 400, NULL);
    const frame_t *hb = h_find(F, n, T_HEARTBEAT);
    CHECK(hb != NULL);
    if (!hb) return;
    CHECK_EQ(hb->p[1], 6);
    CHECK_EQ(hb->p[3], 0x04);              /* fail mask */
    CHECK_EQ(hb->p[22], 2);
}

static void test_startup_refuses_commands(void)
{
    h_send(UART_ESP, C_PING, NULL, 0);
    h_send(UART_ESP, C_LIST, NULL, 0);
    uint8_t set[6] = { 0, 0, 1, 0, 0, 0 };
    h_send(UART_ESP, C_SET, set, 6);
    h_pump(5);
    int n = h_frames(UART_ESP, F, 400, NULL);
    const frame_t *a = h_find_ack(F, n, C_PING);
    CHECK(a && a->p[1] == 0);
    a = h_find_ack(F, n, C_LIST);
    CHECK(a && a->p[1] == 11);             /* still starting */
    a = h_find_ack(F, n, C_SET);
    CHECK(a && a->p[1] == 11);
    CHECK(h_find(F, n, T_PARAM) == NULL);  /* nothing listed or changed */
}

/* collect TEXT frames into whole lines, the way the app does */
static int text_lines(char lines[][256], int max, uint8_t *last_flags)
{
    int n = h_frames(UART_ESP, F, 400, NULL), count = 0;
    char cur[256] = "";
    for (int i = 0; i < n; i++)
    {
        if (F[i].type != T_TEXT) continue;
        uint8_t flags = F[i].p[0];
        strncat(cur, (const char *)F[i].p + 1, (size_t)F[i].len - 1U);
        if (last_flags) *last_flags = flags;
        if (!(flags & 2) && count < max)
        {
            strcpy(lines[count++], cur);
            cur[0] = '\0';
        }
    }
    return count;
}

static void test_text_short_line(void)
{
    char L[8][256];
    uint8_t fl = 0xFF;
    tune_link_text("  [PASS] IMU\r\n", 14);
    CHECK_EQ(text_lines(L, 8, &fl), 1);
    CHECK(strcmp(L[0], "  [PASS] IMU") == 0);
    CHECK_EQ(fl, 0);
}

static void test_text_long_line_split(void)
{
    char line[131];
    for (int i = 0; i < 130; i++) line[i] = (char)('a' + i % 26);
    line[130] = '\0';
    tune_link_text(line, 130);
    tune_link_text("\n", 1);
    int n = h_frames(UART_ESP, F, 400, NULL);
    int texts = 0;
    char joined[256] = "";
    for (int i = 0; i < n; i++)
    {
        if (F[i].type != T_TEXT) continue;
        CHECK(F[i].len - 1 <= 60);
        texts++;
        strncat(joined, (const char *)F[i].p + 1, (size_t)F[i].len - 1U);
        if (texts < 3) CHECK_EQ(F[i].p[0], 2);   /* continued */
        else           CHECK_EQ(F[i].p[0], 0);
    }
    CHECK_EQ(texts, 3);                    /* 60 + 60 + 10 */
    CHECK(strcmp(joined, line) == 0);
}

static void test_text_exactly_60_closed(void)
{
    char line[61];
    memset(line, 'x', 60); line[60] = '\0';
    tune_link_text(line, 60);
    tune_link_text("\r\nnext\r\n", 8);
    char L[8][256];
    CHECK_EQ(text_lines(L, 8, NULL), 2);   /* empty frame closes the 60-char line */
    CHECK(strcmp(L[0], line) == 0);
    CHECK(strcmp(L[1], "next") == 0);
}

static void test_text_redraw_and_controls(void)
{
    tune_link_text("roll 1500\rroll 1510\r\n", 21);
    int n = h_frames(UART_ESP, F, 400, NULL);
    int seen = 0;
    for (int i = 0; i < n; i++)
    {
        if (F[i].type != T_TEXT) continue;
        if (seen == 0) { CHECK_EQ(F[i].p[0], 1); CHECK(memcmp(F[i].p + 1, "roll 1500", 9) == 0); }
        if (seen == 1) { CHECK_EQ(F[i].p[0], 0); CHECK(memcmp(F[i].p + 1, "roll 1510", 9) == 0); }
        seen++;
    }
    CHECK_EQ(seen, 2);
    char L[4][256];
    tune_link_text("a\x01\x7f" "b\tc\n", 7);    /* control chars dropped */
    CHECK_EQ(text_lines(L, 4, NULL), 1);
    CHECK(strcmp(L[0], "abc") == 0);
}

/* ---- running ----------------------------------------------------------- */

static void test_running_heartbeat(void)
{
    fake_orch_reset();
    params_init();
    param_store_boot_load();
    tune_link_set_running();
    h_frames(UART_ESP, F, 400, NULL);
    h_pump(250);
    int n = h_frames(UART_ESP, F, 400, NULL);
    const frame_t *hb = h_find(F, n, T_HEARTBEAT);
    CHECK(hb != NULL);
    if (!hb) return;
    CHECK_EQ(hb->p[1], 2);                 /* DISARMED */
    CHECK_EQ(hb->p[2] & 0x06, 0x06);       /* imu ok, rc ok */
    CHECK_EQ(h_u16(hb->p + 10), 32);       /* param count */
    CHECK_EQ(h_u16(hb->p + 12), 350);      /* tick max from the orchestrator */
    CHECK_EQ(hb->p[22], 7);                /* start-up finished */
}

static void test_param_list(void)
{
    h_send(UART_ESP, C_LIST, NULL, 0);
    h_pump(60);
    int n = h_frames(UART_ESP, F, 400, NULL), params = 0;
    for (int i = 0; i < n; i++) if (F[i].type == T_PARAM) params++;
    CHECK_EQ(params, 32);
}

static void test_param_set_and_event(void)
{
    uint16_t id = (uint16_t)params_find("ITERM_TAKEOFF");
    uint16_t before = events_latest();
    uint8_t set[6] = { (uint8_t)id, (uint8_t)(id >> 8), 40, 0, 0, 0 };
    h_send(UART_ESP, C_SET, set, 6);
    h_pump(5);
    int n = h_frames(UART_ESP, F, 400, NULL);
    const frame_t *a = h_find_ack(F, n, C_SET);
    CHECK(a && a->p[1] == 0 && h_u16(a->p + 2) == id);
    CHECK(h_find(F, n, T_PARAM) != NULL);  /* the new value comes back */
    CHECK_EQ(g_fake_orch.iterm_takeoff, F16(0.40));
    CHECK_EQ(events_latest(), before + 1);
    event_t e;
    CHECK(events_get(events_latest(), &e));
    CHECK_EQ(e.code, EV_PARAM_CHANGED);
    CHECK_EQ(e.value, 40);

    /* armed: a non-"armed ok" parameter is refused with status 2 */
    g_fake_orch.state = ORCH_STATE_ARMED;
    id = (uint16_t)params_find("RATE_ROLL_DLPF");
    uint8_t set2[6] = { (uint8_t)id, (uint8_t)(id >> 8), 150, 0, 0, 0 };
    h_send(UART_ESP, C_SET, set2, 6);
    h_pump(5);
    n = h_frames(UART_ESP, F, 400, NULL);
    a = h_find_ack(F, n, C_SET);
    CHECK(a && a->p[1] == 2);
    g_fake_orch.state = ORCH_STATE_DISARMED;
}

/* Why a level calibration did not start reaches the app as the ACK status. */
static void test_level_refusals(void)
{
    static const int RET[4]        = { 0, -2, -3, -4 };
    static const uint8_t STATUS[4] = { 0, 7, 12, 13 };
    for (int i = 0; i < 4; i++)
    {
        g_fake_orch.level_refusal = RET[i];
        h_send(UART_ESP, C_LEVEL, NULL, 0);
        h_pump(5);
        int n = h_frames(UART_ESP, F, 400, NULL);
        const frame_t *a = h_find_ack(F, n, C_LEVEL);
        CHECK(a && a->p[1] == STATUS[i]);
    }
    g_fake_orch.level_refusal = 0;
}

static void test_bad_frame_ignored(void)
{
    uint8_t f[16];
    uint32_t len = h_build(f, C_PING, NULL, 0);
    f[len - 1] ^= 0xFF;                    /* break the CRC */
    fake_uart_push_rx(UART_ESP, f, len);
    uint8_t junk[5] = { 0x00, 0xA5, 0x13, 0x5A, 0xFF };
    fake_uart_push_rx(UART_ESP, junk, 5);
    h_pump(3);
    int n = h_frames(UART_ESP, F, 400, NULL);
    CHECK(h_find_ack(F, n, C_PING) == NULL);
    h_send(UART_ESP, C_PING, NULL, 0);     /* the next good frame still works */
    h_pump(3);
    n = h_frames(UART_ESP, F, 400, NULL);
    CHECK(h_find_ack(F, n, C_PING) != NULL);
    h_pump(250);
    n = h_frames(UART_ESP, F, 400, NULL);
    const frame_t *hb = h_find(F, n, T_HEARTBEAT);
    CHECK(hb && h_u16(hb->p + 18) >= 1);   /* rx_bad counted */
}

static void test_stream(void)
{
    uint8_t hz[2] = { 100, 0 };
    h_send(UART_ESP, C_STREAM, hz, 2);
    h_pump(2);
    int n = h_frames(UART_ESP, F, 400, NULL);
    const frame_t *a = h_find_ack(F, n, C_STREAM);
    CHECK(a && a->p[1] == 0);
    /* 500 Hz loop for 100 ms -> ~10 samples at 100 Hz */
    for (int i = 0; i < 50; i++) { g_fake_orch.tick_count++; fake_time_advance_ms(2); tune_link_service(); }
    n = h_frames(UART_ESP, F, 400, NULL);
    int samples = 0;
    for (int i = 0; i < n; i++) if (F[i].type == T_SAMPLE) samples++;
    CHECK(samples >= 9 && samples <= 11);
    uint8_t bad[2] = { 7, 0 };             /* 500 is not a multiple of 7 */
    h_send(UART_ESP, C_STREAM, bad, 2);
    h_pump(2);
    n = h_frames(UART_ESP, F, 400, NULL);
    a = h_find_ack(F, n, C_STREAM);
    CHECK(a && a->p[1] == 0xFF);
}

static void test_save_over_link(void)
{
    h_send(UART_ESP, C_SAVE, NULL, 0);
    h_pump(3);
    int n = h_frames(UART_ESP, F, 400, NULL);
    const frame_t *a = h_find_ack(F, n, C_SAVE);
    CHECK(a && a->p[1] == 0);
    const frame_t *s = h_find(F, n, T_STORE);
    CHECK(s && s->p[0] == 1 && h_u32(s->p + 1) == 1);   /* saved, seq 1 */
    CHECK_EQ(fake_flash_writes_outside_window(), 0);
}

static void test_althold_heartbeat_and_event(void)
{
    /* heartbeat flag bit6 mirrors orchestrator_alt_hold_active() */
    h_frames(UART_ESP, F, 400, NULL);
    g_fake_orch.alt_hold_active = true;
    h_pump(250);
    int n = h_frames(UART_ESP, F, 400, NULL);
    const frame_t *hb = h_find(F, n, T_HEARTBEAT);
    CHECK(hb != NULL);
    if (hb) CHECK_EQ(hb->p[2] & 0x40, 0x40);
    g_fake_orch.alt_hold_active = false;
    h_pump(250);
    n = h_frames(UART_ESP, F, 400, NULL);
    hb = h_find(F, n, T_HEARTBEAT);
    CHECK(hb != NULL);
    if (hb) CHECK_EQ(hb->p[2] & 0x40, 0);

    /* EV_ALTHOLD code 26: aux = 0 engaged, 1 disengaged, 2 aborted; value cm */
    CHECK_EQ(EV_ALTHOLD, 26);
    events_post(EV_WARNING, EV_ALTHOLD, 2, 5234);
    uint16_t seq = events_latest();
    event_t e;
    CHECK(events_get(seq, &e));
    CHECK_EQ(e.code, EV_ALTHOLD);
    CHECK_EQ(e.aux, 2);
    CHECK_EQ(e.value, 5234);

    uint8_t from[2] = { (uint8_t)seq, (uint8_t)(seq >> 8) };
    h_send(UART_ESP, C_EVENTS, from, 2);
    h_pump(10);
    n = h_frames(UART_ESP, F, 400, NULL);
    const frame_t *ev = NULL;
    for (int i = 0; i < n; i++)
        if (F[i].type == T_EVENT && F[i].len >= 14 && F[i].p[7] == EV_ALTHOLD)
            ev = &F[i];
    CHECK(ev != NULL);
    if (ev)
    {
        CHECK_EQ(h_u16(ev->p + 8), 2);
        CHECK_EQ((int32_t)h_u32(ev->p + 10), 5234);
    }
}

static void test_events_replay(void)
{
    h_frames(UART_ESP, F, 400, NULL);
    uint8_t from[2] = { 1, 0 };
    h_send(UART_ESP, C_EVENTS, from, 2);
    h_pump(40);
    int n = h_frames(UART_ESP, F, 400, NULL), ev = 0;
    for (int i = 0; i < n; i++) if (F[i].type == T_EVENT) ev++;
    CHECK_EQ(ev, events_latest());         /* all of them (fewer than the ring) */
}

static void test_usb_port(void)
{
    CHECK(!tune_link_feed_usb('h'));       /* plain console text is not ours */
    CHECK(!tune_link_usb_active());
    h_send(UART_USB, C_PING, NULL, 0);
    CHECK(tune_link_usb_active());
    CHECK(!g_fake_orch.text_status);       /* status lines off while the app listens */
    h_pump(2);
    int n = h_frames(UART_USB, F, 400, NULL);
    CHECK(h_find_ack(F, n, C_PING) != NULL);
    h_pump(3100);                          /* app gone for > 3 s */
    CHECK(!tune_link_usb_active());
}

/* Reading the flash can wait up to a second: refused while armed. */
static void test_flash_read_refused_while_armed(void)
{
    static const uint8_t READ[5] = { 0, 0, 0, 0, 16 };
    for (int armed = 1; armed >= 0; armed--)
    {
        g_fake_orch.state = armed ? ORCH_STATE_ARMED : ORCH_STATE_DISARMED;
        (void)h_frames(UART_ESP, F, 400, NULL);
        h_send(UART_ESP, 0x90, NULL, 0);
        h_send(UART_ESP, 0x91, READ, 5);
        h_pump(5);
        int n = h_frames(UART_ESP, F, 400, NULL);
        const frame_t *info = h_find_ack(F, n, 0x90), *read = h_find_ack(F, n, 0x91);
        CHECK_EQ(info != NULL && info->p[1] == 2, armed);       /* 2 = disarm first */
        CHECK_EQ(read != NULL && read->p[1] == 2, armed);
        CHECK_EQ(h_find(F, n, 0x20) != NULL, !armed);
        CHECK_EQ(h_find(F, n, 0x21) != NULL, !armed);
    }
}

int main(void)
{
    fake_uart_reset();
    fake_flash_reset();
    fake_time_set_us(5000000);
    fake_orch_reset();

    RUN(test_startup_heartbeat);
    RUN(test_startup_step_in_heartbeat);
    RUN(test_startup_refuses_commands);
    RUN(test_text_short_line);
    RUN(test_text_long_line_split);
    RUN(test_text_exactly_60_closed);
    RUN(test_text_redraw_and_controls);
    RUN(test_running_heartbeat);
    RUN(test_param_list);
    RUN(test_param_set_and_event);
    RUN(test_level_refusals);
    RUN(test_bad_frame_ignored);
    RUN(test_stream);
    RUN(test_save_over_link);
    RUN(test_althold_heartbeat_and_event);
    RUN(test_events_replay);
    RUN(test_usb_port);
    RUN(test_flash_read_refused_while_armed);
    TEST_MAIN_END();
}
