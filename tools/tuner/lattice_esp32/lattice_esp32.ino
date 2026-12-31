// =============================================================================
//  Lattice ESP32 - Wi-Fi bridge + flight logger for the ARIES v3 flight controller
// =============================================================================
//
//  ARIES I2C1 (or UART2) <--> ESP32, chosen by LINK_USE_I2C below
//
//  * Wi-Fi: at power-on it joins YOUR network (the laptop's Wi-Fi / phone
//    hotspot) named in wifi_secrets.h, and is found as lattice-drone.local.
//    If that network is not there within 15 s it makes its own network
//    "Lattice-Drone" (password lattice123) instead, address 192.168.4.1.
//    Copy wifi_secrets.example.h to wifi_secrets.h and fill it in (that file
//    is not committed).  The network must be 2.4 GHz.
//  * Live link for the Lattice PID Tuner app: UDP port 14561.  Every frame from
//    the ARIES goes to the app; app commands go to the ARIES.
//  * Mission Planner (or another MAVLink ground station): UDP port 14550, VIEW
//    ONLY.  The ARIES sends MAVLink packets inside tuner frames; we unwrap them.
//    Heartbeats are broadcast until a ground station answers, then it gets
//    everything.  What it sends to us is thrown away and never reaches the
//    ARIES, so it cannot arm, move a motor or change a setting.  MAVLink is
//    not logged and not sent to the Tuner app.
//  * Flight logger: everything the ARIES sends is saved in the ESP32's flash
//    (LittleFS), one file per ARIES power-on ("session"):
//      - heartbeats (5 Hz), events/errors and parameter lists: always
//      - fast samples at 50 Hz from 10 s BEFORE arming until 3 s after disarm
//    When the flash is nearly full the OLDEST session file is deleted.
//  * Web page http://lattice-drone.local/ (or http://192.168.4.1/ on its own
//    network) shows the status; the app downloads the logs through /api/...
//
//  The data format is the ARIES tuner protocol (app/src/tune_link.h); log files
//  are that frame stream after a 32-byte header ("LTLOG001"), so a future SD
//  card logger on the ARIES can write exactly the same files.
//
//  ARDUINO IDE SETTINGS (on the laptop you flash from)
//    Board ........... ESP32 Dev Module   (ESP32 core 2.0.x or 3.x)
//    Partition Scheme  No OTA (2MB APP/2MB SPIFFS)    <- gives the logs ~2 MB
//    Upload Speed .... 921600 (or 115200 if uploads fail)
//    Only built-in libraries are used: WiFi, WiFiUdp, WebServer, LittleFS, ESPmDNS.
//
//  WIRING (3.3 V logic, common GND)
//    LINK_USE_I2C 1:  GPIO21 <-> ARIES SDA1,  GPIO22 <-> ARIES SCL1, each with
//                     a pull-up of 2.2k to 4.7k to 3.3 V (one per line)
//    LINK_USE_I2C 0:  GPIO16 <- ARIES UART TX,  GPIO17 -> ARIES UART RX
//    GND             <-> GND
//    Power: 5 V into the ESP32's VIN/5V pin from the drone's BEC.
//
//  LED (GPIO2): slow blink = no ARIES data   solid = ARIES connected
//               fast blink = recording a flight   double blink = log storage full
// =============================================================================

#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <ESPmDNS.h>
#include <Wire.h>
#include "i2c_link_slave.h"

#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"                  // WIFI_SSID / WIFI_PASSWORD (not committed)
#endif
#ifndef WIFI_SSID
#define WIFI_SSID     ""                   // empty: always make our own network
#define WIFI_PASSWORD ""
#endif

// ------------------------------- settings -----------------------------------
static const char    *AP_SSID        = "Lattice-Drone";
static const char    *AP_PASSWORD    = "lattice123";     // at least 8 characters
static const int      AP_CHANNEL     = 6;
static const char    *ESP_VERSION    = "1.3";
static const char    *MDNS_NAME      = "lattice-drone";  // -> lattice-drone.local
static const uint32_t STA_WAIT_MS    = 15000;            // try the user's Wi-Fi this long at power-on

// The wire to the ARIES: 1 = I2C, 0 = UART.  Must match PORT_ESP_I2C /
// PORT_ESP_UART in the ARIES firmware (platform/thejas32/board/ports.h).
#ifndef LINK_USE_I2C
#define LINK_USE_I2C 1
#endif
static const int      LINK_SDA_PIN   = 21;               // I2C: ARIES SDA1
static const int      LINK_SCL_PIN   = 22;               //      ARIES SCL1
static const uint8_t  LINK_I2C_ADDR  = 0x2A;             // = PORT_ESP_I2C_ADDR
static const uint32_t LINK_I2C_HZ    = 400000;           // = PORT_ESP_I2C_HZ
static const int      RX2_PIN        = 16;               // UART: from ARIES TX
static const int      TX2_PIN        = 17;               //       to ARIES RX
static const uint32_t LINK_BAUD      = 250000;           // = esp_link.c
static const size_t   LINK_RX_SIZE   = 16384;            // ~2 s of ARIES data while Wi-Fi is busy (power of two)
static const uint32_t LINK_QUIET_MS  = 3000;             // I2C: nothing for this long -> restart the port
static const int      LED_PIN        = 2;

static const uint16_t UDP_PORT       = 14561;            // the app sends here
static const uint32_t APP_TIMEOUT_MS = 5000;             // app silent -> stop forwarding
static const uint16_t MAV_PORT       = 14550;            // Mission Planner's default UDP port
static const uint32_t MAV_TIMEOUT_MS = 10000;            // ground station silent -> broadcast again

static const uint16_t BOARD_STREAM_HZ = 100;             // what we ask the ARIES for
static const uint32_t LOG_MIN_TICKS  = 10;              // >= 10 control ticks (20 ms) apart -> 50 Hz
static const uint32_t PREARM_MS      = 10000;            // keep this much before arming
static const uint32_t POSTDISARM_MS  = 3000;             // and this much after disarming
static const size_t   PREARM_FRAMES  = 520;              // 10 s at 50 Hz + margin
static const uint32_t MIN_FREE_BYTES = 160 * 1024;       // delete oldest below this
static const uint32_t MIN_FREE_HARD  = 24 * 1024;        // below this stop writing
static const size_t   WBUF_SIZE      = 8192;
static const uint32_t FLUSH_MS       = 1000;
static const size_t   MAX_CHUNK      = 32768;            // per download request

// --------------------------- protocol constants -----------------------------
static const uint8_t SYNC1 = 0xA5, SYNC2 = 0x5A;
static const uint8_t T_HEARTBEAT = 0x01, T_SAMPLE = 0x02, T_EVENT = 0x03, T_TEXT = 0x04, T_MAVLINK = 0x05;
static const uint8_t ST_STARTING = 6;                     // board self-test still running
static const uint8_t T_ACK = 0x11;
static const uint8_t T_PING = 0x81, T_PARAM_LIST = 0x82, T_STREAM = 0x85, T_EVENTS_GET = 0x8C, T_MAVLINK_ON = 0x8D;
static const uint8_t T_LOGINFO = 0x40;                   // written by this logger only
// LOGINFO kinds
static const uint8_t LI_SESSION = 1, LI_FLIGHT_START = 2, LI_FLIGHT_END = 3,
                     LI_ESP_BOOT = 4, LI_DELETED_OLDEST = 5, LI_LOG_FULL = 6;
static const size_t  MAX_FRAME = 6 + 64;

// ------------------------------- state --------------------------------------
WebServer server(80);
WiFiUDP   udp;
WiFiUDP   mav_udp;

struct Board {
  bool     seen = false;           // any heartbeat since ESP boot
  uint32_t last_hb_ms = 0;         // ESP time of the last heartbeat
  uint32_t uptime_ms = 0;          // board uptime in that heartbeat
  uint8_t  state = 0;
  uint8_t  flags = 0;
  uint16_t stream_hz = 0;
  uint32_t frames = 0, bad_crc = 0;
} board;

struct App {
  bool      active = false;
  IPAddress ip;
  uint16_t  port = 0;
  uint32_t  last_ms = 0;
  uint8_t   buf[1400];
  size_t    len = 0;
  uint32_t  first_ms = 0;
  uint32_t  rx_packets = 0;                    // UDP packets received from any app
} app;

struct Gcs {                                   // MAVLink ground station
  bool      active = false;
  IPAddress ip;
  uint16_t  port = 0;
  uint32_t  last_ms = 0;
} gcs;

static char board_text[64] = "";              // newest self-test line from the board
// This session's start-up messages (TEXT frames), replayed to an app that
// connects later.  A redrawn line (stick test) replaces the previous one.
// A line longer than 60 characters comes as several frames (flags bit1 =
// continued), so the bookkeeping is per line, not per frame.
static uint8_t  st_buf[4096];
static size_t   st_len = 0;
static size_t   st_line = 0;                   // start of the line being received
static size_t   st_prev_line = 0;              // start of the last complete line
static bool     st_prev_redraw = false;        // ... which the next line replaces
static bool     st_in_line = false;            // inside a continued line
static bool     st_full = false;               // store full: keep no more (no fragments)

static void startup_text_reset() {
  st_len = st_line = st_prev_line = 0;
  st_prev_redraw = st_in_line = st_full = false;
}

static void startup_text_store(const uint8_t *f, size_t n, uint8_t flags) {
  if (!st_in_line) {                           // a new line starts
    if (st_prev_redraw) st_len = st_prev_line; // it redraws the previous one
    st_line = st_len;
  }
  if (st_full) return;
  if (st_len + n > sizeof(st_buf)) {           // full: keep the first 4 KB of whole lines
    st_len = st_line;                          // drop the part of this line already stored
    st_full = true;
    return;
  }
  memcpy(st_buf + st_len, f, n);
  st_len += n;
  st_in_line = flags & 2;
  if (!st_in_line) {                           // line complete
    st_prev_line = st_line;
    st_prev_redraw = flags & 1;
  }
}
static bool wifi_sta = false;                  // true: on the user's network; false: own network
static String wifi_ip() { return wifi_sta ? WiFi.localIP().toString() : WiFi.softAPIP().toString(); }

struct Log {
  bool     fs_ok = false;
  File     file;
  char     name[24] = "";          // e.g. "00012.ltl"
  uint32_t next_num = 1;
  uint8_t *wbuf = nullptr;
  size_t   wlen = 0;
  uint32_t last_flush_ms = 0;
  bool     full = false;
  uint32_t bytes = 0;              // written to the current file
  uint32_t flights = 0;            // in the current session
  // flight state
  bool     in_flight = false;      // armed, or within POSTDISARM_MS after
  uint32_t disarm_ms = 0;
  bool     was_armed = false;
  uint32_t last_logged_count = 0; // control-tick count of the last kept sample
  bool     have_logged = false;
  // pre-arm ring of raw sample frames
  uint8_t *ring = nullptr;
  size_t   ring_head = 0, ring_count = 0;
} lg;

// ------------------------------- helpers ------------------------------------
static uint16_t crc_step(uint16_t crc, uint8_t b) {
  crc ^= (uint16_t)b << 8;
  for (int i = 0; i < 8; i++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  return crc;
}

// Build a frame: A5 5A type len payload crc16
static size_t make_frame(uint8_t *out, uint8_t type, const uint8_t *payload, uint8_t len) {
  out[0] = SYNC1; out[1] = SYNC2; out[2] = type; out[3] = len;
  if (len) memcpy(out + 4, payload, len);
  uint16_t crc = 0xFFFF;
  for (size_t i = 2; i < 4u + len; i++) crc = crc_step(crc, out[i]);
  out[4 + len] = (uint8_t)crc; out[5 + len] = (uint8_t)(crc >> 8);
  return 6u + len;
}

static void put_u32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
static uint32_t get_u32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

// ------------------------------- wire to the ARIES ---------------------------
#if LINK_USE_I2C
// The ARIES is the I2C master.  Its packets arrive in the Wire library's own
// task (link_on_receive); loop() only touches the two byte queues.
static i2c_link_slave_t link_s;
static portMUX_TYPE     link_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t         link_try_ms = 0;
static uint32_t         link_seen_packets = 0;
static bool             link_open = false;

// The ESP32 cannot hold the clock while it thinks, so the next reply must lie
// ready in the transmit FIFO before the ARIES reads.
static void link_load_reply() {
  uint8_t out[ILS_REPLY_LEN];
  portENTER_CRITICAL(&link_mux);
  ils_reply(&link_s, out);
  portEXIT_CRITICAL(&link_mux);
  Wire.slaveWrite(out, sizeof(out));
}

static void link_on_receive(int n) {
  uint8_t buf[128];
  size_t len = 0;
  while (n-- > 0 && Wire.available()) {
    int b = Wire.read();
    if (len < sizeof(buf)) buf[len++] = (uint8_t)b;
  }
  portENTER_CRITICAL(&link_mux);
  ils_on_packet(&link_s, buf, len);
  portEXIT_CRITICAL(&link_mux);
  link_load_reply();
}

static void link_start() {
  link_try_ms = millis();
  Wire.onReceive(link_on_receive);
  link_open = Wire.begin(LINK_I2C_ADDR, LINK_SDA_PIN, LINK_SCL_PIN, LINK_I2C_HZ);
  if (link_open) link_load_reply();
}

static void link_begin() {
  link_s.rx = (uint8_t *)malloc(LINK_RX_SIZE);
  link_s.rx_size = link_s.rx ? LINK_RX_SIZE : 0;
  if (!link_s.rx) { Serial.println("[link] out of memory!"); return; }
  link_start();
}

// The port does not open while a line is held low (ARIES off, no pull-ups), and
// an ARIES reset in the middle of a byte can leave us holding SDA.  Both are
// cured by starting the port again.
static void link_check() {
  if (!link_s.rx) return;
  uint32_t now = millis();
  if (link_s.packets != link_seen_packets) { link_seen_packets = link_s.packets; link_try_ms = now; }
  if (now - link_try_ms < LINK_QUIET_MS) return;
  if (link_open) Wire.end();
  link_start();
}

static void link_write(const uint8_t *f, size_t n) {
  portENTER_CRITICAL(&link_mux);
  ils_write(&link_s, f, n);                  // full (ARIES gone): dropped
  portEXIT_CRITICAL(&link_mux);
}

static size_t link_read(uint8_t *buf, size_t max) {
  portENTER_CRITICAL(&link_mux);
  size_t n = ils_read(&link_s, buf, max);
  portEXIT_CRITICAL(&link_mux);
  return n;
}
#else
static void link_begin() {
  Serial2.setRxBufferSize(LINK_RX_SIZE);
  Serial2.begin(LINK_BAUD, SERIAL_8N1, RX2_PIN, TX2_PIN);
}
static void link_check() {}
static void link_write(const uint8_t *f, size_t n) { Serial2.write(f, n); }
static size_t link_read(uint8_t *buf, size_t max) {
  int avail = Serial2.available();
  if (avail <= 0) return 0;
  return Serial2.read(buf, (size_t)avail < max ? (size_t)avail : max);
}
#endif

static void send_to_board(uint8_t type, const uint8_t *payload, uint8_t len) {
  uint8_t f[MAX_FRAME];
  size_t n = make_frame(f, type, payload, len);
  link_write(f, n);
}

// ------------------------------- app link ------------------------------------
static void app_flush() {
  if (app.len == 0) return;
  if (app.active) {
    udp.beginPacket(app.ip, app.port);
    udp.write(app.buf, app.len);
    udp.endPacket();
  }
  app.len = 0;
}

static void app_forward(const uint8_t *f, size_t n) {
  if (!app.active) return;
  if (app.len + n > sizeof(app.buf)) app_flush();
  if (app.len == 0) app.first_ms = millis();
  memcpy(app.buf + app.len, f, n);
  app.len += n;
}

// ------------------------------- MAVLink (view only) ------------------------
// One packet from the ARIES -> one UDP datagram.
static void mav_forward(const uint8_t *m, size_t n) {
  if (n < 12 || m[0] != 0xFD) return;
  if (gcs.active) {
    mav_udp.beginPacket(gcs.ip, gcs.port);
  } else {
    bool heartbeat = m[7] == 0 && m[8] == 0 && m[9] == 0;     // message id 0
    if (!heartbeat) return;
    mav_udp.beginPacket(wifi_sta ? WiFi.broadcastIP() : WiFi.softAPBroadcastIP(), MAV_PORT);
  }
  mav_udp.write(m, n);
  mav_udp.endPacket();
}

// Only learns who is listening.  The content is dropped here on purpose: do not
// pass it to the ARIES.
static void poll_gcs() {
  int size = mav_udp.parsePacket();
  if (size > 0) {
    uint8_t first = 0;
    int n = mav_udp.read(&first, 1);
    bool same = gcs.active && gcs.ip == mav_udp.remoteIP() && gcs.port == mav_udp.remotePort();
    if (n == 1 && (first == 0xFD || first == 0xFE) && (same || !gcs.active)) {   // MAVLink 2 or 1
      if (!gcs.active) {
        gcs.ip = mav_udp.remoteIP(); gcs.port = mav_udp.remotePort();
        gcs.active = true;
        Serial.printf("[mavlink] ground station %s:%u\n", gcs.ip.toString().c_str(), gcs.port);
      }
      gcs.last_ms = millis();
    }
    mav_udp.flush();
  }
  if (gcs.active && millis() - gcs.last_ms > MAV_TIMEOUT_MS) {
    gcs.active = false;
    Serial.println("[mavlink] ground station gone");
  }
}

// ------------------------------- logging -------------------------------------
static bool name_to_num(const char *name, uint32_t *num) {
  // "00012.ltl" -> 12
  const char *dot = strchr(name, '.');
  if (!dot || strcmp(dot, ".ltl") != 0 || dot == name) return false;
  uint32_t v = 0;
  for (const char *c = name; c < dot; c++) {
    if (*c < '0' || *c > '9') return false;
    v = v * 10 + (uint32_t)(*c - '0');
  }
  *num = v;
  return true;
}

static const char *base_name(const char *path) {
  const char *s = strrchr(path, '/');
  return s ? s + 1 : path;
}

// Oldest (lowest numbered) log that is not the one being written.
static bool find_oldest(char *out, size_t outlen) {
  File dir = LittleFS.open("/logs");
  if (!dir || !dir.isDirectory()) return false;
  uint32_t best = 0xFFFFFFFF; bool found = false;
  File e = dir.openNextFile();
  while (e) {
    const char *nm = base_name(e.name());
    uint32_t num;
    if (!e.isDirectory() && name_to_num(nm, &num) && strcmp(nm, lg.name) != 0 && num < best) {
      best = num; snprintf(out, outlen, "%s", nm); found = true;
    }
    e.close();
    e = dir.openNextFile();
  }
  dir.close();
  return found;
}

static uint32_t fs_free() {
  size_t total = LittleFS.totalBytes(), used = LittleFS.usedBytes();
  return used >= total ? 0 : (uint32_t)(total - used);
}

static void wbuf_put(const uint8_t *d, size_t n);

static void log_info(uint8_t kind, uint32_t value) {
  uint8_t p[9];
  put_u32(p, millis()); p[4] = kind; put_u32(p + 5, value);
  uint8_t f[16];
  size_t n = make_frame(f, T_LOGINFO, p, sizeof(p));
  wbuf_put(f, n);
}

// Write the buffer to the file; make room first (oldest logs go).
static void log_flush() {
  lg.last_flush_ms = millis();
  if (!lg.file || lg.wlen == 0) return;

  uint32_t free_b = fs_free();
  while (free_b < MIN_FREE_BYTES) {
    char old[24];
    if (!find_oldest(old, sizeof(old))) break;
    char path[40]; snprintf(path, sizeof(path), "/logs/%s", old);
    LittleFS.remove(path);
    Serial.printf("[log] storage low: deleted %s\n", old);
    uint32_t nf = fs_free();
    if (nf <= free_b) break;
    free_b = nf;
    // note it in the log (after this flush)
    uint8_t p[9]; put_u32(p, millis()); p[4] = LI_DELETED_OLDEST; uint32_t num = 0; name_to_num(old, &num); put_u32(p + 5, num);
    uint8_t f[16]; size_t n = make_frame(f, T_LOGINFO, p, sizeof(p));
    if (lg.wlen + n <= WBUF_SIZE) { memcpy(lg.wbuf + lg.wlen, f, n); lg.wlen += n; }
  }
  if (free_b < MIN_FREE_HARD) {
    if (!lg.full) Serial.println("[log] storage FULL: not writing");
    lg.full = true;
    lg.wlen = 0;
    return;
  }
  lg.full = false;
  size_t w = lg.file.write(lg.wbuf, lg.wlen);
  lg.file.flush();
  lg.bytes += w;
  lg.wlen = 0;
}

static void wbuf_put(const uint8_t *d, size_t n) {
  if (!lg.file || !lg.wbuf) return;
  if (lg.wlen + n > WBUF_SIZE) log_flush();
  if (lg.wlen + n > WBUF_SIZE) return;     // full storage: dropped
  memcpy(lg.wbuf + lg.wlen, d, n);
  lg.wlen += n;
}

static void log_close() {
  if (lg.file) {
    log_flush();
    lg.file.close();
    Serial.printf("[log] closed %s (%u bytes)\n", lg.name, (unsigned)lg.bytes);
  }
  lg.name[0] = 0;
}

// New session file: on the first heartbeat and whenever the ARIES restarts.
static void log_open_session(uint32_t board_uptime_ms) {
  startup_text_reset();                        // new board session: new start-up messages
  if (!lg.fs_ok) return;
  log_close();
  snprintf(lg.name, sizeof(lg.name), "%05u.ltl", (unsigned)lg.next_num++);
  char path[40]; snprintf(path, sizeof(path), "/logs/%s", lg.name);
  lg.file = LittleFS.open(path, FILE_WRITE);
  lg.bytes = 0; lg.flights = 0; lg.in_flight = false; lg.was_armed = false;
  lg.ring_head = lg.ring_count = 0;
  lg.have_logged = false;                   // board restarted: its count restarts
  if (!lg.file) { Serial.printf("[log] cannot create %s\n", path); lg.name[0] = 0; return; }

  uint8_t hdr[32] = {0};
  memcpy(hdr, "LTLOG001", 8);
  put_u32(hdr + 8, 1);                      // format version
  put_u32(hdr + 12, lg.next_num - 1);       // session number
  put_u32(hdr + 16, millis());              // ESP time at start
  put_u32(hdr + 20, 1);                     // bit0: written by the ESP32
  lg.file.write(hdr, sizeof(hdr));
  lg.bytes = sizeof(hdr);
  log_info(LI_SESSION, board_uptime_ms);
  Serial.printf("[log] new session %s\n", lg.name);

  // Ask the ARIES for its event history and full parameter list so every
  // log starts with them.
  uint8_t from[2] = {1, 0};
  send_to_board(T_EVENTS_GET, from, 2);
  send_to_board(T_PARAM_LIST, nullptr, 0);
}

static void ring_push(const uint8_t *f, size_t n) {
  if (!lg.ring || n > MAX_FRAME) return;
  uint8_t *slot = lg.ring + (lg.ring_head % PREARM_FRAMES) * MAX_FRAME;
  memcpy(slot, f, n);
  lg.ring_head = (lg.ring_head + 1) % PREARM_FRAMES;
  if (lg.ring_count < PREARM_FRAMES) lg.ring_count++;
}

static void ring_dump() {
  size_t start = (lg.ring_head + PREARM_FRAMES - lg.ring_count) % PREARM_FRAMES;
  for (size_t i = 0; i < lg.ring_count; i++) {
    const uint8_t *f = lg.ring + ((start + i) % PREARM_FRAMES) * MAX_FRAME;
    wbuf_put(f, 6u + f[3]);
  }
  lg.ring_count = 0;
}

// ------------------------------- frames from the ARIES -----------------------
static void on_board_frame(const uint8_t *f, size_t n) {
  uint8_t type = f[2], len = f[3];
  const uint8_t *p = f + 4;
  board.frames++;
  if (type == T_MAVLINK) { mav_forward(p, len); return; }    // not logged, not for the app
  // An ARIES that is still in its self-test, with firmware that does not know
  // T_MAVLINK_ON, refuses it every second: keep that out of the log.
  if (type == T_ACK && len >= 1 && p[0] == T_MAVLINK_ON) return;
  // The app's STREAM is answered by us (we ask the board for BOARD_STREAM_HZ),
  // so every STREAM ack from the board is for our own request: keep it here.
  if (type == T_ACK && len >= 1 && p[0] == T_STREAM) return;
  app_forward(f, n);

  if (type == T_HEARTBEAT && len >= 20) {
    uint32_t up = get_u32(p + 4);
    bool restarted = board.seen && (up + 2000 < board.uptime_ms);
    bool first = !board.seen;
    board.seen = true;
    board.last_hb_ms = millis();
    board.uptime_ms = up;
    if (board.state == ST_STARTING && p[1] != ST_STARTING && !first && !restarted)
      send_to_board(T_PARAM_LIST, nullptr, 0);   // self-test done: parameters exist now -> log them
    board.state = p[1];
    board.flags = p[2];
    board.stream_hz = get_u16(p + 8);
    if (first || restarted || !lg.file) log_open_session(up);

    bool armed = board.flags & 0x01;
    if (armed && !lg.was_armed) {              // flight starts: write the 10 s before it
      lg.flights++;
      lg.in_flight = true;
      log_info(LI_FLIGHT_START, lg.flights);
      ring_dump();
    } else if (!armed && lg.was_armed) {
      lg.disarm_ms = millis();
    }
    lg.was_armed = armed;
    if (lg.in_flight && !armed && millis() - lg.disarm_ms > POSTDISARM_MS) {
      lg.in_flight = false;
      log_info(LI_FLIGHT_END, lg.flights);
    }
    wbuf_put(f, n);
    return;
  }

  if (type == T_SAMPLE && len >= 8) {
    // 100 Hz in, 50 Hz kept: at least LOG_MIN_TICKS control ticks apart (the
    // count starts anywhere and can skip when the link drops a sample).
    uint32_t count = get_u32(p);
    if (lg.have_logged && (uint32_t)(count - lg.last_logged_count) < LOG_MIN_TICKS) return;
    lg.have_logged = true;
    lg.last_logged_count = count;
    if (lg.in_flight) wbuf_put(f, n);
    else ring_push(f, n);
    return;
  }

  if (type == T_TEXT && len >= 1) {            // keep the newest line for the status page
    if (len > 1) {                             // (an empty frame only closes a long line)
      size_t m = len - 1 < sizeof(board_text) - 1 ? len - 1 : sizeof(board_text) - 1;
      memcpy(board_text, p + 1, m);
      board_text[m] = 0;
    }
    startup_text_store(f, n, p[0]);
  }
  if (type == T_ACK && len >= 1 && p[0] == T_PING) return;   // our own 1 Hz pings
  wbuf_put(f, n);                              // events, params, acks, store status ...
}

// Byte-wise frame parser for the ARIES stream.
static void parse_board_byte(uint8_t b) {
  static uint8_t f[MAX_FRAME];
  static size_t pos = 0;
  static size_t need = 0;
  if (pos == 0) { if (b == SYNC1) f[pos++] = b; return; }
  if (pos == 1) { if (b == SYNC2) f[pos++] = b; else pos = (b == SYNC1) ? 1 : 0; return; }
  f[pos++] = b;
  if (pos == 4) {
    if (f[3] > 64) { board.bad_crc++; pos = 0; return; }
    need = 6u + f[3];
  }
  if (pos >= 4 && pos == need) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 2; i < need - 2; i++) crc = crc_step(crc, f[i]);
    if (f[need - 2] == (uint8_t)crc && f[need - 1] == (uint8_t)(crc >> 8)) on_board_frame(f, need);
    else board.bad_crc++;
    pos = 0;
  }
}

// Everything that has arrived, at most one queue full.
static void poll_board() {
  uint8_t buf[256];
  size_t n, total = 0;
  while (total < LINK_RX_SIZE && (n = link_read(buf, sizeof(buf))) > 0) {
    for (size_t i = 0; i < n; i++) parse_board_byte(buf[i]);
    total += n;
  }
}

// ------------------------------- frames from the app -------------------------
static void on_app_frame(const uint8_t *f, size_t n) {
  if (f[2] == T_STREAM) {                      // the logger owns this port's rate
    uint8_t ack[4] = {T_STREAM, 0, 0, 0};
    uint8_t out[16]; size_t m = make_frame(out, T_ACK, ack, 4);
    app_forward(out, m);
    return;
  }
  link_write(f, n);
}

static void poll_app() {
  int size = udp.parsePacket();
  if (size <= 0) return;
  uint8_t buf[512];
  int n = udp.read(buf, sizeof(buf));
  if (n <= 0) return;
  app.rx_packets++;
  if (!app.active || app.ip != udp.remoteIP() || app.port != udp.remotePort()) {
    app.ip = udp.remoteIP(); app.port = udp.remotePort();
    Serial.printf("[app] connected from %s:%u\n", app.ip.toString().c_str(), app.port);
    app.active = true;
    // Replay this session's start-up messages so the app sees them all.
    size_t i = 0;
    while (i + 6 <= st_len) {
      size_t fl = 6 + st_buf[i + 3];
      if (i + fl > st_len) break;
      app_forward(st_buf + i, fl);
      i += fl;
    }
  }
  app.active = true;
  app.last_ms = millis();
  // split into frames (the app sends whole frames)
  int i = 0;
  while (i + 6 <= n) {
    if (buf[i] != SYNC1 || buf[i + 1] != SYNC2) { i++; continue; }
    int len = buf[i + 3];
    if (len > 64 || i + 6 + len > n) break;
    uint16_t crc = 0xFFFF;
    for (int k = i + 2; k < i + 4 + len; k++) crc = crc_step(crc, buf[k]);
    if (buf[i + 4 + len] == (uint8_t)crc && buf[i + 5 + len] == (uint8_t)(crc >> 8))
      on_app_frame(buf + i, 6 + len);
    i += 6 + len;
  }
}

// ------------------------------- web interface -------------------------------
static const char *state_name(uint8_t s) {
  static const char *names[] = {"BOOT", "CALIBRATING", "DISARMED", "ARMED", "FAILSAFE", "NOT_SAFE", "STARTING"};
  return s < 7 ? names[s] : "?";
}

// Board text for JSON / HTML: keep letters, digits and plain punctuation only.
static String safe_text(const char *t) {
  String o;
  for (; *t; t++) {
    char c = *t;
    if (c == '"' || c == '\\' || c == '<' || c == '>' || c == '&') c = ' ';
    o += c;
  }
  return o;
}

static bool board_connected() { return board.seen && millis() - board.last_hb_ms < 2000; }

static void h_status() {
  char js[800];
  snprintf(js, sizeof(js),
    "{\"esp_version\":\"%s\",\"esp_uptime_s\":%lu,"
    "\"board\":{\"connected\":%s,\"state\":\"%s\",\"armed\":%s,\"uptime_s\":%lu,\"stream_hz\":%u,\"frames\":%lu,\"bad_crc\":%lu,\"text\":\"%s\"},"
    "\"log\":{\"current\":\"%s\",\"bytes\":%lu,\"flights\":%lu,\"recording\":%s,\"full\":%s,\"fs_total\":%lu,\"fs_free\":%lu},"
    "\"app\":{\"connected\":%s,\"rx_packets\":%lu},"
    "\"wifi\":{\"mode\":\"%s\",\"ssid\":\"%s\",\"ip\":\"%s\",\"rssi\":%d}}",
    ESP_VERSION, (unsigned long)(millis() / 1000),
    board_connected() ? "true" : "false", state_name(board.state), (board.flags & 1) ? "true" : "false",
    (unsigned long)(board.uptime_ms / 1000), board.stream_hz, (unsigned long)board.frames, (unsigned long)board.bad_crc,
    safe_text(board_text).c_str(),
    lg.name, (unsigned long)(lg.bytes + lg.wlen), (unsigned long)lg.flights, lg.in_flight ? "true" : "false",
    lg.full ? "true" : "false", (unsigned long)LittleFS.totalBytes(), (unsigned long)fs_free(),
    app.active ? "true" : "false", (unsigned long)app.rx_packets,
    wifi_sta ? "station" : "own_network", wifi_sta ? WIFI_SSID : AP_SSID, wifi_ip().c_str(),
    wifi_sta ? (int)WiFi.RSSI() : 0);
  server.send(200, "application/json", js);
}

static void h_logs() {
  String js = "[";
  File dir = LittleFS.open("/logs");
  bool firstItem = true;
  if (dir && dir.isDirectory()) {
    File e = dir.openNextFile();
    while (e) {
      const char *nm = base_name(e.name());
      uint32_t num;
      if (!e.isDirectory() && name_to_num(nm, &num)) {
        bool cur = strcmp(nm, lg.name) == 0;
        unsigned long sz = cur ? (unsigned long)(lg.bytes + lg.wlen) : (unsigned long)e.size();
        char item[96];
        snprintf(item, sizeof(item), "%s{\"name\":\"%s\",\"size\":%lu,\"current\":%s}",
                 firstItem ? "" : ",", nm, sz, cur ? "true" : "false");
        js += item; firstItem = false;
      }
      e.close();
      e = dir.openNextFile();
    }
    dir.close();
  }
  js += "]";
  server.send(200, "application/json", js);
}

static bool valid_log_name(const String &nm) {
  uint32_t num;
  return nm.length() > 0 && nm.length() < 20 && name_to_num(nm.c_str(), &num);
}

// GET /api/log?name=00012.ltl&off=0&len=32768  -> up to len bytes from off
static void h_log_get() {
  String nm = server.arg("name");
  if (!valid_log_name(nm)) { server.send(400, "text/plain", "bad name"); return; }
  if (nm == lg.name) log_flush();              // serve what is written so far
  uint32_t off = server.arg("off").toInt();
  uint32_t len = server.hasArg("len") ? (uint32_t)server.arg("len").toInt() : MAX_CHUNK;
  if (len > MAX_CHUNK) len = MAX_CHUNK;
  File f = LittleFS.open(String("/logs/") + nm, FILE_READ);
  if (!f) { server.send(404, "text/plain", "no such log"); return; }
  uint32_t size = f.size();
  if (off > size) off = size;
  if (len > size - off) len = size - off;
  f.seek(off);
  server.setContentLength(len);
  server.sendHeader("X-File-Size", String(size));
  server.send(200, "application/octet-stream", "");
  WiFiClient c = server.client();
  uint8_t buf[1024];
  uint32_t left = len;
  while (left > 0) {
    size_t n = f.read(buf, left < sizeof(buf) ? left : sizeof(buf));
    if (n == 0) break;
    c.write(buf, n);
    left -= n;
    poll_board();                              // keep logging
  }
  f.close();
}

// DELETE /api/log?name=00012.ltl  (not the one being written)
static void h_log_delete() {
  String nm = server.arg("name");
  if (!valid_log_name(nm)) { server.send(400, "text/plain", "bad name"); return; }
  if (nm == lg.name) { server.send(409, "text/plain", "this log is being written"); return; }
  bool ok = LittleFS.remove(String("/logs/") + nm);
  server.send(ok ? 200 : 404, "text/plain", ok ? "deleted" : "no such log");
}

static void h_root() {
  char page[2200];
  snprintf(page, sizeof(page),
    "<!doctype html><html><head><meta name=viewport content='width=device-width'>"
    "<meta http-equiv=refresh content=2><title>Lattice Drone</title>"
    "<style>body{font-family:sans-serif;margin:16px;background:#1e1e1e;color:#ddd}"
    "td{padding:3px 10px}.ok{color:#6c6}.bad{color:#e66}</style></head><body>"
    "<h2>Lattice Drone</h2><table>"
    "<tr><td>Flight controller</td><td class=%s>%s</td></tr>"
    "<tr><td>State</td><td>%s</td></tr>"
    "<tr><td>Board says</td><td><code>%s</code></td></tr>"
    "<tr><td>Board uptime</td><td>%lu s</td></tr>"
    "<tr><td>Recording</td><td>%s</td></tr>"
    "<tr><td>Current log</td><td>%s (%lu KB, %lu flights)</td></tr>"
    "<tr><td>Storage free</td><td class=%s>%lu of %lu KB%s</td></tr>"
    "<tr><td>Link errors</td><td>%lu bad frames of %lu</td></tr>"
    "<tr><td>Tuner app</td><td>%s</td></tr>"
    "<tr><td>Wi-Fi</td><td>%s %s (%s)</td></tr>"
    "</table><p>Open the <b>Lattice PID Tuner</b> app on the laptop to see live data and download logs.</p>"
    "<p style='color:#888'>ESP32 firmware %s</p></body></html>",
    board_connected() ? "ok" : "bad", board_connected() ? "connected" : "NO DATA - check wiring/power",
    state_name(board.state), safe_text(board_text).c_str(), (unsigned long)(board.uptime_ms / 1000),
    lg.in_flight ? "FLIGHT" : "idle (pre-arm buffer)",
    lg.name[0] ? lg.name : "-", (unsigned long)((lg.bytes + lg.wlen) / 1024), (unsigned long)lg.flights,
    lg.full ? "bad" : "ok", (unsigned long)(fs_free() / 1024), (unsigned long)(LittleFS.totalBytes() / 1024),
    lg.full ? " - FULL" : "",
    (unsigned long)board.bad_crc, (unsigned long)board.frames,
    app.active ? "connected" : "not connected",
    wifi_sta ? "joined" : "own network", wifi_sta ? WIFI_SSID : AP_SSID, wifi_ip().c_str(), ESP_VERSION);
  server.send(200, "text/html", page);
}

// ------------------------------- setup / loop --------------------------------
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  Serial.printf("\n[lattice-esp32 %s]\n", ESP_VERSION);

  link_begin();

  lg.wbuf = (uint8_t *)malloc(WBUF_SIZE);
  lg.ring = (uint8_t *)malloc(PREARM_FRAMES * MAX_FRAME);
  if (!lg.wbuf || !lg.ring) Serial.println("[log] out of memory!");

  lg.fs_ok = LittleFS.begin(true);             // formats on first use
  if (lg.fs_ok) {
    LittleFS.mkdir("/logs");
    File dir = LittleFS.open("/logs");          // continue numbering after the newest log
    if (dir && dir.isDirectory()) {
      File e = dir.openNextFile();
      while (e) {
        uint32_t num;
        if (!e.isDirectory() && name_to_num(base_name(e.name()), &num) && num >= lg.next_num) lg.next_num = num + 1;
        e.close();
        e = dir.openNextFile();
      }
      dir.close();
    }
    Serial.printf("[log] storage %lu KB, free %lu KB, next log %05lu\n",
                  (unsigned long)(LittleFS.totalBytes() / 1024), (unsigned long)(fs_free() / 1024),
                  (unsigned long)lg.next_num);
  } else {
    Serial.println("[log] LittleFS failed - check Partition Scheme (No OTA 2MB APP/2MB SPIFFS)");
  }

  // Wi-Fi: join the user's network if it is there, else make our own.
  WiFi.persistent(false);
  if (strlen(WIFI_SSID) > 0) {
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(MDNS_NAME);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    Serial.printf("[wifi] joining \"%s\" ...\n", WIFI_SSID);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < STA_WAIT_MS) {
      uint8_t skip[256];                        // don't let the ARIES data overflow meanwhile
      while (link_read(skip, sizeof(skip)) > 0) {}
      digitalWrite(LED_PIN, (millis() / 100) % 2);
      delay(20);
    }
    wifi_sta = WiFi.status() == WL_CONNECTED;
  }
  if (wifi_sta) {
    WiFi.setAutoReconnect(true);               // hotspot off and on again -> rejoins by itself
    Serial.printf("[wifi] joined \"%s\", address %s, signal %d dBm\n", WIFI_SSID,
                  WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
  } else {
    if (strlen(WIFI_SSID) > 0) Serial.printf("[wifi] \"%s\" not found - making own network\n", WIFI_SSID);
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASSWORD, AP_CHANNEL, 0, 2);
    Serial.printf("[wifi] own network \"%s\", address %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  }
  WiFi.setSleep(false);
  if (MDNS.begin(MDNS_NAME)) {
    MDNS.addService("http", "tcp", 80);
    MDNS.addService("lattice", "udp", UDP_PORT);
    Serial.printf("[wifi] name %s.local\n", MDNS_NAME);
  }

  udp.begin(UDP_PORT);
  mav_udp.begin(MAV_PORT);
  server.on("/", HTTP_GET, h_root);
  server.on("/api/status", HTTP_GET, h_status);
  server.on("/api/logs", HTTP_GET, h_logs);
  server.on("/api/log", HTTP_GET, h_log_get);
  server.on("/api/log", HTTP_DELETE, h_log_delete);
  server.begin();
}

void loop() {
  uint32_t now = millis();

  // 1. ARIES -> parse, log, forward
  poll_board();
  link_check();

  // 2. keep the ARIES streaming to us (it stops after 3 s without a frame)
  static uint32_t last_ping = 0, last_stream_req = 0;
  if (now - last_ping >= 1000) {
    last_ping = now;
    send_to_board(T_PING, nullptr, 0);
    send_to_board(T_MAVLINK_ON, nullptr, 0);
  }
  if (board_connected() && board.stream_hz != BOARD_STREAM_HZ && now - last_stream_req >= 1000) {
    last_stream_req = now;
    uint8_t hz[2] = {(uint8_t)BOARD_STREAM_HZ, (uint8_t)(BOARD_STREAM_HZ >> 8)};
    send_to_board(T_STREAM, hz, 2);
  }

  // 3. app link
  poll_app();
  if (app.active && millis() - app.last_ms > APP_TIMEOUT_MS) {   // fresh millis(): last_ms may be newer than `now`
    app.active = false; app.len = 0;
    Serial.println("[app] disconnected");
  }
  if (app.len > 0 && millis() - app.first_ms >= 20) app_flush();
  poll_gcs();

  // 4. logger
  if (lg.wlen > 0 && millis() - lg.last_flush_ms >= FLUSH_MS) log_flush();

  // 5. web
  server.handleClient();

  // 6. LED
  bool on;
  if (lg.full)                     on = ((now / 150) % 6) == 0 || ((now / 150) % 6) == 2;   // double blink
  else if (lg.in_flight)           on = (now / 100) % 2;                                    // fast
  else if (board_connected())      on = true;                                               // solid
  else                             on = (now / 700) % 2;                                    // slow
  digitalWrite(LED_PIN, on ? HIGH : LOW);

  // 7. status every 10 s on the USB serial (115200)
  static uint32_t last_print = 0;
  if (now - last_print >= 10000) {
    last_print = now;
    Serial.printf("[status] board %s %s, frames %lu bad %lu | log %s %lu B, flights %lu%s | free %lu KB | app %s (%lu pkts) | wifi %s %s\n",
                  board_connected() ? "OK" : "NO DATA", state_name(board.state),
                  (unsigned long)board.frames, (unsigned long)board.bad_crc,
                  lg.name[0] ? lg.name : "-", (unsigned long)(lg.bytes + lg.wlen), (unsigned long)lg.flights,
                  lg.full ? " FULL" : "", (unsigned long)(fs_free() / 1024), app.active ? "yes" : "no",
                  (unsigned long)app.rx_packets, wifi_sta ? (WiFi.status() == WL_CONNECTED ? "joined" : "LOST") : "own",
                  wifi_ip().c_str());
  }
}
