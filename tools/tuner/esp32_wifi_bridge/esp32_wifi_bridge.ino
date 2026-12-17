// Lattice PID tuner - ESP32 Wi-Fi bridge
//
// Passes bytes unchanged between ARIES UART2 and the laptop over Wi-Fi (UDP).
// The protocol lives in the ARIES firmware (app/src/tune_link.h) and the app
// (tools/tuner/lattice_tuner.py); this sketch does not look at the data.
//
//   ARIES UART2 --250000 8N1--> ESP32 Serial2 --UDP--> laptop:14560 (app)
//   ARIES UART2 <-------------- ESP32 Serial2 <--UDP-- laptop       (commands)
//
// Finding the laptop: until the app has sent something, the bridge broadcasts
// on the local network, so no IP address needs to be typed in anywhere.  Once
// the app answers (it pings every second) the bridge sends only to it.
//
// Board: ESP32 WROOM DevKit ("ESP32 Dev Module" in the Arduino IDE).
// Wiring (3.3 V logic, common GND):
//   ESP32 GPIO16 (RX2) <- ARIES UART2 TX
//   ESP32 GPIO17 (TX2) -> ARIES UART2 RX
//   GND               <-> GND
//
// Updates over Wi-Fi (no cable): after this sketch is on the ESP32 once, the
// Arduino IDE shows a network port "lattice-bridge" under Tools > Port.
//
// LED (GPIO2): blinking = joining Wi-Fi, on = connected, off for a moment
// whenever data from the app arrives.

#include <WiFi.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>

// ========================= EDIT THESE =========================
// The laptop's hotspot (or any Wi-Fi both the laptop and ESP32 join).
const char *WIFI_SSID     = "lattice-tuner";
const char *WIFI_PASSWORD = "lattice123";        // at least 8 characters
const char *OTA_PASSWORD  = "lattice";           // asked when updating over Wi-Fi
// ==============================================================

static const uint32_t LINK_BAUD   = 250000;      // must match TL_BAUD in tune_link.c
static const int      RX2_PIN     = 16;
static const int      TX2_PIN     = 17;
static const int      LED_PIN     = 2;

static const uint16_t APP_PORT    = 14560;       // the app listens here
static const uint16_t BRIDGE_PORT = 14561;       // this bridge listens here

static const uint32_t FLUSH_US         = 4000;   // send at most every 4 ms...
static const size_t   MAX_DATAGRAM     = 1024;   // ...or when this much is waiting
static const uint32_t APP_TIMEOUT_MS   = 5000;   // app silent: broadcast again

WiFiUDP udp;

IPAddress appIp;
bool      haveApp = false;
uint32_t  lastFromAppMs = 0;

uint8_t   txBuf[MAX_DATAGRAM];
size_t    txLen = 0;
uint32_t  firstByteUs = 0;

bool      netStarted = false;
uint32_t  lastBlinkMs = 0;
uint32_t  ledOffUntilMs = 0;

static void sendToApp() {
  if (txLen == 0) return;
  IPAddress dst = haveApp ? appIp : WiFi.broadcastIP();
  udp.beginPacket(dst, APP_PORT);
  udp.write(txBuf, txLen);
  udp.endPacket();
  txLen = 0;
}

static void startNetwork() {
  udp.begin(BRIDGE_PORT);

  ArduinoOTA.setHostname("lattice-bridge");
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([]() { Serial2.end(); });   // quiet UART while updating
  ArduinoOTA.begin();

  netStarted = true;
  Serial.print("[bridge] Wi-Fi connected, IP ");
  Serial.print(WiFi.localIP());
  Serial.print(", sending to ");
  Serial.print(WiFi.broadcastIP());
  Serial.print(":");
  Serial.println(APP_PORT);
}

void setup() {
  Serial.begin(115200);                          // USB: status messages only
  pinMode(LED_PIN, OUTPUT);

  Serial2.setRxBufferSize(4096);
  Serial2.begin(LINK_BAUD, SERIAL_8N1, RX2_PIN, TX2_PIN);

  WiFi.mode(WIFI_STA);
  WiFi.setHostname("lattice-bridge");
  WiFi.setSleep(false);                          // power save adds ~100 ms lag
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("[bridge] joining Wi-Fi \"");
  Serial.print(WIFI_SSID);
  Serial.println("\"");
}

void loop() {
  uint32_t nowMs = millis();
  bool connected = (WiFi.status() == WL_CONNECTED);

  if (!connected) {
    // Keep draining the ARIES so its bytes do not pile up; nothing to send to.
    while (Serial2.available()) Serial2.read();
    txLen = 0;
    if (nowMs - lastBlinkMs > 250) {
      lastBlinkMs = nowMs;
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    }
    return;
  }

  if (!netStarted) startNetwork();
  ArduinoOTA.handle();

  // ---- ARIES -> laptop: collect bytes, send in small batches
  int avail = Serial2.available();
  if (avail > 0) {
    size_t room = MAX_DATAGRAM - txLen;
    size_t n = (size_t)avail < room ? (size_t)avail : room;
    if (txLen == 0) firstByteUs = micros();
    txLen += Serial2.readBytes(txBuf + txLen, n);
  }
  if (txLen > 0 && (txLen >= MAX_DATAGRAM || (uint32_t)(micros() - firstByteUs) >= FLUSH_US))
    sendToApp();

  // ---- laptop -> ARIES
  int size = udp.parsePacket();
  if (size > 0) {
    uint8_t buf[512];
    int n = udp.read(buf, sizeof(buf));
    if (n > 0) {
      Serial2.write(buf, n);
      if (!haveApp || udp.remoteIP() != appIp) {
        Serial.print("[bridge] app found at ");
        Serial.println(udp.remoteIP());
      }
      appIp = udp.remoteIP();
      haveApp = true;
      lastFromAppMs = nowMs;
      ledOffUntilMs = nowMs + 30;
    }
  }

  if (haveApp && nowMs - lastFromAppMs > APP_TIMEOUT_MS) {
    haveApp = false;                             // app closed or laptop moved
    Serial.println("[bridge] app silent, broadcasting again");
  }

  digitalWrite(LED_PIN, (int32_t)(nowMs - ledOffUntilMs) < 0 ? LOW : HIGH);
}
