/*
 * ESP32 <-> VEGA THEJAS32 UART communication bridge.
 *
 * - Uses ESP32 hardware UART2.
 * - Starts Wi-Fi AP "AERIS_PID" / "12345678".
 * - Listens for a TCP client on port 5000 and forwards PING/response logs.
 * - Sends "PING\n" to the VEGA every PING_INTERVAL_MS.
 *
 * Default UART pins are for a classic ESP32 (RX=GPIO16, TX=GPIO17).
 * Change VEGA_UART_RX_PIN / VEGA_UART_TX_PIN below for other ESP32 variants.
 */

#include <WiFi.h>
#include <WiFiAP.h>

#include "line_framer.h"

// ---------------------------------------------------------------------------
// User configuration
// ---------------------------------------------------------------------------
static const unsigned long VEGA_UART_BAUD = 115200UL;

// ESP32 pins connected to VEGA UART2:
//   ESP32 TX (VEGA_UART_TX_PIN) -> VEGA UART2 RX (J5 pin 1)
//   ESP32 RX (VEGA_UART_RX_PIN) <- VEGA UART2 TX (J5 pin 2)
static const int VEGA_UART_RX_PIN = 16;
static const int VEGA_UART_TX_PIN = 17;

static const char *WIFI_AP_SSID = "AERIS_PID";
static const char *WIFI_AP_PASSWORD = "12345678";
static const uint16_t TCP_PORT = 5000;

static const unsigned long PING_INTERVAL_MS = 2000UL;

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------
HardwareSerial VegaSerial(2);
WiFiServer tcpServer(TCP_PORT);
WiFiClient tcpClient;
bool tcpClientActive = false;
line_framer_t uartLine;
unsigned long lastPingMs = 0;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
static bool logClientReady(void)
{
    return tcpClientActive && tcpClient.connected();
}

static void logText(const char *text)
{
    Serial.print(text);
    if (logClientReady()) {
        tcpClient.print(text);
    }
}

static void logLine(const char *prefix, const char *line)
{
    Serial.print(prefix);
    Serial.println(line);
    if (logClientReady()) {
        tcpClient.print(prefix);
        tcpClient.print(line);
        tcpClient.print('\n');
    }
}

static void acceptNewClient(void)
{
    WiFiClient incoming = tcpServer.available();
    if (!incoming) {
        return;
    }

    if (tcpClientActive && tcpClient.connected()) {
        tcpClient.print("[bridge] replaced by new TCP client\n");
        tcpClient.flush();
        tcpClient.stop();
        Serial.println("Old TCP client replaced");
    }

    tcpClient = incoming;
    tcpClientActive = true;
    Serial.print("TCP client connected: ");
    Serial.println(tcpClient.remoteIP());
}

static void cleanupClient(void)
{
    if (tcpClientActive && !tcpClient.connected()) {
        tcpClient.stop();
        tcpClientActive = false;
        Serial.println("TCP client disconnected");
    }
}

static void pollVegaUart(void)
{
    while (VegaSerial.available() > 0) {
        int value = VegaSerial.read();
        if (value < 0) {
            break;
        }

        const char *completed = NULL;
        if (line_framer_push(&uartLine, (char)value, &completed)) {
            logLine("VEGA response: ", completed);
        }
    }
}

static void maybeSendPing(void)
{
    unsigned long now = millis();
    if ((unsigned long)(now - lastPingMs) < PING_INTERVAL_MS) {
        return;
    }
    lastPingMs = now;

    VegaSerial.print("PING\n");
    logText("Sent: PING\n");
}

// ---------------------------------------------------------------------------
// Arduino entry points
// ---------------------------------------------------------------------------
void setup(void)
{
    Serial.begin(115200);

    VegaSerial.begin(VEGA_UART_BAUD, SERIAL_8N1,
                     VEGA_UART_RX_PIN, VEGA_UART_TX_PIN);
    line_framer_reset(&uartLine);

    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD)) {
        Serial.println("WiFi AP start failed");
    }
    Serial.print("WiFi AP SSID: ");
    Serial.println(WIFI_AP_SSID);
    Serial.print("WiFi AP IP: ");
    Serial.println(WiFi.softAPIP());

    tcpServer.begin();
    Serial.print("TCP server listening on port ");
    Serial.println(TCP_PORT);

    lastPingMs = millis() - PING_INTERVAL_MS;
}

void loop(void)
{
    acceptNewClient();
    cleanupClient();
    pollVegaUart();
    maybeSendPing();
}
