// Bench test only: ESP32 as a USB <-> ARIES UART2 pass-through, no Wi-Fi.
// Lets tools/tuner/tune_cli.py talk to the tuner link over the ESP32's USB
// port before the Wi-Fi bridge exists.
//
// Board: ESP32 WROOM DevKit.  Wiring (3.3 V logic, common GND):
//   ESP32 GPIO16 (RX2) <- ARIES UART2 TX
//   ESP32 GPIO17 (TX2) -> ARIES UART2 RX
//   GND               <-> GND
//
// Then on the laptop:  python3 tune_cli.py /dev/ttyUSB1 list
// (the ESP32's own port; /dev/ttyUSB0 is the ARIES console)

static const uint32_t LINK_BAUD = 250000;   // must match TL_BAUD in tune_link.c
static const int RX2_PIN = 16;
static const int TX2_PIN = 17;

void setup() {
  Serial.begin(LINK_BAUD);                  // USB side, same rate as the link
  Serial2.setRxBufferSize(4096);
  Serial2.begin(LINK_BAUD, SERIAL_8N1, RX2_PIN, TX2_PIN);
}

void loop() {
  uint8_t buf[256];
  size_t n;

  n = Serial2.available();
  if (n) {
    n = Serial2.readBytes(buf, min(n, sizeof(buf)));
    Serial.write(buf, n);
  }

  n = Serial.available();
  if (n) {
    n = Serial.readBytes(buf, min(n, sizeof(buf)));
    Serial2.write(buf, n);
  }
}
