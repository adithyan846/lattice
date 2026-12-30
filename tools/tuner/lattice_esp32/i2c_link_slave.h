// =============================================================================
//  ESP32 half of the ARIES <-> ESP32 I2C link.  The packets are described in
//  app/src/esp_link.h, which is the other half.
//
//  Plain C without Arduino calls, so tests/host/test_esp_link.c can run it on
//  the laptop against the real esp_link.c.  It does no locking: in the sketch
//  the I2C task and loop() both come here, so every call is made inside a
//  critical section.
// =============================================================================
#ifndef LATTICE_I2C_LINK_SLAVE_H
#define LATTICE_I2C_LINK_SLAVE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#define ILS_REPLY_LEN   16u
#define ILS_REPLY_DATA  10u
#define ILS_TX_SIZE     1024u               // to the ARIES, power of two

typedef struct {
  uint8_t *rx;                              // from the ARIES
  uint32_t rx_size;                         // power of two
  uint32_t rx_head, rx_tail;
  uint8_t  tx[ILS_TX_SIZE];
  uint32_t tx_head, tx_tail;
  bool     synced;                          // a SYNC came since power-on
  uint8_t  rx_seq;                          // last data taken from the ARIES
  uint8_t  tx_seq;                          // number of our newest data
  uint32_t in_flight;                       // our bytes sent, not acknowledged
  uint32_t packets, bad;
} i2c_link_slave_t;

static inline uint16_t ils_crc16(const uint8_t *d, size_t n) {
  uint16_t crc = 0xFFFF;
  while (n--) {
    crc ^= (uint16_t)((uint16_t)*d++ << 8);
    for (int i = 0; i < 8; i++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

// A write from the ARIES.  Damaged packets are ignored: the ARIES repeats them.
static inline void ils_on_packet(i2c_link_slave_t *s, const uint8_t *p, size_t n) {
  if (n < 5) { s->bad++; return; }
  uint16_t crc = ils_crc16(p, n - 2);
  if (p[n - 2] != (uint8_t)crc || p[n - 1] != (uint8_t)(crc >> 8)) { s->bad++; return; }
  s->packets++;

  if (p[0] == 0xA1) {                       // SYNC: start over
    s->synced = true;
    s->rx_seq = p[1];
    s->tx_seq = 0;
    s->in_flight = 0;
    s->tx_tail = s->tx_head;                // commands for the time before are stale
    return;
  }
  if (!s->synced) return;                   // the reply asks for a SYNC

  if (s->in_flight != 0 && p[2] == s->tx_seq) {
    s->tx_tail += s->in_flight;
    s->in_flight = 0;
  }
  if (p[0] == 0xA2 && p[1] != s->rx_seq) {
    uint32_t len = (uint32_t)(n - 5);
    if (s->rx_size - (s->rx_head - s->rx_tail) < len) return;   // full: not acknowledged, comes again
    for (uint32_t i = 0; i < len; i++) s->rx[s->rx_head++ & (s->rx_size - 1)] = p[3 + i];
    s->rx_seq = p[1];
  }
}

// What the ARIES gets when it reads next.
static inline void ils_reply(i2c_link_slave_t *s, uint8_t out[ILS_REPLY_LEN]) {
  if (s->synced && s->in_flight == 0 && s->tx_head != s->tx_tail) {
    uint32_t used = s->tx_head - s->tx_tail;
    s->in_flight = used < ILS_REPLY_DATA ? used : ILS_REPLY_DATA;
    s->tx_seq = s->tx_seq == 255 ? 1 : (uint8_t)(s->tx_seq + 1);
  }
  out[0] = s->synced ? 0xB1 : 0xB0;
  out[1] = s->rx_seq;
  out[2] = s->tx_seq;
  out[3] = (uint8_t)s->in_flight;
  for (uint32_t i = 0; i < ILS_REPLY_DATA; i++)
    out[4 + i] = i < s->in_flight ? s->tx[(s->tx_tail + i) & (ILS_TX_SIZE - 1)] : 0;
  uint16_t crc = ils_crc16(out, ILS_REPLY_LEN - 2);
  out[14] = (uint8_t)crc;
  out[15] = (uint8_t)(crc >> 8);
}

// Queue bytes for the ARIES: all or none.
static inline bool ils_write(i2c_link_slave_t *s, const uint8_t *d, size_t n) {
  if (ILS_TX_SIZE - (s->tx_head - s->tx_tail) < n) return false;
  for (size_t i = 0; i < n; i++) s->tx[s->tx_head++ & (ILS_TX_SIZE - 1)] = d[i];
  return true;
}

static inline size_t ils_read(i2c_link_slave_t *s, uint8_t *out, size_t max) {
  size_t n = 0;
  while (n < max && s->rx_tail != s->rx_head) out[n++] = s->rx[s->rx_tail++ & (s->rx_size - 1)];
  return n;
}

#endif
