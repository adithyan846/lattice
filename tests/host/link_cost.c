/* What the ESP32 link costs the flight loop in RISC-V instructions, counted in
 * the toolchain's simulator (no board).  Run: sh tests/host/link_cost.sh
 * The worst pass: a good reply comes in and a full 112-byte packet goes out. */
#include <stdint.h>
#include <stdio.h>
#include "../../app/src/esp_link.c"

static uint32_t clock_us;
static int xfer = -EAGAIN;
static uint8_t *reply_to;
uint32_t hal_time_us(void)          { return clock_us; }
uint64_t hal_time_ms(void)          { return clock_us / 1000U; }
int hal_timer_delay_us(uint32_t us) { clock_us += us; return 0; }
int hal_i2c_init(hal_i2c_bus_t b, uint32_t f) { (void)b; (void)f; return 0; }
int hal_i2c_xfer_start(hal_i2c_bus_t b, uint8_t a, const uint8_t *t, uint8_t *r, uint32_t n)
{ (void)b; (void)a; (void)t; (void)n; reply_to = r; xfer = 0; return 0; }
int hal_i2c_xfer_result(hal_i2c_bus_t b) { (void)b; return xfer; }

/* link_cost.sh counts the traced instructions between these two. */
void __attribute__((noinline)) mark_on(void)  { __asm__ __volatile__ ("nop"); }
void __attribute__((noinline)) mark_off(void) { __asm__ __volatile__ ("nop"); }

int main(void)
{
    static const uint8_t junk[72];

    esp_link_init();
    for (int i = 0; i < 200; i++)
    {
        while (esp_link_write_nb(junk, sizeof(junk)) > 0) { }       /* always full packets */
        if (g.state == L_READ)
        {
            uint8_t r[16] = { K_REPLY, g.tx_seq, (uint8_t)(1 + i % 250), 10 };
            uint16_t crc = crc16(r, 14);
            r[14] = (uint8_t)crc;
            r[15] = (uint8_t)(crc >> 8);
            memcpy(reply_to, r, 16);
        }
        clock_us += 2000U;
        mark_on();
        (void)esp_link_service(clock_us / 1000U);
        mark_off();
        g.rx_tail = g.rx_head;
    }
    printf("rounds ok %u, bad %u\n", (unsigned)g.ok, (unsigned)g.bad);
    return g.ok > 40U ? 0 : 1;
}
