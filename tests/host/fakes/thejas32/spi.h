/* Host stand-in for the vendor's spi.h: only what platform/thejas32/flash.c
 * uses, with the vendor's bit values.  Every SPIreg() access runs the chip
 * model in test_flash_driver.c first. */
#ifndef FAKE_VENDOR_SPI_H
#define FAKE_VENDOR_SPI_H
#include <stdint.h>
#define LOW                     0
#define HIGH                    1
#define SPI_BUSY_BIT            (1U << 4)
#define SPI_RX_COMPLETE_BIT     (1U << 6)
#define SPI_TX_HOLD_EMPTY_BIT   (1U << 7)
typedef struct { uint32_t Status, TxData, RxData; } fake_spi_regs_t;
fake_spi_regs_t *fake_spi_regs(int bus);
void SPI_set_CSAAT_pin(unsigned char bus, unsigned char status);
#define SPIreg(n) (*fake_spi_regs(n))
#endif
