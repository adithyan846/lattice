# API Reference

---
tags: [api, reference, bsp, freertos]
status: active
created: 2026-11-01
---

# API Reference

> All available headers and functions for development on THEJAS32.

## Vendor BSP Headers (from freertos-thejas32)

Located in `freertos-thejas32/Demo/RISCV_CDAC_THEJAS32/thejas32_hal/drivers/vega-sdk_freertos_thejas32/bsp/include/`

| Header | Purpose | Key Functions |
|--------|---------|---------------|
| `debug_uart.h` | Debug UART @ 115200 | `init_uart()`, `Transmit_uart()`, `tx_uart()`, `rx_uart()`, `get_hex()`, `get_decimal()` |
| `uart.h` | UART driver | `uart_init()`, `uart_putchar()`, `uart_getchar()`, `uart_configure()` |
| `gpio.h` | GPIO control | `gpio_init()`, `gpio_set()`, `gpio_clear()`, `gpio_toggle()`, `gpio_read()` |
| `led.h` | LED control | `led_init()`, `vToggleLED()`, `led_on()`, `led_off()` |
| `i2c.h` | I2C bus | `i2c_init()`, `i2c_write()`, `i2c_read()`, `i2c_write_read()` |
| `spi.h` | SPI bus | `spi_init()`, `spi_transfer()`, `spi_write()`, `spi_read()` |
| `timer.h` | Timer | `timer_init()`, `timer_start()`, `timer_stop()`, `timer_get_count()` |
| `interrupt.h` | Interrupts | `interrupt_enable()`, `interrupt_disable()`, `interrupt_configure()` |
| `pwmc.h` | PWM | `pwmc_init()`, `pwmc_set_duty()`, `pwmc_set_period()`, `pwmc_start()`, `pwmc_stop()` |
| `adc.h` | ADC | `adc_init()`, `adc_read()`, `adc_config_channel()` |
| `qspi.h` | QSPI flash | `qspi_init()`, `qspi_read()`, `qspi_write()`, `qspi_erase()` |
| `at25sf161.h` | Flash storage | `at25sf161_init()`, `at25sf161_read()`, `at25sf161_write()`, `at25sf161_erase()` |
| `encoding.h` | CSR encoding | `csr_read()`, `csr_write()` |
| `config.h` | Board config | `UART_BASE`, `configMTIMECMP_BASE_ADDRESS`, etc. |

## FreeRTOS Kernel APIs

| Header | Purpose |
|--------|---------|
| `FreeRTOS.h` | Core definitions |
| `task.h` | Task management (`xTaskCreate`, `vTaskStartScheduler`, `vTaskDelay`) |
| `queue.h` | Message queues (`xQueueCreate`, `xQueueSend`, `xQueueReceive`) |
| `semphr.h` | Semaphores/mutexes (`xSemaphoreCreateBinary`, `xSemaphoreTake`) |
| `timers.h` | Software timers (`xTimerCreate`, `xTimerStart`) |
| `event_groups.h` | Event groups (`xEventGroupCreate`, `xEventGroupSetBits`) |
| `stream_buffer.h` | Stream buffers (`xStreamBufferCreate`, `xStreamBufferSend`) |
| `croutine.h` | Co-routines |

## Lattice HAL (`hal/include/`)

The project HAL wraps what the firmware actually uses; new code should prefer it
over the vendor BSP. Implementations live in `platform/thejas32/`.

| Header | Purpose | Key Functions |
|--------|---------|---------------|
| `hal_i2c.h` | I2C master (register-level) | `hal_i2c_init`, `hal_i2c_write` (len 0 = probe), `hal_i2c_read`, `hal_i2c_write_read`, `hal_i2c_deinit` |
| `hal_spi.h` | SPI master | `hal_spi_init`, `hal_spi_transfer`, `hal_spi_write_read`, `hal_spi_write`, `hal_spi_read`, `hal_spi_set_cs`, `hal_spi_set_baud_div`, `hal_spi_set_mode` |
| `hal_gpio.h` | GPIO | `hal_gpio_init`, `hal_gpio_write`, `hal_gpio_read`, `hal_gpio_set_dir` |
| `hal_uart.h` | UART | `hal_uart_init`, `hal_uart_write`, `hal_uart_read`, `hal_uart_deinit` |
| `hal_timer.h` | Time base | `hal_time_ms`, `hal_timer_delay_us`, `hal_timer_delay_ms`, `hal_timer_init/start/stop` |
| `hal_pwm.h` | PWM | `hal_pwm_init`, `hal_pwm_write` (atomic multi-channel, µs), `hal_pwm_set_pulse_us`, `hal_pwm_start/stop/deinit`; only `platform/thejas32/pwm.c` includes the BSP `pwmc.h` |
| `hal_errno.h` | Error codes | negative errno returns (`-EINVAL`, `-ENODEV`, `-EIO`, `-ENXIO`, `-ENOTSUP`, `-ETIMEDOUT`) |

HAL rules:

- All blocking operations are bounded; timeouts return `-ETIMEDOUT`.
- `hal_i2c_write(bus, addr, NULL, 0)` is an address-only probe for bus scans.
- I2C reads are limited to **16 bytes** (RX FIFO); longer reads return `-ENOTSUP`.
- `hal_pwm` is specified in **microseconds**, never duty-percent (1 % of 20 ms =
  200 µs); use `hal_pwm_write()` so all channels of one frame update together.
- Integer data only — no float in the data path (see [[Developer Notes]]).

## Vendor Types

Defined in `uart.h`:
```c
typedef unsigned char UC;    // 1 Byte
typedef unsigned short US;   // 2 Bytes
typedef unsigned int UI;     // 4 Bytes
typedef unsigned long UL;    // 8 Bytes
```

## Example Usage

```c
#include <FreeRTOS.h>
#include <task.h>
#include "debug_uart.h"
#include "i2c.h"
#include "gpio.h"

int main(void) {
    init_uart();                    // 115200 baud
    gpio_init();
    i2c_init(I2C_0, 400000);
    
    Transmit_uart((UC*)"Hello FC\n\r");
    
    xTaskCreate(flight_task, "Flight", configMINIMAL_STACK_SIZE*2, NULL, tskIDLE_PRIORITY+1, NULL);
    vTaskStartScheduler();
}
```

### HAL example (current style)

```c
#include "hal_i2c.h"
#include "hal_timer.h"

#define MPU_ADDR 0x68
#define MPU_WHO_AM_I 0x75

hal_i2c_init(HAL_I2C_BUS_0, 100000);

int found = (hal_i2c_write(HAL_I2C_BUS_0, MPU_ADDR, NULL, 0) == 0);

uint8_t reg = MPU_WHO_AM_I, who = 0;
if (hal_i2c_write_read(HAL_I2C_BUS_0, MPU_ADDR, &reg, 1, &who, 1) == 0) {
    /* who == 0x68 for a genuine MPU6050 */
}

hal_timer_delay_ms(100);
```

## Project Interfaces (`interfaces/`)

| File | Purpose |
|------|---------|
| `interfaces/imu/imu.h` | `imu_init`, `imu_update`, `imu_publish`, `imu_get_latest` — integer units (`gyro_mdps`, `accel_mg`) |
| `interfaces/barometer/barometer.h` | `barometer_init`, `barometer_update`, `barometer_publish`, `barometer_get_latest` |
| *(pending)* RC input | `hal_rc` / UART protocol (SBUS, CRSF or PPM) — not implemented |
| *(pending)* motor output | per-motor ESC API; currently BSP `pwmc` in bench apps |

## Navigation

- [[Developer Notes]] — Project overview and phases
- [[Architecture Details]] — Detailed layer specifications
- [[Makefile Evolution]] — How the Makefile grows across phases
- [[Flash Workflow]] — Flashing to SRAM vs SPI FLASH

All notes link back to [[_index.md]].
