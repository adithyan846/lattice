/* The simulators have no battery sensor. */
#include "hal_adc_bus.h"

int hal_adc_bus_init(uint32_t hz) { (void)hz; return -1; }
int hal_adc_bus_start_write(uint8_t a, const uint8_t *d, uint32_t n, uint32_t t)
{ (void)a; (void)d; (void)n; (void)t; return -1; }
int hal_adc_bus_start_read(uint8_t a, uint32_t n, uint32_t t) { (void)a; (void)n; (void)t; return -1; }
int hal_adc_bus_poll(uint32_t t, uint8_t *rx) { (void)t; (void)rx; return -1; }
