#ifndef DEBUG_BUS_H
#define DEBUG_BUS_H

#include <stdbool.h>
#include <stdint.h>

extern volatile uint32_t g_debug_ms;

void debug_clock_init(void);
void debug_delay_ms(uint32_t ms);
bool sensor_write_reg(uint8_t address, uint8_t reg, uint8_t value);
// All reads in this program are at most six bytes (hardware FIFO size: eight).
bool sensor_read_regs(uint8_t address, uint8_t reg, uint8_t *data,
    uint8_t length, bool repeated_start);

// OLED: open-drain software I2C on PB3 (SDA), PB2 (SCL).
void oled_bus_init(void);
bool oled_bus_write(uint8_t address, uint8_t control,
    const uint8_t *data, uint16_t length);

#endif
