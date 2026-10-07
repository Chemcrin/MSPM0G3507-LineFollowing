#ifndef OLED_DEBUG_H
#define OLED_DEBUG_H

#include <stdbool.h>
#include <stdint.h>

bool oled_debug_init(uint8_t *address);
// Eight rows of 6x8 characters, up to 21 characters per row.
void oled_debug_text(uint8_t row, const char *text);
bool oled_debug_refresh(void);
void oled_debug_refresh_begin(void);
bool oled_debug_refresh_busy(void);
bool oled_debug_refresh_step(void);

#endif
