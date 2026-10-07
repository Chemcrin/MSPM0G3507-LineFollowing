#include "oled_debug.h"
#include "debug_bus.h"
#include "oled_debug_font.h"
#include <string.h>

static uint8_t oled_address;
static uint8_t framebuffer[8][128];
static uint8_t refresh_page, refresh_column;
static bool refresh_pending;

bool oled_debug_init(uint8_t *address)
{
    static const uint8_t addresses[] = {0x3CU, 0x3DU};
    static const uint8_t init[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0xA1, 0xC8, 0xDA, 0x12, 0x81, 0x7F, 0xD9, 0xF1,
        0xDB, 0x30, 0x20, 0x02, 0x8D, 0x14, 0xA4, 0xA6, 0xAF
    };
    *address = 0;
    for (uint8_t i = 0; i < sizeof(addresses); ++i) {
        if (oled_bus_write(addresses[i], 0x00, init, sizeof(init))) {
            oled_address = addresses[i];
            *address = oled_address;
            memset(framebuffer, 0, sizeof(framebuffer));
            return oled_debug_refresh();
        }
    }
    return false;
}

void oled_debug_text(uint8_t row, const char *text)
{
    if (row >= 8) {
        return;
    }
    memset(framebuffer[row], 0, sizeof(framebuffer[row]));
    for (uint8_t column = 0; *text && column < 21; ++column, ++text) {
        unsigned char ch = (unsigned char)*text;
        if (ch < ' ' || ch > '~') {
            ch = '?';
        }
        memcpy(&framebuffer[row][column * 6U],
            oled_font_6x8[ch - ' '], 6);
    }
}

bool oled_debug_refresh(void)
{
    for (uint8_t page = 0; page < 8; ++page) {
        uint8_t position[] = {(uint8_t)(0xB0U + page), 0x00, 0x10};
        if (!oled_bus_write(oled_address, 0x00, position, sizeof(position)) ||
            !oled_bus_write(oled_address, 0x40, framebuffer[page], 128)) {
            return false;
        }
    }
    return true;
}

void oled_debug_refresh_begin(void)
{
    refresh_page = refresh_column = 0;
    refresh_pending = true;
}

bool oled_debug_refresh_busy(void)
{
    return refresh_pending;
}

bool oled_debug_refresh_step(void)
{
    if (!refresh_pending) { return true; }
    uint8_t position[] = {(uint8_t)(0xB0U + refresh_page),
        (uint8_t)(refresh_column & 0x0FU),
        (uint8_t)(0x10U | (refresh_column >> 4))};
    if (!oled_bus_write(oled_address, 0, position, sizeof(position)) ||
        !oled_bus_write(oled_address, 0x40,
                       &framebuffer[refresh_page][refresh_column], 16)) {
        refresh_pending = false;
        return false;
    }
    refresh_column += 16U;
    if (refresh_column == 128U) {
        refresh_column = 0;
        if (++refresh_page == 8U) { refresh_pending = false; }
    }
    return true;
}
