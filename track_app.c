#include "ti_msp_dl_config.h"
#include "track_app.h"
#include "track_control.h"
#include "track_config.h"
#include "track_motor.h"
#include "track_uart.h"
#include "debug_bus.h"
#include "sensor_debug.h"
#include "oled_debug.h"
#include <stdio.h>
#include <string.h>

// Add g_track to CCS Expressions for live debugging.
TrackControl g_track;
static TrackInput input;
static TrackRemote remote;
static uint32_t last_control_ms, last_display_ms, last_retry_ms;

typedef struct {
    uint32_t pin, changed_ms;
    bool raw_down, stable_down;
} Key;
static Key keys[] = {
    {DL_GPIO_PIN_5, 0, false, false},
    {DL_GPIO_PIN_10, 0, false, false},
    {DL_GPIO_PIN_15, 0, false, false}
};

static bool key_pressed(Key *key, uint32_t now)
{
    bool down = !DL_GPIO_readPins(GPIOB, key->pin);
    if (down != key->raw_down) {
        key->raw_down = down;
        key->changed_ms = now;
    }
    if (down != key->stable_down && (uint32_t)(now - key->changed_ms) >= 20U) {
        key->stable_down = down;
        return down;
    }
    return false;
}

static void sensor_sample(void)
{
    if (g_sensor_debug.imu_ok) { icm_debug_sample(); }
    if (g_debug_ms >= TRACK_WARMUP_MS) { line_debug_sample(); }
    input.now_ms = g_debug_ms;
    input.imu_ok = g_sensor_debug.imu_ok;
    input.line_ok = g_sensor_debug.line_ok;
    input.gyro_dps = TRACK_YAW_SIGN *
        (float)g_sensor_debug.gyro_raw[TRACK_YAW_AXIS] * 2000.0f / 32768.0f;
    input.black = 0;
    for (uint8_t i = 0; i < 8; ++i) {
        if (g_sensor_debug.line_black[i]) {
            input.black |= TRACK_SENSOR_REVERSED ? (1U << i) : (0x80U >> i);
        }
    }
}

static void display_prepare(uint32_t now)
{
    char text[24];
    snprintf(text, sizeof(text), "%s N:%u L:%u",
        track_state_name(g_track.state), (unsigned)g_track.target_laps,
        (unsigned)g_track.completed_laps);
    oled_debug_text(0, text);
    snprintf(text, sizeof(text), "ICM:%s IR:%s",
        input.imu_ok ? "OK" : "ERR", input.line_ok ? "OK" : "ERR");
    oled_debug_text(1, text);
    snprintf(text, sizeof(text), "Y:%ld E:%ld/100",
        (long)g_track.yaw, (long)(g_track.line_error * 100));
    oled_debug_text(2, text);
    memcpy(text, "B:--------", 11);
    if (input.line_ok) {
        unsigned count = 0;
        for (uint8_t i = 0; i < 8; ++i) {
            text[2U + i] = (input.black & (0x80U >> i)) ? '1' : '0';
            count += text[2U + i] == '1';
        }
        snprintf(text + 10, sizeof(text) - 10, " %u%s", count,
                 count >= TRACK_MARK_MIN_PROBES ? " MARK" : "");
    }
    oled_debug_text(3, text);
    snprintf(text, sizeof(text), "L:%+ld R:%+ld /1000",
        (long)g_track.left_pwm, (long)g_track.right_pwm);
    oled_debug_text(4, text);
    if (g_track.state == TRACK_DONE) {
        snprintf(text, sizeof(text), "DONE T:%lums", (unsigned long)g_track.finish_ms);
    } else if (g_track.state == TRACK_MARK_WAIT) {
        snprintf(text, sizeof(text), "T:0ms");
    } else {
        snprintf(text, sizeof(text), "G:%+ld T:%lus",
            (long)(input.gyro_dps - g_track.bias),
            (unsigned long)((now - g_track.run_ms) / 1000U));
    }
    oled_debug_text(5, text);
    if (g_track.state == TRACK_FAULT) {
        snprintf(text, sizeof(text), "ERR:%s K1:RECAL",
            track_error_name(g_track.error));
        oled_debug_text(6, text);
    } else if (g_track.state == TRACK_WAIT) {
        uint32_t waited = now - g_track.state_ms;
        uint32_t remaining = waited < TRACK_WARMUP_MS ? TRACK_WARMUP_MS - waited : 0;
        snprintf(text, sizeof(text), "WAIT:%lus KEEP STILL",
            (unsigned long)((remaining + 999U) / 1000U));
        oled_debug_text(6, text);
    } else if (g_track.state == TRACK_CALIBRATE) {
        oled_debug_text(6, "CAL: KEEP CAR STILL");
    } else if (g_track.state == TRACK_MARK_WAIT) {
        oled_debug_text(6, "WAIT MARK K1:STOP");
    } else if (g_track.exit_index && (g_track.state == TRACK_FOLLOW || g_track.state == TRACK_DONE)) {
        snprintf(text, sizeof(text), "C%u T:%lums", (unsigned)g_track.exit_index,
            (unsigned long)g_track.exit_ms);
        oled_debug_text(6, text);
    } else {
        oled_debug_text(6, "K1:RUN/STOP K2:N");
    }
    if (remote.task) {
        snprintf(text, sizeof(text), "UART Q%u K1:STOP", (unsigned)remote.task);
        oled_debug_text(7, text);
    } else {
        oled_debug_text(7, "K3:MOTOR TEST");
    }
    oled_debug_refresh_begin();
}

void track_app_init(void)
{
    debug_clock_init();
    track_motor_init();
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM18,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM27,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM32,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    track_init(&g_track, 0);
    oled_bus_init();
    debug_delay_ms(100);
    uint8_t address;
    g_sensor_debug.oled_ok = oled_debug_init(&address);
    g_sensor_debug.oled_address = address;
    (void)icm_debug_init();
    track_uart_init();
    last_control_ms = last_retry_ms = g_debug_ms;
}

void track_app_poll(void)
{
    uint32_t now = g_debug_ms;
    if (g_motor_timeout && track_active(&g_track)) {
        track_fail(&g_track, TRACK_ERROR_TIMING);
    }
    bool k1 = key_pressed(&keys[0], now);
    bool k2 = key_pressed(&keys[1], now);
    bool k3 = key_pressed(&keys[2], now);
    input.now_ms = now;
    bool was_active = track_active(&g_track);
    bool owned = remote.task != 0;
    track_uart_poll(&remote, &g_track, &input);
    if (k1 && (owned || remote.task || was_active)) {
        remote_stop(&remote, &g_track, now);
        track_motor_stop();
    } else if (k1) {
        if (!track_active(&g_track)) { g_motor_timeout = 0; }
        track_start_stop(&g_track, &input);
        if (!track_active(&g_track)) { track_motor_stop(); }
    } else if (k2 && !remote.task) {
        track_next_laps(&g_track);
    } else if (k3 && !remote.task) {
        // Test always starts with a stopped output, even following a fault.
        if (!track_active(&g_track)) { g_motor_timeout = 0; }
        track_motor_test(&g_track, now);
    }

    // Starting on a sample boundary must not trigger a zero-dt timing fault.
    if (track_active(&g_track) && g_track.previous_ms == now) {
        last_control_ms = now;
    }
    if ((uint32_t)(now - last_control_ms) >= TRACK_CONTROL_PERIOD_MS) {
        sensor_sample();
        last_control_ms = input.now_ms;
        track_update(&g_track, &input);
        track_motor_set((int16_t)g_track.left_pwm, (int16_t)g_track.right_pwm);
    }

    // Slow initialization and full screen refresh are allowed only at rest.
    now = g_debug_ms;
    if (!track_active(&g_track) && (uint32_t)(now - last_retry_ms) >= 1000U) {
        last_retry_ms = now;
        if (!g_sensor_debug.imu_ok) { (void)icm_debug_init(); }
        if (!g_sensor_debug.oled_ok) {
            uint8_t address;
            g_sensor_debug.oled_ok = oled_debug_init(&address);
            g_sensor_debug.oled_address = address;
        }
    }
    now = g_debug_ms;
    if (g_sensor_debug.oled_ok && !oled_debug_refresh_busy() &&
        (uint32_t)(now - last_display_ms) >= 200U) {
        last_display_ms = now;
        display_prepare(now);
    }
    // A 16-byte OLED chunk fits in the gap before the next control update.
    if (g_sensor_debug.oled_ok && (uint32_t)(g_debug_ms - last_control_ms) < 5U) {
        g_sensor_debug.oled_ok = oled_debug_refresh_step();
    }
    track_uart_log_idle(&g_track, g_debug_ms);
}
