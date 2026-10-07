#ifndef SENSOR_DEBUG_H
#define SENSOR_DEBUG_H

#include <stdbool.h>
#include <stdint.h>

#define LINE_WARMUP_MS 20000U

typedef struct {
    uint8_t imu_address;
    uint8_t imu_who_am_i;
    bool imu_ok;
    bool line_ok;
    bool oled_ok;
    uint8_t oled_address;
    int16_t gyro_raw[3];
    int32_t gyro_dps_x10[3];
    uint8_t line_raw;
    uint8_t line_black[8]; // X1..X8; 1 = black, 0 = white.
    uint32_t imu_errors;
    uint32_t imu_retry_recoveries;
    uint32_t line_errors;
} SensorDebug;

// Add g_sensor_debug to the CCS Expressions window when OLED is disconnected.
extern volatile SensorDebug g_sensor_debug;

bool icm_debug_init(void);
void icm_debug_sample(void);
void line_debug_sample(void);

#endif
