#include "sensor_debug.h"
#include "debug_bus.h"

#define ICM_WHO_AM_I 0x75U
#define ICM_DEVICE_CONFIG 0x11U
#define ICM_REG_BANK_SEL 0x76U
#define ICM_PWR_MGMT0 0x4EU
#define ICM_GYRO_CONFIG0 0x4FU
#define ICM_ACCEL_CONFIG0 0x50U
#define ICM_GYRO_DATA_X1 0x25U
#define LINE_ADDRESS 0x12U
#define LINE_STATE_REG 0x30U

volatile SensorDebug g_sensor_debug = {0};

bool icm_debug_init(void)
{
    static const uint8_t addresses[] = {0x68U, 0x69U};
    g_sensor_debug.imu_ok = false;
    g_sensor_debug.imu_address = 0;
    g_sensor_debug.imu_who_am_i = 0;
    for (uint8_t i = 0; i < sizeof(addresses); ++i) {
        uint8_t who = 0;
        if (!sensor_read_regs(addresses[i], ICM_WHO_AM_I, &who, 1, true)) {
            continue;
        }
        g_sensor_debug.imu_address = addresses[i];
        g_sensor_debug.imu_who_am_i = who;
        if (who != 0x47U) {
            continue;
        }
        uint8_t address = addresses[i];
        if (!sensor_write_reg(address, ICM_REG_BANK_SEL, 0) ||
            !sensor_write_reg(address, ICM_DEVICE_CONFIG, 0x01U)) {
            break;
        }
        debug_delay_ms(20);
        if (!sensor_read_regs(address, ICM_WHO_AM_I, &who, 1, true) ||
            who != 0x47U ||
            !sensor_write_reg(address, ICM_GYRO_CONFIG0, 0x07U) ||
            !sensor_write_reg(address, ICM_ACCEL_CONFIG0, 0x07U) ||
            !sensor_write_reg(address, ICM_PWR_MGMT0, 0x0FU)) {
            break;
        }
        // +/-2000 deg/s, +/-16 g, 200 Hz. Allow gyro startup (at least 45 ms).
        debug_delay_ms(50);
        g_sensor_debug.imu_ok = true;
        return true;
    }
    ++g_sensor_debug.imu_errors;
    return false;
}

void icm_debug_sample(void)
{
    uint8_t bytes[6];
    if (!sensor_read_regs(g_sensor_debug.imu_address,
            ICM_GYRO_DATA_X1, bytes, sizeof(bytes), true)) {
        ++g_sensor_debug.imu_errors;
        // The failed transaction already resets/re-enables the I2C controller.
        // Retry once in this sample; never report cached gyro data as fresh.
        if (!sensor_read_regs(g_sensor_debug.imu_address,
                ICM_GYRO_DATA_X1, bytes, sizeof(bytes), true)) {
            g_sensor_debug.imu_ok = false;
            ++g_sensor_debug.imu_errors;
            return;
        }
        ++g_sensor_debug.imu_retry_recoveries;
    }
    g_sensor_debug.imu_ok = true;
    for (uint8_t i = 0; i < 3; ++i) {
        int16_t raw = (int16_t)(((uint16_t)bytes[2U * i] << 8) |
                               bytes[2U * i + 1U]);
        g_sensor_debug.gyro_raw[i] = raw;
        // Integer fixed-point conversion avoids printf float support.
        g_sensor_debug.gyro_dps_x10[i] = (int32_t)raw * 20000 / 32768;
    }
}

void line_debug_sample(void)
{
    uint8_t raw;
    g_sensor_debug.line_ok = sensor_read_regs(
        LINE_ADDRESS, LINE_STATE_REG, &raw, 1, false);
    if (!g_sensor_debug.line_ok) {
        ++g_sensor_debug.line_errors;
        return;
    }
    g_sensor_debug.line_raw = raw;
    // Vendor example: bit7 = X1, bit0 = X8; a zero denotes black.
    for (uint8_t i = 0; i < 8; ++i) {
        g_sensor_debug.line_black[i] =
            ((raw >> (7U - i)) & 1U) ? 0U : 1U;
    }
}
