#include "ti_msp_dl_config.h"
#include "debug_bus.h"
#include "track_motor.h"

#define BUS_TIMEOUT_MS 10U
#define OLED_SDA DL_GPIO_PIN_3
#define OLED_SCL DL_GPIO_PIN_2

volatile uint32_t g_debug_ms = 0;

void SysTick_Handler(void)
{
    ++g_debug_ms;
    track_motor_watchdog_tick(g_debug_ms);
}

void debug_clock_init(void)
{
    SysTick_Config(CPUCLK_FREQ / 1000U);
}

void debug_delay_ms(uint32_t ms)
{
    uint32_t start = g_debug_ms;
    while ((uint32_t)(g_debug_ms - start) < ms) {
        __WFI();
    }
}

static bool sensor_abort(void)
{
    DL_I2C_resetControllerTransfer(SENSOR_I2C_INST);
    DL_I2C_flushControllerTXFIFO(SENSOR_I2C_INST);
    DL_I2C_flushControllerRXFIFO(SENSOR_I2C_INST);
    // Reset clears controller enable too; restore it for the next retry.
    SYSCFG_DL_SENSOR_I2C_init();
    return false;
}

static bool sensor_wait_idle(void)
{
    uint32_t start = g_debug_ms;
    while (!(DL_I2C_getControllerStatus(SENSOR_I2C_INST) &
             DL_I2C_CONTROLLER_STATUS_IDLE)) {
        if ((uint32_t)(g_debug_ms - start) >= BUS_TIMEOUT_MS) {
            return sensor_abort();
        }
    }
    return true;
}

static bool sensor_wait_transfer(void)
{
    uint32_t start = g_debug_ms;
    // I2C_ERR_13: wait at least three I2C functional-clock cycles after START.
    delay_cycles(CPUCLK_FREQ / 1000000U);
    while (DL_I2C_getControllerStatus(SENSOR_I2C_INST) &
           DL_I2C_CONTROLLER_STATUS_BUSY) {
        if ((uint32_t)(g_debug_ms - start) >= BUS_TIMEOUT_MS) {
            return sensor_abort();
        }
    }
    if (DL_I2C_getControllerStatus(SENSOR_I2C_INST) &
        DL_I2C_CONTROLLER_STATUS_ERROR) {
        return sensor_abort();
    }
    return true;
}

bool sensor_write_reg(uint8_t address, uint8_t reg, uint8_t value)
{
    uint8_t packet[2] = {reg, value};
    if (!sensor_wait_idle()) {
        return false;
    }
    DL_I2C_flushControllerTXFIFO(SENSOR_I2C_INST);
    DL_I2C_fillControllerTXFIFO(SENSOR_I2C_INST, packet, sizeof(packet));
    DL_I2C_startControllerTransfer(SENSOR_I2C_INST, address,
        DL_I2C_CONTROLLER_DIRECTION_TX, sizeof(packet));
    return sensor_wait_transfer() && sensor_wait_idle();
}

bool sensor_read_regs(uint8_t address, uint8_t reg, uint8_t *data,
    uint8_t length, bool repeated_start)
{
    if (!sensor_wait_idle()) {
        return false;
    }
    DL_I2C_flushControllerTXFIFO(SENSOR_I2C_INST);
    DL_I2C_flushControllerRXFIFO(SENSOR_I2C_INST);
    DL_I2C_fillControllerTXFIFO(SENSOR_I2C_INST, &reg, 1);
    DL_I2C_startControllerTransferAdvanced(SENSOR_I2C_INST, address,
        DL_I2C_CONTROLLER_DIRECTION_TX, 1, DL_I2C_CONTROLLER_START_ENABLE,
        repeated_start ? DL_I2C_CONTROLLER_STOP_DISABLE :
                         DL_I2C_CONTROLLER_STOP_ENABLE,
        DL_I2C_CONTROLLER_ACK_DISABLE);
    if (!sensor_wait_transfer()) {
        return false;
    }
    // The line-module example uses STOP between the register and data phases.
    if (!repeated_start && !sensor_wait_idle()) {
        return false;
    }
    DL_I2C_startControllerTransfer(SENSOR_I2C_INST, address,
        DL_I2C_CONTROLLER_DIRECTION_RX, length);
    if (!sensor_wait_transfer() || !sensor_wait_idle()) {
        return false;
    }
    for (uint8_t i = 0; i < length; ++i) {
        if (DL_I2C_isControllerRXFIFOEmpty(SENSOR_I2C_INST)) {
            return sensor_abort();
        }
        data[i] = DL_I2C_receiveControllerData(SENSOR_I2C_INST);
    }
    return true;
}

static void oled_bus_delay(void)
{
    delay_cycles(CPUCLK_FREQ / 200000U);
}

static void oled_low(uint32_t pin)
{
    // Output latch is always zero. Enabling output pulls the line low.
    DL_GPIO_enableOutput(GPIOB, pin);
}

static void oled_release(uint32_t pin)
{
    // Releasing the output implements open drain; never drive a logic high.
    DL_GPIO_disableOutput(GPIOB, pin);
}

static bool oled_clock_high(void)
{
    uint32_t start = g_debug_ms;
    oled_release(OLED_SCL);
    while (!DL_GPIO_readPins(GPIOB, OLED_SCL)) {
        if ((uint32_t)(g_debug_ms - start) >= BUS_TIMEOUT_MS) {
            return false;
        }
    }
    oled_bus_delay();
    return true;
}

void oled_bus_init(void)
{
    DL_GPIO_enablePower(GPIOB);
    delay_cycles(16);
    DL_GPIO_disableOutput(GPIOB, OLED_SDA | OLED_SCL);
    DL_GPIO_clearPins(GPIOB, OLED_SDA | OLED_SCL);
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM16,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(IOMUX_PINCM15,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
}

static void oled_stop(void)
{
    oled_low(OLED_SCL | OLED_SDA);
    oled_bus_delay();
    (void)oled_clock_high();
    oled_release(OLED_SDA);
    oled_bus_delay();
}

static bool oled_send_byte(uint8_t value)
{
    for (uint8_t bit = 0; bit < 8; ++bit) {
        if (value & 0x80U) {
            oled_release(OLED_SDA);
        } else {
            oled_low(OLED_SDA);
        }
        oled_bus_delay();
        if (!oled_clock_high()) {
            return false;
        }
        oled_low(OLED_SCL);
        value <<= 1;
    }
    oled_release(OLED_SDA);
    oled_bus_delay();
    if (!oled_clock_high()) {
        return false;
    }
    bool ack = !DL_GPIO_readPins(GPIOB, OLED_SDA);
    oled_low(OLED_SCL);
    return ack;
}

bool oled_bus_write(uint8_t address, uint8_t control,
    const uint8_t *data, uint16_t length)
{
    oled_release(OLED_SDA);
    if (!oled_clock_high() || !DL_GPIO_readPins(GPIOB, OLED_SDA)) {
        oled_release(OLED_SDA | OLED_SCL);
        return false;
    }
    oled_low(OLED_SDA);
    oled_bus_delay();
    oled_low(OLED_SCL);
    bool ok = oled_send_byte((uint8_t)(address << 1));
    if (ok) {
        ok = oled_send_byte(control);
    }
    for (uint16_t i = 0; ok && i < length; ++i) {
        ok = oled_send_byte(data[i]);
    }
    oled_stop();
    return ok;
}
