#include "ti_msp_dl_config.h"
#include "track_config.h"
#include "track_motor.h"

#define PWM_PERIOD (CPUCLK_FREQ / 20000U)
static volatile bool motor_initialized;
static volatile bool motor_running;
static volatile uint32_t last_command_ms;
volatile uint8_t g_motor_timeout;
extern volatile uint32_t g_debug_ms;

void track_motor_stop(void)
{
    if (motor_initialized) {
        DL_TimerG_setCCPOutputDisabled(TIMG0,
            DL_TIMER_CCP_DIS_OUT_LOW, DL_TIMER_CCP_DIS_OUT_LOW);
        motor_running = false;
    }
}

void track_motor_watchdog_tick(uint32_t now_ms)
{
    if (motor_running && (uint32_t)(now_ms - last_command_ms) > 60U) {
        track_motor_stop();
        g_motor_timeout = 1;
    }
}

void track_motor_init(void)
{
    DL_GPIO_clearPins(GPIOA, DL_GPIO_PIN_16);
    DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_17);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM38);
    DL_GPIO_initDigitalOutput(IOMUX_PINCM43);
    DL_GPIO_enableOutput(GPIOA, DL_GPIO_PIN_16);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_17);
    DL_TimerG_reset(TIMG0);
    DL_TimerG_enablePower(TIMG0);
    delay_cycles(16);
    DL_TimerG_ClockConfig clock = {
        DL_TIMER_CLOCK_BUSCLK, DL_TIMER_CLOCK_DIVIDE_1, 0
    };
    DL_TimerG_PWMConfig pwm = {
        PWM_PERIOD, DL_TIMER_PWM_MODE_EDGE_ALIGN_UP, false, DL_TIMER_STOP
    };
    DL_TimerG_setClockConfig(TIMG0, &clock);
    DL_TimerG_initPWMMode(TIMG0, &pwm);
    DL_TimerG_setCCPDirection(TIMG0, DL_TIMER_CC0_OUTPUT | DL_TIMER_CC1_OUTPUT);
    DL_TimerG_setCCPOutputDisabled(TIMG0,
        DL_TIMER_CCP_DIS_OUT_LOW, DL_TIMER_CCP_DIS_OUT_LOW);
    DL_TimerG_setCaptureCompareValue(TIMG0, 0, DL_TIMER_CC_0_INDEX);
    DL_TimerG_setCaptureCompareValue(TIMG0, 0, DL_TIMER_CC_1_INDEX);
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM34, IOMUX_PINCM34_PF_TIMG0_CCP0);
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM35, IOMUX_PINCM35_PF_TIMG0_CCP1);
    DL_TimerG_enableClock(TIMG0);
    DL_TimerG_startCounter(TIMG0);
    last_command_ms = g_debug_ms;
    motor_initialized = true;
}

void track_motor_set(int16_t left, int16_t right)
{
    static int8_t last_left_sign, last_right_sign;
    int8_t ls = left > 0 ? 1 : left < 0 ? -1 : 0;
    int8_t rs = right > 0 ? 1 : right < 0 ? -1 : 0;
    // Ensure a zero-output interval before changing either direction.
    if ((ls && last_left_sign && ls != last_left_sign) ||
        (rs && last_right_sign && rs != last_right_sign)) {
        track_motor_stop();
        last_left_sign = last_right_sign = 0;
        last_command_ms = g_debug_ms;
        return;
    }
    last_left_sign = ls;
    last_right_sign = rs;
    uint16_t l = (uint16_t)(left < 0 ? -left : left);
    uint16_t r = (uint16_t)(right < 0 ? -right : right);
    l = ((uint32_t)l * TRACK_LEFT_SCALE + 500U) / 1000U;
    r = ((uint32_t)r * TRACK_RIGHT_SCALE + 500U) / 1000U;
    if (l > TRACK_MAX_PWM) { l = TRACK_MAX_PWM; }
    if (r > TRACK_MAX_PWM) { r = TRACK_MAX_PWM; }
    bool ld = left >= 0 ? TRACK_LEFT_FORWARD_LEVEL : !TRACK_LEFT_FORWARD_LEVEL;
    bool rd = right >= 0 ? TRACK_RIGHT_FORWARD_LEVEL : !TRACK_RIGHT_FORWARD_LEVEL;
    if (ld) { DL_GPIO_setPins(GPIOA, DL_GPIO_PIN_16); }
    else { DL_GPIO_clearPins(GPIOA, DL_GPIO_PIN_16); }
    if (rd) { DL_GPIO_setPins(GPIOB, DL_GPIO_PIN_17); }
    else { DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_17); }
    DL_TimerG_setCaptureCompareValue(TIMG0,
        (uint32_t)r * PWM_PERIOD / 1000U, DL_TIMER_CC_0_INDEX);
    DL_TimerG_setCaptureCompareValue(TIMG0,
        (uint32_t)l * PWM_PERIOD / 1000U, DL_TIMER_CC_1_INDEX);
    uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    last_command_ms = g_debug_ms;
    // A latched watchdog failure cannot accidentally restart the motors.
    if (g_motor_timeout) { l = r = 0; }
    motor_running = l || r;
    DL_TimerG_setCCPOutputDisabled(TIMG0,
        r ? DL_TIMER_CCP_DIS_OUT_SET_BY_OCTL : DL_TIMER_CCP_DIS_OUT_LOW,
        l ? DL_TIMER_CCP_DIS_OUT_SET_BY_OCTL : DL_TIMER_CCP_DIS_OUT_LOW);
    __set_PRIMASK(irq_mask);
}
