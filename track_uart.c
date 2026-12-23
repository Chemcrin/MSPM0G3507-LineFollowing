#include "ti_msp_dl_config.h"
#include "track_uart.h"
#include "track_motor.h"
#include "sensor_debug.h"
#include <stdio.h>

// RX runs even during I2C transactions. Only the main loop changes car state.
#define MASK 63U
static volatile uint8_t rx[MASK + 1U], head, tail;
static uint8_t tx[MASK + 1U], out, end;
static volatile uint32_t rx_bytes;
static uint32_t valid_frames, tx_bytes;

void CAR_UART_INST_IRQHandler(void)
{
    uint8_t byte;
    (void)DL_UART_Main_getPendingInterrupt(CAR_UART_INST);
    while (DL_UART_Main_receiveDataCheck(CAR_UART_INST, &byte)) {
        ++rx_bytes;
        uint8_t next = (head + 1U) & MASK;
        if (next != tail) {
            rx[head] = byte;
            head = next;
        }
    }
}

void track_uart_init(void)
{
    NVIC_EnableIRQ(CAR_UART_INST_INT_IRQN);
}

static void queue_bytes(const uint8_t *data, unsigned size)
{
    for (unsigned i = 0; i < size; ++i) {
        tx[end] = data[i];
        end = (end + 1U) & MASK;
    }
}

void track_uart_poll(TrackRemote *remote, TrackControl *car, const TrackInput *sample)
{
    remote_tick(remote, car, sample->now_ms);
    uint8_t reply[REMOTE_FRAME];
    uint8_t until = head;
    while (tail != until) {
        uint8_t byte = rx[tail];
        tail = (tail + 1U) & MASK;
        if (!remote_receive(remote, car, sample, byte, reply)) { continue; }
        ++valid_frames;
        if (reply[3] == 'S' || reply[3] == 'A') { track_motor_stop(); }
        unsigned available = (out - end - 1U) & MASK;
        uint8_t timing[REMOTE_TIMING];
        if (available >= REMOTE_TIMING + REMOTE_FRAME &&
            remote_timing(car, reply, timing)) {
            queue_bytes(timing, REMOTE_TIMING);
        }
        if (available >= REMOTE_FRAME) { queue_bytes(reply, REMOTE_FRAME); }
    }
    if (!track_active(car)) { track_motor_stop(); }
    while (out != end && DL_UART_Main_transmitDataCheck(CAR_UART_INST, tx[out])) {
        out = (out + 1U) & MASK;
        ++tx_bytes;
    }
}

// Export the MCU side of the link even if the OLED or sensors are unplugged.
// Never wait for the USB serial port, and leave the control loop alone in motion.
void track_uart_log_idle(const TrackControl *car, uint32_t now)
{
    static char line[160];
    static unsigned pos, len;
    static uint32_t last_ms;
    if (track_active(car)) {
        pos = len = 0;
        return;
    }
    if (pos == len && (uint32_t)(now - last_ms) >= 1000U) {
        last_ms = now;
        int n = snprintf(line, sizeof(line),
            "\r\nCAR %lu %s/%s OLED=%02X IMU=%u IR=%u RAW=%02X RX=%lu OK=%lu TX=%lu\r\n",
            (unsigned long)now, track_state_name(car->state), track_error_name(car->error),
            g_sensor_debug.oled_ok ? (unsigned)g_sensor_debug.oled_address : 0U,
            (unsigned)g_sensor_debug.imu_ok, (unsigned)g_sensor_debug.line_ok,
            (unsigned)g_sensor_debug.line_raw, (unsigned long)rx_bytes,
            (unsigned long)valid_frames, (unsigned long)tx_bytes);
        len = n > 0 && (unsigned)n < sizeof(line) ? (unsigned)n : 0U;
        pos = 0;
    }
    while (pos < len && DL_UART_Main_transmitDataCheck(LOG_UART_INST, (uint8_t)line[pos])) {
        ++pos;
    }
}
