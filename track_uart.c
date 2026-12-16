#include "ti_msp_dl_config.h"
#include "track_uart.h"
#include "track_motor.h"

// RX runs even during I2C transactions. Only the main loop changes car state.
#define MASK 63U
static volatile uint8_t rx[MASK + 1U], head, tail;
static uint8_t tx[MASK + 1U], out, end;

void CAR_UART_INST_IRQHandler(void)
{
    uint8_t byte;
    (void)DL_UART_Main_getPendingInterrupt(CAR_UART_INST);
    while (DL_UART_Main_receiveDataCheck(CAR_UART_INST, &byte)) {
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

void track_uart_poll(TrackRemote *remote, TrackControl *car, const TrackInput *sample)
{
    remote_tick(remote, car, sample->now_ms);
    uint8_t reply[REMOTE_FRAME];
    uint8_t until = head;
    while (tail != until) {
        uint8_t byte = rx[tail];
        tail = (tail + 1U) & MASK;
        if (!remote_receive(remote, car, sample, byte, reply)) { continue; }
        if (reply[3] == 'S' || reply[3] == 'A') { track_motor_stop(); }
        if (((out - end - 1U) & MASK) >= REMOTE_FRAME) {
            for (unsigned i = 0; i < REMOTE_FRAME; ++i) {
                tx[end] = reply[i];
                end = (end + 1U) & MASK;
            }
        }
    }
    if (!track_active(car)) { track_motor_stop(); }
    while (out != end && DL_UART_Main_transmitDataCheck(CAR_UART_INST, tx[out])) {
        out = (out + 1U) & MASK;
    }
}
