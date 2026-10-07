#ifndef TRACK_MOTOR_H
#define TRACK_MOTOR_H

#include <stdint.h>

void track_motor_init(void);
void track_motor_stop(void);
void track_motor_set(int16_t left, int16_t right);
void track_motor_watchdog_tick(uint32_t now_ms);
extern volatile uint8_t g_motor_timeout;

#endif
