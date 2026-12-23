#ifndef TRACK_UART_H
#define TRACK_UART_H

#include "track_remote.h"

void track_uart_init(void);
void track_uart_poll(TrackRemote *remote, TrackControl *car, const TrackInput *sample);
void track_uart_log_idle(const TrackControl *car, uint32_t now);

#endif
