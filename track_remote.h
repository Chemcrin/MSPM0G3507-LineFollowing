#ifndef TRACK_REMOTE_H
#define TRACK_REMOTE_H

#include "track_control.h"

#define REMOTE_FRAME 6U
#define REMOTE_TIMING 11U
#define REMOTE_TIMEOUT_MS 600U

typedef struct {
    uint16_t session;
    uint8_t task, local_laps, used, frame[REMOTE_FRAME];
    uint32_t last_ms;
    bool running;
} TrackRemote;

bool remote_receive(TrackRemote *r, TrackControl *car, const TrackInput *in,
                    uint8_t byte, uint8_t reply[REMOTE_FRAME]);
bool remote_timing(const TrackControl *car, const uint8_t reply[REMOTE_FRAME],
                   uint8_t data[REMOTE_TIMING]);
void remote_tick(TrackRemote *r, TrackControl *car, uint32_t now);
void remote_stop(TrackRemote *r, TrackControl *car, uint32_t now);

#endif
