#include "track_remote.h"
#include <string.h>

// A5, session LE16, opcode, argument, CRC-8/ATM over bytes 0..4.
static uint8_t crc8(const uint8_t *p, unsigned length)
{
    uint8_t crc = 0;
    for (unsigned i = 0; i < length; ++i) {
        crc ^= p[i];
        for (unsigned j = 0; j < 8; ++j) {
            crc = (crc << 1) ^ ((crc & 0x80U) ? 7U : 0U);
        }
    }
    return crc;
}

// Optional timing packet precedes the standard R/D reply. Re-send the latest
// exit on every heartbeat so a dropped report cannot shift a calibration mark.
bool remote_timing(const TrackControl *car, const uint8_t reply[REMOTE_FRAME],
                   uint8_t data[REMOTE_TIMING])
{
    if (reply[3] != 'D' && (reply[3] != 'R' || !car->exit_index)) { return false; }
    data[0] = 0x5A;
    data[1] = reply[1];
    data[2] = reply[2];
    data[3] = car->exit_index;
    for (unsigned i = 0; i < 3; ++i) {
        data[4+i] = (uint8_t)(car->exit_ms >> (8*i));
        data[7+i] = (uint8_t)(car->finish_ms >> (8*i));
    }
    data[10] = crc8(data, 10);
    return true;
}

void remote_stop(TrackRemote *r, TrackControl *car, uint32_t now)
{
    if (track_active(car)) {
        TrackInput stop = {.now_ms = now};
        track_start_stop(car, &stop);
    }
    if (r->running) { car->target_laps = r->local_laps; }
    r->running = false;
    r->task = 0;
}

void remote_tick(TrackRemote *r, TrackControl *car, uint32_t now)
{
    if (r->task && (uint32_t)(now - r->last_ms) >= REMOTE_TIMEOUT_MS) {
        if (r->running && track_active(car)) {
            track_fail(car, TRACK_ERROR_LINK);
        }
        remote_stop(r, car, now);
    }
}

static uint8_t command(TrackRemote *r, TrackControl *car, const TrackInput *in,
                       uint16_t id, uint8_t op, uint8_t arg, uint8_t *value)
{
    remote_tick(r, car, in->now_ms);
    if (op == 'S') {
        remote_stop(r, car, in->now_ms);
        return 'S';
    }
    if (op == 'P' && arg >= 1 && arg <= 5 && id && id != r->session) {
        // A new selection stops even a local run. Never start from PREPARE.
        remote_stop(r, car, in->now_ms);
        r->session = id;
        r->task = arg;
    } else if (!r->task || r->session != id ||
               (op != 'H' && op != 'G' && !(op == 'P' && arg == r->task))) {
        return 'X';
    }
    r->last_ms = in->now_ms;
    if (car->state == TRACK_FAULT) {
        *value = car->error;
        return 'F';
    }
    if (op == 'G' && !r->running) {
        if ((r->task != 1 && r->task != 4 && r->task != 5) || arg > 5 ||
            (car->state != TRACK_READY && car->state != TRACK_DONE) ||
            !car->calibrated) {
            r->task = 0; // A refused GO requires a new selection.
            return 'B';
        }
        uint8_t previous = car->target_laps;
        car->target_laps = r->task == 1 ? (arg ? arg : previous) :
                           r->task == 4 ? 1 : 2;
        track_start_stop(car, in);
        if (car->state != TRACK_MARK_WAIT) {
            car->target_laps = previous;
            r->task = 0;
            return 'B';
        }
        r->local_laps = previous;
        r->running = true;
    }
    *value = car->target_laps;
    if (!r->running) { return 'A'; }
    if (car->state == TRACK_MARK_WAIT) { return 'W'; }
    if (car->state == TRACK_DONE) { return 'D'; }
    if (!track_active(car)) { return 'X'; }
    *value = (car->target_laps << 5) | car->completed_laps;
    return 'R';
}

bool remote_receive(TrackRemote *r, TrackControl *car, const TrackInput *in,
                    uint8_t byte, uint8_t reply[REMOTE_FRAME])
{
    if (!r->used && byte != 0xA5) { return false; }
    r->frame[r->used++] = byte;
    if (r->used < REMOTE_FRAME) { return false; }
    if (crc8(r->frame, 5) != r->frame[5]) {
        // Keep any embedded prefix so a dropped byte costs at most one frame.
        do {
            --r->used;
            memmove(r->frame, r->frame + 1, r->used);
        } while (r->used && r->frame[0] != 0xA5);
        return false;
    }
    r->used = 0;
    memcpy(reply, r->frame, 3);
    uint16_t id = reply[1] | ((uint16_t)reply[2] << 8);
    reply[4] = 0;
    reply[3] = command(r, car, in, id, r->frame[3], r->frame[4], &reply[4]);
    reply[5] = crc8(reply, 5);
    return true;
}
