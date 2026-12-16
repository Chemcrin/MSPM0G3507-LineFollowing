#ifndef TRACK_CONTROL_H
#define TRACK_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    TRACK_WAIT, TRACK_CALIBRATE, TRACK_READY, TRACK_FOLLOW,
    TRACK_MARK_WAIT, TRACK_TEST,
    TRACK_DONE, TRACK_FAULT
} TrackState;

typedef enum {
    TRACK_ERROR_NONE, TRACK_ERROR_IMU, TRACK_ERROR_LINE,
    TRACK_ERROR_LOST, TRACK_ERROR_TIMING,
    TRACK_ERROR_LIMIT, TRACK_ERROR_MOVING, TRACK_ERROR_LINK, TRACK_ERROR_MARK
} TrackError;

typedef struct {
    uint32_t now_ms;
    float gyro_dps;    // Orientation already applied; CCW is positive.
    uint8_t black;     // bit7 leftmost, bit0 rightmost; 1 = black.
    bool imu_ok;
    bool line_ok;
} TrackInput;

typedef struct {
    TrackState state;
    TrackError error;
    uint8_t target_laps, completed_laps, test_step;
    uint32_t previous_ms, state_ms, run_ms, calibration_ms;
    uint32_t last_lap_ms, finish_ms;
    uint16_t cal_count, lost_ms, clear_ms;
    uint8_t mark_frames;
    bool mark_armed;
    // Optional calibration telemetry. Never controls lap counting or motors.
    uint32_t entry_ms, exit_ms;
    uint16_t enter_hold_ms, exit_hold_ms;
    uint8_t bends, exit_index;
    int8_t candidate;
    bool in_bend;
    float cal_sum, cal_square_sum, bias, yaw, rate, heading;
    float line_error, previous_error, rate_integral;
    float rate_previous, rate_derivative;
    float left_pwm, right_pwm;
    bool calibrated;
    bool rate_derivative_ready;
} TrackControl;

void track_init(TrackControl *c, uint32_t now_ms);
void track_update(TrackControl *c, const TrackInput *in);
void track_start_stop(TrackControl *c, const TrackInput *in);
void track_next_laps(TrackControl *c);
void track_motor_test(TrackControl *c, uint32_t now_ms);
void track_fail(TrackControl *c, TrackError error);
bool track_active(const TrackControl *c);
const char *track_state_name(TrackState state);
const char *track_error_name(TrackError error);

#endif
