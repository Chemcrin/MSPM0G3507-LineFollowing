#ifndef TRACK_CONTROL_H
#define TRACK_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    TRACK_WAIT, TRACK_CALIBRATE, TRACK_READY, TRACK_FOLLOW,
    TRACK_APPROACH, TRACK_TURN, TRACK_SEARCH_RIGHT, TRACK_RETURN, TRACK_TEST,
    TRACK_DONE, TRACK_FAULT
} TrackState;

typedef enum {
    TRACK_ERROR_NONE, TRACK_ERROR_IMU, TRACK_ERROR_LINE,
    TRACK_ERROR_LOST, TRACK_ERROR_TIMING,
    TRACK_ERROR_LIMIT, TRACK_ERROR_MOVING, TRACK_ERROR_LINK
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
    uint8_t target_laps, corners, test_step;
    uint32_t previous_ms, state_ms, run_ms, last_corner_ms;
    uint32_t first_half_ms, final_half_ms, calibration_ms;
    uint16_t cal_count, corner_hold_ms, center_hold_ms, lost_ms;
    float cal_sum, cal_square_sum, bias, yaw, rate, heading, turn_target;
    float line_error, previous_error, rate_integral;
    float rate_previous, rate_derivative;
    float left_pwm, right_pwm;
    bool corner_armed, calibrated;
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
