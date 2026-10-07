#ifndef TRACK_CONFIG_H
#define TRACK_CONFIG_H

// Hardware orientation: verify with the wheels lifted before line following.
#define TRACK_RIGHT_FORWARD_LEVEL 0
#define TRACK_LEFT_FORWARD_LEVEL 0
#define TRACK_SENSOR_REVERSED 0 // 0: X1 is the leftmost probe.
#define TRACK_YAW_AXIS 2        // ICM42688 Z axis is vertical.
#define TRACK_YAW_SIGN -1       // Raw gyro is negative on this car's CCW turn.

// Motor commands are PWM permille, not measured wheel speed.
#define TRACK_BASE_PWM 260.0f
#define TRACK_MAX_PWM 450.0f
#define TRACK_APPROACH_PWM 180.0f
#define TRACK_TURN_MAX_PWM 300.0f
#define TRACK_RIGHT_SEARCH_PWM 180.0f // Right pivot after a left turn misses the line.
#define TRACK_TEST_PWM 180.0f
#define TRACK_PWM_SLEW_PER_S 3000.0f
#define TRACK_LINE_KP 11.0f // Line position -> deg/s.
#define TRACK_LINE_KD 0.35f

#define TRACK_RATE_KP 1.5f // deg/s error -> PWM permille.
#define TRACK_RATE_KI 0.8f
#define TRACK_RATE_KD 0.05f // Measured-rate derivative -> PWM permille.

#define TRACK_TURN_ANGLE_KP 2.80f
#define TRACK_MAX_RATE_DPS 140.0f

// Start at AB midpoint, travel counterclockwise. These need track calibration.
#define TRACK_CORNER_ADVANCE_MS 220U // Probe-to-axle travel before pivoting.
#define TRACK_CORNER_LOCKOUT_MS 500U
#define TRACK_LOST_LINE_MS 2000U
#define TRACK_FINAL_HALF_MS 0U // 0: learn first half-edge time; >0: fixed time.
#define TRACK_WARMUP_MS 20000U
#define TRACK_CALIBRATION_SAMPLES 150U // 1.5 s stationary at 100 Hz.
#define TRACK_RUN_LIMIT_PER_LAP_MS 30000U
#define TRACK_CONTROL_PERIOD_MS 10U

#endif
