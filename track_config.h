#ifndef TRACK_CONFIG_H
#define TRACK_CONFIG_H

// Hardware orientation: verify with the wheels lifted before line following.
#define TRACK_RIGHT_FORWARD_LEVEL 0
#define TRACK_LEFT_FORWARD_LEVEL 0
#define TRACK_SENSOR_REVERSED 0 // 0: X1 is the leftmost probe.
#define TRACK_YAW_AXIS 2        // ICM42688 Z axis is vertical.
#define TRACK_YAW_SIGN -1       // Raw gyro is negative on this car's CCW turn.

// 12 V brushed motors on DRV8701E. Duty in permille, no encoder feedback.
// The 21.3:1 gearbox does not determine loaded wheel RPM. Tune on the car.
#define TRACK_MOTOR_MODEL 370
#if TRACK_MOTOR_MODEL == 370
#define TRACK_BASE_PWM 220.0f
#define TRACK_MAX_PWM 400U
#define TRACK_APPROACH_PWM 165.0f
#define TRACK_TURN_MAX_PWM 270.0f
#define TRACK_RIGHT_SEARCH_PWM 165.0f
#define TRACK_TEST_PWM 150.0f
#define TRACK_PWM_SLEW_PER_S 1800.0f
#define TRACK_LEFT_SCALE 1000U
#define TRACK_RIGHT_SCALE 1000U
#elif TRACK_MOTOR_MODEL == 310
#define TRACK_BASE_PWM 260.0f
#define TRACK_MAX_PWM 450U
#define TRACK_APPROACH_PWM 180.0f
#define TRACK_TURN_MAX_PWM 300.0f
#define TRACK_RIGHT_SEARCH_PWM 180.0f // Right pivot after a left turn misses the line.
#define TRACK_TEST_PWM 180.0f
#define TRACK_PWM_SLEW_PER_S 3000.0f
#define TRACK_LEFT_SCALE 1000U
#define TRACK_RIGHT_SCALE 1000U
#else
#error Unsupported TRACK_MOTOR_MODEL
#endif
#if TRACK_MAX_PWM > 1000U || TRACK_LEFT_SCALE > 1500U || TRACK_RIGHT_SCALE > 1500U
#error Invalid motor duty or trim
#endif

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
