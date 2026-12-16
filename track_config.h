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
#define TRACK_TEST_PWM 150.0f
#define TRACK_PWM_SLEW_PER_S 1800.0f
#define TRACK_LEFT_SCALE 1000U
#define TRACK_RIGHT_SCALE 1000U
#elif TRACK_MOTOR_MODEL == 310
#define TRACK_BASE_PWM 260.0f
#define TRACK_MAX_PWM 450U
#define TRACK_APPROACH_PWM 180.0f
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

#define TRACK_MAX_RATE_DPS 140.0f

// Stadium course: two straights joined by two semicircles. Both directions.
#define TRACK_BENDS_PER_LAP 2U
#define TRACK_BEND_ENTER_DPS 14.0f
#define TRACK_BEND_EXIT_DPS 10.0f
#define TRACK_BEND_ENTER_MS 120U
#define TRACK_BEND_EXIT_MS 180U
#define TRACK_BEND_MIN_DEG 155.0f
#define TRACK_BEND_MAX_DEG 205.0f
#define TRACK_BEND_MIN_MS 900U
#define TRACK_BEND_LINE_KP 28.0f // Additional steering authority near outer probes.
#define TRACK_LOST_LINE_MS 2000U

// 5 cm black start/finish stripe. Any four probes may detect it.
#define TRACK_MARK_MIN_PROBES 4U
#define TRACK_MARK_CONFIRM_FRAMES 2U
#define TRACK_MARK_CLEAR_MS 150U
#define TRACK_MARK_WAIT_MS 5000U
#if TRACK_MARK_MIN_PROBES < 2 || TRACK_MARK_MIN_PROBES > 8 || TRACK_MARK_CONFIRM_FRAMES < 1 || TRACK_MARK_CONFIRM_FRAMES > 255
#error Invalid start stripe settings
#endif

#define TRACK_WARMUP_MS 20000U
#define TRACK_CALIBRATION_SAMPLES 150U // 1.5 s stationary at 100 Hz.
#define TRACK_RUN_LIMIT_PER_LAP_MS 30000U
#define TRACK_CONTROL_PERIOD_MS 10U

#endif
