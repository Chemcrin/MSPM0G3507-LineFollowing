// Inspired by the original project's weighted line error, yaw-rate feedback,
// yaw-angle corner control and PWM slew limiting. New digital-sensor controller.
#include "track_control.h"
#include "track_config.h"
#include <math.h>
#include <string.h>

static float clip(float v, float lo, float hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

bool track_active(const TrackControl *c)
{
    return c->state == TRACK_FOLLOW || c->state == TRACK_APPROACH ||
           c->state == TRACK_TURN || c->state == TRACK_RETURN ||
           c->state == TRACK_SEARCH_RIGHT || c->state == TRACK_TEST;
}

static void stop(TrackControl *c, TrackState state)
{
    c->state = state;
    c->left_pwm = c->right_pwm = c->rate_integral = 0;
    c->rate_previous = c->rate_derivative = 0;
    c->rate_derivative_ready = false;
}

void track_fail(TrackControl *c, TrackError error)
{
    stop(c, TRACK_FAULT);
    c->error = error;
}

void track_init(TrackControl *c, uint32_t now_ms)
{
    memset(c, 0, sizeof(*c));
    c->state = TRACK_WAIT;
    c->target_laps = 1;
    c->previous_ms = c->state_ms = now_ms;
}

static void calibrate_begin(TrackControl *c, uint32_t now_ms)
{
    stop(c, TRACK_CALIBRATE);
    c->error = TRACK_ERROR_NONE;
    c->calibrated = false;
    c->cal_count = 0;
    c->cal_sum = c->cal_square_sum = 0;
    c->calibration_ms = now_ms;
}

void track_start_stop(TrackControl *c, const TrackInput *in)
{
    if (track_active(c)) {
        stop(c, TRACK_READY);
        return;
    }
    if (c->state == TRACK_WAIT || c->state == TRACK_CALIBRATE) {
        return;
    }
    if (c->state == TRACK_FAULT || !c->calibrated) {
        calibrate_begin(c, in->now_ms);
        return; // A second press is needed after calibration finishes.
    }
    if (!in->imu_ok || !in->line_ok || !in->black ||
        fabsf(in->gyro_dps - c->bias) > 10.0f) {
        return;
    }
    c->corners = 0;
    c->first_half_ms = c->final_half_ms = 0;
    c->yaw = c->heading = c->rate = 0;
    c->line_error = c->previous_error = c->rate_integral = 0;
    c->rate_previous = c->rate_derivative = 0;
    c->rate_derivative_ready = false;
    c->corner_hold_ms = c->center_hold_ms = c->lost_ms = 0;
    c->corner_armed = false;
    c->error = TRACK_ERROR_NONE;
    c->previous_ms = c->state_ms = c->run_ms = c->last_corner_ms = in->now_ms;
    c->state = TRACK_FOLLOW;
}

void track_next_laps(TrackControl *c)
{
    if (!track_active(c)) {
        c->target_laps = (uint8_t)(c->target_laps % 5U + 1U);
    }
}

void track_motor_test(TrackControl *c, uint32_t now_ms)
{
    if (track_active(c) || c->state == TRACK_WAIT ||
        c->state == TRACK_CALIBRATE) {
        return;
    }
    stop(c, TRACK_TEST);
    c->error = TRACK_ERROR_NONE;
    c->test_step = 0;
    c->previous_ms = c->state_ms = now_ms;
}

static uint8_t count_black(uint8_t bits)
{
    uint8_t n = 0;
    for (; bits; bits >>= 1) {
        n += bits & 1U;
    }
    return n;
}

static float position(uint8_t bits)
{
    float sum = 0;
    uint8_t n = 0;
    for (uint8_t i = 0; i < 8; ++i) {
        if (bits & (0x80U >> i)) {
            sum += 3.5f - i;
            ++n;
        }
    }
    return n ? sum / n : 0;
}

static void drive(TrackControl *c, float base, float desired_rate,
                  float limit, float dt)
{
    float e = desired_rate - c->rate;
    // D on measured rate avoids a derivative kick when the outer loop switches
    // targets. Filter the derivative with a 20 ms time constant to limit noise.
    if (c->rate_derivative_ready) {
        float derivative = (c->rate - c->rate_previous) / dt;
        float alpha = dt / (0.02f + dt);
        c->rate_derivative += alpha * (derivative - c->rate_derivative);
    } else {
        c->rate_derivative = 0;
        c->rate_derivative_ready = true;
    }
    c->rate_previous = c->rate;
    float damping = -TRACK_RATE_KD * c->rate_derivative;
    float proposed = clip(c->rate_integral + e * TRACK_RATE_KI * dt, -80, 80);
    float correction = e * TRACK_RATE_KP + proposed + damping;
    // Anti-windup while either motor would saturate.
    if (fabsf(base - correction) <= limit && fabsf(base + correction) <= limit) {
        c->rate_integral = proposed;
    }
    correction = e * TRACK_RATE_KP + c->rate_integral + damping;
    float left = clip(base - correction, -limit, limit);
    float right = clip(base + correction, -limit, limit);
    float step = TRACK_PWM_SLEW_PER_S * dt;
    c->left_pwm += clip(left - c->left_pwm, -step, step);
    c->right_pwm += clip(right - c->right_pwm, -step, step);
}

static void test_update(TrackControl *c, uint32_t now)
{
    uint32_t duration = (c->test_step & 1U) ? 300U : 1000U;
    if ((uint32_t)(now - c->state_ms) >= duration) {
        c->state_ms = now;
        ++c->test_step;
    }
    c->left_pwm = c->right_pwm = 0;
    switch (c->test_step) {
        case 0: c->right_pwm = TRACK_TEST_PWM; break;
        case 2: c->left_pwm = TRACK_TEST_PWM; break;
        case 4: c->right_pwm = -TRACK_TEST_PWM; break;
        case 6: c->left_pwm = -TRACK_TEST_PWM; break;
        case 8: stop(c, TRACK_READY); break;
        default: break;
    }
}

void track_update(TrackControl *c, const TrackInput *in)
{
    uint32_t elapsed = in->now_ms - c->previous_ms;
    c->previous_ms = in->now_ms;
    if (track_active(c) && (elapsed == 0 || elapsed > 35U)) {
        track_fail(c, TRACK_ERROR_TIMING);
        return;
    }
    if (c->state == TRACK_TEST) {
        test_update(c, in->now_ms);
        return;
    }
    if (c->state == TRACK_WAIT) {
        if ((uint32_t)(in->now_ms - c->state_ms) >= TRACK_WARMUP_MS) {
            calibrate_begin(c, in->now_ms);
        }
        return;
    }
    if (c->state == TRACK_CALIBRATE) {
        if (!in->imu_ok) {
            track_fail(c, TRACK_ERROR_IMU);
            return;
        }
        c->cal_sum += in->gyro_dps;
        c->cal_square_sum += in->gyro_dps * in->gyro_dps;
        ++c->cal_count;
        if (c->cal_count >= TRACK_CALIBRATION_SAMPLES) {
            float mean = c->cal_sum / c->cal_count;
            float variance = c->cal_square_sum / c->cal_count - mean * mean;
            if (variance < 0.64f && fabsf(mean) < 10.0f) {
                c->bias = mean;
                c->calibrated = true;
                c->yaw = c->rate = 0;
                stop(c, TRACK_READY);
            } else if ((uint32_t)(in->now_ms - c->calibration_ms) > 10000U) {
                track_fail(c, TRACK_ERROR_MOVING);
            } else {
                c->cal_sum = c->cal_square_sum = 0;
                c->cal_count = 0;
            }
        }
        return;
    }
    if (!track_active(c)) {
        return;
    }
    if (!in->imu_ok || !in->line_ok) {
        track_fail(c, in->imu_ok ? TRACK_ERROR_LINE : TRACK_ERROR_IMU);
        return;
    }
    if ((uint32_t)(in->now_ms - c->run_ms) >
        (uint32_t)c->target_laps * TRACK_RUN_LIMIT_PER_LAP_MS) {
        track_fail(c, TRACK_ERROR_LIMIT);
        return;
    }

    float dt = elapsed * 0.001f;
    float corrected = in->gyro_dps - c->bias;
    c->yaw += corrected * dt;
    c->rate += 0.3f * (corrected - c->rate);
    uint8_t n = count_black(in->black);
    bool center = (in->black & 0x18U) && n <= 3;

    if (c->state == TRACK_TURN) {
        float e = c->turn_target - c->yaw;
        // Finish rotation by angle/rate. If probes miss the next edge, pivot
        // right to reacquire it; a visible broad corner can resume following.
        if (fabsf(e) < 6.0f && fabsf(c->rate) < 30.0f) {
            c->center_hold_ms += (uint16_t)elapsed;
        } else {
            c->center_hold_ms = 0;
        }
        if (c->center_hold_ms >= 30U) {
            ++c->corners;
            c->heading = c->turn_target;
            c->last_corner_ms = c->state_ms = in->now_ms;
            c->rate_integral = 0;
            c->corner_armed = false;
            c->center_hold_ms = c->corner_hold_ms = c->lost_ms = 0;
            c->line_error = c->previous_error = 0;
            c->state = !n ? TRACK_SEARCH_RIGHT :
                c->corners >= 4U * c->target_laps ? TRACK_RETURN : TRACK_FOLLOW;
        } else {
            float desired = clip(e * TRACK_TURN_ANGLE_KP,
                                 -TRACK_MAX_RATE_DPS, TRACK_MAX_RATE_DPS);
            // Overcome friction while far from the corner target.
            if (e > 8.0f && desired < 35.0f) { desired = 35.0f; }
            drive(c, 0, desired, TRACK_TURN_MAX_PWM, dt);
            return;
        }
    }
    if (c->state == TRACK_SEARCH_RIGHT) {
        if (n) {
            // End the right pivot immediately, then resume following next tick.
            // stop() also clears PID history from before the open-loop search.
            stop(c, c->corners >= 4U * c->target_laps ? TRACK_RETURN : TRACK_FOLLOW);
            c->state_ms = c->last_corner_ms = in->now_ms;
            c->center_hold_ms = c->corner_hold_ms = c->lost_ms = 0;
            c->line_error = c->previous_error = 0;
            return;
        }
        c->lost_ms += (uint16_t)elapsed;
        if (c->lost_ms >= TRACK_LOST_LINE_MS) {
            track_fail(c, TRACK_ERROR_LOST);
            return;
        }
        float pwm = clip(TRACK_RIGHT_SEARCH_PWM, 0, TRACK_TURN_MAX_PWM);
        float step = TRACK_PWM_SLEW_PER_S * dt;
        // Positive-left / negative-right produces clockwise rotation.
        c->left_pwm += clip(pwm - c->left_pwm, -step, step);
        c->right_pwm += clip(-pwm - c->right_pwm, -step, step);
        return;
    }
    if (c->state == TRACK_APPROACH) {
        if ((uint32_t)(in->now_ms - c->state_ms) >= TRACK_CORNER_ADVANCE_MS) {
            c->turn_target = c->heading + 90.0f;
            c->state = TRACK_TURN;
            c->state_ms = in->now_ms;
            c->center_hold_ms = 0;
            c->rate_integral = 0;
        }
        drive(c, TRACK_APPROACH_PWM,
            clip((c->heading - c->yaw) * 3.0f, -60, 60), TRACK_MAX_PWM, dt);
        return;
    }
    if (c->state == TRACK_RETURN &&
        (uint32_t)(in->now_ms - c->state_ms) >= c->final_half_ms) {
        stop(c, TRACK_DONE);
        return;
    }

    if (!n) {
        c->lost_ms += (uint16_t)elapsed;
        if (c->lost_ms >= TRACK_LOST_LINE_MS) {
            track_fail(c, TRACK_ERROR_LOST);
            return;
        }
        drive(c, TRACK_APPROACH_PWM,
            clip((c->heading - c->yaw) * 3.0f, -60, 60), TRACK_MAX_PWM, dt);
        c->corner_hold_ms = c->center_hold_ms = 0;
        return;
    }
    c->lost_ms = 0;
    c->line_error += 0.4f * (position(in->black) - c->line_error);
    float derivative = clip((c->line_error - c->previous_error) / dt, -100, 100);
    c->previous_error = c->line_error;

    if (c->state == TRACK_FOLLOW) {
        if (center) { c->center_hold_ms += (uint16_t)elapsed; }
        else { c->center_hold_ms = 0; }
        if (c->center_hold_ms >= 100U &&
            (uint32_t)(in->now_ms - c->last_corner_ms) >= TRACK_CORNER_LOCKOUT_MS) {
            c->corner_armed = true;
        }
        bool left_corner = count_black(in->black & 0xF0U) >= 3 &&
                           (in->black & 0xC0U);
        if (c->corner_armed && left_corner) {
            c->corner_hold_ms += (uint16_t)elapsed;
        } else {
            c->corner_hold_ms = 0;
        }
        if (c->corner_hold_ms >= 30U) {
            if (!c->corners) {
                c->first_half_ms = in->now_ms - c->run_ms;
                c->final_half_ms = TRACK_FINAL_HALF_MS ? TRACK_FINAL_HALF_MS :
                    c->first_half_ms;
            }
            c->state = TRACK_APPROACH;
            c->state_ms = in->now_ms;
            c->corner_armed = false;
            c->rate_integral = 0;
            drive(c, TRACK_APPROACH_PWM, 0, TRACK_MAX_PWM, dt);
            return;
        }
    }
    float desired = clip(TRACK_LINE_KP * c->line_error +
                         TRACK_LINE_KD * derivative,
                         -TRACK_MAX_RATE_DPS, TRACK_MAX_RATE_DPS);
    // Reduce open-loop drive on large position errors.
    float base = TRACK_BASE_PWM - 20.0f * fabsf(c->line_error);
    drive(c, base, desired, TRACK_MAX_PWM, dt);
}

const char *track_state_name(TrackState state)
{
    static const char *const names[] = {
        "WAIT", "CAL", "READY", "FOLLOW", "ADVANCE", "TURN", "SEARCH_R",
        "RETURN", "TEST", "DONE", "FAULT"
    };
    return names[state];
}

const char *track_error_name(TrackError error)
{
    static const char *const names[] = {
        "NONE", "IMU", "LINE", "LOST", "TIMING", "LIMIT", "MOVING", "LINK"
    };
    return names[error];
}
