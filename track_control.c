// Continuous line steering. Semicircle detection observes motion only.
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
    return c->state == TRACK_FOLLOW || c->state == TRACK_MARK_WAIT ||
           c->state == TRACK_TEST;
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
    if (!in->imu_ok || !in->line_ok || fabsf(in->gyro_dps - c->bias) > 10.0f) {
        return;
    }
    c->completed_laps = c->mark_frames = 0;
    c->clear_ms = 0;
    c->mark_armed = false;
    c->entry_ms = c->exit_ms = c->last_lap_ms = c->finish_ms = 0;
    c->bends = c->exit_index = c->candidate = 0;
    c->in_bend = false;
    c->yaw = c->heading = c->rate = 0;
    c->line_error = c->previous_error = 0;
    c->enter_hold_ms = c->exit_hold_ms = c->lost_ms = 0;
    c->error = TRACK_ERROR_NONE;
    c->previous_ms = c->state_ms = in->now_ms;
    stop(c, TRACK_MARK_WAIT);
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
    // Saturate the differential before either wheel would reverse.
    float bound = fminf(base, limit - base);
    if (fabsf(correction) <= bound || e * c->rate_integral < 0) {
        c->rate_integral = proposed;
    }
    correction = clip(e * TRACK_RATE_KP + c->rate_integral + damping, -bound, bound);
    float left = base - correction;
    float right = base + correction;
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

// Optional timing anchors only. Each lap between black stripes has at most two.
static void observe_bend(TrackControl *c, uint32_t t, uint32_t dt,
                         bool visible, bool center)
{
    if (c->bends >= TRACK_BENDS_PER_LAP) { return; }
    if (!c->in_bend) {
        int8_t sign = c->rate > 0 ? 1 : -1;
        if (!visible || fabsf(c->rate) < TRACK_BEND_ENTER_DPS) {
            c->enter_hold_ms = 0;
            if (center) { c->heading = c->yaw; }
            return;
        }
        if (sign != c->candidate) { c->enter_hold_ms = 0; }
        c->candidate = sign;
        c->enter_hold_ms += dt;
        if (c->enter_hold_ms < TRACK_BEND_ENTER_MS) { return; }
        c->entry_ms = t - c->enter_hold_ms;
        c->enter_hold_ms = 0;
        c->in_bend = true;
        return;
    }
    if (!center || fabsf(c->rate) > TRACK_BEND_EXIT_DPS) {
        c->exit_hold_ms = 0;
        return;
    }
    c->exit_hold_ms += dt;
    if (c->exit_hold_ms < TRACK_BEND_EXIT_MS) { return; }
    uint32_t exit = t - c->exit_hold_ms;
    float delta = c->candidate * (c->yaw - c->heading);
    c->exit_hold_ms = 0;
    c->heading = c->yaw;
    c->in_bend = false;
    if (delta >= TRACK_BEND_MIN_DEG && delta <= TRACK_BEND_MAX_DEG &&
        exit - c->entry_ms >= TRACK_BEND_MIN_MS) {
        ++c->bends;
        c->exit_index = c->completed_laps * TRACK_BENDS_PER_LAP + c->bends;
        c->exit_ms = exit;
    }
}

// Start and finish use the same physical mark. A continuously asserted
// signal is one visit. Only a sustained narrow line re-arms the counter.
static void update_mark(TrackControl *c, uint32_t now, uint32_t dt,
                        bool mark, bool on_line)
{
    if (!mark) {
        c->mark_frames = 0;
        if (c->state == TRACK_FOLLOW && !c->mark_armed) {
            c->clear_ms = on_line ? c->clear_ms + dt : 0;
            if (c->clear_ms >= TRACK_MARK_CLEAR_MS) { c->mark_armed = true; }
        }
        return;
    }
    c->clear_ms = 0;
    if (c->mark_frames >= TRACK_MARK_CONFIRM_FRAMES) { return; }
    if (++c->mark_frames < TRACK_MARK_CONFIRM_FRAMES) { return; }
    if (c->state == TRACK_MARK_WAIT) {
        c->run_ms = c->last_lap_ms = now;
        c->state = TRACK_FOLLOW;
        return;
    }
    if (!c->mark_armed) { return; }
    c->mark_armed = false;
    c->last_lap_ms = now;
    ++c->completed_laps;
    if (c->completed_laps >= c->target_laps) {
        c->finish_ms = now - c->run_ms;
        stop(c, TRACK_DONE);
        return;
    }
    c->bends = 0;
    c->enter_hold_ms = c->exit_hold_ms = 0;
    c->in_bend = false;
    c->heading = c->yaw;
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
    uint8_t n = count_black(in->black);
    bool mark = n >= TRACK_MARK_MIN_PROBES;
    if (c->state == TRACK_MARK_WAIT) {
        if (in->now_ms - c->state_ms >= TRACK_MARK_WAIT_MS) {
            track_fail(c, TRACK_ERROR_MARK);
            return;
        }
        if (fabsf(in->gyro_dps - c->bias) > 10.0f) { c->mark_frames = 0; return; }
        update_mark(c, in->now_ms, elapsed, mark, n != 0);
        return;
    }
    if (in->now_ms - c->last_lap_ms > TRACK_RUN_LIMIT_PER_LAP_MS) {
        track_fail(c, TRACK_ERROR_LIMIT);
        return;
    }
    update_mark(c, in->now_ms, elapsed, mark, n != 0);
    if (c->state == TRACK_DONE) { return; }

    float dt = elapsed * 0.001f;
    float corrected = in->gyro_dps - c->bias;
    c->yaw += corrected * dt;
    c->rate += 0.3f * (corrected - c->rate);
    bool center = (in->black & 0x18U) && !mark;
    observe_bend(c, in->now_ms - c->run_ms, elapsed, n != 0, center);

    if (!n) {
        c->lost_ms += (uint16_t)elapsed;
        if (c->lost_ms >= TRACK_LOST_LINE_MS) {
            track_fail(c, TRACK_ERROR_LOST);
            return;
        }
        // Bridge only a short gap. Never drive toward a stale straight heading.
        if (c->lost_ms > 120U) {
            stop(c, c->state);
        } else {
            drive(c, TRACK_APPROACH_PWM, c->rate, TRACK_MAX_PWM, dt);
        }
        return;
    }
    c->lost_ms = 0;
    c->line_error += 0.4f * ((mark ? 0.0f : position(in->black)) - c->line_error);
    float derivative = clip((c->line_error - c->previous_error) / dt, -100, 100);
    c->previous_error = c->line_error;

    // Retain the original gain in the middle and increase it continuously
    // toward the edges so the probes can command a sustained curve.
    float outer = clip((fabsf(c->line_error) - 0.5f) / 1.5f, 0, 1);
    float gain = TRACK_LINE_KP + outer * (TRACK_BEND_LINE_KP - TRACK_LINE_KP);
    float desired = clip(gain * c->line_error + TRACK_LINE_KD * derivative,
                         -TRACK_MAX_RATE_DPS, TRACK_MAX_RATE_DPS);
    // Reduce open-loop drive on large position errors.
    float base = TRACK_BASE_PWM - 20.0f * fabsf(c->line_error);
    drive(c, base, desired, TRACK_MAX_PWM, dt);
}

const char *track_state_name(TrackState state)
{
    static const char *const names[] = {
        "WAIT", "CAL", "READY", "FOLLOW", "MARK", "TEST", "DONE", "FAULT"
    };
    return names[state];
}

const char *track_error_name(TrackError error)
{
    static const char *const names[] = {
        "NONE", "IMU", "LINE", "LOST", "TIMING", "LIMIT", "MOVING", "LINK", "MARK"
    };
    return names[error];
}
