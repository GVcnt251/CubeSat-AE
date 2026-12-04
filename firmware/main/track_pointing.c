#include "track_pointing.h"
#include <math.h>
#include <string.h>

#define BODY_RATE_REFERENCE_RAD_S 0.060f
#define CENTERED_ERROR_RAD 0.006f
#define QUIET_RATE_RAD_S 0.003f
#define RATE_GAIN_REV_S2_PER_RAD_S 80.0f
#define TRACK_BAND_REV_S 0.5f
#define TRACK_BREAKAWAY_MAX_NM 0.060f
#define TRACK_BREAKAWAY_RAMP_S 1.0f
#define TRACK_SCAN_RATE_RAD_S 0.180f
#define TRACK_SCAN_RAMP_US 250000u
#define TRACK_SCAN_WHEEL_REV_S 75.0f
#define TRACK_UNLOAD_ACCEL_REV_S2 0.6f
#define TRACK_UNLOAD_MAX_ACCEL_REV_S2 3.0f
#define TRACK_UNLOAD_TARGET_REV_S 16.0f
#define TRACK_UNLOAD_REVERSE_RAD 0.015f


void track_yaw_start_pulse(track_drive_t *drive, uint64_t now)
{
    drive->yaw_pulse_end_us = now + 20000u;
}

void track_yaw_pulse_step(track_drive_t *drive, uint64_t now, bool searching,
                          const track_scan_t *scan, const float gyro[3], unsigned axis_mask)
{
    if (!drive->yaw_pulse_end_us) return;
    const float rate = hypotf(gyro[0], hypotf(gyro[1], gyro[2]));
    if (!searching || now >= drive->yaw_pulse_end_us || !(rate < 0.015f)) {
        drive->yaw_pulse_end_us = 0;
        return;
    }
    /* A wheel impulse opposite the vertical gives the body a yaw impulse.
     * The wheel API applies the individual motor signs on transmission. */
    for (unsigned i = 0; i < WHEEL_AXIS_COUNT; ++i)
        if (axis_mask & (1u << i))
            drive->feedforward_nm[i] = -0.018f * scan->direction * scan->down_at_start[i];
}

static void body_down(const float q[4], float down[3])
{
    const float inverse[4] = {q[0], -q[1], -q[2], -q[3]};
    const float vertical[3] = {0, 0, 1};
    cc3_rotate(inverse, vertical, down);
}

void track_scan_start(track_scan_t *scan, const float q[4], uint64_t now)
{
    scan->start_us = now;
    scan->direction = 1.0f;
    body_down(q, scan->down_at_start);
}

void track_scan_rate(track_scan_t *scan, const float q[4], uint64_t now,
                     float body_rate[3])
{
    float down[3];
    body_down(q, down);
    const float ramp = fminf(1.0f, (now - scan->start_us) / (float)TRACK_SCAN_RAMP_US);
    for (unsigned i = 0; i < 3; ++i) {
        unsigned j = (i + 1) % 3, k = (i + 2) % 3;
        float tilt = scan->down_at_start[j] * down[k] - scan->down_at_start[k] * down[j];
        const float tilt_rate = fmaxf(-BODY_RATE_REFERENCE_RAD_S,
                                      fminf(BODY_RATE_REFERENCE_RAD_S, 0.8f * tilt));
        body_rate[i] = ramp * (scan->direction * TRACK_SCAN_RATE_RAD_S * down[i] + tilt_rate);
    }
}

/* Rotation from the requested camera ray to the accepted, attitude-compensated
 * target ray. A centered point must not demand a roll manoeuvre. */
void track_ray_error(const float q[4], const float target_world[3], const float aim[3], float error[3])
{
    const float inverse[4] = {q[0], -q[1], -q[2], -q[3]};
    const float wanted[3] = {1, tanf(aim[2]), tanf(aim[1])};
    float ray[3];
    cc3_rotate(inverse, target_world, ray);
    for (unsigned i = 0; i < 3; ++i) {
        unsigned j = (i + 1) % 3, k = (i + 2) % 3;
        error[i] = wanted[j] * ray[k] - wanted[k] * ray[j];
    }
    const float length = hypotf(error[0], hypotf(error[1], error[2]));
    const float dot = wanted[0]*ray[0] + wanted[1]*ray[1] + wanted[2]*ray[2];
    if (length > 1e-6f) {
        const float scale = atan2f(length, dot) / length;
        for (unsigned i = 0; i < 3; ++i) error[i] *= scale;
    }
}

static float clamp(float value, float limit)
{
    return fmaxf(-limit, fminf(limit, value));
}

void track_drive_start(track_drive_t *drive, const wheel_state_t wheels[3])
{
    *drive = (track_drive_t){.scan_yaw_axis = WHEEL_AXIS_COUNT};
    for (unsigned i = 0; i < WHEEL_AXIS_COUNT; ++i)
        drive->speed_rev_s[i] = wheels[i].vel_rps / TRACK_RAD_PER_REV;
}

bool track_body_rate_ok(float rate_rad_s)
{
    return isfinite(rate_rad_s) && fabsf(rate_rad_s) < TRACK_BODY_CUTOFF_REV_S * TRACK_RAD_PER_REV;
}

float track_pointing_rate(float error_rad)
{
    return fabsf(error_rad) <= CENTERED_ERROR_RAD ? 0.0f : clamp(error_rad, BODY_RATE_REFERENCE_RAD_S);
}

track_action_t track_recovery_step(track_recovery_t *state, uint64_t now, bool visible,
                                   const float q[4], const float rate[3])
{
    float peak = 0;
    for (unsigned i = 0; i < 3; ++i) {
        if (!isfinite(rate[i])) return TRACK_RATE_FAULT;
        peak = fmaxf(peak, fabsf(rate[i]));
    }
    if (!track_body_rate_ok(peak)) {
        if (!state->fast_us) state->fast_us = now;
        if (now - state->fast_us >= 2000000u) return TRACK_RATE_FAULT;
    } else {
        state->fast_us = 0;
    }
    track_action_t action;
    if (state->fast_us || (state->previous == TRACK_DAMP && peak > BODY_RATE_REFERENCE_RAD_S)) {
        if (state->previous != TRACK_DAMP)
            state->resume_scan = state->previous == TRACK_SCAN;
        if (visible) state->resume_scan = false;
        action = TRACK_DAMP;
    } else if (visible) {
        state->hold_until_visible = false;
        state->lost_us = 0;
        action = TRACK_POINT;
    } else if (state->previous == TRACK_DAMP && state->resume_scan) {
        action = TRACK_SCAN;
    } else if (state->previous == TRACK_DAMP || state->previous == TRACK_POINT) {
        memcpy(state->hold_q, q, sizeof state->hold_q);
        state->lost_us = now;
        state->hold_until_visible = state->previous == TRACK_DAMP;
        action = TRACK_HOLD;
    } else if (state->previous == TRACK_HOLD &&
               (state->hold_until_visible || now - state->lost_us < 3000000u)) {
        action = TRACK_HOLD;
    } else {
        action = TRACK_SCAN;
    }
    state->previous = action;
    return action;
}

/* Bound the lead on CAN feedback without ever jumping a setpoint back to a
 * noisy measurement. The drive itself also limits the velocity trajectory. */
static float wheel_step(float command, float measured, float step)
{
    float lead = command - measured;
    return step >= 0.0f ? fminf(step, fmaxf(0.0f, TRACK_BAND_REV_S - lead))
                        : fmaxf(step, fminf(0.0f, -TRACK_BAND_REV_S - lead));
}

void track_drive_step(track_drive_t *drive, unsigned axis_mask, unsigned correction_mask, bool searching,
                      const float requested_rad_s[3], const float body_rad_s[3],
                      const wheel_state_t wheels[3], float dt, cc3_out_t *out)
{
    *out = (cc3_out_t){0};
    dt = fminf(0.025f, fmaxf(dt, 0.0f));
    if (!searching) {
        drive->unloading_yaw = false;
        drive->saturated_s = 0;
    }
    for (unsigned i = 0; i < WHEEL_AXIS_COUNT; ++i) {
        if (!(axis_mask & (1u << i))) continue;
        drive->feedforward_nm[i] = 0.0f;
        const float command = drive->speed_rev_s[i];
        const float limit = searching && i == drive->scan_yaw_axis ?
                            TRACK_SCAN_WHEEL_REV_S : TRACK_COMMAND_REV_S;
        const float measured = wheels[i].vel_rps / TRACK_RAD_PER_REV;
        if (!(correction_mask & (1u << i))) continue;
        const float demand = requested_rad_s[i];
        if (searching && i == drive->scan_yaw_axis) {
            const float forward_rate = copysignf(1.0f, demand) * body_rad_s[i];
            const bool at_limit = fabsf(demand) > 0.025f && command * demand < 0 &&
                fabsf(command) >= limit - 0.05f && fabsf(measured - command) < TRACK_BAND_REV_S;
            if (!drive->unloading_yaw) {
                drive->saturated_s = at_limit && fabsf(forward_rate) < 0.02f ?
                                     drive->saturated_s + dt : 0;
                drive->unloading_yaw = drive->saturated_s >= 0.5f;
                drive->unload_reverse_rad = 0.0f;
            }
            if (drive->unloading_yaw) {
                /* End unloading on actual backward displacement, ignoring a
                 * single noisy gyro sample or forward progress during coast. */
                drive->unload_reverse_rad = fmaxf(0.0f, drive->unload_reverse_rad - forward_rate * dt);
                if ((fabsf(command) <= TRACK_UNLOAD_TARGET_REV_S &&
                     fabsf(measured) <= TRACK_UNLOAD_TARGET_REV_S + TRACK_BAND_REV_S) ||
                    drive->unload_reverse_rad >= TRACK_UNLOAD_REVERSE_RAD || fabsf(demand) <= 0.025f) {
                    drive->unloading_yaw = false;
                    drive->saturated_s = 0;
                } else {
                    /* Use the stationary gimbal's friction while returning wheel
                     * momentum slowly. Resume yaw control if the body moves. */
                    const float slip_fraction = drive->unload_reverse_rad / TRACK_UNLOAD_REVERSE_RAD;
                    const float unload_accel = TRACK_UNLOAD_MAX_ACCEL_REV_S2 -
                        slip_fraction * (TRACK_UNLOAD_MAX_ACCEL_REV_S2 - TRACK_UNLOAD_ACCEL_REV_S2);
                    const float amount = fminf(unload_accel * dt,
                                               fmaxf(0.0f, fabsf(command) - TRACK_UNLOAD_TARGET_REV_S));
                    const float step = -copysignf(amount, command);
                    drive->speed_rev_s[i] = command + wheel_step(command, measured, step);
                    drive->stalled_s[i] = 0;
                    out->axis[i] = (cc_out_t){
                        .enable = 1,
                        .wheel_cmd_rps = drive->speed_rev_s[i] * TRACK_RAD_PER_REV,
                        .accel_limit_rps2 = unload_accel * TRACK_RAD_PER_REV,
                        .torque_max_nm = TRACK_WHEEL_TORQUE_NM,
                    };
                    continue;
                }
            }
        }
        const bool stalled = searching && fabsf(demand) > 0.025f &&
            copysignf(1.0f, demand) * body_rad_s[i] < 0.25f * fabsf(demand);
        if (stalled)
            drive->stalled_s[i] = fminf(TRACK_BREAKAWAY_RAMP_S, drive->stalled_s[i] + dt);
        else if (searching)
            drive->stalled_s[i] = fmaxf(0.0f, drive->stalled_s[i] - dt);
        else
            drive->stalled_s[i] = 0.0f;
        const float ramp_fraction = drive->stalled_s[i] / TRACK_BREAKAWAY_RAMP_S;
        const float boost = 1.0f + ramp_fraction;
        const float rate_limit = searching ? TRACK_SCAN_RATE_RAD_S : BODY_RATE_REFERENCE_RAD_S;
        const float error = body_rad_s[i] - clamp(demand, rate_limit);
        const bool yaw_spin_up = searching && i == drive->scan_yaw_axis &&
                                 error * demand < 0.0f && command * error >= 0.0f;
        const float accel_limit = TRACK_WHEEL_ACCEL_REV_S2 * (yaw_spin_up ? 3.0f : 1.0f);
        const float accel = clamp(boost * RATE_GAIN_REV_S2_PER_RAD_S * error, accel_limit);
        if (fabsf(error) > QUIET_RATE_RAD_S) {
            /* On acquisition, allow an existing high speed to come down under
             * rate feedback without an abrupt step back to the pointing limit. */
            drive->speed_rev_s[i] = clamp(command + wheel_step(command, measured, accel * dt),
                                          fmaxf(limit, fabsf(command)));
            /* Apply bounded breakaway torque only while the encoder tracks the ramp.
             * Fade it out before reaching the command limit. */
            float margin = fminf(1.0f, limit - fabsf(measured));
            if (margin > 0 && fabsf(command - measured) < TRACK_BAND_REV_S)
                drive->feedforward_nm[i] = copysignf(TRACK_BREAKAWAY_MAX_NM *
                    ramp_fraction * margin, error);
        }
        out->axis[i] = (cc_out_t){
            .enable = 1,
            .wheel_cmd_rps = drive->speed_rev_s[i] * TRACK_RAD_PER_REV,
            .accel_limit_rps2 = accel_limit * TRACK_RAD_PER_REV,
            .torque_max_nm = TRACK_WHEEL_TORQUE_NM +
                ramp_fraction * (BENCH_WHEEL_MAX_TORQUE_NM - TRACK_WHEEL_TORQUE_NM),
        };
    }
}
