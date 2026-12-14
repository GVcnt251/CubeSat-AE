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

#ifdef CUBE_TRACK_HORIZONTAL_ONLY
#define POINT_PULSE_MAX_BODY_RATE_RAD_S (20.0f * TRACK_RAD_PER_REV / 360.0f)
#define POINT_HOLD_EXIT_RAD  0.08727f  /* 5 degrees */
#define POINT_BRAKE_KD_NM_PER_RAD_S 1.0f
#define POINT_BRAKE_MAX_NM 0.018f
#define POINT_BRAKE_DECEL_RAD_S2 1.0f
#define POINT_BRAKE_FRAME_DELAY_S 0.055f
#define POINT_UNLOAD_DWELL_US 2000000u
#define POINT_UNLOAD_DECEL_RAD_S2 (5.0f * TRACK_RAD_PER_REV / 60.0f)  /* 5 rpm/s */
#define POINT_UNLOAD_MIN_RAD_S (250.0f * TRACK_RAD_PER_REV / 60.0f)
#define POINT_BOOST_MIN_RAD (2.0f * TRACK_RAD_PER_REV / 360.0f)
#define POINT_SPEED_HOLD_COAST_US 40000u
#define POINT_SPEED_HOLD_RAMP_US 250000.0f
#define POINT_SPEED_HOLD_MIN_NM 0.002f
#define POINT_SPEED_HOLD_MAX_NM 0.018f
#define POINT_BOOST_MAX_RAD (4.0f * TRACK_RAD_PER_REV / 360.0f)
#define POINT_BOOST_GROUP_SIZE 4u
#define POINT_BOOST_PROGRESS_RAD (0.15f * TRACK_RAD_PER_REV / 360.0f)
#define POINT_PULSE_MIN_PAUSE_US 120000u
#define POINT_PULSE_EXTRA_PAUSE_US 80000u
#define OPTICAL_SCAN_DELAY_US 600000u
#define OPTICAL_SCAN_PLATEAU_US 350000u
#define OPTICAL_SCAN_DESCENT_INTERVAL_US 1500000u
#define OPTICAL_SCAN_SETTLE_US 2000000u
#define OPTICAL_SCAN_RPM_TO_RAD_S (TRACK_RAD_PER_REV / 60.0f)
#define OPTICAL_SCAN_PEAK_RPM 3000.0f
#define OPTICAL_SCAN_DESCENT_STEPS 8u
#define OPTICAL_SCAN_PEAK_RAD_S (OPTICAL_SCAN_PEAK_RPM * OPTICAL_SCAN_RPM_TO_RAD_S)
#define OPTICAL_SCAN_SETTLE_TOL_RAD_S (25.0f * OPTICAL_SCAN_RPM_TO_RAD_S)
#define OPTICAL_SCAN_SPEED_TOL_RAD_S (10.0f * OPTICAL_SCAN_RPM_TO_RAD_S)
#define OPTICAL_SCAN_SPEED_LEAD_RAD_S (75.0f * OPTICAL_SCAN_RPM_TO_RAD_S)
#define OPTICAL_SCAN_SPIN_UP_RPM_S 75.0f
#define OPTICAL_SCAN_SPIN_UP_NM 0.030f
#define OPTICAL_SCAN_SPIN_DOWN_NM 0.054f
#define OPTICAL_SCAN_YAW_PAUSE_RAD_S 0.120f

bool track_optical_memory_step(track_optical_memory_t *memory, uint64_t now, bool visible,
                               bool aligned, const float target_world[3])
{
    if (visible) {
        memory->lost_since_us = 0;
        memory->aligned = aligned;
        if (aligned) memcpy(memory->target_world, target_world, sizeof memory->target_world);
        return false;
    }
    if (!memory->aligned) return false;
    if (!memory->lost_since_us) memory->lost_since_us = now;
    if (now - memory->lost_since_us < TRACK_OPTICAL_OCCLUSION_US) return true;
    memory->aligned = false;
    return false;
}

bool track_optical_scan_step(track_optical_scan_t *scan, uint64_t now, bool target_visible,
                             bool can_move, float yaw_rate_rad_s, float wheel_speed_rad_s,
                             cc_out_t *wheel, bool *hold_speed)
{
    *hold_speed = false;
    if (target_visible) {
        *scan = (track_optical_scan_t){0};
        return false;
    }
    if (!scan->missing_since_us) {
        scan->missing_since_us = now;
        scan->last_step_us = now;
    }

    const float dt = fminf(0.025f, (now - scan->last_step_us) * 1.0e-6f);
    scan->last_step_us = now;
    if (!can_move || !isfinite(yaw_rate_rad_s) || !isfinite(wheel_speed_rad_s) ||
        now - scan->missing_since_us < OPTICAL_SCAN_DELAY_US) {
        scan->plateau_since_us = 0;
        scan->setpoint_since_us = 0;
        scan->speed_reference_rad_s = wheel_speed_rad_s;
        return false;
    }
    *wheel = (cc_out_t){.enable = 1, .torque_max_nm = POINT_SPEED_HOLD_MIN_NM};
    if (fabsf(yaw_rate_rad_s) > OPTICAL_SCAN_YAW_PAUSE_RAD_S) {
        scan->plateau_since_us = 0;
        scan->setpoint_since_us = 0;
        scan->speed_reference_rad_s = wheel_speed_rad_s;
        return true;
    }
    if (scan->descent_step > 0 && scan->descent_step < OPTICAL_SCAN_DESCENT_STEPS) {
        if (!scan->descent_step_since_us) {
            scan->descent_step_since_us = now;
        } else if (now - scan->descent_step_since_us >= OPTICAL_SCAN_DESCENT_INTERVAL_US) {
            ++scan->descent_step;
            scan->descent_step_since_us = now;
        }
    }
    if (scan->descent_step) {
        const float rpm = (OPTICAL_SCAN_DESCENT_STEPS - scan->descent_step) *
                          (OPTICAL_SCAN_PEAK_RPM / OPTICAL_SCAN_DESCENT_STEPS);
        scan->speed_reference_rad_s = rpm * OPTICAL_SCAN_RPM_TO_RAD_S;
    } else {
        const float ref = scan->speed_reference_rad_s;
        const float increment = OPTICAL_SCAN_SPIN_UP_RPM_S * OPTICAL_SCAN_RPM_TO_RAD_S * dt;
        const float next = ref < OPTICAL_SCAN_PEAK_RAD_S
            ? fminf(OPTICAL_SCAN_PEAK_RAD_S, ref + increment)
            : fmaxf(OPTICAL_SCAN_PEAK_RAD_S, ref - increment);
        scan->speed_reference_rad_s = fmaxf(wheel_speed_rad_s - OPTICAL_SCAN_SPEED_LEAD_RAD_S,
            fminf(next, wheel_speed_rad_s + OPTICAL_SCAN_SPEED_LEAD_RAD_S));
    }
    wheel->wheel_cmd_rps = scan->speed_reference_rad_s;
    wheel->torque_max_nm = scan->descent_step ? OPTICAL_SCAN_SPIN_DOWN_NM : OPTICAL_SCAN_SPIN_UP_NM;
    *hold_speed = true;

    /* Wheel-speed feedback is used only at the peak and before repeating from zero. */
    if (scan->descent_step > 0 && scan->descent_step < OPTICAL_SCAN_DESCENT_STEPS)
        return true;

    const bool plateau_requested = scan->descent_step || scan->speed_reference_rad_s == OPTICAL_SCAN_PEAK_RAD_S;
    if (!plateau_requested) scan->setpoint_since_us = 0;
    else if (!scan->setpoint_since_us) scan->setpoint_since_us = now;
    /* Allow a wider settling band at nonzero setpoints, while requiring near standstill at zero. */
    const float tolerance = scan->setpoint_since_us && scan->speed_reference_rad_s != 0.0f &&
                            now - scan->setpoint_since_us >= OPTICAL_SCAN_SETTLE_US
        ? OPTICAL_SCAN_SETTLE_TOL_RAD_S : OPTICAL_SCAN_SPEED_TOL_RAD_S;
    const bool settled = plateau_requested &&
                         fabsf(wheel_speed_rad_s - scan->speed_reference_rad_s) <= tolerance;
    if (!settled) {
        scan->plateau_since_us = 0;
    } else if (!scan->plateau_since_us) {
        scan->plateau_since_us = now;
    } else if (now - scan->plateau_since_us >= OPTICAL_SCAN_PLATEAU_US) {
        scan->descent_step = (scan->descent_step + 1u) % (OPTICAL_SCAN_DESCENT_STEPS + 1u);
        scan->plateau_since_us = 0;
        scan->setpoint_since_us = 0;
        scan->descent_step_since_us = 0;
    }
    return true;
}

bool track_horizontal_hold_speed(track_horizontal_pulse_t *pulse, uint64_t now, bool target_visible, float error,
                                 const wheel_state_t *wheel, cc_out_t *out)
{
    const bool within_axis_band = target_visible && fabsf(error) <= TRACK_POINT_AXIS_HOLD_RAD;
    const bool hold_requested = within_axis_band || (!target_visible && !pulse->braking);
    if (!hold_requested) {
        pulse->hold_started_us = 0;
        pulse->speed_latched_us = 0;
        return false;
    }
    if (!pulse->hold_started_us) pulse->hold_started_us = now;
    pulse->end_us = now;
    pulse->band_direction = 0;
    pulse->braking = false;
    /* A detection inside the band captures the current speed immediately. */
    const uint64_t latch_after = pulse->hold_started_us + POINT_SPEED_HOLD_COAST_US;
    if (!pulse->speed_latched_us && wheel->valid && wheel->feedback_us && isfinite(wheel->vel_rps) &&
        (within_axis_band || wheel->feedback_us >= latch_after)) {
        pulse->locked_speed_rps = wheel->vel_rps;
        pulse->speed_latched_us = now;
    }
    out->torque_max_nm = POINT_SPEED_HOLD_MIN_NM;
    if (pulse->speed_latched_us) {
        const float ramp = fminf(1.0f, (now - pulse->speed_latched_us) / POINT_SPEED_HOLD_RAMP_US);
        out->wheel_cmd_rps = pulse->locked_speed_rps;
        out->torque_max_nm += ramp * (POINT_SPEED_HOLD_MAX_NM - POINT_SPEED_HOLD_MIN_NM);
    }
    return true;
}

void track_optical_unload_step(track_optical_unload_t *unload, uint64_t now, bool both_in_band,
                               track_horizontal_pulse_t pulses[WHEEL_AXIS_COUNT], cc3_out_t *out)
{
    if (!both_in_band || !pulses[WHEEL_AXIS_Y].speed_latched_us || !pulses[WHEEL_AXIS_Z].speed_latched_us) {
        *unload = (track_optical_unload_t){0};
        return;
    }
    if (!unload->aligned_since_us) unload->aligned_since_us = now;
    const uint64_t begin_us = unload->aligned_since_us + POINT_UNLOAD_DWELL_US;
    const uint64_t previous_us = unload->last_update_us;
    unload->last_update_us = now;
    if (now <= begin_us) return;

    const uint64_t from_us = previous_us > begin_us ? previous_us : begin_us;
    const float dt = fminf(0.025f, (now - from_us) * 1.0e-6f);
    const float decrement = POINT_UNLOAD_DECEL_RAD_S2 * dt;
    for (unsigned axis = WHEEL_AXIS_Y; axis <= WHEEL_AXIS_Z; ++axis) {
        track_horizontal_pulse_t *pulse = &pulses[axis];
        const float speed = pulse->locked_speed_rps;
        const float magnitude = fabsf(speed);
        if (magnitude > POINT_UNLOAD_MIN_RAD_S)
            pulse->locked_speed_rps = copysignf(fmaxf(POINT_UNLOAD_MIN_RAD_S, magnitude - decrement), speed);
        out->axis[axis].wheel_cmd_rps = pulse->locked_speed_rps;
    }
}

float track_horizontal_pulse(track_horizontal_pulse_t *pulse, uint64_t now,
                             uint64_t observation_us, float error, float body_rate,
                             const track_optical_pulse_tuning_t *tuning)
{
    const bool target_valid = observation_us && isfinite(error);
    const float distance = fabsf(error);
    const float speed = fabsf(body_rate);
    const bool moving = isfinite(speed) && speed > TRACK_POINT_SETTLED_RATE_RAD_S;
    const bool approaching = target_valid && moving && error * body_rate > 0.0f;
    const float braking_distance = speed * speed / (2.0f * POINT_BRAKE_DECEL_RAD_S2) +
                                   speed * POINT_BRAKE_FRAME_DELAY_S;
    const bool near_center = target_valid && distance < TRACK_POINT_HOLD_RAD;
    pulse->braking = moving && (pulse->braking || near_center ||
                     (approaching && distance <= TRACK_POINT_HOLD_RAD + braking_distance));
    if (pulse->braking) {
        if (now < pulse->end_us) pulse->band_pulse_pending = false;
        pulse->end_us = now;
        /* Wheel torque in the gyro direction slows the body, even after crossing the target. */
        return fmaxf(-POINT_BRAKE_MAX_NM, fminf(POINT_BRAKE_MAX_NM, POINT_BRAKE_KD_NM_PER_RAD_S * body_rate));
    }
    if (!target_valid || !isfinite(body_rate) || near_center) {
        pulse->end_us = now;
        pulse->band_direction = 0;
        return 0.0f;
    }
    const int band_direction = observation_us && distance >= POINT_BOOST_MIN_RAD && distance <= POINT_BOOST_MAX_RAD
        ? (error > 0.0f ? 1 : -1) : 0;
    if (band_direction != pulse->band_direction) {
        pulse->band_direction = band_direction;
        pulse->band_pulses = 0;
        pulse->band_pulse_pending = false;
        pulse->band_start_error = 0.0f;
    }
    const bool can_pulse = fabsf(body_rate) <= POINT_PULSE_MAX_BODY_RATE_RAD_S;
    if (pulse->end_us && now < pulse->end_us) {
        if (can_pulse && error * pulse->torque_nm < 0.0f)
            return pulse->torque_nm;
        pulse->end_us = now;
        pulse->band_pulse_pending = false;
        return 0.0f;
    }
    if (!can_pulse || approaching || now < pulse->next_us || observation_us <= pulse->end_us)
        return 0.0f;
    float strength = fminf(1.0f, (distance - TRACK_POINT_HOLD_RAD) /
                                (POINT_HOLD_EXIT_RAD - TRACK_POINT_HOLD_RAD));
    const float fine_scale = fminf(1.0f, 0.5f + 0.5f * (distance - TRACK_POINT_HOLD_RAD) /
                                         (POINT_BOOST_MIN_RAD - TRACK_POINT_HOLD_RAD));
    float torque_nm = fine_scale * (tuning->min_torque_nm +
                        strength * (tuning->nominal_max_torque_nm - tuning->min_torque_nm));
    if (distance >= POINT_BOOST_MIN_RAD) {
        const float initial_nm = (torque_nm + tuning->initial_boost_nm) * tuning->initial_scale;
        torque_nm = fminf(tuning->max_torque_nm, fmaxf(tuning->initial_min_torque_nm, initial_nm));
    }
    if (band_direction) {
        /* Compare against a frame captured after the previous impulse and its pause. */
        if (pulse->band_pulse_pending && observation_us < pulse->next_us)
            return 0.0f;
        if (pulse->band_start_error == 0.0f) {
            pulse->band_start_error = distance;
            pulse->band_torque_nm = torque_nm;
            pulse->band_strength = strength;
        }
        if (pulse->band_pulse_pending && ++pulse->band_pulses == POINT_BOOST_GROUP_SIZE) {
            if (pulse->band_start_error - distance < POINT_BOOST_PROGRESS_RAD)
                pulse->band_torque_nm = fminf(tuning->max_torque_nm, pulse->band_torque_nm + tuning->boost_step_nm);
            pulse->band_start_error = distance;
            pulse->band_pulses = 0;
        }
        strength = pulse->band_strength;
        torque_nm = pulse->band_torque_nm;
        pulse->band_pulse_pending = true;
    }
    pulse->end_us = now + 12000u + (uint64_t)(8000.0f * strength);
    pulse->next_us = pulse->end_us + POINT_PULSE_MIN_PAUSE_US +
                     (uint64_t)(POINT_PULSE_EXTRA_PAUSE_US * (1.0f - strength));
    pulse->torque_nm = -copysignf(torque_nm, error);
    return pulse->torque_nm;
}
#endif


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
    bool rate_ok = track_body_rate_ok(peak);
    float damping_exit_rad_s = BODY_RATE_REFERENCE_RAD_S;
#ifdef CUBE_TRACK_HORIZONTAL_ONLY
    /* A fresh optical target may be acquired at the same rate allowed for a pulse. */
    if (visible) {
        rate_ok = peak <= POINT_PULSE_MAX_BODY_RATE_RAD_S;
        damping_exit_rad_s = POINT_PULSE_MAX_BODY_RATE_RAD_S;
    }
#endif
    if (!rate_ok) {
        if (!state->fast_us) state->fast_us = now;
        if (now - state->fast_us >= 2000000u) return TRACK_RATE_FAULT;
    } else {
        state->fast_us = 0;
    }
    track_action_t action;
    if (state->fast_us || (state->previous == TRACK_DAMP && peak > damping_exit_rad_s)) {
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
