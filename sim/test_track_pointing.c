/* Offline regression for the controller used by the physical TRACK build. */
#include "track_pointing.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const float dt = 0.005f;
static const float zero[3] = {0};

static void check_wheel_references(void)
{
    track_drive_t drive;
    cc3_out_t out;
    wheel_state_t wheels[3] = {0};
    track_drive_start(&drive, wheels);
    for (unsigned k = 0; k < 425; ++k) {
        track_drive_step(&drive, 7, 7, true, zero, zero, wheels, dt, &out);
        for (unsigned i = 0; i < 3; ++i) {
            assert(out.axis[i].enable);
            assert(fabsf(out.axis[i].wheel_cmd_rps - wheels[i].vel_rps) <= 0.00251f * TRACK_RAD_PER_REV);
            wheels[i].vel_rps = out.axis[i].wheel_cmd_rps;
        }
    }
    for (unsigned i = 0; i < 3; ++i) assert(fabsf(drive.speed_rev_s[i]) < 0.0001f);
    for (unsigned axis = 0; axis < 3; ++axis) {
        float before[3], demand[3] = {0};
        memcpy(before, drive.speed_rev_s, sizeof before);
        demand[axis] = 0.06f;
        track_drive_step(&drive, 7, 7, true, demand, zero, wheels, dt, &out);
        for (unsigned i = 0; i < 3; ++i) {
            if (i == axis) assert(drive.speed_rev_s[i] < before[i]);
            else assert(drive.speed_rev_s[i] == before[i]);
        }
    }
    /* A blocked wheel cannot accumulate setpoint lead, including during spin-up. */
    memset(wheels, 0, sizeof wheels);
    track_drive_start(&drive, wheels);
    const float request[3] = {0, 0, -0.06f};
    for (unsigned k = 0; k < 2000; ++k)
        track_drive_step(&drive, 7, 7, true, request, zero, wheels, dt, &out);
    assert(drive.speed_rev_s[2] == 0.5f);
    assert(drive.stalled_s[2] == 4.0f);

    wheels[2].vel_rps = TRACK_COMMAND_REV_S * TRACK_RAD_PER_REV;
    track_drive_start(&drive, wheels);
    track_drive_step(&drive, 4, 4, false, request, zero, wheels, dt, &out);
    assert(!out.axis[0].enable && !out.axis[1].enable && out.axis[2].enable);
    assert(drive.speed_rev_s[2] == TRACK_COMMAND_REV_S);
}

static void check_scan_reversal(void)
{
    float angle[3] = {0}, q[4], rate[3];
    track_scan_t scan;
    cc3_quat_from_euler(angle, q);
    track_scan_start(&scan, q, 0);
    track_scan_rate(&scan, q, 1000000, zero, zero, rate);
    assert(rate[0] == 0 && rate[1] == 0 && rate[2] > 0);
    float loaded[3] = {0, 0, -7.5f};
    track_scan_rate(&scan, q, 9000000, loaded, zero, rate);
    assert(rate[2] < 0 && rate[1] == 0);
    angle[0] = 0.1f;
    cc3_quat_from_euler(angle, q);
    track_scan_rate(&scan, q, 10000000, zero, zero, rate);
    assert(rate[0] < 0);
    const float camera_ray[3] = {0.98f, 0.1f, 0.15f};
    float world[3];
    cc3_rotate(q, camera_ray, world);
    track_ray_error(q, world, zero, rate);
    assert(fabsf(rate[0]) < 1e-5f && rate[1] < 0 && rate[2] > 0);
    const float demand[3] = {0.05f, -0.05f, 0.06f};
    wheel_state_t wheels[3] = {0};
    track_drive_t drive;
    cc3_out_t out;
    track_drive_start(&drive, wheels);
    for (unsigned k = 0; k < 100; ++k) {
        track_drive_step(&drive, 7, 7, true, demand, zero, wheels, dt, &out);
        for (unsigned i = 0; i < 3; ++i) wheels[i].vel_rps = out.axis[i].wheel_cmd_rps;
    }
    assert(drive.feedforward_nm[0] < 0 && drive.feedforward_nm[1] > 0 && drive.feedforward_nm[2] < 0);
    for (unsigned i = 0; i < 3; ++i) {
        assert(fabsf(fabsf(drive.feedforward_nm[i]) - 0.0075f) < 1e-5f);
        assert(fabsf(out.axis[i].torque_max_nm - 0.089375f) < 1e-5f);
        drive.stalled_s[i] = 4.0f;
    }
    track_drive_step(&drive, 7, 7, true, demand, zero, wheels, dt, &out);
    for (unsigned i = 0; i < 3; ++i) {
        assert(fabsf(fabsf(drive.feedforward_nm[i]) - 0.060f) < 1e-6f);
        assert(fabsf(out.axis[i].torque_max_nm - 0.40f) < 1e-6f);
    }
    track_drive_step(&drive, 7, 7, false, demand, zero, wheels, dt, &out);
    assert(drive.feedforward_nm[0] == 0 && drive.feedforward_nm[2] == 0);
    assert(out.axis[2].torque_max_nm == TRACK_WHEEL_TORQUE_NM);
}

static void check_acquisition(float disturbance)
{
    /* Linearized, frictionless gimbal. The motor has a 35 ms speed response
     * and three independently sampled CAN encoders. A virtual camera sees
     * the fixed target once its yaw is within 0.10 rad of the boresight. */
    float angle[3] = {0}, rate[3] = {0}, motor[3] = {0}, previous[3] = {0};
    const float target[3] = {0, 0, 0.30f};
    const float target_world[3] = {cosf(target[2]), sinf(target[2]), 0};
    bool acquired = false;
    track_recovery_t recovery = {0};
    track_drive_t drive;
    track_scan_t scan;
    wheel_state_t wheels[3] = {0};
    cc3_out_t out;
    float q[4];
    cc3_quat_from_euler(angle, q);
    track_scan_start(&scan, q, 0);
    track_drive_start(&drive, wheels);

    for (unsigned k = 0; k < 6000; ++k) {
        float demand[3];
        if (k == 2800) {
            assert(acquired);
            angle[2] += copysignf(0.523599f, disturbance);
            rate[2] += disturbance;
        }
        cc3_quat_from_euler(angle, q);
        if (fabsf(angle[2] - target[2]) < 0.10f) acquired = true;
        /* Cover the camera for 2.5 seconds, then present the target again. */
        const bool visible = acquired && !(k >= 2300 && k < 2800);
        const track_action_t action = track_recovery_step(&recovery, 1 + 5000ULL*k, visible, q, rate);
        assert(action != TRACK_RATE_FAULT);
        if (k >= 2300 && k < 2800) assert(action == TRACK_HOLD);
        if (k == 2800) assert(action == TRACK_DAMP);
        if (action != TRACK_SCAN) {
            float error[3] = {0};
            if (action == TRACK_POINT) track_ray_error(q, target_world, zero, error);
            if (action == TRACK_HOLD) cc3_rotation_error(q, recovery.hold_q, error);
            for (unsigned i = 0; i < 3; ++i) demand[i] = track_pointing_rate(error[i]);
        } else {
            track_scan_rate(&scan, q, 5000u * k, drive.speed_rev_s, rate, demand);
        }
        track_drive_step(&drive, 7, 7, !acquired, demand, rate, wheels, dt, &out);
        for (unsigned i = 0; i < 3; ++i) {
            const float cmd = out.axis[i].wheel_cmd_rps;
            assert(fabsf(cmd - previous[i]) < TRACK_WHEEL_ACCEL_REV_S2 * TRACK_RAD_PER_REV * dt + 1e-5f);
            previous[i] = cmd;
            const float step = (cmd - motor[i]) * dt / 0.035f;
            motor[i] += step;
            if (k % 3 == i) wheels[i].vel_rps = motor[i];
            rate[i] -= step / 60.0f;
            angle[i] += rate[i] * dt;
            assert(isfinite(rate[i]));
        }
    }
    for (unsigned i = 0; i < 3; ++i) {
        if (i != WHEEL_AXIS_X) assert(fabsf(target[i] - angle[i]) < 0.009f);
        assert(fabsf(rate[i]) < 0.0035f);
    }
}

int main(void)
{
    track_recovery_t state = {0};
    float q[4] = {1, 0, 0, 0};
    assert(track_recovery_step(&state, 1, true, q, zero) == TRACK_POINT);
    assert(track_recovery_step(&state, 2, false, q, zero) == TRACK_HOLD);
    float tilt[3] = {0, 0.523599f, 0}, error[3];
    cc3_quat_from_euler(tilt, q);
    assert(track_recovery_step(&state, 3000001, false, q, zero) == TRACK_HOLD);
    cc3_rotation_error(q, state.hold_q, error);
    assert(fabsf(error[1] + tilt[1]) < 1e-5f);
    assert(track_recovery_step(&state, 3000002, false, q, zero) == TRACK_SCAN);
    const float push[3] = {0, 1.5f, 0};
    track_recovery_t searching = {0};
    assert(track_recovery_step(&searching, 1, false, q, push) == TRACK_DAMP);
    assert(track_recovery_step(&searching, 500001, false, q, zero) == TRACK_SCAN);
    assert(track_recovery_step(&state, 4000000, true, q, push) == TRACK_DAMP);
    assert(track_recovery_step(&state, 4100000, false, q, zero) == TRACK_HOLD);
    assert(track_recovery_step(&state, 8100000, false, q, zero) == TRACK_HOLD);
    assert(track_recovery_step(&state, 8200000, true, q, zero) == TRACK_POINT);
    assert(track_recovery_step(&state, 9000000, true, q, push) == TRACK_DAMP);
    assert(track_recovery_step(&state, 11000000, true, q, push) == TRACK_RATE_FAULT);
    assert(track_body_rate_ok(0.17698f) && track_body_rate_ok(-0.24474f));
    const float cutoff = TRACK_BODY_CUTOFF_REV_S * TRACK_RAD_PER_REV;
    assert(!track_body_rate_ok(cutoff) && !track_body_rate_ok(-cutoff));
    assert(!track_body_rate_ok(NAN) && !track_body_rate_ok(INFINITY));
    check_wheel_references();
    check_scan_reversal();
    check_acquisition(0.38f);
    check_acquisition(-0.38f);
    puts("PASS: body peaks, yaw first, stalled search, XYZ hold, slew, saturation, masks, scan, acquisition and recovery");
    return 0;
}
