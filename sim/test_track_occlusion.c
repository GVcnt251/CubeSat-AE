#include "track_pointing.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    track_optical_memory_t memory = {0};
    track_optical_scan_t scan = {0};
    cc_out_t wheel = {0};
    bool hold_speed;
    const float target[3] = {1, 0, 0};
    const float other_target[3] = {0, 1, 0};

    assert(!track_optical_memory_step(&memory, 1000, false, false, target));
    assert(!track_optical_memory_step(&memory, 2000, true, false, target));
    assert(!track_optical_memory_step(&memory, 3000, false, false, target));
    assert(!track_optical_memory_step(&memory, 4000, true, true, target));

    const uint64_t hidden_at = 5000;
    for (uint64_t elapsed = 0; elapsed <= TRACK_OPTICAL_OCCLUSION_US; elapsed += 5000) {
        const uint64_t now = hidden_at + elapsed;
        const bool holding = track_optical_memory_step(&memory, now, false, false, other_target);
        assert(holding == (elapsed < TRACK_OPTICAL_OCCLUSION_US));
        const bool scanning = track_optical_scan_step(&scan, now, false, !holding, 0, 0,
                                                       &wheel, &hold_speed);
        assert(scanning == !holding);
        assert(memory.target_world[0] == 1 && memory.target_world[1] == 0);
    }
    assert(hold_speed && wheel.wheel_cmd_rps > 0);
    assert(!track_optical_memory_step(&memory, 3100000, false, false, other_target));

    /* A new detection replaces the saved direction and starts a fresh window upon loss. */
    assert(!track_optical_memory_step(&memory, 3200000, true, true, target));
    assert(track_optical_memory_step(&memory, 3300000, false, false, target));
    assert(!track_optical_memory_step(&memory, 3400000, true, true, other_target));
    assert(!track_optical_scan_step(&scan, 3400000, true, false, 0, 0, &wheel, &hold_speed));
    assert(track_optical_memory_step(&memory, 3500000, false, false, target));
    assert(track_optical_memory_step(&memory, 6499999, false, false, target));
    assert(!track_optical_memory_step(&memory, 6500000, false, false, target));
    assert(memory.target_world[0] == 0 && memory.target_world[1] == 1);

    /* Rotate the body away from the hidden target and check that the IMU yields a correction. */
    const float attitude[3] = {0, 0, 1.4f}, aim[3] = {0};
    float q[4], error[3];
    cc3_quat_from_euler(attitude, q);
    track_ray_error(q, memory.target_world, aim, error);
    assert(fabsf(error[2] - (TRACK_RAD_PER_REV / 4.0f - attitude[2])) < 0.0001f);
    puts("PASS: held direction, 3-second search transition, and reacquisition");
    return 0;
}
