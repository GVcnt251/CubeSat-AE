#pragma once

#include "wheel.h"
#include "cube_core3.h"

typedef struct {
    float speed_rev_s[WHEEL_AXIS_COUNT];
    float feedforward_nm[3];
    float stalled_s[3];
} track_drive_t;

typedef struct {
    float down_at_start[3], direction;
    uint64_t start_us;
} track_scan_t;

void track_scan_start(track_scan_t *scan, const float q[4], uint64_t now);
void track_scan_rate(track_scan_t *scan, const float q[4], uint64_t now, const float wheel_rev_s[3], const float gyro[3], float body_rate[3]);
void track_ray_error(const float q[4], const float target_world[3], const float aim[3], float error[3]);
void track_drive_start(track_drive_t *drive, const wheel_state_t wheels[WHEEL_AXIS_COUNT]);
float track_pointing_rate(float error_rad);
bool track_body_rate_ok(float rate_rad_s);
typedef enum { TRACK_SCAN, TRACK_POINT, TRACK_HOLD, TRACK_DAMP, TRACK_RATE_FAULT } track_action_t;
typedef struct {
    track_action_t previous;
    uint64_t lost_us, fast_us;
    float hold_q[4];
    bool hold_until_visible, resume_scan;
} track_recovery_t;
track_action_t track_recovery_step(track_recovery_t *state, uint64_t now, bool visible,
                                   const float q[4], const float rate[3]);

/* Body rate feedback drives the three wheels independently. */
void track_drive_step(track_drive_t *drive, unsigned axis_mask, unsigned correction_mask, bool searching,
                      const float requested_rad_s[3], const float body_rad_s[3],
                      const wheel_state_t wheels[3], float dt, cc3_out_t *out);
