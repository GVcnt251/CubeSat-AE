#pragma once

#include "wheel.h"
#include "cube_core3.h"

#ifdef CUBE_TRACK_HORIZONTAL_ONLY
typedef struct {
    uint64_t end_us, next_us, band_since_us, hold_started_us, speed_latched_us;
    float torque_nm;
    int band_direction;
    bool holding;
    float locked_speed_rps;
} track_horizontal_pulse_t;

typedef struct {
    uint64_t missing_since_us, last_step_us, plateau_since_us, peak_since_us;
    float speed_reference_rad_s;
    bool stepping_to_zero;
} track_optical_scan_t;

#define TRACK_HORIZONTAL_WHEEL_LIMIT_REV_S 50.0f  /* 3000 rpm */
#define TRACK_POINT_HOLD_RAD (TRACK_RAD_PER_REV / 360.0f)  /* 1 degree */
bool track_optical_scan_step(track_optical_scan_t *scan, uint64_t now, bool target_visible,
                             bool can_move, float yaw_rate_rad_s, float wheel_speed_rad_s,
                             cc_out_t *wheel, bool *hold_speed);
bool track_horizontal_hold_speed(track_horizontal_pulse_t *pulse, uint64_t now, bool hold_requested,
                                 const wheel_state_t *wheel, cc_out_t *out);
float track_horizontal_pulse(track_horizontal_pulse_t *pulse, uint64_t now,
                             uint64_t observation_us, float error, float body_rate,
                             float min_torque_nm, float max_torque_nm);
#endif

typedef struct {
    uint64_t yaw_pulse_end_us;
    unsigned scan_yaw_axis;
    bool unloading_yaw;
    float saturated_s;
    float unload_reverse_rad;
    float speed_rev_s[WHEEL_AXIS_COUNT];
    float feedforward_nm[3];
    float stalled_s[3];
} track_drive_t;

typedef struct {
    float down_at_start[3], direction;
    uint64_t start_us;
} track_scan_t;

void track_yaw_start_pulse(track_drive_t *drive, uint64_t now);
void track_yaw_pulse_step(track_drive_t *drive, uint64_t now, bool searching,
                          const track_scan_t *scan, const float gyro[3], unsigned axis_mask);

void track_scan_start(track_scan_t *scan, const float q[4], uint64_t now);
void track_scan_rate(track_scan_t *scan, const float q[4], uint64_t now, float body_rate[3]);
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
