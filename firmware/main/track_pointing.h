#pragma once

#include "wheel.h"
#include "cube_core3.h"

#ifdef CUBE_TRACK_HORIZONTAL_ONLY
typedef struct {
    uint64_t end_us, next_us, hold_started_us, speed_latched_us;
    float torque_nm;
    int band_direction;
    unsigned band_pulses;
    bool band_pulse_pending;
    float band_start_error, band_torque_nm, band_strength;
    bool braking;
    float locked_speed_rps;
} track_horizontal_pulse_t;

typedef struct {
    uint64_t missing_since_us, last_step_us, plateau_since_us, setpoint_since_us;
    uint64_t descent_step_since_us;
    float speed_reference_rad_s;
    unsigned descent_step;
} track_optical_scan_t;

typedef struct {
    uint64_t lost_since_us;
    float target_world[3];
    bool aligned;
} track_optical_memory_t;

typedef struct {
    uint64_t aligned_since_us, last_update_us;
} track_optical_unload_t;

typedef struct {
    float min_torque_nm, nominal_max_torque_nm;
    float initial_boost_nm, initial_scale, initial_min_torque_nm;
    float boost_step_nm, max_torque_nm;
} track_optical_pulse_tuning_t;

#define TRACK_HORIZONTAL_WHEEL_LIMIT_REV_S 100.0f  /* 6000 rpm */
#define TRACK_POINT_HOLD_RAD (TRACK_RAD_PER_REV / 360.0f)  /* 1 degree */
#define TRACK_POINT_AXIS_HOLD_RAD (2.0f * TRACK_RAD_PER_REV / 360.0f)
#define TRACK_POINT_SETTLED_RATE_RAD_S 0.015f  /* approx. 0.86 deg/s */
#define TRACK_OPTICAL_OCCLUSION_US 3000000u
bool track_optical_memory_step(track_optical_memory_t *memory, uint64_t now, bool visible,
                               bool aligned, const float target_world[3]);
bool track_optical_scan_step(track_optical_scan_t *scan, uint64_t now, bool target_visible,
                             bool can_move, float yaw_rate_rad_s, float wheel_speed_rad_s,
                             cc_out_t *wheel, bool *hold_speed);
bool track_horizontal_hold_speed(track_horizontal_pulse_t *pulse, uint64_t now, bool target_visible, float error,
                                 const wheel_state_t *wheel, cc_out_t *out);
void track_optical_unload_step(track_optical_unload_t *unload, uint64_t now, bool both_in_band,
                               track_horizontal_pulse_t pulses[WHEEL_AXIS_COUNT], cc3_out_t *out);
float track_horizontal_pulse(track_horizontal_pulse_t *pulse, uint64_t now,
                             uint64_t observation_us, float error, float body_rate,
                             const track_optical_pulse_tuning_t *tuning);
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
