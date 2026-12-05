#pragma once

#include <stdbool.h>
#include "cube_core.h"

enum {
    WHEEL_AXIS_X = 0,
    WHEEL_AXIS_Y,
    WHEEL_AXIS_Z,
    WHEEL_AXIS_COUNT
};

#ifdef CUBE_TRACK_LIVE
void wheel_track_feedforward(const float torque_nm[3]);
#ifdef CUBE_TRACK_HORIZONTAL_ONLY
void wheel_track_hold_speed(unsigned axis, float kd_scale);
#endif
#define TRACK_RAD_PER_REV 6.28318530718f
#define TRACK_COMMAND_REV_S 50.0f
#define TRACK_WHEEL_LIMIT_REV_S 100.0f
#define TRACK_WHEEL_CUTOFF_REV_S (7000.f / 60.0f)
#define TRACK_WHEEL_ACCEL_REV_S2 25.0f
#define TRACK_WHEEL_TORQUE_NM 0.245f
#define BENCH_WHEEL_MAX_TORQUE_NM 1.40f
#define TRACK_BODY_CUTOFF_REV_S 0.05f
#define BENCH_BODY_RATE_CUTOFF_RAD_S 0.15f /* Manual and dedicated gimbal tests. */
#endif

#ifdef CUBE_WHEEL_MANUAL
#define MANUAL_WHEEL_MAX_RPM 3000.0f
#define MANUAL_WHEEL_MAX_NM BENCH_WHEEL_MAX_TORQUE_NM
#endif

typedef struct {
    float vel_rps;     /* Angular velocity in rad/s, in core convention. */
    float torque_nm;
    float vbat_v;
    float position_rev;
    float temp_c;
    float iq_a;
    uint64_t feedback_us;
    uint8_t moteus_mode;
    uint8_t moteus_fault;
    bool valid;        /* Recent, complete feedback without motor fault. */
} wheel_state_t;

int wheel_init(void);
#ifdef CUBE_WHEEL_MANUAL
void wheel_manual_select(unsigned axis, float feedforward_nm);
#endif
#ifdef CUBE_GIMBAL_TEST
#define GIMBAL_SPIN_TARGET_RPM 200.0f
#define GIMBAL_TORQUE_SPEED_LIMIT_REV_S 0.2f /* 12 rpm */
#define GIMBAL_LOW_SPEED_CUTOFF_RAD_S 1.5707963f /* 15 rpm */
#define GIMBAL_XYZ_SPEED_LIMIT_REV_S 100.0f /* 6000 rpm */
#define GIMBAL_XYZ_COMMAND_LIMIT_REV_S 25.0f /* 1500 rpm */
void wheel_gimbal_torque(unsigned axis, bool active, float torque_nm);
void wheel_gimbal_select_xyz(float speed_limit_rev_s);
void wheel_gimbal_position(unsigned axis, float position_rev, float feedforward_nm, float velocity_limit);
void wheel_gimbal_velocity(unsigned axis, float feedforward_nm, float velocity_limit, float accel_limit);
#endif

/* Update all wheels together. Commands and states use XYZ order. */
void wheels_update(
    const cc_out_t commands[WHEEL_AXIS_COUNT],
    wheel_state_t states[WHEEL_AXIS_COUNT]);

/* Compatibility with the existing single-axis firmware. */
wheel_state_t wheel_update(const cc_out_t *command);
