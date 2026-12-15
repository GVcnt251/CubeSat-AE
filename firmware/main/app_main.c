/*
 * app_main.c - liga o nÃºcleo de controlo (core/) ao hardware.
 *
 *   control_task  200 Hz, nÃºcleo 1, prioridade 20 : IMU -> cc3_step_with_imu -> roda (moteus)
 *   camera_task   ~20 fps, nÃºcleo 0               : cÃ¢mara -> cc_detect -> cc3_on_detection
 *   comms_task    200 Hz, nÃºcleo 0                : UDP (TC in, TM out)
 *
 * Nada de lÃ³gica de controlo aqui: estÃ¡ toda em core/, igual ao simulador (SIL).
 */
#include <string.h>
#include <math.h>
#include <stdio.h>
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "app.h"
#include "battery.h"
#include "board.h"
#include "camera.h"
#include "comms.h"
#include "imu.h"
#include "manual_wheel.h"
#include "bench_trace.h"
#include "track_pointing.h"
#include "wheel.h"
#include "esp_err.h"

static const char *TAG = "cube";

cc3_t g_core;
SemaphoreHandle_t g_core_mtx;

static bool s_imu_ok;

#ifdef CUBE_TRACK_LIVE
#if !defined(CONFIG_CUBE_REAL_WHEEL_READ_ONLY) || defined(CONFIG_CUBE_WHEEL_FAKE) || defined(CUBE_TRACK_PROBE)
#error "Live TRACK must be the only real-wheel actuation path"
#endif
_Static_assert(CUBE_TRACK_LIVE_AXES > 0 && CUBE_TRACK_LIVE_AXES <= 7, "Invalid TRACK axis mask");
_Static_assert(CUBE_TRACK_LIVE_AXES != 7 || (CONFIG_CUBE_MOTEUS_ID_X && CONFIG_CUBE_MOTEUS_ID_Y),
               "Three-axis TRACK requires configured X and Y motor IDs in sdkconfig");
#ifdef CUBE_TRACK_HORIZONTAL_ONLY
static track_horizontal_pulse_t s_horizontal_pulse[WHEEL_AXIS_COUNT];
static track_optical_scan_t s_optical_scan;
static track_optical_memory_t s_optical_memory;
/* Independent of the original wheel-speed latch and short optical occlusion. */
typedef struct {
    uint64_t centred_us, away_us;
    float q[4];
    bool ready, active;
} attitude_return_t;
static attitude_return_t s_return;

/* Only an acquisition from a scan can arm this short return. Keep it
 * separate from the five-second lock and the ordinary pointing loop. */
typedef struct {
    bool scanning, armed, retracing;
    uint64_t frame_us;
    float q[4];
} step_return_t;
static step_return_t s_step;
#define STEP_HANDOVER_RAD_S 0.120f  /* same as optical scan pause */

static bool step_return_update(uint64_t now, bool visible, bool aligned, float error[3])
{
    if (visible) {
        const float peak = fmaxf(fabsf(g_core.rate[WHEEL_AXIS_Y]), fabsf(g_core.rate[WHEEL_AXIS_Z]));
        if (s_step.retracing && peak <= STEP_HANDOVER_RAD_S) {
            /* A slow reacquisition hands over even at the edge of the frame.
             * A fast glimpse instead refreshes the exposure reference below. */
            memset(s_horizontal_pulse, 0, sizeof s_horizontal_pulse);
            s_step = (step_return_t){0};
            return false;
        }
        if (!s_step.scanning && !s_step.armed) return false;
        if (s_step.scanning) {
            s_step.scanning = false;
            s_step.armed = peak > STEP_HANDOVER_RAD_S;
        }
        if (aligned && peak <= TRACK_POINT_SETTLED_RATE_RAD_S) s_step.armed = false;
        if (!s_step.armed || s_step.frame_us == g_core.last_cam) return false;
        /* Use the last IMU sample at or before exposure, not at delivery. */
        for (unsigned j = 0; j < g_core.count; ++j) {
            unsigned k = (g_core.head + CC_HIST - 1u - j) % CC_HIST;
            if (g_core.hist_t[k] > g_core.last_capture) continue;
            memcpy(s_step.q, g_core.hist_q[k], sizeof s_step.q);
            s_step.frame_us = g_core.last_cam;
            return false;
        }
        s_step = (step_return_t){0};
        return false;
    }
    if (!s_step.armed) return false;
    if (now - s_step.frame_us >= TRACK_OPTICAL_OCCLUSION_US) {
        s_step = (step_return_t){0};
        memset(s_horizontal_pulse, 0, sizeof s_horizontal_pulse);
        return false;
    }
    if (!s_step.retracing) {
        memset(s_horizontal_pulse, 0, sizeof s_horizontal_pulse);
        s_step.retracing = true;
    }
    cc3_rotation_error(g_core.q, s_step.q, error);
    return true;
}

static bool attitude_return_step(uint64_t now, bool aligned, const float q[4],
                                 float error[3])
{
    if (aligned) {
        s_return.away_us = 0;
        s_return.active = false;
        if (!s_return.centred_us) s_return.centred_us = now;
        if (now - s_return.centred_us >= 5000000ULL) s_return.ready = true;
        if (s_return.ready) memcpy(s_return.q, q, sizeof s_return.q);
        return false;
    }
    s_return.centred_us = 0;
    if (!s_return.ready) return false;
    if (!s_return.away_us) s_return.away_us = now;
    if (now - s_return.away_us >= 15000000ULL) {
        s_return = (attitude_return_t){0};
        return false;
    }
    float delta[3];
    cc3_rotation_error(q, s_return.q, delta);
    /* A 25 degree disturbance crosses this threshold on either axis.
     * Small displacements stay under the original visual controller. */
    const float peak = fmaxf(fabsf(delta[WHEEL_AXIS_Y]), fabsf(delta[WHEEL_AXIS_Z]));
    if (peak >= 10.0f * TRACK_RAD_PER_REV / 360.0f) s_return.active = true;
    if (!s_return.active) return false;
    memcpy(error, delta, sizeof delta);
    return true;
}
static track_optical_unload_t s_optical_unload;
#define TRACK_LIVE_LEASE_US 1200000u
static const track_optical_pulse_tuning_t s_optical_pulse_tuning[WHEEL_AXIS_COUNT] = {
    [WHEEL_AXIS_Y] = {
        .min_torque_nm = 0.020f, .nominal_max_torque_nm = 0.075f, .initial_scale = 1.0f,
        .boost_step_nm = 0.005f, .max_torque_nm = 0.075f,
    },
    [WHEEL_AXIS_Z] = {
        .min_torque_nm = 0.01575f, .nominal_max_torque_nm = 0.0495f,
        .initial_boost_nm = 0.018f, .initial_scale = 2.0f, .initial_min_torque_nm = 0.10125f,
        .boost_step_nm = 0.045f, .max_torque_nm = 0.450f,
    },
};
#else
#define TRACK_LIVE_LEASE_US 450000u
#endif
static uint64_t s_live_lease_until;
static uint64_t s_live_stop_until;
static unsigned s_live_stop_axes;
static bool s_live_started;
static track_recovery_t s_recovery;
static uint64_t s_live_drive_us;
static track_drive_t s_live_drive;
static const char *s_live_stop_reason = "";
static track_scan_t s_track_scan;
enum yaw_phase { YAW_CHARGE, YAW_RELEASE, YAW_GUIDE };
static struct {
    enum yaw_phase phase;
    uint64_t since_us, settled_us;
    float travel_rad;
} s_yaw_cycle;
#ifdef CUBE_WHEEL_MANUAL
bool track_live_busy(void)
{
    return s_live_lease_until || s_live_stop_until;
}
#endif
#ifdef CUBE_GIMBAL_TEST
#define GIMBAL_SPIN_OVERSPEED_US 90000u
#define GIMBAL_SPIN_RAMP_US 10000000u
#define GIMBAL_SPIN_HOLD_US 5000000u
#define GIMBAL_SPIN_700_RAMP_US 24000000u
#define GIMBAL_SPIN_1500_RAMP_US 30000000u
#define GIMBAL_SPIN_5000_RAMP_US 50000000u
#define GIMBAL_SPIN_5000_X_RAMP_US (GIMBAL_SPIN_5000_RAMP_US / 4u)
#define GIMBAL_XYZ_AXES ((1u << WHEEL_AXIS_COUNT) - 1u)
#define GIMBAL_XYZ_TORQUE_NM 0.055f
#define GIMBAL_XYZ_DURATION_US 10000000u
#define GIMBAL_XYZ_BODY_RATE_RAD_S 0.055f
#define GIMBAL_XYZ_BODY_TRAVEL_RAD 0.9599311f /* 55 degrees */
#define GIMBAL_XYZ_DEFAULT_STEP_RPM 45u
#define GIMBAL_XYZ_TURN_RATE_RAD_S 0.0837758f /* 4.8 degrees/s */
#define GIMBAL_XYZ_TURN_GOAL_RAD 0.4363323f /* 25 degrees */
#define GIMBAL_XYZ_TURN_AUX_RPM 120.0f
#define GIMBAL_XYZ_TURN_MAIN_TORQUE_NM 0.10f
#define GIMBAL_XYZ_TURN_AUX_TORQUE_NM 0.035f
#define GIMBAL_XYZ_2000_DURATION_US 4000000u
#define GIMBAL_XYZ_2000_REFERENCE_RPM 2000.0f
#define GIMBAL_XYZ_2000_CUTOFF_RPM 2200.0f
#define GIMBAL_XYZ_2000_TORQUE_NM 0.10f
#define GIMBAL_XYZ_2000_SLEW_RPM_S 570.0f
#define GIMBAL_X_GOAL_RAD 0.34906585f /* 20 degrees */
#define GIMBAL_X_TOLERANCE_RAD 0.03490659f /* 2 degrees */
#define GIMBAL_X_RELEASE_RATE_RAD_S 0.01221730f /* 0.7 degrees/s */
#define GIMBAL_X_TRAVEL_RAD 0.52359878f /* 30 degrees */
#define GIMBAL_X_MAX_RATE_RAD_S 0.06981317f /* 4 degrees/s */
#define GIMBAL_X_WHEEL_MAX_REV_S 5.0f /* 300 rpm */
#define GIMBAL_X_WHEEL_CUTOFF_RAD_S 39.793507f /* 380 rpm */
#define GIMBAL_X_RELEASE_WHEEL_RAD_S 1.5707963f /* 15 rpm */
#define GIMBAL_X_STEP_MAX_TORQUE_NM 0.40f
#define GIMBAL_X_RAMP_MAX_TORQUE_NM 0.065f
#define GIMBAL_X_START_STEP_RPM 116.0f
#define GIMBAL_X_MAX_STEP_RPM 190.0f
#define GIMBAL_X_RAMP_BODY_RATE_RAD_S 0.10471976f /* 6 degrees/s */
#define GIMBAL_X_STOP_ACCEL_REV_S2 0.95f
#define GIMBAL_X_STEP_US 125000u
#define GIMBAL_X_RAMP_TIMEOUT_US 8500000u
#define GIMBAL_X_TIMEOUT_US 55000000u
#define GIMBAL_X_HOLD_US 5000000u
static uint64_t s_gimbal_test_start;
static uint64_t s_gimbal_test_end;
static unsigned s_gimbal_axis;
static gimbal_test_profile_t s_gimbal_profile;
static bool s_gimbal_external_cutoff;
static bool s_gimbal_external_cutoff_used;
static uint32_t s_gimbal_spin_ramp_us;
static bool s_gimbal_spin_step;
static bool s_gimbal_ignore_angle;
static float s_gimbal_spin_target_rpm;
static float s_gimbal_initial_angle;
static float s_gimbal_integrated_angle;
static float s_gimbal_xyz_travel_rad;
static float s_gimbal_xyz_step_rad_s;
static float s_gimbal_xyz_turn_slew_rpm_s;
static float s_gimbal_xyz_peak_rpm[WHEEL_AXIS_COUNT];
static float s_gimbal_xyz_peak_torque[WHEEL_AXIS_COUNT];
static uint64_t s_gimbal_previous_us;
static uint64_t s_gimbal_overspeed_since;
static float s_gimbal_spin_reference_rpm;
static float s_gimbal_spin_measured_rpm;
static float s_gimbal_spin_travel;
static float s_gimbal_initial_position;
static float s_gimbal_last_torque;
static float s_gimbal_max_torque;
static float s_gimbal_x_start_q[4];
static float s_gimbal_x_goal;
static uint64_t s_gimbal_x_hold_since;
static uint64_t s_gimbal_x_next_step;
static uint64_t s_gimbal_x_ramp_start;
static uint64_t s_gimbal_x_stall_since;
static unsigned s_gimbal_x_stalls;
static float s_gimbal_x_previous_error;
static bool s_gimbal_x_recheck_progress;
static float s_gimbal_x_step_rpm;
static float s_gimbal_x_wheel_reference;
static const char *s_gimbal_x_release_reason;
static char s_gimbal_result[GIMBAL_TEST_RESULT_SIZE] = "none";
#endif
typedef struct {
    uint64_t us;
    float position;
} track_encoder_point_t;
static track_encoder_point_t s_z_points[4];
static unsigned s_z_count;
static float s_z_encoder_rpm;
static float s_z_window_rpm;

static void track_live_sample_encoder(const wheel_state_t *z)
{
    if (!z->valid || !isfinite(z->position_rev)) return;
    const track_encoder_point_t point = {z->feedback_us, z->position_rev};
    if (s_z_count && point.us <= s_z_points[(s_z_count - 1) % 4].us) return;
    if (s_z_count) {
        const track_encoder_point_t previous = s_z_points[(s_z_count - 1) % 4];
        const uint64_t interval = point.us - previous.us;
        if (interval >= 5000 && interval <= 50000) {
            s_z_encoder_rpm = 60000000.0f * (point.position - previous.position) / (float)interval;
        }
    }
    if (s_z_count >= 3) {
        const track_encoder_point_t first = s_z_points[(s_z_count - 3) % 4];
        const uint64_t interval = point.us - first.us;
        if (interval >= 20000 && interval <= 100000) {
            s_z_window_rpm = 60000000.0f * (point.position - first.position) / (float)interval;
        }
    }
    s_z_points[s_z_count++ % 4] = point;
}


static bool track_live_camera_fresh(uint64_t now)
{
    return camera_last_frame_us && now >= camera_last_frame_us &&
           now - camera_last_frame_us < 500000;
}

const char *track_live_stop_reason(void)
{
    return s_live_stop_reason;
}

#ifndef CUBE_TRACK_HORIZONTAL_ONLY
static void track_live_drive(uint64_t now, bool searching, const float requested_rate[3],
                             const wheel_state_t wheels[WHEEL_AXIS_COUNT], cc3_out_t *out)
{
    const float dt = (now - s_live_drive_us) * 1.0e-6f;
    s_live_drive_us = now;
    track_drive_step(&s_live_drive, CUBE_TRACK_LIVE_AXES, CUBE_TRACK_LIVE_AXES, searching, requested_rate,
                     g_core.rate, wheels, dt, out);
    track_yaw_pulse_step(&s_live_drive, now, searching, &s_track_scan, g_core.rate, CUBE_TRACK_LIVE_AXES);
    wheel_track_feedforward(s_live_drive.feedforward_nm);
    for (unsigned i = 0; i < WHEEL_AXIS_COUNT; ++i) {
        g_core.tlm.axis[i].wheel_cmd_rps = out->axis[i].wheel_cmd_rps;
#ifdef CUBE_BENCH_TRACE
        bench_trace_torque(i, s_live_drive.feedforward_nm[i]);
#endif
    }
}

static const char *track_live_scan(uint64_t now, const wheel_state_t wheels[WHEEL_AXIS_COUNT], cc3_out_t *out)
{
    float body_rate[3];
    unsigned yaw_axis = 0;
    for (unsigned i = 1; i < WHEEL_AXIS_COUNT; ++i)
        if (fabsf(s_track_scan.down_at_start[i]) > fabsf(s_track_scan.down_at_start[yaw_axis]))
            yaw_axis = i;
    if (!(CUBE_TRACK_LIVE_AXES & (1u << yaw_axis))) return "yaw_axis";
    const float dt = fminf(0.025f, (now - s_live_drive_us) * 1.0e-6f);
    const float vertical[3] = {0, 0, 1};
    const float inv[4] = {g_core.q[0], -g_core.q[1], -g_core.q[2], -g_core.q[3]};
    float down[3];
    cc3_rotate(inv, vertical, down);
    float yaw_rate = 0;
    for (unsigned i = 0; i < 3; ++i) yaw_rate += down[i] * g_core.rate[i];
    s_yaw_cycle.travel_rad += yaw_rate * dt;
    const float measured = wheels[yaw_axis].vel_rps / TRACK_RAD_PER_REV;
    const float plateau = copysignf(8.0f, s_track_scan.down_at_start[yaw_axis]);
    float previous_speed[WHEEL_AXIS_COUNT];
    memcpy(previous_speed, s_live_drive.speed_rev_s, sizeof previous_speed);
    if (s_yaw_cycle.phase == YAW_CHARGE) {
        bool settled = fabsf(yaw_rate) < 0.035f;
        for (unsigned i = 0; i < WHEEL_AXIS_COUNT; ++i) {
            if (!(CUBE_TRACK_LIVE_AXES & (1u << i))) continue;
            const float target = i == yaw_axis ? plateau : 1.0f;
            settled = settled && fabsf(wheels[i].vel_rps / TRACK_RAD_PER_REV - target) < 0.35f;
        }
        if (!settled)
            s_yaw_cycle.settled_us = 0;
        else if (!s_yaw_cycle.settled_us) s_yaw_cycle.settled_us = now;
        if (s_yaw_cycle.settled_us && now - s_yaw_cycle.settled_us >= 200000) {
            s_yaw_cycle.phase = YAW_RELEASE;
            s_yaw_cycle.since_us = now;
            s_yaw_cycle.settled_us = 0;
        } else if (now - s_yaw_cycle.since_us > 20000000) return "yaw_plateau";
    } else if (s_yaw_cycle.phase == YAW_RELEASE) {
        if (fabsf(yaw_rate) >= 0.045f || fabsf(measured) < 0.5f ||
            now - s_yaw_cycle.since_us >= 400000) {
            s_yaw_cycle.phase = YAW_GUIDE;
            s_yaw_cycle.since_us = now;
            s_live_drive.speed_rev_s[yaw_axis] = measured;
        }
    } else {
        if (fabsf(yaw_rate) >= 0.02f) s_yaw_cycle.settled_us = 0;
        else if (!s_yaw_cycle.settled_us) s_yaw_cycle.settled_us = now;
        if (s_yaw_cycle.settled_us && now - s_yaw_cycle.settled_us >= 500000) {
            if (s_yaw_cycle.travel_rad < 0.0174533f) return "yaw_no_progress";
            s_yaw_cycle.phase = YAW_CHARGE;
            s_yaw_cycle.since_us = now;
            s_yaw_cycle.settled_us = 0;
            s_yaw_cycle.travel_rad = 0;
        }
    }
    /* Keep ordinary rate feedback for tilt and guided yaw. The charge/release
     * cycle handles wheel momentum in SEARCH. */
    s_live_drive.scan_yaw_axis = WHEEL_AXIS_COUNT;
    track_scan_rate(&s_track_scan, g_core.q, now, body_rate);
    g_core.trk = CC_TRK_SEARCH;
    for (unsigned i = 0; i < WHEEL_AXIS_COUNT; ++i) g_core.tlm.axis[i].trk = CC_TRK_SEARCH;
    if (s_yaw_cycle.phase != YAW_GUIDE) body_rate[yaw_axis] = g_core.rate[yaw_axis];
    track_live_drive(now, false, body_rate, wheels, out);
    for (unsigned i = 0; i < WHEEL_AXIS_COUNT; ++i) {
        if (!(CUBE_TRACK_LIVE_AXES & (1u << i)) || s_yaw_cycle.phase == YAW_GUIDE ||
            (s_yaw_cycle.phase == YAW_RELEASE && i != yaw_axis)) continue;
        cc_out_t command = {0};
        if (s_yaw_cycle.phase == YAW_CHARGE) {
            const float step = dt * 2.0f;
            const float target = i == yaw_axis ? plateau : 1.0f;
            const float speed = previous_speed[i] + fmaxf(-step, fminf(step, target - previous_speed[i]));
            s_live_drive.speed_rev_s[i] = speed;
            command = (cc_out_t){.enable = 1, .wheel_cmd_rps = speed * TRACK_RAD_PER_REV,
                .accel_limit_rps2 = 2.0f * TRACK_RAD_PER_REV, .torque_max_nm = TRACK_WHEEL_TORQUE_NM};
        } else {
            s_live_drive.speed_rev_s[yaw_axis] = measured;
        }
        out->axis[i] = command;
        g_core.tlm.axis[i].wheel_cmd_rps = command.wheel_cmd_rps;
    }
    return NULL;
}
#endif

static void track_live_reset_encoder(void)
{
    s_z_count = 0;
    s_z_encoder_rpm = NAN;
    s_z_window_rpm = NAN;
}

#ifdef CUBE_GIMBAL_TEST
bool track_live_gimbal_test(unsigned axis, gimbal_test_profile_t profile, unsigned profile_arg)
{
#ifdef CUBE_WHEEL_MANUAL
    if (manual_wheel_busy()) return false;
#endif
    const uint64_t now = (uint64_t)esp_timer_get_time();
    const bool attitude_x = profile == GIMBAL_ATTITUDE_X;
    unsigned xyz_step_rpm = profile_arg;
    const bool spin_xyz = profile == GIMBAL_SPIN_2000_XYZ;
    const bool xyz = spin_xyz || profile == GIMBAL_ROTATION_XYZ;
    const bool turn_about_x = profile == GIMBAL_ROTATION_XYZ && axis == WHEEL_AXIS_X;
    const bool external_cutoff = profile == GIMBAL_EXTERNAL_CUTOFF_SPIN;
    const bool spin_1500 = profile == GIMBAL_SPIN_1500;
    const bool ignore_angle = profile == GIMBAL_STEP_5000_NO_ANGLE;
    const bool step_5000 = ignore_angle || profile == GIMBAL_STEP_5000;
    const bool spin_5000 = profile == GIMBAL_SPIN_5000 || step_5000;
    const bool fast_spin = spin_5000 || spin_1500 || profile == GIMBAL_SPIN_700;
    if (external_cutoff && s_gimbal_external_cutoff_used) return false;
    if (external_cutoff || fast_spin) profile = GIMBAL_CONTINUOUS_SPIN;
    if (axis != WHEEL_AXIS_X && axis != WHEEL_AXIS_Z) return false;
    if (attitude_x && (axis != WHEEL_AXIS_X || (profile_arg && profile_arg != '+' && profile_arg != '-'))) return false;
    if ((spin_1500 || step_5000) && axis != WHEEL_AXIS_X) return false;
    if (!xyz && !attitude_x && profile != GIMBAL_TORQUE_RAMP && !fast_spin && axis != WHEEL_AXIS_Z) return false;
    const cc_tlm_t *measurement = &g_core.tlm.axis[axis];
    if (g_core.mode != CC_MODE_IDLE || s_live_lease_until || s_live_stop_until ||
        g_core.tlm.imu_status != CC_IMU_OK || g_core.tlm.motor_valid_mask != 7 ||
        !isfinite(measurement->heading) || !isfinite(measurement->rate) ||
        fabsf(measurement->rate) > 0.025f) return false;
    if (xyz) {
        if (xyz_step_rpm == 0) xyz_step_rpm = GIMBAL_XYZ_DEFAULT_STEP_RPM;
        if (xyz_step_rpm < 25 || xyz_step_rpm > 65) return false;
    }
    if (xyz || attitude_x) {
        for (unsigned i = 0; i < WHEEL_AXIS_COUNT; ++i)
            if (!isfinite(g_core.rate[i]) || fabsf(g_core.rate[i]) > 0.025f) return false;
    }
    const cc_cmd_t rate = {.type = CC_CMD_MODE, .a = CC_MODE_RATE};
    float setpoint[3] = {0};
    setpoint[axis] = 0.05235988f;
    if (xyz) setpoint[axis] = turn_about_x ? GIMBAL_XYZ_TURN_RATE_RAD_S : 0.0f;
    if (attitude_x) setpoint[axis] = 0.0f;
    if (!cc3_command_legacy(&g_core, &rate)) return false;
    if (!cc3_command_vector(&g_core, CC_CMD_RATE, setpoint)) {
        const cc_cmd_t idle = {.type = CC_CMD_MODE, .a = CC_MODE_IDLE};
        cc3_command_legacy(&g_core, &idle);
        return false;
    }
    s_gimbal_axis = axis;
    s_gimbal_profile = profile;
    s_gimbal_external_cutoff = external_cutoff;
    if (external_cutoff) s_gimbal_external_cutoff_used = true;
    s_gimbal_spin_ramp_us = spin_5000
        ? (axis == WHEEL_AXIS_X ? GIMBAL_SPIN_5000_X_RAMP_US : GIMBAL_SPIN_5000_RAMP_US)
        : spin_1500 ? GIMBAL_SPIN_1500_RAMP_US : fast_spin ? GIMBAL_SPIN_700_RAMP_US : GIMBAL_SPIN_RAMP_US;
    s_gimbal_spin_step = step_5000;
    s_gimbal_ignore_angle = ignore_angle;
    s_gimbal_spin_target_rpm = spin_5000 ? 5000.0f : spin_1500 ? 1500.0f :
                               fast_spin ? 700.0f : GIMBAL_SPIN_TARGET_RPM;
    s_gimbal_initial_angle = measurement->heading;
    if (attitude_x) {
        memcpy(s_gimbal_x_start_q, g_core.q, sizeof s_gimbal_x_start_q);
        s_gimbal_x_goal = profile_arg == '-' ? -GIMBAL_X_GOAL_RAD : GIMBAL_X_GOAL_RAD;
        s_gimbal_x_hold_since = 0;
        s_gimbal_x_next_step = now;
        s_gimbal_x_ramp_start = 0;
        s_gimbal_x_stall_since = 0;
        s_gimbal_x_stalls = 0;
        s_gimbal_x_previous_error = GIMBAL_X_GOAL_RAD;
        s_gimbal_x_recheck_progress = false;
        s_gimbal_x_step_rpm = GIMBAL_X_START_STEP_RPM;
        s_gimbal_x_wheel_reference = 0.0f;
        s_gimbal_x_release_reason = NULL;
    }
    s_gimbal_integrated_angle = 0.0f;
    s_gimbal_xyz_travel_rad = 0.0f;
    s_gimbal_xyz_step_rad_s = (float)xyz_step_rpm * 0.104719755f;
    s_gimbal_xyz_turn_slew_rpm_s = 10.0f * (float)xyz_step_rpm;
    memset(s_gimbal_xyz_peak_rpm, 0, sizeof s_gimbal_xyz_peak_rpm);
    memset(s_gimbal_xyz_peak_torque, 0, sizeof s_gimbal_xyz_peak_torque);
    s_gimbal_previous_us = now;
    s_gimbal_overspeed_since = 0;
    s_gimbal_spin_reference_rpm = (turn_about_x || spin_xyz) ? 40.0f : 0.0f;
    s_gimbal_spin_measured_rpm = 0.0f;
    s_gimbal_spin_travel = 0.0f;
    s_gimbal_initial_position = NAN;
    s_gimbal_test_start = now;
    s_gimbal_test_end = now + (attitude_x ? GIMBAL_X_TIMEOUT_US : spin_xyz ? GIMBAL_XYZ_2000_DURATION_US :
                             xyz ? GIMBAL_XYZ_DURATION_US : profile == GIMBAL_CONTINUOUS_SPIN ?
                             s_gimbal_spin_ramp_us + GIMBAL_SPIN_HOLD_US : 10000000u);
    s_gimbal_last_torque = 0.0f;
    s_gimbal_max_torque = spin_xyz ? GIMBAL_XYZ_2000_TORQUE_NM :
                         xyz ? GIMBAL_XYZ_TORQUE_NM : spin_5000 ? 0.10f : spin_1500 ? 1.5f : profile == GIMBAL_BREAKAWAY ? 0.05f :
                         profile == GIMBAL_CONTINUOUS_SPIN ? 0.30f : 0.025f;
    s_live_lease_until = now + 450000;
    s_live_started = false;
    track_live_reset_encoder();
    return true;
}

const char *track_live_gimbal_result(void)
{
    return s_gimbal_test_end ? "running" : s_gimbal_result;
}
#endif

bool track_live_request(void)
{
#ifdef CUBE_WHEEL_MANUAL
    if (manual_wheel_busy()) return false;
#endif
    const uint64_t now = (uint64_t)esp_timer_get_time();
    if (g_core.mode != CC_MODE_IDLE || s_live_lease_until || s_live_stop_until ||
        !track_live_camera_fresh(now) || g_core.tlm.imu_status != CC_IMU_OK ||
        g_core.tlm.motor_valid_mask != 7) return false;
    const cc_cmd_t track = {.type = CC_CMD_MODE, .a = CC_MODE_TRACK};
    if (!cc3_command_legacy(&g_core, &track)) return false;
    s_live_lease_until = now + TRACK_LIVE_LEASE_US;
    s_live_started = false;
    s_recovery = (track_recovery_t){0};
    memset(&s_yaw_cycle, 0, sizeof s_yaw_cycle);
    s_yaw_cycle.since_us = now;
    s_live_stop_reason = "";
#ifdef CUBE_TRACK_HORIZONTAL_ONLY
    memset(s_horizontal_pulse, 0, sizeof s_horizontal_pulse);
    s_optical_scan = (track_optical_scan_t){0};
    s_step = (step_return_t){0};
    s_optical_memory = (track_optical_memory_t){0};
    s_return = (attitude_return_t){0};
    s_optical_unload = (track_optical_unload_t){0};
#endif
    s_live_drive_us = now;
    track_scan_start(&s_track_scan, g_core.q, now);
    track_live_reset_encoder();
#ifdef CUBE_BENCH_TRACE
    bench_trace_start(now, BENCH_TRACE_TRACK, 0xff);
#endif
    return true;
}

bool track_live_keepalive(void)
{
    const uint64_t now = (uint64_t)esp_timer_get_time();
    cc_mode_t mode = CC_MODE_TRACK;
#ifdef CUBE_GIMBAL_TEST
    if (s_gimbal_test_end) mode = CC_MODE_RATE;
#endif
    if (g_core.mode != mode || now >= s_live_lease_until) return false;
    s_live_lease_until = now + (mode == CC_MODE_TRACK ? TRACK_LIVE_LEASE_US : 450000u);
#ifdef CUBE_BENCH_TRACE
    bench_trace_keepalive(now);
#endif
    return true;
}

static bool track_live_step(uint64_t now, cc_imu_status_t imu_status,
                            const wheel_state_t wheels[WHEEL_AXIS_COUNT], cc3_out_t *out)
{
#ifdef CUBE_GIMBAL_TEST
    if (s_live_stop_until && s_live_stop_axes == GIMBAL_XYZ_AXES)
        wheel_gimbal_select_xyz(GIMBAL_XYZ_COMMAND_LIMIT_REV_S);
    else
        wheel_gimbal_torque(s_live_stop_until && (s_live_stop_axes & (1u << s_gimbal_axis))
                            ? s_gimbal_axis : WHEEL_AXIS_COUNT, false, 0.0f);
#endif
    if (s_live_lease_until) {
        const char *reason = NULL;
        float optical_error[3] = {0};
#ifdef CUBE_TRACK_HORIZONTAL_ONLY
        bool optical_target_visible = false;
        bool optical_target_aligned = false;
        bool optical_holding = false;
        bool step_damping = false;
        bool returning = false;
        bool optical_scanning = false;
        bool scan_hold_speed = false;
        cc_out_t scan_wheel = {0};
#endif
        if (g_core.target_valid) track_ray_error(g_core.q, g_core.target_world, g_core.aim, optical_error);
        bool gimbal_test = false;
        unsigned axis_mask = CUBE_TRACK_LIVE_AXES;
        unsigned observed_axis = WHEEL_AXIS_Z;
#if defined(CUBE_TRACK_HORIZONTAL_ONLY) && CUBE_TRACK_LIVE_AXES == 2
        observed_axis = WHEEL_AXIS_Y;
#endif
        float angle_change = 0.0f;
#ifdef CUBE_GIMBAL_TEST
        float gimbal_dt = 0.0f;
        const bool spin_1500 = s_gimbal_spin_target_rpm >= 1500.0f;
        const bool spin_5000 = s_gimbal_spin_target_rpm >= 5000.0f;
        const bool fast_spin = s_gimbal_spin_target_rpm >= 700.0f;
        const float spin_sustained_limit_rpm = spin_5000 ? 5200.0f : spin_1500 ? 1575.0f : fast_spin ? 750.0f
            : fmaxf(40.0f, s_gimbal_spin_reference_rpm + 25.0f);
        const float spin_peak_limit_rpm = spin_5000 ? 5500.0f : spin_1500 ? 1650.0f : fast_spin ? 775.0f
            : fmaxf(65.0f, s_gimbal_spin_reference_rpm + 45.0f);
        const float spin_travel_limit_rev = spin_5000
            ? (s_gimbal_spin_step ? 1100.0f : s_gimbal_axis == WHEEL_AXIS_X ? 1000.0f : 2700.0f)
            : spin_1500 ? 535.0f : fast_spin ? 210.0f : 40.0f;
        gimbal_test = s_gimbal_test_end != 0;
        const bool attitude_x = gimbal_test && s_gimbal_profile == GIMBAL_ATTITUDE_X;
        const bool spin_xyz = gimbal_test && s_gimbal_profile == GIMBAL_SPIN_2000_XYZ;
        const bool xyz = spin_xyz || (gimbal_test && s_gimbal_profile == GIMBAL_ROTATION_XYZ);
        const bool turn_about_x = xyz && !spin_xyz && s_gimbal_axis == WHEEL_AXIS_X;
        float xyz_body_speed = 0.0f;
        float attitude_travel = 0.0f;
        if (gimbal_test) {
            observed_axis = s_gimbal_axis;
            axis_mask = xyz ? GIMBAL_XYZ_AXES : 1u << observed_axis;
            if (!isfinite(s_gimbal_initial_position) && wheels[observed_axis].valid)
                s_gimbal_initial_position = wheels[observed_axis].position_rev;
            angle_change = remainderf(g_core.tlm.axis[observed_axis].heading - s_gimbal_initial_angle,
                                       6.2831853f);
            if (attitude_x) {
                /* The relative quaternion gives the rotation about the starting body X axis. */
                const float *q0 = s_gimbal_x_start_q;
                const float *q = g_core.q;
                const float w = q0[0]*q[0] + q0[1]*q[1] + q0[2]*q[2] + q0[3]*q[3];
                const float x = q0[0]*q[1] - q0[1]*q[0] - q0[2]*q[3] + q0[3]*q[2];
                angle_change = remainderf(2.0f * atan2f(x, w), 6.2831853f);
                attitude_travel = 2.0f * acosf(fminf(1.0f, fabsf(w)));
            }
            if (xyz || s_gimbal_profile == GIMBAL_CONTINUOUS_SPIN) {
                gimbal_dt = fminf(0.025f, (float)(now - s_gimbal_previous_us) * 1.0e-6f);
                s_gimbal_previous_us = now;
            }
            if (xyz) {
                float rate_sq = 0.0f;
                for (unsigned i = 0; i < WHEEL_AXIS_COUNT; ++i) {
                    rate_sq += g_core.rate[i] * g_core.rate[i];
                    if (wheels[i].valid) {
                        s_gimbal_xyz_peak_rpm[i] = fmaxf(s_gimbal_xyz_peak_rpm[i], fabsf(wheels[i].vel_rps) * 9.5492966f);
                        s_gimbal_xyz_peak_torque[i] = fmaxf(s_gimbal_xyz_peak_torque[i], fabsf(wheels[i].torque_nm));
                    }
                }
                xyz_body_speed = sqrtf(rate_sq);
                s_gimbal_xyz_travel_rad += gimbal_dt * xyz_body_speed;
                angle_change = s_gimbal_xyz_travel_rad;
                if (turn_about_x)
                    s_gimbal_integrated_angle += gimbal_dt * g_core.rate[WHEEL_AXIS_X];
            } else if (s_gimbal_profile == GIMBAL_CONTINUOUS_SPIN) {
                s_gimbal_integrated_angle += gimbal_dt * g_core.rate[observed_axis];
                angle_change = s_gimbal_integrated_angle;
            }
        }
#endif
        track_live_sample_encoder(&wheels[observed_axis]);
#ifdef CUBE_GIMBAL_TEST
        if (gimbal_test && s_gimbal_profile == GIMBAL_CONTINUOUS_SPIN && !s_gimbal_external_cutoff) {
            if (fabsf(s_z_window_rpm) >= spin_sustained_limit_rpm) {
                if (!s_gimbal_overspeed_since) s_gimbal_overspeed_since = now;
            } else {
                s_gimbal_overspeed_since = 0;
            }
        }
#endif
        const cc_mode_t expected_mode = gimbal_test ? CC_MODE_RATE : CC_MODE_TRACK;
        if (g_core.mode != expected_mode) reason = "idle";
        else if (now >= s_live_lease_until) reason = "link";
        else if (imu_status != CC_IMU_OK) reason = "imu";
#ifndef CUBE_TRACK_HORIZONTAL_ONLY
        else if (!gimbal_test && !track_live_camera_fresh(now)) reason = "camera";
#endif
#ifdef CUBE_GIMBAL_TEST
        else if (gimbal_test && !attitude_x && now >= s_gimbal_test_end) reason = "duration";
        else if (gimbal_test && !isfinite(angle_change)) reason = "angle_invalid";
        else if (turn_about_x && s_gimbal_integrated_angle >= GIMBAL_XYZ_TURN_GOAL_RAD)
            reason = "turn_complete";
        else if (attitude_x && attitude_travel > GIMBAL_X_TRAVEL_RAD) reason = "angle_limit";
        else if (gimbal_test && !s_gimbal_ignore_angle &&
                 !attitude_x && (xyz ? angle_change > GIMBAL_XYZ_BODY_TRAVEL_RAD :
                  s_gimbal_profile == GIMBAL_CONTINUOUS_SPIN ? fabsf(angle_change) > 0.122173f :
                  angle_change < -0.0174533f || angle_change > 0.0872665f)) reason = "angle_limit";
        else if (gimbal_test && !xyz && !attitude_x && s_gimbal_profile != GIMBAL_TORQUE_RAMP &&
                 (!isfinite(s_gimbal_initial_position) || !isfinite(wheels[observed_axis].position_rev)))
            reason = "encoder_invalid";
        else if (gimbal_test && s_gimbal_profile == GIMBAL_BREAKAWAY &&
                 fabsf(wheels[observed_axis].position_rev - s_gimbal_initial_position) >= 1.0f / 12.0f)
            reason = "wheel_travel";
        else if (gimbal_test && s_gimbal_profile == GIMBAL_CONTINUOUS_SPIN &&
                 fabsf(wheels[observed_axis].position_rev - s_gimbal_initial_position) >=
                    spin_travel_limit_rev)
            reason = "wheel_travel";
        else if (gimbal_test && s_gimbal_profile == GIMBAL_CONTINUOUS_SPIN && !s_gimbal_external_cutoff &&
                 !spin_5000 &&
                 fabsf(s_z_encoder_rpm) >= spin_peak_limit_rpm)
            reason = "encoder_peak";
        else if (gimbal_test && s_gimbal_overspeed_since &&
                 now - s_gimbal_overspeed_since >= GIMBAL_SPIN_OVERSPEED_US)
            reason = "encoder_speed";
        else if (gimbal_test && !xyz && !attitude_x && s_gimbal_profile != GIMBAL_CONTINUOUS_SPIN &&
                 fabsf(s_z_window_rpm) >= 15.0f) reason = "encoder_speed";
#endif
        for (unsigned axis = 0; !reason && axis < WHEEL_AXIS_COUNT; ++axis) {
            if (!wheels[axis].valid) reason = "wheel_feedback";
            else if (!isfinite(g_core.rate[axis]) || (gimbal_test &&
                     fabsf(g_core.rate[axis]) >= BENCH_BODY_RATE_CUTOFF_RAD_S)) {
                reason = "body_rate";
                ESP_LOGW(TAG, "Body rate cutoff %c: %.4f rev/s", "XYZ"[axis],
                         (double)(g_core.rate[axis] / TRACK_RAD_PER_REV));
            }
            else if ((axis_mask & (1u << axis)) != 0) {
#ifdef CUBE_TRACK_HORIZONTAL_ONLY
                const float speed_cutoff = TRACK_HORIZONTAL_WHEEL_LIMIT_REV_S * TRACK_RAD_PER_REV;
#else
                float speed_cutoff = TRACK_WHEEL_CUTOFF_REV_S * TRACK_RAD_PER_REV;
#endif
#ifdef CUBE_GIMBAL_TEST
                if (gimbal_test) {
                    speed_cutoff = GIMBAL_LOW_SPEED_CUTOFF_RAD_S;
                    if (attitude_x)
                        speed_cutoff = GIMBAL_X_WHEEL_CUTOFF_RAD_S;
                    else if (spin_xyz)
                        speed_cutoff = GIMBAL_XYZ_2000_CUTOFF_RPM * 0.104719755f;
                    else if (xyz)
                        speed_cutoff = GIMBAL_XYZ_SPEED_LIMIT_REV_S * 6.2831853f;
                    else if (s_gimbal_profile == GIMBAL_CONTINUOUS_SPIN)
                        speed_cutoff = s_gimbal_external_cutoff ? INFINITY : spin_peak_limit_rpm * 0.10471976f;
                }
#endif
                if (!isfinite(wheels[axis].vel_rps) ||
                    fabsf(wheels[axis].vel_rps) >= speed_cutoff)
                    reason = "wheel_speed";
                else if (!s_live_started && (wheels[axis].moteus_mode != 0 ||
                                             fabsf(wheels[axis].vel_rps) > 0.16f))
                    reason = "wheel_not_stopped";
                else if (!isfinite(g_core.err[axis])) reason = "error";

            }
        }
        if (!reason && !gimbal_test) {
            if (!s_live_started) track_drive_start(&s_live_drive, wheels);
            /* camera_last_frame_us and last_cam match only if the most recent
             * complete frame was accepted. Both are published under CORE_LOCK. */
            const bool visible = track_live_camera_fresh(now) &&
                                 g_core.target_valid && g_core.trk == CC_TRK_LOCKED &&
                                 g_core.last_cam == camera_last_frame_us;
#ifndef CUBE_TRACK_HORIZONTAL_ONLY
            const track_action_t previous = s_recovery.previous;
#endif
            const track_action_t action = track_recovery_step(&s_recovery, now, visible,
                                                             g_core.q, g_core.rate);
            if (action == TRACK_RATE_FAULT) {
                reason = "body_rate";
            }
#ifdef CUBE_TRACK_HORIZONTAL_ONLY
            optical_target_visible = visible;
            if (visible && action == TRACK_POINT) {
                /* Camera vertical offset uses the opposite sign to rotation about Y. */
                optical_error[WHEEL_AXIS_Y] = g_core.tlm.axis[WHEEL_AXIS_Y].target_err
                    + g_core.aim[WHEEL_AXIS_Y];
                optical_error[WHEEL_AXIS_Z] = g_core.tlm.axis[WHEEL_AXIS_Z].target_err
                    - g_core.aim[WHEEL_AXIS_Z];
                optical_target_aligned =
                    fabsf(optical_error[WHEEL_AXIS_Y]) <= TRACK_POINT_AXIS_HOLD_RAD &&
                    fabsf(optical_error[WHEEL_AXIS_Z]) <= TRACK_POINT_AXIS_HOLD_RAD;
            }
            const bool remembering = track_optical_memory_step(
                &s_optical_memory, now, visible, optical_target_aligned, g_core.target_world);
            if (!track_live_camera_fresh(now)) s_return = (attitude_return_t){0};
            /* Only an ongoing return must settle before handing back to vision. */
            const bool recovered = optical_target_aligned && (!s_return.active ||
                (fabsf(g_core.rate[WHEEL_AXIS_Y]) <= TRACK_POINT_SETTLED_RATE_RAD_S &&
                 fabsf(g_core.rate[WHEEL_AXIS_Z]) <= TRACK_POINT_SETTLED_RATE_RAD_S));
            returning = !reason && attitude_return_step(now, recovered,
                                                        g_core.q, optical_error);
            if (reason || s_return.ready) s_step = (step_return_t){0};
            else if (step_return_update(now, visible, optical_target_aligned, optical_error))
                returning = true;
            /* Once below the scan pause rate, a remembered pass may resume
             * before ordinary search damping exits at 0.060 rad/s. Never
             * change the overspeed timer or start a new scan here. */
            const float peak_yz = fmaxf(fabsf(g_core.rate[WHEEL_AXIS_Y]),
                                        fabsf(g_core.rate[WHEEL_AXIS_Z]));
            const bool resume_pass = s_step.retracing && returning && !s_recovery.fast_us &&
                peak_yz <= STEP_HANDOVER_RAD_S && fabsf(g_core.rate[0]) <= STEP_HANDOVER_RAD_S;
            step_damping = !reason && s_step.armed && !resume_pass &&
                (action == TRACK_DAMP || peak_yz > STEP_HANDOVER_RAD_S);
            optical_holding = (remembering || returning) &&
                (action != TRACK_DAMP || resume_pass) && !reason;
            if (optical_holding && !returning) {
                /* The IMU still measures attitude against the saved direction. */
                track_ray_error(g_core.q, s_optical_memory.target_world, g_core.aim, optical_error);
            }
            if (axis_mask & (1u << WHEEL_AXIS_Y)) {
                optical_scanning = track_optical_scan_step(
                    &s_optical_scan, now, visible,
                    !returning && !remembering && track_live_camera_fresh(now) && action != TRACK_DAMP && !reason,
                    g_core.rate[WHEEL_AXIS_Y], wheels[WHEEL_AXIS_Y].vel_rps,
                    &scan_wheel, &scan_hold_speed);
                if (optical_scanning) s_step.scanning = true;
            }
            if (!visible) {
                g_core.trk = optical_scanning ? CC_TRK_SEARCH : CC_TRK_COAST;
                for (unsigned i = 0; i < WHEEL_AXIS_COUNT; ++i)
                    g_core.tlm.axis[i].trk = g_core.trk;
            }
#else
            else if (action == TRACK_SCAN) {
                if (previous == TRACK_DAMP) {
                    s_yaw_cycle.phase = YAW_GUIDE;
                    s_yaw_cycle.settled_us = 0;
                } else if (previous != TRACK_SCAN) {
                    memset(&s_yaw_cycle, 0, sizeof s_yaw_cycle);
                    s_yaw_cycle.since_us = now;
                }
                if (previous == TRACK_DAMP) s_track_scan.start_us = now;
                else if (previous != TRACK_SCAN) track_scan_start(&s_track_scan, g_core.q, now);
                reason = track_live_scan(now, wheels, out);
                if (!reason) {
                    s_live_started = true;
                    return true;
                }
            } else if (action != TRACK_POINT) {
                if (action == TRACK_HOLD)
                    cc3_rotation_error(g_core.q, s_recovery.hold_q, optical_error);
                else
                    memset(optical_error, 0, sizeof optical_error);
                g_core.trk = CC_TRK_COAST;
                for (unsigned i = 0; i < WHEEL_AXIS_COUNT; ++i)
                    g_core.tlm.axis[i].trk = CC_TRK_COAST;
            }
#endif
        }
#ifdef CUBE_GIMBAL_TEST
        if (!reason && attitude_x) {
            const float wheel_speed = fabsf(wheels[WHEEL_AXIS_X].vel_rps);
            const float body_rate = fabsf(g_core.rate[WHEEL_AXIS_X]);
            const float angle_error = fabsf(s_gimbal_x_goal - angle_change);
            if (!s_gimbal_x_ramp_start) {
                const bool stalled = wheel_speed > 28.0f && body_rate < 0.0174533f &&
                                     angle_error > GIMBAL_X_TOLERANCE_RAD;
                if (!stalled) s_gimbal_x_stall_since = 0;
                else if (!s_gimbal_x_stall_since) s_gimbal_x_stall_since = now;
                const bool stall_persisted = s_gimbal_x_stall_since &&
                                             now - s_gimbal_x_stall_since >= 500000u;
                if (now >= s_gimbal_test_end || stall_persisted || body_rate >= GIMBAL_X_RAMP_BODY_RATE_RAD_S ||
                    (angle_error < 0.0279253f && body_rate <= GIMBAL_X_RELEASE_RATE_RAD_S)) {
                    s_gimbal_x_ramp_start = now;
                    s_gimbal_x_recheck_progress = stall_persisted;
                    if (now >= s_gimbal_test_end) s_gimbal_x_release_reason = "duration";
                }
            }
            if (s_gimbal_x_ramp_start) {
                const bool stopped = wheel_speed <= GIMBAL_X_RELEASE_WHEEL_RAD_S &&
                                     body_rate <= GIMBAL_X_RELEASE_RATE_RAD_S;
                if (stopped && s_gimbal_x_release_reason) reason = s_gimbal_x_release_reason;
                else if (!stopped) {
                    s_gimbal_x_hold_since = 0;
                    if (now - s_gimbal_x_ramp_start > GIMBAL_X_RAMP_TIMEOUT_US) reason = "ramp_timeout";
                } else if (angle_error <= GIMBAL_X_TOLERANCE_RAD) {
                    if (!s_gimbal_x_hold_since) s_gimbal_x_hold_since = now;
                    else if (now - s_gimbal_x_hold_since >= GIMBAL_X_HOLD_US) reason = "attitude_hold";
                } else if (now >= s_gimbal_test_end) {
                    reason = "duration";
                } else {
                    if (s_gimbal_x_recheck_progress) {
                        const float improvement = s_gimbal_x_previous_error - angle_error;
                        s_gimbal_x_stalls = improvement >= 0.010472f ? 0 : s_gimbal_x_stalls + 1;
                        s_gimbal_x_previous_error = angle_error;
                    }
                    if (s_gimbal_x_stalls >= 2) reason = "stalled";
                    else {
                        s_gimbal_x_hold_since = 0;
                        s_gimbal_x_ramp_start = 0;
                        s_gimbal_x_stall_since = 0;
                        s_gimbal_x_recheck_progress = false;
                        s_gimbal_x_next_step = now;
                    }
                }
            }
        }
#endif
        if (!reason) {
            s_live_started = true;
#ifdef CUBE_GIMBAL_TEST
            if (attitude_x) {
                memset(out, 0, sizeof(*out));
                const float angle_error = s_gimbal_x_goal - angle_change;
                const float rate_reference = fminf(GIMBAL_X_MAX_RATE_RAD_S,
                                                  fmaxf(-GIMBAL_X_MAX_RATE_RAD_S, 0.95f * angle_error));
                const bool stopping = s_gimbal_x_ramp_start != 0;
                if (!stopping && now >= s_gimbal_x_next_step) {
                    const float rate = g_core.rate[WHEEL_AXIS_X];
                    if (fabsf(rate) < 0.0174533f && fabsf(angle_error) > GIMBAL_X_TOLERANCE_RAD)
                        s_gimbal_x_step_rpm = fminf(GIMBAL_X_MAX_STEP_RPM, s_gimbal_x_step_rpm + 8.0f);
                    const float rate_fraction = fminf(1.0f, fmaxf(-1.0f,
                        (rate_reference - rate) / GIMBAL_X_MAX_RATE_RAD_S));
                    const float step_rpm = fabsf(rate) <= 0.02618f && fabsf(angle_error) > 0.06981317f
                        ? s_gimbal_x_step_rpm : fminf(50.0f, s_gimbal_x_step_rpm);
                    const float speed = wheels[WHEEL_AXIS_X].vel_rps -
                                        rate_fraction * step_rpm * 0.104719755f;
                    const float limit = GIMBAL_X_WHEEL_MAX_REV_S * 6.2831853f;
                    s_gimbal_x_wheel_reference = fminf(limit, fmaxf(-limit, speed));
                    s_gimbal_x_next_step = now + GIMBAL_X_STEP_US;
                }
                cc_out_t *wheel = &out->axis[WHEEL_AXIS_X];
                wheel->enable = 1;
                wheel->wheel_cmd_rps = stopping ? 0.0f : s_gimbal_x_wheel_reference;
                wheel->torque_max_nm = stopping ? GIMBAL_X_RAMP_MAX_TORQUE_NM : GIMBAL_X_STEP_MAX_TORQUE_NM;
                g_core.tlm.axis[WHEEL_AXIS_X].wheel_cmd_rps = wheel->wheel_cmd_rps;
                g_core.tlm.axis[WHEEL_AXIS_X].err = angle_error;
                g_core.tlm.axis[WHEEL_AXIS_X].rate_ref = stopping ? 0.0f : rate_reference;
                wheel_gimbal_velocity(WHEEL_AXIS_X, 0.0f, GIMBAL_X_WHEEL_MAX_REV_S,
                                      stopping ? GIMBAL_X_STOP_ACCEL_REV_S2 : -1.0f);
                return true;
            }
            if (xyz) {
                memset(out, 0, sizeof(*out));
                const float limit_rev_s = spin_xyz ? GIMBAL_XYZ_2000_REFERENCE_RPM / 60.0f :
                                                   GIMBAL_XYZ_COMMAND_LIMIT_REV_S;
                const float command_limit = limit_rev_s * 6.2831853f;
                /* Reduce all three drives as the gimbal speeds up, regardless of rotation axis. */
                const float speed_step = s_gimbal_xyz_step_rad_s *
                    fmaxf(0.0f, 1.0f - xyz_body_speed / GIMBAL_XYZ_BODY_RATE_RAD_S);
                if (spin_xyz) {
                    const float throttle = fminf(1.0f, fmaxf(0.0f, (0.125f - xyz_body_speed) / 0.05f));
                    s_gimbal_spin_reference_rpm = fminf(GIMBAL_XYZ_2000_REFERENCE_RPM,
                        s_gimbal_spin_reference_rpm + throttle * GIMBAL_XYZ_2000_SLEW_RPM_S * gimbal_dt);
                } else if (turn_about_x) {
                    /* Keep the established wheel direction and reduce acceleration near the body-rate target. */
                    const float rate = fmaxf(g_core.rate[WHEEL_AXIS_X], xyz_body_speed - 0.0174533f);
                    const float throttle = fminf(1.0f, fmaxf(0.0f, 2.0f * (1.0f - rate / GIMBAL_XYZ_TURN_RATE_RAD_S)));
                    const float wheel_rpm = -wheels[WHEEL_AXIS_X].vel_rps * 9.5492966f;
                    const float peak_rpm = GIMBAL_XYZ_COMMAND_LIMIT_REV_S * 60.0f;
                    s_gimbal_spin_reference_rpm = fminf(peak_rpm, fminf(fmaxf(40.0f, wheel_rpm + 90.0f),
                        s_gimbal_spin_reference_rpm + throttle * s_gimbal_xyz_turn_slew_rpm_s * gimbal_dt));
                }
                for (unsigned axis = 0; axis < WHEEL_AXIS_COUNT; ++axis) {
                    cc_out_t *wheel = &out->axis[axis];
                    float speed = wheels[axis].vel_rps - speed_step;
                    wheel->torque_max_nm = s_gimbal_max_torque;
                    wheel->accel_limit_rps2 = -1.0f;
                    if (spin_xyz) {
                        const float measured_rpm = -wheels[axis].vel_rps * 9.5492966f;
                        const float rpm = fminf(s_gimbal_spin_reference_rpm, fmaxf(40.0f, measured_rpm + 90.0f));
                        speed = -rpm * 0.104719755f;
                        wheel->accel_limit_rps2 = 10.0f * 6.2831853f;
                    } else if (turn_about_x) {
                        const bool primary = axis == WHEEL_AXIS_X;
                        const float rpm = primary ? s_gimbal_spin_reference_rpm : GIMBAL_XYZ_TURN_AUX_RPM;
                        speed = -rpm * 0.104719755f;
                        wheel->torque_max_nm = primary ? GIMBAL_XYZ_TURN_MAIN_TORQUE_NM : GIMBAL_XYZ_TURN_AUX_TORQUE_NM;
                        wheel->accel_limit_rps2 = (primary ? 8.0f : 1.5f) * 6.2831853f;
                    }
                    wheel->wheel_cmd_rps = fminf(command_limit, fmaxf(-command_limit, speed));
                    wheel->enable = 1;
                    g_core.tlm.axis[axis].wheel_cmd_rps = wheel->wheel_cmd_rps;
                }
                wheel_gimbal_select_xyz(limit_rev_s);
                return true;
            }
            if (gimbal_test) {
                const uint64_t elapsed = now - s_gimbal_test_start;
                const bool spin = s_gimbal_profile == GIMBAL_CONTINUOUS_SPIN;
                float torque = spin ? 0.0f :
                    -fminf(s_gimbal_max_torque, (float)elapsed * 8.0e-9f);
                float speed = 0.0f;
                if (spin) {
                    const float ramp = fminf(1.0f, (float)elapsed / s_gimbal_spin_ramp_us);
                    if (isfinite(s_z_window_rpm)) {
                        s_gimbal_spin_measured_rpm += (gimbal_dt / 0.15f) *
                            (-s_z_window_rpm - s_gimbal_spin_measured_rpm);
                    }
                    if (s_gimbal_spin_step) {
                        s_gimbal_spin_reference_rpm = s_gimbal_spin_target_rpm;
                    } else {
                        const float scheduled_rpm = s_gimbal_spin_target_rpm * ramp;
                        const float ramp_rpm_per_s = s_gimbal_spin_target_rpm * 1.0e6f / s_gimbal_spin_ramp_us;
                        const float headroom_rpm = spin_5000 ? 60.0f : 35.0f;
                        const float feedback_limit = fmaxf(headroom_rpm, s_gimbal_spin_measured_rpm + headroom_rpm);
                        s_gimbal_spin_reference_rpm = fminf(fminf(scheduled_rpm, feedback_limit),
                            s_gimbal_spin_reference_rpm + ramp_rpm_per_s * gimbal_dt);
                    }
                    const float measured_rpm = isfinite(s_z_window_rpm) ? -s_z_window_rpm : 0.0f;
                    const float speed_error = s_gimbal_spin_reference_rpm - measured_rpm;
                    if (spin_5000) {
                        torque = -fminf(0.04f, fmaxf(0.0f, 0.0015f * (speed_error - 1.0f)));
                        const float accel_rev_s2 = observed_axis == WHEEL_AXIS_X ? 8.0f : 2.0f;
                        wheel_gimbal_velocity(observed_axis, torque, s_gimbal_spin_target_rpm / 60.0f,
                                              accel_rev_s2);
                    } else {
                        s_gimbal_spin_travel += s_gimbal_spin_reference_rpm * gimbal_dt / 60.0f;
                        const float actual = wheels[observed_axis].position_rev;
                        const float requested = s_gimbal_initial_position - s_gimbal_spin_travel;
                        /* Bound the target lead even when the wheel is stationary. */
                        const float position = fmaxf(actual - 0.10f, fminf(actual, requested));
                        torque = -fminf(0.115f, fmaxf(0.0f, 0.003f * (speed_error - 1.0f)));
                        wheel_gimbal_position(observed_axis, position, torque, s_gimbal_spin_target_rpm / 60.0f);
                    }
                    speed = -s_gimbal_spin_reference_rpm * 0.10471976f;
                } else {
                    wheel_gimbal_torque(observed_axis, true, torque);
                }
                s_gimbal_last_torque = torque;
                memset(out, 0, sizeof(*out));
                out->axis[observed_axis].enable = 1;
                out->axis[observed_axis].torque_max_nm = s_gimbal_max_torque;
                for (unsigned axis = 0; axis < WHEEL_AXIS_COUNT; ++axis)
                    g_core.tlm.axis[axis].wheel_cmd_rps = 0.0f;
                out->axis[observed_axis].wheel_cmd_rps = speed;
                g_core.tlm.axis[observed_axis].wheel_cmd_rps = speed;
                return true;
            }
#endif
#ifdef CUBE_TRACK_HORIZONTAL_ONLY
            float torque[WHEEL_AXIS_COUNT] = {0};
            *out = (cc3_out_t){0};
            if (optical_scanning) memset(s_horizontal_pulse, 0, sizeof s_horizontal_pulse);
            for (unsigned axis = WHEEL_AXIS_Y; axis <= WHEEL_AXIS_Z; ++axis) {
                if (!(axis_mask & (1u << axis))) continue;
                track_horizontal_pulse_t *pulse = &s_horizontal_pulse[axis];
                cc_out_t *wheel = &out->axis[axis];
                const int optical_sign = axis == WHEEL_AXIS_Z ? CUBE_TRACK_Z_SIGN : CUBE_TRACK_HORIZONTAL_SIGN;
                /* Quaternion errors already use the gyro frame. */
                const float error = returning && optical_holding ? optical_error[axis] :
                    (s_recovery.previous == TRACK_POINT || optical_holding
                     ? optical_sign * optical_error[axis] : NAN);
                const float body_rate = g_core.rate[axis];
                if (step_damping && fabsf(body_rate) > STEP_HANDOVER_RAD_S) {
                    /* Damping only. No stale speed latch, drive pulse or
                     * zero-speed request. Reuse the existing capped brake. */
                    *pulse = (track_horizontal_pulse_t){.braking = true};
                    torque[axis] = track_horizontal_pulse(pulse, now, 0, NAN, body_rate,
                                                          &s_optical_pulse_tuning[axis]);
                    wheel->enable = 1;
                    wheel->torque_max_nm = fabsf(torque[axis]);
                    pulse->braking = false;
                    continue;
                }
                const bool arrest = returning && fabsf(body_rate) > TRACK_POINT_SETTLED_RATE_RAD_S &&
                    ((s_recovery.previous == TRACK_DAMP && !optical_holding) || fabsf(error) <= TRACK_POINT_AXIS_HOLD_RAD ||
                     (s_step.retracing && error * body_rate < 0.0f));
                if (arrest) pulse->braking = true;
                wheel->enable = 1;
                if (optical_scanning) {
                    /* Leave Z coasting without a braking impulse. */
                    if (axis == WHEEL_AXIS_Y) {
                        *wheel = scan_wheel;
                        if (scan_hold_speed) wheel_track_hold_speed(axis, 0.50f);
                    } else {
                        wheel->torque_max_nm = 0.002f;
                    }
                } else if (!arrest && track_horizontal_hold_speed(
                        pulse, now, optical_target_visible || optical_holding, error,
                        &wheels[axis], wheel)) {
                    if (pulse->speed_latched_us) wheel_track_hold_speed(axis, 0.25f);
                } else {
                    const track_optical_pulse_tuning_t *tuning = &s_optical_pulse_tuning[axis];
                    torque[axis] = track_horizontal_pulse(
                        pulse, now, optical_holding ? now : g_core.last_cam, error, body_rate, tuning);
                    wheel->torque_max_nm = tuning->max_torque_nm;
                }
            }
            const unsigned pointing_axes = (1u << WHEEL_AXIS_Y) | (1u << WHEEL_AXIS_Z);
            const bool both_in_band = (axis_mask & pointing_axes) == pointing_axes &&
                                     optical_target_aligned;
            track_optical_unload_step(&s_optical_unload, now, both_in_band, s_horizontal_pulse, out);
            wheel_track_feedforward(torque);
            for (unsigned i = 0; i < WHEEL_AXIS_COUNT; ++i) {
                g_core.tlm.axis[i].wheel_cmd_rps = out->axis[i].wheel_cmd_rps;
#ifdef CUBE_BENCH_TRACE
                bench_trace_torque(i, torque[i]);
#endif
            }
#else
            float requested_rate[WHEEL_AXIS_COUNT];
            for (unsigned i = 0; i < WHEEL_AXIS_COUNT; ++i)
                requested_rate[i] = track_pointing_rate(optical_error[i]);
            track_live_drive(now, false, requested_rate, wheels, out);
#endif
            s_live_started = true;
            return true;
        }
        s_live_lease_until = 0;
        s_live_stop_reason = reason;
#ifdef CUBE_BENCH_TRACE
        bench_trace_stop(now, reason);
#endif
        s_live_stop_until = now + 350000;
        s_live_stop_axes = axis_mask;
#ifdef CUBE_GIMBAL_TEST
        if (gimbal_test) {
            s_gimbal_test_end = 0;
            s_gimbal_external_cutoff = false;
            s_gimbal_ignore_angle = false;
            wheel_gimbal_torque(observed_axis, false, 0.0f);
            if (attitude_x) {
                const double hold = s_gimbal_x_hold_since ? (now - s_gimbal_x_hold_since) * 1.0e-6 : 0.0;
                snprintf(s_gimbal_result, sizeof s_gimbal_result,
                         "X attitude %s x_deg=%.3f goal_deg=%.1f hold_s=%.3f wheel_rpm=%.1f",
                         reason, (double)angle_change * 57.2957795, (double)s_gimbal_x_goal * 57.2957795,
                         hold, (double)wheels[WHEEL_AXIS_X].vel_rps * 9.5492966);
                ESP_LOGI(TAG, "%s", s_gimbal_result);
            } else if (xyz) {
                wheel_gimbal_select_xyz(GIMBAL_XYZ_COMMAND_LIMIT_REV_S);
                snprintf(s_gimbal_result, sizeof s_gimbal_result,
                         "XYZ %s body_deg=%.3f x_deg=%.3f rpm=%.1f/%.1f/%.1f torque_nm=%.3f/%.3f/%.3f",
                         reason, (double)angle_change * 57.2957795, (double)s_gimbal_integrated_angle * 57.2957795,
                         (double)s_gimbal_xyz_peak_rpm[0], (double)s_gimbal_xyz_peak_rpm[1],
                         (double)s_gimbal_xyz_peak_rpm[2], (double)s_gimbal_xyz_peak_torque[0],
                         (double)s_gimbal_xyz_peak_torque[1], (double)s_gimbal_xyz_peak_torque[2]);
                ESP_LOGI(TAG, "%s", s_gimbal_result);
            } else {
                const float position_change = wheels[observed_axis].position_rev - s_gimbal_initial_position;
                snprintf(s_gimbal_result, sizeof s_gimbal_result,
                         "%c %s wheel_deg=%.3f wheel_rpm=%.3f body_deg=%.3f cmd_nm=%.4f est_rpm=%.1f enc_peak=%.1f",
                         "XYZ"[observed_axis], reason, (double)position_change * 360.0,
                         (double)wheels[observed_axis].vel_rps * 9.5492966,
                         (double)angle_change * 57.2957795, (double)s_gimbal_last_torque,
                         (double)s_z_window_rpm, (double)s_z_encoder_rpm);
                ESP_LOGI(TAG, "GIMBAL_TEST axis=%c end reason=%s angle_deg=%.4f torque_command=%.5f",
                         "XYZ"[observed_axis], reason, (double)angle_change * 57.2957795,
                         (double)s_gimbal_last_torque);
            }
        }
#else
        (void)angle_change;
#endif
        const cc_cmd_t idle = {.type = CC_CMD_MODE, .a = CC_MODE_IDLE};
        cc3_command_legacy(&g_core, &idle);
        ESP_LOGI(TAG, "TRACK stop: %s encoder_axis=%c rpm=%.3f position_rpm=%.3f window_rpm=%.3f torque=%.4f",
                 reason, "XYZ"[observed_axis], (double)wheels[observed_axis].vel_rps * 9.5492966, (double)s_z_encoder_rpm,
                 (double)s_z_window_rpm, (double)wheels[observed_axis].torque_nm);
    }
    memset(out, 0, sizeof(*out));
    for (unsigned axis = 0; axis < WHEEL_AXIS_COUNT; ++axis)
        g_core.tlm.axis[axis].wheel_cmd_rps = 0.0f;
    if (s_live_stop_until && now >= s_live_stop_until) {
        bool stopped = true;
        for (unsigned axis = 0; axis < WHEEL_AXIS_COUNT; ++axis) {
            if (s_live_stop_axes & (1u << axis))
                stopped = stopped && wheels[axis].valid && wheels[axis].moteus_mode == 0;
        }
        /* Leave STOP active after a communication failure until it is confirmed. */
        if (stopped) {
            s_live_stop_until = 0;
            ESP_LOGI(TAG, "TRACK stop: confirmed by CAN");
        }
    }
    return s_live_stop_until != 0;
}
#endif

#ifdef CUBE_TRACK_PROBE
#if !defined(CONFIG_CUBE_REAL_WHEEL_READ_ONLY) || defined(CONFIG_CUBE_WHEEL_FAKE)
#error "The one-shot TRACK probe needs the read-only real-wheel build"
#endif
static bool s_probe_used;
static uint64_t s_probe_end;
static uint64_t s_probe_stop_end;
static float s_probe_direction;
static float s_probe_initial_error;
#ifdef CUBE_TRACK_DIRECT
static uint64_t s_track_request_deadline;
#define TRACK_PROBE_DURATION_US 1500000u
#else
#define TRACK_PROBE_DURATION_US 750000u
#endif

static bool track_probe_has_target(uint64_t now)
{
    return g_core.mode == CC_MODE_TRACK && g_core.trk == CC_TRK_LOCKED &&
           g_core.target_valid && now >= g_core.last_cam &&
           now - g_core.last_cam < 160000;
}

bool track_probe_arm(void)
{
    const uint64_t now = (uint64_t)esp_timer_get_time();
    const float error = g_core.err[WHEEL_AXIS_Z];
    if (s_probe_used || !track_probe_has_target(now) ||
        g_core.tlm.motor_valid_mask != 7 || !isfinite(error) ||
        fabsf(error) < 0.006f ||
#ifdef CUBE_TRACK_DIRECT
        fabsf(error) > 0.40f ||
#else
        fabsf(error) > 0.09f ||
#endif
        !isfinite(g_core.tlm.axis[WHEEL_AXIS_Z].wheel_rps) ||
        fabsf(g_core.tlm.axis[WHEEL_AXIS_Z].wheel_rps) > 0.16f) {
        return false;
    }
    s_probe_used = true;
    s_probe_initial_error = error;
    s_probe_direction = -copysignf(1.0f, error);
    s_probe_end = now + TRACK_PROBE_DURATION_US;
    return true;
}

#ifdef CUBE_TRACK_DIRECT
bool track_direct_request(void)
{
    const uint64_t now = (uint64_t)esp_timer_get_time();
    if (g_core.mode != CC_MODE_IDLE || s_probe_end || s_probe_stop_end ||
        !g_core.target_valid || now < g_core.last_cam ||
        now - g_core.last_cam >= 160000) return false;
    const cc_cmd_t track = {.type = CC_CMD_MODE, .a = CC_MODE_TRACK};
    if (!cc3_command_legacy(&g_core, &track)) return false;
    s_probe_used = false;
    s_track_request_deadline = now + 180000;
    return true;
}
#endif

static bool track_probe_step(uint64_t now, cc_imu_status_t imu_status,
                             const wheel_state_t wheels[WHEEL_AXIS_COUNT], cc3_out_t *out)
{
    memset(out, 0, sizeof(*out));
#ifdef CUBE_TRACK_DIRECT
    if (s_track_request_deadline) {
        if (g_core.mode != CC_MODE_TRACK || now >= s_track_request_deadline) {
            s_track_request_deadline = 0;
            if (g_core.mode == CC_MODE_TRACK) {
                const cc_cmd_t idle = {.type = CC_CMD_MODE, .a = CC_MODE_IDLE};
                cc3_command_legacy(&g_core, &idle);
            }
        } else if (imu_status == CC_IMU_OK && wheels[0].valid && wheels[1].valid &&
                   wheels[2].valid && wheels[2].moteus_mode == 0 &&
                   track_probe_arm()) {
            s_track_request_deadline = 0;
        }
    }
#endif
    if (s_probe_end) {
        const float error = g_core.err[WHEEL_AXIS_Z];
        const char *stop_reason = NULL;
        if (now >= s_probe_end) stop_reason = "duration";
        else if (imu_status != CC_IMU_OK) stop_reason = "imu";
        else if (!wheels[0].valid || !wheels[1].valid || !wheels[2].valid) stop_reason = "wheel_feedback";
        else if (!track_probe_has_target(now)) stop_reason = "target";
        else if (!isfinite(wheels[2].vel_rps) || fabsf(wheels[2].vel_rps) >= 0.63f) stop_reason = "wheel_speed";
        else if (!isfinite(g_core.rate[2]) || fabsf(g_core.rate[2]) >= 0.15f) stop_reason = "body_rate";
        else if (!isfinite(error) || error * s_probe_initial_error <= 0.00002f) stop_reason = "error";
#ifdef CUBE_TRACK_DIRECT
        else if (fabsf(error) > fabsf(s_probe_initial_error) + 0.01f) stop_reason = "error_increased";
#endif
        if (!stop_reason) {
            out->axis[WHEEL_AXIS_Z] = (cc_out_t){
                .enable = 1, .wheel_cmd_rps = s_probe_direction * 0.3141593f,
                .torque_max_nm = 0.01f, .accel_limit_rps2 = 0.9424778f,
            };
            return true;
        }
        const uint64_t elapsed_ms = (now - (s_probe_end - TRACK_PROBE_DURATION_US)) / 1000;
        s_probe_end = 0;
        s_probe_stop_end = now + 350000;
        ESP_LOGI(TAG, "TRACK_PROBE end reason=%s elapsed_ms=%lu mode=%u tracking=%u "
                 "imu=%u wheel_valid=%u%u%u initial_error=%.5f final_error=%.5f wheel=%.5f",
                 stop_reason, (unsigned long)elapsed_ms, (unsigned)g_core.mode,
                 (unsigned)g_core.trk, (unsigned)imu_status, (unsigned)wheels[0].valid,
                 (unsigned)wheels[1].valid, (unsigned)wheels[2].valid,
                 (double)s_probe_initial_error, (double)error, (double)wheels[2].vel_rps);
        const cc_cmd_t idle = {.type = CC_CMD_MODE, .a = CC_MODE_IDLE};
        cc3_command_legacy(&g_core, &idle);
    }
    if (s_probe_stop_end && now >= s_probe_stop_end) {
        s_probe_stop_end = 0;
        const wheel_state_t *z = &wheels[WHEEL_AXIS_Z];
        ESP_LOGI(TAG, "TRACK_PROBE stop_confirmed=%u mode=%u wheel=%.5f",
                 (unsigned)(z->valid && z->moteus_mode == 0),
                 (unsigned)z->moteus_mode, (double)z->vel_rps);
    }
    return s_probe_stop_end != 0;
}
#endif

/* DisponibilizaÃ§Ã£o dos mÃ³dulos necessÃ¡rios, etiqueta de diagnÃ³stico 
preparaÃ§Ã£o do estado partilhado de controlo, proteÃ§Ã£o por mutex e indicador
da inicializaÃ§Ã£o da IMU*/

static void control_task(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1000 / CONTROL_HZ);
    uint32_t n = 0, late = 0, over_budget = 0;
    uint64_t max_cycle_us = 0;
    const uint64_t budget_us = 1000000ULL / CONTROL_HZ;

    #ifndef CONFIG_CUBE_WHEEL_FAKE
        uint32_t stale = 0;
    #endif
    float vbat = 0;
    cc3_out_t out = { 0 };
    imu_sample_t s = { 0 };
    wheel_state_t w[WHEEL_AXIS_COUNT] = { 0 };
    
    /*PreparaÃ§Ã£o para funcionamento a 200HZ (Control_hz), guarda separadamente
    mediÃ§Ãµes e comandos e verifica atrasos e/ou ausÃªncia da resposta da wheel*/

    for (;;) {
        if (xTaskDelayUntil(&last, period) == pdFALSE) late++;      /* perdeu o prazo */
        uint64_t t = (uint64_t)esp_timer_get_time();

        bool imu_sample_ok = false;

        if (s_imu_ok) {
            imu_sample_ok = imu_read(&s) == ESP_OK;
        }

        float mag[3] = { 0 };
        bool have_mag = imu_sample_ok &&
            (n % MAG_DIV == 0) && mag_read(mag) == ESP_OK;
        if (n % 40 == 0) vbat = battery_read_v();

        cc3_meas_t m = { 0 };
        m.vbat_v = vbat > 0.0f ? vbat : 0.0f;
        m.mag_valid = have_mag;
        if (have_mag) {
            memcpy(m.mag, mag, sizeof(m.mag));
        }

        for (unsigned axis = 0; axis < WHEEL_AXIS_COUNT; ++axis) {
            m.wheel_rps[axis] = w[axis].vel_rps;
            m.wheel_torque[axis] = w[axis].torque_nm;
            if (w[axis].valid) {
                m.motor_valid_mask |= (uint8_t)(1u << axis);
                if (m.vbat_v <= 0.0f && w[axis].vbat_v > 0.0f) {
                    m.vbat_v = w[axis].vbat_v;
                }
            }
        }
        memcpy(m.gyro, s.gyro, sizeof(m.gyro));
        memcpy(m.accel, s.accel, sizeof(m.accel));

        CORE_LOCK();
        /*a tarefa espera pelo instante previsto, tenta ler os sensores Ã s respetivas 
        frequÃªncias, reÃºne as mediÃ§Ãµes e sÃ³ depois obtÃ©m acesso exclusivo ao nÃºcleo. 
        AtÃ© aqui, ainda nÃ£o calculou nem enviou um novo comando Ã  roda.*/
        
        cc_imu_status_t imu_status = cc3_step_with_imu(
            &g_core, t, &m, imu_sample_ok, &out);

        cc_mode_t mode = g_core.mode;
#ifdef CUBE_TRACK_PROBE
        const bool probe_command = track_probe_step(
            (uint64_t)esp_timer_get_time(), imu_status, w, &out);
#elif defined(CUBE_TRACK_LIVE)
        wheel_track_feedforward(NULL);
        const uint64_t live_now = (uint64_t)esp_timer_get_time();
#ifdef CUBE_BENCH_TRACE
        bench_trace_begin_cycle();
#endif
#ifdef CUBE_WHEEL_MANUAL
        manual_wheel_snapshot(w);
        const bool live_command = manual_wheel_busy()
            ? manual_wheel_step(live_now, imu_status, w, &out)
            : track_live_step(live_now, imu_status, w, &out);
#else
        const bool live_command = track_live_step(live_now, imu_status, w, &out);
#endif
#ifdef CUBE_BENCH_TRACE
        const bool apply = live_command && (imu_status == CC_IMU_OK || mode == CC_MODE_WHEEL);
        bench_trace_record(live_now, &g_core, imu_status, w, apply ? out.axis : NULL);
#endif
#endif
#ifdef CONFIG_CUBE_ALIGNMENT_BUZZER
        alignment_buzzer_update((uint64_t)esp_timer_get_time(),
                                imu_status == CC_IMU_OK, g_core.mode == CC_MODE_IDLE);
#endif

        CORE_UNLOCK();

        /* Sem IMU utilizÃ¡vel, bloquear modos dependentes da orientaÃ§Ã£o. */
        if (imu_status != CC_IMU_OK && mode != CC_MODE_WHEEL) {
            for (unsigned axis = 0; axis < WHEEL_AXIS_COUNT; ++axis) {
                out.axis[axis].enable = 0;
            }
        }
#ifdef CUBE_TRACK_PROBE
        wheels_update(probe_command ? out.axis : NULL, w);
#elif defined(CUBE_TRACK_LIVE)
        wheels_update(live_command ? out.axis : NULL, w);
#else
        wheels_update(out.axis, w);
#endif
#ifndef CONFIG_CUBE_WHEEL_FAKE
        /* All motors are required in the attitude-dependent modes.
         * WHEEL keeps independent operation of each available motor.
         * The core and wheel driver already guard actuation each cycle.
         */
        bool all_motors_valid = true;
        for (unsigned axis = 0; axis < WHEEL_AXIS_COUNT; ++axis) {
            all_motors_valid = all_motors_valid && w[axis].valid;
        }
        bool needs_all_motors = mode == CC_MODE_RATE ||
            mode == CC_MODE_HEADING || mode == CC_MODE_TRACK;

        if (needs_all_motors && !all_motors_valid) {
            if (++stale == 40) { /* 40 cycles: nominally 200 ms at 200 Hz. */
                cc_cmd_t idle = { .type = CC_CMD_MODE, .a = CC_MODE_IDLE };
                CORE_LOCK();
                int applied = cc3_command_legacy(&g_core, &idle);
                CORE_UNLOCK();
                if (applied) {
                    ESP_LOGE(TAG, "Motor feedback unavailable: mode IDLE");
                }
            }
        } else {
            stale = 0;
        }
/*o nÃºcleo calcula, o firmware aplica a proteÃ§Ã£o da IMU, o mÃ³dulo da roda 
comunica com o hardware e a ausÃªncia consecutiva de respostas provoca um pedido 
interno de IDLE. A leitura do cÃ³digo demonstra essa sequÃªncia; 
a paragem efetiva da roda exige validaÃ§Ã£o no sistema fÃsico.*/

#endif
        uint64_t cycle_us = (uint64_t)esp_timer_get_time() - t;

        if (cycle_us > max_cycle_us) {
            max_cycle_us = cycle_us;
        }

        if (cycle_us > budget_us) {
            over_budget++;
        }

        if (++n % (CONTROL_HZ * 10) == 0) {
            ESP_LOGI(TAG,
                     "Controlo: max=%llu us, acima do periodo=%u, atrasos=%u",
                     (unsigned long long)max_cycle_us,
                     (unsigned)over_budget,
                     (unsigned)late);

            max_cycle_us = 0;
            over_budget = 0;
            late = 0;
        }
    }
}

/*o firmware mede a duraÃ§Ã£o do trabalho, guarda o mÃ¡ximo e conta ultrapassagens 
e atrasos. Esses registos ajudam a verificar o cumprimento dos 200 Hz nas 
condiÃ§Ãµes ensaiadas, mas nÃ£o demonstram, por si sÃ³, que o controlo 
fÃsico do CubeSat funciona corretamente.*/

void app_main(void)
{
    esp_err_t e = nvs_flash_init();

    if (e == ESP_ERR_NVS_NO_FREE_PAGES ||
        e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }

ESP_ERROR_CHECK(e);

    g_core_mtx = xSemaphoreCreateMutex();

    if (g_core_mtx == NULL) {
        ESP_LOGE(TAG, "Falha ao criar mutex do nÃºcleo");
        return;
    }

    if (!cc3_init(&g_core, NULL)) {
        ESP_LOGE(TAG, "Failed to initialize the three-axis core");
        ESP_ERROR_CHECK(ESP_FAIL);
    }
    const float calib_s = g_core.cfg.axis[WHEEL_AXIS_Z].calib_s;
    if (battery_init() != 0) {
    ESP_LOGE(TAG, "Falha na inicializaÃ§Ã£o da leitura da bateria");
    }
    s_imu_ok = imu_init() == ESP_OK;
    if (!s_imu_ok) {
        ESP_LOGE(TAG,
                "Falha na inicializaÃ§Ã£o da IMU: corrigir a causa e reiniciar o ESP32. "
                "WHEEL requer calibraÃ§Ã£o inicial concluÃda.");
    }

    /*Se NVS permanecer indisponÃvel, provoca a interrupÃ§Ã£o fatal da execuÃ§Ã£o normal, 
    se houver uma falha no mutex hÃ¡ o registo do erro e a saÃda da app_main, 
    se houver um erro da inicializaÃ§Ã£o da bateria, hÃ¡ o registo do erro e a 
    continuaÃ§Ã£o do programa e se houver uma falha na inicializaÃ§Ã£o da IMU, 
    hÃ¡ o registo do erro, o indicaÃ§Ã£o de leitura a falso, mas a continuaÃ§Ã£o.*/

    if (wheel_init() != 0) ESP_LOGE(TAG, "roda indisponÃvel (driver CAN)");
#ifdef CONFIG_CUBE_ALIGNMENT_BUZZER
    alignment_buzzer_init();
#endif
    comms_init();

        BaseType_t task_result;

        task_result = xTaskCreatePinnedToCore(
            control_task, "control", 4096, NULL, 20, NULL, 1);
        if (task_result != pdPASS) {
            ESP_LOGE(TAG, "Falha ao criar tarefa de controlo");
            ESP_ERROR_CHECK(ESP_FAIL);
        }

        task_result = xTaskCreatePinnedToCore(
            comms_task, "comms", 6144, NULL, 8, NULL, 0);
        if (task_result != pdPASS) {
            ESP_LOGE(TAG, "Falha ao criar tarefa de comunicaÃ§Ãµes");
            ESP_ERROR_CHECK(ESP_FAIL);
        }

        task_result = xTaskCreatePinnedToCore(
            camera_task, "camera", 8192, NULL, 6, NULL, 0);
        if (task_result != pdPASS) {
            ESP_LOGE(TAG, "Falha ao criar tarefa da cÃ¢mara");
            ESP_ERROR_CHECK(ESP_FAIL);
        }
    ESP_LOGI(TAG, "cubo a arrancar: calibraÃ§Ã£o do giroscÃ³pio nos primeiros %.1f s (cubo PARADO)", calib_s);
}
/*20, 5 e 6 Ã© a prioridade. Prioridade maior significa preferÃªncia de 
execuÃ§Ã£o quando existem tarefas prontas a executar no mesmo nÃºcleo
(nÃ£o Ã© uma percentagem fixa do processador).

O app_main.c inicializa os mÃ³dulos do CubeSat e cria as tarefas de controlo, 
cÃ¢mara e comunicaÃ§Ãµes. A tarefa de controlo funciona nominalmente a 200 Hz, 
reÃºne mediÃ§Ãµes, chama o nÃºcleo de controlo e envia os comandos Ã  roda.
Protege o acesso ao nÃºcleo com um mutex, aplica proteÃ§Ãµes 
perante falhas e regista os tempos de execuÃ§Ã£o e atrasos.*/
