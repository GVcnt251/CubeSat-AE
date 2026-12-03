#include "manual_wheel.h"

#ifdef CUBE_WHEEL_MANUAL
#include <math.h>
#include <string.h>

#include "app.h"
#include "bench_trace.h"
#include "wire_le.h"

static const float rpm_to_rad_s = 0.104719755f;
static const uint64_t lease_us = 450000;
static wheel_state_t diagnostics[WHEEL_AXIS_COUNT];
static unsigned selected_axis = WHEEL_AXIS_COUNT;
static uint8_t command_mode;
static float command_value;
static uint64_t lease_until;
static uint64_t stop_after;
static bool started;

bool manual_wheel_busy(void)
{
    return selected_axis < WHEEL_AXIS_COUNT;
}

bool manual_wheel_arm(unsigned axis, uint8_t mode, uint64_t now)
{
    if (axis >= WHEEL_AXIS_COUNT || mode > MANUAL_WHEEL_TORQUE || manual_wheel_busy() ||
        track_live_busy() || g_core.mode != CC_MODE_IDLE || g_core.tlm.imu_status != CC_IMU_OK ||
        !diagnostics[axis].valid || diagnostics[axis].moteus_mode != 0 ||
        fabsf(diagnostics[axis].vel_rps) > 0.16f) return false;
    for (unsigned i = 0; i < WHEEL_AXIS_COUNT; ++i)
        if (!isfinite(g_core.rate[i]) || fabsf(g_core.rate[i]) > 0.025f) return false;

    const cc_cmd_t wheel_mode = {.type = CC_CMD_MODE, .a = CC_MODE_WHEEL};
    if (!cc3_command_legacy(&g_core, &wheel_mode)) return false;

    selected_axis = axis;
    command_mode = mode;
    command_value = 0.0f;
    started = false;
    lease_until = now + lease_us;
#ifdef CUBE_BENCH_TRACE
    bench_trace_start(now, BENCH_TRACE_MANUAL, axis);
#endif
    return true;
}

bool manual_wheel_update(unsigned axis, uint8_t mode, float value, uint64_t now)
{
    const float limit = mode == MANUAL_WHEEL_TORQUE ? MANUAL_WHEEL_MAX_NM : MANUAL_WHEEL_MAX_RPM;
    if (!manual_wheel_busy() || axis != selected_axis || mode != command_mode ||
        g_core.mode != CC_MODE_WHEEL || now >= lease_until || !isfinite(value) ||
        fabsf(value) > limit) return false;
    command_value = value;
    lease_until = now + lease_us;
    return true;
}

void manual_wheel_snapshot(const wheel_state_t wheels[WHEEL_AXIS_COUNT])
{
    memcpy(diagnostics, wheels, sizeof diagnostics);
}

void manual_wheel_pack_status(uint8_t out[TM_WHEEL_DIAGNOSTICS_SIZE], uint64_t now)
{
    out[0] = 1;
    out[1] = lease_until > now && g_core.mode == CC_MODE_WHEEL;
    cc_write_le_float(out + 2, MANUAL_WHEEL_MAX_RPM);
    cc_write_le_float(out + 6, MANUAL_WHEEL_MAX_NM);
    uint8_t *p = out + 10;
    for (unsigned i = 0; i < WHEEL_AXIS_COUNT; ++i, p += 27) {
        const wheel_state_t *wheel = &diagnostics[i];
        const bool recent = wheel->feedback_us && now >= wheel->feedback_us &&
                            now - wheel->feedback_us < 250000;
        p[0] = (wheel->valid ? 1u : 0u) | (recent ? 2u : 0u);
        p[1] = wheel->moteus_mode;
        p[2] = wheel->moteus_fault;
        cc_write_le_float(p + 3, wheel->vel_rps / rpm_to_rad_s);
        cc_write_le_float(p + 7, wheel->torque_nm);
        cc_write_le_float(p + 11, wheel->position_rev);
        cc_write_le_float(p + 15, wheel->vbat_v);
        cc_write_le_float(p + 19, wheel->temp_c);
        cc_write_le_float(p + 23, wheel->iq_a);
    }
}

bool manual_wheel_step(uint64_t now, cc_imu_status_t imu_status,
                       const wheel_state_t wheels[WHEEL_AXIS_COUNT], cc3_out_t *out)
{
    const wheel_state_t *wheel = &wheels[selected_axis];
    const float speed_limit = MANUAL_WHEEL_MAX_RPM * rpm_to_rad_s;
    bool body_ok = imu_status == CC_IMU_OK;
    for (unsigned i = 0; i < WHEEL_AXIS_COUNT; ++i)
        body_ok = body_ok && isfinite(g_core.rate[i]) &&
                  fabsf(g_core.rate[i]) < BENCH_BODY_RATE_CUTOFF_RAD_S;

    memset(out, 0, sizeof *out);
    for (unsigned i = 0; i < WHEEL_AXIS_COUNT; ++i)
        g_core.tlm.axis[i].wheel_cmd_rps = 0.0f;

    if (lease_until) {
        const bool wheel_ok = wheel->valid && isfinite(wheel->vel_rps) &&
            fabsf(wheel->vel_rps) < speed_limit &&
            (started || (wheel->moteus_mode == 0 && fabsf(wheel->vel_rps) <= 0.16f));
        if (now >= lease_until || g_core.mode != CC_MODE_WHEEL || !body_ok || !wheel_ok) {
#ifdef CUBE_BENCH_TRACE
            const char *reason = now >= lease_until ? "link" :
                g_core.mode != CC_MODE_WHEEL ? "idle" :
                imu_status != CC_IMU_OK ? "imu" :
                !body_ok ? "body_rate" :
                !wheel->valid ? "wheel_feedback" :
                !isfinite(wheel->vel_rps) || fabsf(wheel->vel_rps) >= speed_limit ? "wheel_speed" :
                "wheel_not_stopped";
            bench_trace_stop(now, reason);
#endif
            const cc_cmd_t idle = {.type = CC_CMD_MODE, .a = CC_MODE_IDLE};
            cc3_command_legacy(&g_core, &idle);
            lease_until = 0;
            stop_after = now + 120000;
        }
    }

    if (lease_until && command_value != 0.0f) {
        const bool torque_mode = command_mode == MANUAL_WHEEL_TORQUE;
        cc_out_t *command = &out->axis[selected_axis];
        command->enable = 1;
        command->wheel_cmd_rps = torque_mode ? 0.0f : command_value * rpm_to_rad_s;
        command->torque_max_nm = MANUAL_WHEEL_MAX_NM;
        g_core.tlm.axis[selected_axis].wheel_cmd_rps = command->wheel_cmd_rps;
        float torque = NAN;
        if (torque_mode) {
            const float taper_width = 0.25f * speed_limit;
            const float positive_limit = MANUAL_WHEEL_MAX_NM *
                fminf(1.0f, fmaxf(0.0f, (speed_limit - wheel->vel_rps) / taper_width));
            const float negative_limit = MANUAL_WHEEL_MAX_NM *
                fminf(1.0f, fmaxf(0.0f, (speed_limit + wheel->vel_rps) / taper_width));
            torque = fminf(positive_limit, fmaxf(-negative_limit, command_value));
        }
        wheel_manual_select(selected_axis, torque);
#ifdef CUBE_BENCH_TRACE
        bench_trace_torque(selected_axis, torque);
#endif
        started = true;
        return true;
    }

    if (stop_after && now >= stop_after && wheel->valid && wheel->moteus_mode == 0 &&
        fabsf(wheel->vel_rps) < 0.16f) {
        selected_axis = WHEEL_AXIS_COUNT;
        stop_after = 0;
        command_value = 0.0f;
        wheel_manual_select(WHEEL_AXIS_COUNT, NAN);
        return false;
    }

    wheel_manual_select(selected_axis, NAN);
    return true;
}
#endif
