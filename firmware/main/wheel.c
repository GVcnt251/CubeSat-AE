#include "wheel.h"
#ifdef CUBE_TRACK_HORIZONTAL_ONLY
#include "track_pointing.h"
#endif

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"
#include "can_port.h"
#include "moteus_proto.h"
#ifdef CUBE_MOTEUS_CONFIG_READ
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#if !defined(CONFIG_CUBE_REAL_WHEEL_READ_ONLY) || defined(CUBE_TRACK_LIVE) || defined(CUBE_TRACK_PROBE)
#error "Configuration readout requires a read-only wheel build"
#endif
#endif
#if defined(CUBE_TRACK_PROBE) || defined(CUBE_TRACK_LIVE)
#include "wire_le.h"
#endif

static const char *TAG = "wheel";

#define TWO_PI 6.28318530718f
#define WHEEL_REPLY_TIMEOUT_US 50000ULL
#define WHEEL_RX_LIMIT 4U

_Static_assert((int)WHEEL_AXIS_COUNT == (int)CAN_PORT_COUNT, "CAN port count must match wheel axes");

#ifndef CONFIG_CUBE_REAL_WHEEL_READ_ONLY
static bool command_valid(const cc_out_t *command)
{
    return command != NULL &&
           isfinite(command->wheel_cmd_rps) &&
           isfinite(command->torque_max_nm) &&
           isfinite(command->accel_limit_rps2) &&
           command->torque_max_nm > 0.0f &&
           command->accel_limit_rps2 > 0.0f;
}
#endif

#ifdef CONFIG_CUBE_WHEEL_FAKE

static float s_velocity[WHEEL_AXIS_COUNT];
static uint64_t s_last_us;
static bool s_have_time;

int wheel_init(void)
{
    memset(s_velocity, 0, sizeof(s_velocity));
    s_last_us = 0;
    s_have_time = false;

    ESP_LOGW(TAG, "Three simulated wheels enabled");
    return 0;
}

void wheels_update(
    const cc_out_t commands[WHEEL_AXIS_COUNT],
    wheel_state_t states[WHEEL_AXIS_COUNT])
{
    if (states == NULL) {
        return;
    }

    uint64_t now = (uint64_t)esp_timer_get_time();
    float dt = s_have_time
        ? (float)(now - s_last_us) * 1e-6f
        : 0.005f;

    s_last_us = now;
    s_have_time = true;

    for (unsigned axis = 0; axis < WHEEL_AXIS_COUNT; ++axis) {
        const cc_out_t *command =
            commands != NULL ? &commands[axis] : NULL;

        if (command_valid(command) && command->enable) {
            float step = command->accel_limit_rps2 * dt;
            float delta =
                command->wheel_cmd_rps - s_velocity[axis];

            s_velocity[axis] +=
                fmaxf(-step, fminf(step, delta));
        }

        /*
         * Disabled wheels coast at their current simulated velocity.
         * This is a simple model, without friction or motor dynamics.
         */
        states[axis] = (wheel_state_t) {
            .vel_rps = s_velocity[axis],
            .torque_nm = 0.0f,
            .vbat_v = 22.2f,
            .valid = true
        };
    }
}

#else

typedef struct {
    wheel_state_t state;
    uint64_t last_reply_us;
    bool have_reply;
    bool motor_fault;
} wheel_runtime_t;

#ifdef CUBE_TRACK_LIVE
static float s_track_ff_nm[3];
#ifdef CUBE_TRACK_HORIZONTAL_ONLY
static float s_track_speed_kd_scale[WHEEL_AXIS_COUNT];
void wheel_track_hold_speed(unsigned axis, float kd_scale) { s_track_speed_kd_scale[axis] = kd_scale; }
#endif

void wheel_track_feedforward(const float torque_nm[3])
{
    if (torque_nm) memcpy(s_track_ff_nm, torque_nm, sizeof s_track_ff_nm);
    else {
        memset(s_track_ff_nm, 0, sizeof s_track_ff_nm);
#ifdef CUBE_TRACK_HORIZONTAL_ONLY
        memset(s_track_speed_kd_scale, 0, sizeof s_track_speed_kd_scale);
#endif
    }
}
#endif
static wheel_runtime_t s_wheels[WHEEL_AXIS_COUNT];
static bool s_can_ok;
#ifdef CUBE_WHEEL_MANUAL
static unsigned s_manual_wheel_axis = WHEEL_AXIS_COUNT;
static float s_manual_wheel_torque;

void wheel_manual_select(unsigned axis, float feedforward_nm)
{
    s_manual_wheel_axis = axis;
    s_manual_wheel_torque = feedforward_nm;
}
#endif
#ifdef CUBE_GIMBAL_TEST
static bool s_gimbal_torque_active;
static float s_gimbal_torque_nm;
static float s_gimbal_position_rev;
static float s_gimbal_velocity_limit;
static bool s_gimbal_native_velocity;
static float s_gimbal_native_accel_limit;
static unsigned s_gimbal_torque_axis = WHEEL_AXIS_COUNT;
static bool s_gimbal_xyz_selected;
static bool s_gimbal_xyz_was_driving;
static float s_gimbal_xyz_speed_limit;

void wheel_gimbal_torque(unsigned axis, bool active, float torque_nm)
{
    s_gimbal_torque_axis = axis;
    s_gimbal_xyz_selected = false;
    s_gimbal_torque_active = active;
    s_gimbal_torque_nm = torque_nm;
    s_gimbal_position_rev = NAN;
    s_gimbal_native_velocity = false;
}

void wheel_gimbal_select_xyz(float speed_limit_rev_s)
{
    wheel_gimbal_torque(WHEEL_AXIS_COUNT, false, 0.0f);
    s_gimbal_xyz_selected = true;
    s_gimbal_xyz_speed_limit = speed_limit_rev_s;
}

void wheel_gimbal_position(unsigned axis, float position_rev, float feedforward_nm, float velocity_limit)
{
    s_gimbal_torque_axis = axis;
    s_gimbal_xyz_selected = false;
    s_gimbal_torque_active = false;
    s_gimbal_position_rev = position_rev;
    s_gimbal_torque_nm = feedforward_nm;
    s_gimbal_velocity_limit = velocity_limit;
    s_gimbal_native_velocity = false;
}

void wheel_gimbal_velocity(unsigned axis, float feedforward_nm, float velocity_limit, float accel_limit)
{
    wheel_gimbal_position(axis, NAN, feedforward_nm, velocity_limit);
    s_gimbal_native_velocity = true;
    s_gimbal_native_accel_limit = accel_limit;
}
#endif
#ifdef CONFIG_CUBE_REAL_WHEEL_READ_ONLY
static unsigned s_poll_axis;
#if defined(CUBE_TRACK_LIVE) && CUBE_TRACK_LIVE_AXES == 4
static unsigned s_live_poll_step;
static bool s_live_was_driving;
#endif
#endif

static const unsigned s_motor_id[WHEEL_AXIS_COUNT] = {
    CONFIG_CUBE_MOTEUS_ID_X,
    CONFIG_CUBE_MOTEUS_ID_Y,
    CONFIG_CUBE_MOTEUS_ID
};

static const int s_sign[WHEEL_AXIS_COUNT] = {
    CONFIG_CUBE_WHEEL_SIGN_X,
    CONFIG_CUBE_WHEEL_SIGN_Y,
    CONFIG_CUBE_WHEEL_SIGN
};

static const char *const s_axis_name[WHEEL_AXIS_COUNT] = {
    "X", "Y", "Z"
};

#ifdef CUBE_MOTEUS_CONFIG_READ
static void read_moteus_config(unsigned axis)
{
    static const char *const parameters[] = {
        "servo.max_current_A", "servo.max_velocity", "servo.max_power_W",
        "servo.default_velocity_limit", "servo.default_accel_limit",
        "servo.max_position_slip", "servo.max_velocity_slip",
        "servo.pid_position.kp", "servo.pid_position.ki", "servo.pid_position.kd",
        "servo.pid_position.ilimit", "servopos.position_min", "servopos.position_max",
        "servo.voltage_mode_control", "servo.fixed_voltage_mode", "servo.timeout_mode",
        "motor.Kv", "motor.v_per_hz", "motor.poles", "motor.resistance_ohm", "motor.phase_invert",
        "motor_position.rotor_to_output_ratio", "motor_position.commutation_source",
        "motor_position.output.source", "motor_position.output.sign",
        "motor_position.sources.0.type", "motor_position.sources.0.cpr",
        "motor_position.sources.0.pll_filter_hz",
    };
    const uint32_t write_id = moteus_can_id(0, s_motor_id[axis], 0);
    const uint32_t poll_id = moteus_can_id(0, s_motor_id[axis], 1);
    const uint32_t reply_id = moteus_can_id(s_motor_id[axis], 0, 0);

    for (size_t index = 0; index < sizeof(parameters) / sizeof(parameters[0]); ++index) {
        char command[61];
        const int length = snprintf(command, sizeof command, "conf get %s\n", parameters[index]);
        if (length <= 0 || (size_t)length >= sizeof command) continue;
        can_frame_t request = {.id = write_id, .len = 64};
        memset(request.data, 0x50, sizeof request.data);
        request.data[0] = 0x40; /* Client diagnostic data, channel 1. */
        request.data[1] = 1;
        request.data[2] = (uint8_t)length;
        memcpy(request.data + 3, command, (size_t)length);
        if (can_port_send(axis, &request) != ESP_OK) {
            ESP_LOGW(TAG, "MOTEUS_CONF %s %s: TX failed", s_axis_name[axis], parameters[index]);
            continue;
        }
        char answer[145] = {0};
        size_t used = 0;
        const can_frame_t poll = {.id = poll_id, .len = 3, .data = {0x42, 1, 48}};
        for (unsigned attempt = 0; attempt < 12; ++attempt) {
            vTaskDelay(pdMS_TO_TICKS(12));
            if (can_port_send(axis, &poll) != ESP_OK) continue;
            vTaskDelay(pdMS_TO_TICKS(10));
            for (unsigned frame = 0; frame < 4; ++frame) {
                can_frame_t reply;
                if (!can_port_recv(axis, &reply)) break;
                if (reply.id != reply_id || reply.len < 3 ||
                    reply.data[0] != 0x41 || reply.data[1] != 1) continue;
                size_t bytes = reply.data[2];
                if (bytes > (size_t)reply.len - 3 || bytes >= sizeof(answer) - used) continue;
                memcpy(answer + used, reply.data + 3, bytes);
                used += bytes;
            }
            if (strstr(answer, "OK\n") || strstr(answer, "OK\r\n") ||
                strstr(answer, "ERR") || (used && strchr(answer, '\n'))) break;
        }
        for (size_t i = 0; i < used; ++i)
            if (answer[i] == '\r' || answer[i] == '\n') answer[i] = ' ';
        ESP_LOGI(TAG, "MOTEUS_CONF %s %s: %s", s_axis_name[axis], parameters[index], used ? answer : "no reply");
    }
    ESP_LOGI(TAG, "MOTEUS_CONF_DONE %s", s_axis_name[axis]);
}
#endif

int wheel_init(void)
{
    memset(s_wheels, 0, sizeof(s_wheels));
    s_can_ok = false;
#ifdef CONFIG_CUBE_REAL_WHEEL_READ_ONLY
    s_poll_axis = 0;
#if defined(CUBE_TRACK_LIVE) && CUBE_TRACK_LIVE_AXES == 4
    s_live_poll_step = 0;
    s_live_was_driving = false;
#endif
#endif

    unsigned configured = 0;

    for (unsigned axis = 0; axis < WHEEL_AXIS_COUNT; ++axis) {
        if (s_motor_id[axis] == 0) {
            ESP_LOGW(TAG, "Wheel %s is not configured",
                     s_axis_name[axis]);
            continue;
        }

        if (s_motor_id[axis] > 127 ||
            (s_sign[axis] != 1 && s_sign[axis] != -1)) {
            ESP_LOGE(TAG, "Invalid configuration for wheel %s",
                     s_axis_name[axis]);
            return -1;
        }

        configured++;
    }

    if (configured == 0) {
        ESP_LOGE(TAG, "No wheels configured");
        return -1;
    }

#ifdef CUBE_TRACK_LIVE
    ESP_LOGI(TAG, "TRACK continuo limitado: mascara de eixos %u", (unsigned)CUBE_TRACK_LIVE_AXES);
#elif defined(CUBE_TRACK_DIRECT)
    ESP_LOGI(TAG, "TRACK limitado: apenas roda Z, por pedido explicito");
#elif defined(CONFIG_CUBE_REAL_WHEEL_READ_ONLY)
    ESP_LOGI(TAG, "Rodas reais: ensaio de leitura CAN, atuacao desativada");
#endif
    s_can_ok = can_port_init() == ESP_OK;
#ifdef CUBE_MOTEUS_CONFIG_READ
    if (s_can_ok) {
        if (s_motor_id[WHEEL_AXIS_X]) read_moteus_config(WHEEL_AXIS_X);
        if (s_motor_id[WHEEL_AXIS_Z]) read_moteus_config(WHEEL_AXIS_Z);
    }
#endif
    return s_can_ok ? 0 : -1;
}

static void wheel_apply_reply(
    unsigned axis,
    const moteus_status_t *status)
{
    wheel_runtime_t *wheel = &s_wheels[axis];

    /*
     * A reported fault blocks actuation immediately, even when
     * the reply does not contain all requested measurements.
     */
    const bool output_limited = status->have_mode && status->mode == 10 &&
                                status->fault >= 96 && status->fault <= 106;
    const bool fault = status->have_aux && status->fault != 0 && !output_limited;
    if (status->have_aux) wheel->state.moteus_fault = status->fault;
    if (fault) {
        if (!wheel->motor_fault) {
            ESP_LOGE(TAG, "Wheel %s fault: %u",
                     s_axis_name[axis],
                     (unsigned)status->fault);
        }

        wheel->motor_fault = true;
        wheel->state.valid = false;
    }

    /*
     * Only complete replies refresh feedback and clear a previous
     * fault. Partial replies cannot make an old state usable.
     */
    if (!status->have_mode ||
        !status->have_motion ||
        !status->have_aux) {
        return;
    }

    if (!isfinite(status->velocity_rev_s) ||
        !isfinite(status->torque_nm) ||
        !isfinite(status->voltage_v)) {
        wheel->have_reply = false;
        wheel->state.valid = false;
        return;
    }

    float velocity =
        (float)s_sign[axis] * status->velocity_rev_s * TWO_PI;

    if (!isfinite(velocity)) {
        wheel->have_reply = false;
        wheel->state.valid = false;
        return;
    }

    wheel->state.vel_rps = velocity;
    wheel->state.torque_nm =
        (float)s_sign[axis] * status->torque_nm;
    wheel->state.vbat_v = status->voltage_v;
    wheel->state.temp_c = status->temp_c;
    wheel->state.iq_a = status->iq_a;
    wheel->state.position_rev = (float)s_sign[axis] * status->position_rev;
    wheel->state.moteus_mode = status->mode;

    wheel->motor_fault = fault;
    wheel->last_reply_us = (uint64_t)esp_timer_get_time();
    wheel->state.feedback_us = wheel->last_reply_us;
    wheel->have_reply = true;
}

static void wheel_receive(unsigned axis)
{
    if (s_motor_id[axis] == 0) return;
    for (unsigned received = 0; received < WHEEL_RX_LIMIT; ++received) {
        can_frame_t frame;
        if (!can_port_recv(axis, &frame)) break;
        if (frame.id != moteus_can_id(s_motor_id[axis], 0, 0)) continue;
        moteus_status_t status = {0};
        if (moteus_parse_reply(frame.data, frame.len, &status) == 0) {
            wheel_apply_reply(axis, &status);
        }
    }
}

#if defined(CUBE_TRACK_PROBE) || defined(CUBE_TRACK_LIVE)
static size_t pack_limited_position(uint8_t *data, float position, float velocity,
                                    float max_torque, float velocity_limit,
                                    float feedforward_nm, float kp_scale, float kd_scale,
                                    float accel_limit)
{
    memset(data, 0x50, 64);
    static const uint8_t header[] = {0x01, 0x00, 10, 0x0c, 6, 0x20};
    memcpy(data, header, sizeof header);
    cc_write_le_float(data + 6, position);
    cc_write_le_float(data + 10, velocity);
    cc_write_le_float(data + 14, feedforward_nm);
    cc_write_le_float(data + 18, kp_scale);
    cc_write_le_float(data + 22, kd_scale);
    cc_write_le_float(data + 26, max_torque);
    data[30] = 0x0f;
    data[31] = 0x27;
#if defined(CUBE_TRACK_LIVE) && !defined(CUBE_GIMBAL_TEST)
    cc_write_le_float(data + 32, 0.05f);
#else
    cc_write_le_float(data + 32, 0.12f);
#endif
    cc_write_le_float(data + 36, velocity_limit);
    cc_write_le_float(data + 40, accel_limit);
    data[44] = 0x0d;
    data[45] = 0x2b;
    cc_write_le_float(data + 46, 0.0f);  /* no position integral term */
    moteus_pack_query(data + 50);
    return 64;
}
#endif

static void wheel_send(
    unsigned axis,
    const cc_out_t *command)
{
    wheel_runtime_t *wheel = &s_wheels[axis];
    uint8_t buffer[64];
    size_t length;

#ifdef CONFIG_CUBE_REAL_WHEEL_READ_ONLY
#if defined(CUBE_TRACK_LIVE)
    bool enabled_axis = (CUBE_TRACK_LIVE_AXES & (1u << axis)) != 0;
#ifdef CUBE_GIMBAL_TEST
    if (s_gimbal_xyz_selected) enabled_axis = true;
    else if (s_gimbal_torque_axis < WHEEL_AXIS_COUNT) enabled_axis = axis == s_gimbal_torque_axis;
#endif
#ifdef CUBE_WHEEL_MANUAL
    if (s_manual_wheel_axis < WHEEL_AXIS_COUNT) enabled_axis = axis == s_manual_wheel_axis;
#endif
    if (enabled_axis && command) {
        const float velocity = s_sign[axis] * command->wheel_cmd_rps / TWO_PI;
        const float limit = TRACK_WHEEL_LIMIT_REV_S;
        if (command->enable && wheel->state.valid && isfinite(velocity)) {
#ifndef CUBE_TRACK_HORIZONTAL_ONLY
            const float target = fminf(limit, fmaxf(-limit, velocity));
#else
            (void)limit;
#endif
#ifdef CUBE_WHEEL_MANUAL
            if (axis == s_manual_wheel_axis) {
                const bool torque_mode = isfinite(s_manual_wheel_torque);
                /* The manual demo sends a velocity step, without a moteus acceleration trajectory. */
                length = pack_limited_position(buffer, NAN, torque_mode ? 0.0f : velocity,
                    command->torque_max_nm, MANUAL_WHEEL_MAX_RPM / 60.0f,
                    torque_mode ? s_sign[axis] * s_manual_wheel_torque : 0.0f,
                    0.0f, torque_mode ? 0.0f : 1.0f, -1.0f);
            } else
#endif
#ifdef CUBE_GIMBAL_TEST
            if (s_gimbal_xyz_selected) {
                const float speed_limit = s_gimbal_xyz_speed_limit;
                const float speed = fminf(speed_limit, fmaxf(-speed_limit, velocity));
                const float accel = command->accel_limit_rps2 / TWO_PI;
                length = pack_limited_position(buffer, NAN, speed, command->torque_max_nm,
                                               speed_limit, 0.0f, 0.0f, 1.0f, accel);
            } else if (axis == s_gimbal_torque_axis && s_gimbal_torque_active) {
                length = pack_limited_position(buffer, NAN, 0.0f, command->torque_max_nm,
                                               GIMBAL_TORQUE_SPEED_LIMIT_REV_S,
                                               s_sign[axis] * s_gimbal_torque_nm, 0.0f, 0.0f, 0.15f);
            } else if (axis == s_gimbal_torque_axis && s_gimbal_native_velocity) {
                const float speed = fminf(s_gimbal_velocity_limit, fmaxf(-s_gimbal_velocity_limit, velocity));
                length = pack_limited_position(buffer, NAN, speed, command->torque_max_nm,
                    s_gimbal_velocity_limit, s_sign[axis] * s_gimbal_torque_nm, 0.0f, 1.0f,
                    s_gimbal_native_accel_limit);
            } else if (axis == s_gimbal_torque_axis && isfinite(s_gimbal_position_rev)) {
                const float accel_limit = s_gimbal_velocity_limit >= 25.0f ? 1.0f :
                    s_gimbal_velocity_limit > GIMBAL_SPIN_TARGET_RPM / 60.0f ? 0.6f : 0.45f;
                length = pack_limited_position(buffer, s_sign[axis] * s_gimbal_position_rev, 0.0f,
                                               command->torque_max_nm, s_gimbal_velocity_limit,
                                               s_sign[axis] * s_gimbal_torque_nm, 0.75f, 0.7f, accel_limit);
            } else
#endif
            {
#ifdef CUBE_TRACK_HORIZONTAL_ONLY
                if (s_track_speed_kd_scale[axis] > 0.0f) {
                    length = pack_limited_position(buffer, NAN, velocity, command->torque_max_nm,
                                                   TRACK_HORIZONTAL_WHEEL_LIMIT_REV_S,
                                                   0.0f, 0.0f, s_track_speed_kd_scale[axis], -1.0f);
                } else {
                    length = pack_limited_position(buffer, NAN, 0.0f, command->torque_max_nm,
                                                   TRACK_HORIZONTAL_WHEEL_LIMIT_REV_S,
                                                   s_sign[axis] * s_track_ff_nm[axis], 0.0f, 0.0f, -1.0f);
                }
#else
                /* Follow the moteus velocity trajectory from the current position. */
                length = pack_limited_position(buffer, NAN, target, command->torque_max_nm, limit,
                                               s_sign[axis] * s_track_ff_nm[axis], 1.0f, 1.0f,
                                               command->accel_limit_rps2 / TWO_PI);
#endif
            }
        } else {
            length = moteus_pack_stop(buffer, 1);
        }
    } else {
        length = moteus_pack_query(buffer);
    }
#elif defined(CUBE_TRACK_PROBE)
    if (axis == WHEEL_AXIS_Z && command) {
        length = command->enable && wheel->state.valid
            ? pack_limited_position(buffer, NAN, copysignf(0.05f, s_sign[axis] * command->wheel_cmd_rps),
                                    0.01f, 0.05f, 0.0f, 0.0f, 0.35f, 0.15f)
            : moteus_pack_stop(buffer, 1);
    } else {
        length = moteus_pack_query(buffer);
    }
#else
    (void)command;
    length = moteus_pack_query(buffer);
#endif
#else
    bool enabled = command_valid(command) &&
                   command->enable &&
                   wheel->state.valid;

    if (enabled) {
        length = moteus_pack_velocity(
            buffer,
            (float)s_sign[axis] *
                command->wheel_cmd_rps / TWO_PI,
            command->torque_max_nm,
            command->accel_limit_rps2 / TWO_PI,
            1);
    } else {
        /* STOP also requests feedback, allowing initial discovery. */
        length = moteus_pack_stop(buffer, 1);
    }
#endif

    can_frame_t frame = {
        .id = moteus_can_id(0, s_motor_id[axis], 1),
        .len = 0
    };

    if (length == 0 || length > sizeof(frame.data)) {
        wheel->state.valid = false;
        wheel->have_reply = false;
        return;
    }

    frame.len = (uint8_t)length;
    memcpy(frame.data, buffer, length);

    if (can_port_send(axis, &frame) != ESP_OK) {
        wheel->state.valid = false;
        wheel->have_reply = false;
    }
}

void wheels_update(
    const cc_out_t commands[WHEEL_AXIS_COUNT],
    wheel_state_t states[WHEEL_AXIS_COUNT])
{
    if (states == NULL) {
        return;
    }

    if (!s_can_ok) {
        for (unsigned axis = 0;
             axis < WHEEL_AXIS_COUNT;
             ++axis) {
            s_wheels[axis].state.valid = false;
            states[axis] = s_wheels[axis].state;
        }
        return;
    }

#ifdef CONFIG_CUBE_REAL_WHEEL_READ_ONLY
    /* Poll one bus per cycle. Each wheel is sampled every 15 ms at 200 Hz. */
    unsigned poll_axis;
#if defined(CUBE_TRACK_LIVE) && CUBE_TRACK_LIVE_AXES == 4
    unsigned priority_axis = WHEEL_AXIS_Z;
#ifdef CUBE_GIMBAL_TEST
    if (s_gimbal_torque_axis < WHEEL_AXIS_COUNT) priority_axis = s_gimbal_torque_axis;
#endif
#ifdef CUBE_WHEEL_MANUAL
    if (s_manual_wheel_axis < WHEEL_AXIS_COUNT) priority_axis = s_manual_wheel_axis;
#endif
    bool prioritize = true;
#ifdef CUBE_GIMBAL_TEST
    prioritize = !s_gimbal_xyz_selected;
#endif
    const bool driving = prioritize && commands && commands[priority_axis].enable;
    if (prioritize && commands && s_live_was_driving && !driving) {
        poll_axis = priority_axis;
    } else if (driving) {
        const unsigned step = s_live_poll_step++ % 4;
        poll_axis = (priority_axis + step % 2 + (step == 3)) % WHEEL_AXIS_COUNT;
    } else
    /* Continue polling all controllers after the first STOP frame. */
#endif
    {
        poll_axis = s_poll_axis;
        s_poll_axis = (s_poll_axis + 1) % WHEEL_AXIS_COUNT;
    }
#if defined(CUBE_TRACK_LIVE) && CUBE_TRACK_LIVE_AXES == 4
    s_live_was_driving = driving;
#endif
#if defined(CUBE_TRACK_HORIZONTAL_ONLY) && CUBE_TRACK_LIVE_AXES == 6
    if (commands) {
        wheel_receive(WHEEL_AXIS_Y);
        wheel_receive(WHEEL_AXIS_Z);
        if (poll_axis == WHEEL_AXIS_X) wheel_receive(WHEEL_AXIS_X);
    } else
#endif
    wheel_receive(poll_axis);
#else
    for (unsigned axis = 0; axis < WHEEL_AXIS_COUNT; ++axis) wheel_receive(axis);
#endif

    uint64_t now = (uint64_t)esp_timer_get_time();

    for (unsigned axis = 0; axis < WHEEL_AXIS_COUNT; ++axis) {
        wheel_runtime_t *wheel = &s_wheels[axis];

        wheel->state.valid =
            s_motor_id[axis] != 0 &&
            wheel->have_reply &&
            !wheel->motor_fault &&
            (now - wheel->last_reply_us <
                WHEEL_REPLY_TIMEOUT_US);
    }

#ifdef CONFIG_CUBE_REAL_WHEEL_READ_ONLY
#ifdef CUBE_GIMBAL_TEST
    const bool xyz_driving = s_gimbal_xyz_selected && commands && commands[0].enable;
    if (s_gimbal_xyz_selected && commands && xyz_driving != s_gimbal_xyz_was_driving) {
        /* Send the start and stop to all three drives in this control cycle. */
        for (unsigned axis = 0; axis < WHEEL_AXIS_COUNT; ++axis)
            if (s_motor_id[axis] != 0) wheel_send(axis, &commands[axis]);
    } else
#endif
#if defined(CUBE_TRACK_HORIZONTAL_ONLY) && CUBE_TRACK_LIVE_AXES == 6
    if (commands) {
        /* Dispatch both pulse edges on the same control tick, including STOP. */
        wheel_send(WHEEL_AXIS_Y, &commands[WHEEL_AXIS_Y]);
        wheel_send(WHEEL_AXIS_Z, &commands[WHEEL_AXIS_Z]);
        if (poll_axis == WHEEL_AXIS_X && s_motor_id[WHEEL_AXIS_X])
            wheel_send(WHEEL_AXIS_X, &commands[WHEEL_AXIS_X]);
    } else
#endif
    if (s_motor_id[poll_axis] != 0) {
        wheel_send(poll_axis, commands ? &commands[poll_axis] : NULL);
    }
#ifdef CUBE_GIMBAL_TEST
    s_gimbal_xyz_was_driving = xyz_driving;
#endif
#else
    for (unsigned axis = 0; axis < WHEEL_AXIS_COUNT; ++axis) {
        if (s_motor_id[axis] != 0) {
            const cc_out_t *command =
                commands != NULL ? &commands[axis] : NULL;

            wheel_send(axis, command);
        }
    }
#endif
    for (unsigned axis = 0; axis < WHEEL_AXIS_COUNT; ++axis) {
        states[axis] = s_wheels[axis].state;
    }
}

#endif

wheel_state_t wheel_update(const cc_out_t *command)
{
    cc_out_t commands[WHEEL_AXIS_COUNT] = { 0 };
    wheel_state_t states[WHEEL_AXIS_COUNT] = { 0 };

    if (command != NULL) {
        commands[WHEEL_AXIS_Z] = *command;
    }

    wheels_update(commands, states);
    return states[WHEEL_AXIS_Z];
}
