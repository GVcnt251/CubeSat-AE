#include "bench_trace.h"

#ifdef CUBE_BENCH_TRACE
#include <math.h>

#include "cc_proto.h"
#include "wire_le.h"

enum { TRACE_EMPTY, TRACE_RUNNING, TRACE_STOPPING, TRACE_READY };
enum {
    TRACE_VERSION = 1,
    TRACE_CAPACITY = 128,
    TRACE_SLOW_PERIOD_US = 40000,
    TRACE_POST_STOP_US = 400000,
};

_Static_assert(BENCH_TRACE_INFO_SIZE <= CC_MAX_PAYLOAD, "bench info payload too large");
_Static_assert(BENCH_TRACE_SAMPLE_SIZE <= CC_MAX_PAYLOAD, "bench sample payload too large");

typedef struct {
    uint32_t elapsed_us, keepalive_count, last_keepalive_us, keepalive_gap_us;
    uint8_t mode, track, imu_status, feedback_mask, enable_mask;
    float attitude[4];
    float rate[3], rpm[3], torque_nm[3];
    float command_rpm[3], feedforward_nm[3], torque_limit_nm[3];
    uint32_t feedback_age_us[3];
} trace_sample_t;

typedef struct {
    trace_sample_t samples[TRACE_CAPACITY];
    unsigned count, next;
} trace_ring_t;

static trace_ring_t fast, slow;
static uint8_t state, capture_kind, capture_axis;
static uint32_t capture_id, keepalive_count, keepalive_gap_us, max_keepalive_gap_us;
static uint64_t start_us, stop_us, last_keepalive_us, next_slow_us;
static uint64_t slow_period_us;
static const char *stop_reason;
static float feedforward_nm[WHEEL_AXIS_COUNT];

static uint32_t time_difference(uint64_t newer, uint64_t older)
{
    if (newer < older || newer - older >= UINT32_MAX) return UINT32_MAX;
    return (uint32_t)(newer - older);
}

void bench_trace_start(uint64_t now, uint8_t kind, uint8_t axis)
{
    ++capture_id;
    capture_kind = kind;
    capture_axis = axis;
    start_us = next_slow_us = now;
    slow_period_us = TRACE_SLOW_PERIOD_US;
    stop_us = last_keepalive_us = 0;
    keepalive_count = keepalive_gap_us = max_keepalive_gap_us = 0;
    stop_reason = "";
    fast.count = fast.next = slow.count = slow.next = 0;
    state = TRACE_RUNNING;
}

void bench_trace_keepalive(uint64_t now)
{
    if (state != TRACE_RUNNING || capture_kind != BENCH_TRACE_TRACK) return;

    keepalive_gap_us = time_difference(now, keepalive_count ? last_keepalive_us : start_us);
    if (keepalive_gap_us > max_keepalive_gap_us) max_keepalive_gap_us = keepalive_gap_us;
    last_keepalive_us = now;
    ++keepalive_count;
}

void bench_trace_stop(uint64_t now, const char *reason)
{
    if (state != TRACE_RUNNING) return;

    stop_us = now;
    stop_reason = reason;
    state = TRACE_STOPPING;
}

void bench_trace_begin_cycle(void)
{
    for (unsigned axis = 0; axis < WHEEL_AXIS_COUNT; ++axis) feedforward_nm[axis] = NAN;
}

void bench_trace_torque(unsigned axis, float torque_nm)
{
    feedforward_nm[axis] = torque_nm;
}

static void append_sample(trace_ring_t *ring, const trace_sample_t *sample)
{
    ring->samples[ring->next] = *sample;
    ring->next = (ring->next + 1) % TRACE_CAPACITY;
    if (ring->count < TRACE_CAPACITY) ++ring->count;
}

void bench_trace_record(uint64_t now, const cc3_t *core, cc_imu_status_t imu_status,
                        const wheel_state_t wheels[WHEEL_AXIS_COUNT], const cc_out_t *commands)
{
    if (state != TRACE_RUNNING && state != TRACE_STOPPING) return;

    trace_sample_t sample = {
        .elapsed_us = time_difference(now, start_us),
        .keepalive_count = keepalive_count,
        .last_keepalive_us = keepalive_count ? time_difference(last_keepalive_us, start_us) : UINT32_MAX,
        .keepalive_gap_us = keepalive_gap_us,
        .mode = core->mode,
        .track = core->trk,
        .imu_status = imu_status,
    };
    memcpy(sample.attitude, core->q, sizeof sample.attitude);
    memcpy(sample.rate, core->rate, sizeof sample.rate);

    for (unsigned axis = 0; axis < WHEEL_AXIS_COUNT; ++axis) {
        const wheel_state_t *wheel = &wheels[axis];
        const bool enabled = commands && commands[axis].enable;
        if (wheel->valid) sample.feedback_mask |= 1u << axis;
        if (enabled) sample.enable_mask |= 1u << axis;
        sample.rpm[axis] = wheel->vel_rps * 9.549296586f;
        sample.torque_nm[axis] = wheel->torque_nm;
        sample.feedback_age_us[axis] = wheel->feedback_us
            ? time_difference(now, wheel->feedback_us) : UINT32_MAX;
        sample.command_rpm[axis] = enabled ? commands[axis].wheel_cmd_rps * 9.549296586f : 0.0f;
        sample.torque_limit_nm[axis] = enabled ? commands[axis].torque_max_nm : 0.0f;
        sample.feedforward_nm[axis] = enabled ? feedforward_nm[axis] : NAN;
    }

    append_sample(&fast, &sample);
    if (now >= next_slow_us) {
        if (capture_kind == BENCH_TRACE_TRACK && slow.count == TRACE_CAPACITY) {
            /* Preserve startup at full overview resolution, then thin the
             * remainder in place. The independent stop ring stays dense. */
            unsigned write = 16;
            for (unsigned read = 16; read < TRACE_CAPACITY; read += 2)
                slow.samples[write++] = slow.samples[read];
            slow.count = slow.next = write;
            slow_period_us *= 2;
        }
        append_sample(&slow, &sample);
        next_slow_us = now + slow_period_us;
    }

    if (state == TRACE_STOPPING && now - stop_us >= TRACE_POST_STOP_US) state = TRACE_READY;
}

void bench_trace_pack_info(uint8_t out[BENCH_TRACE_INFO_SIZE])
{
    memset(out, 0, BENCH_TRACE_INFO_SIZE);
    out[0] = TRACE_VERSION;
    out[1] = state;
    out[2] = capture_kind;
    out[3] = capture_axis;
    cc_write_le32(out + 4, capture_id);
    cc_write_le32(out + 8, state >= TRACE_STOPPING ? time_difference(stop_us, start_us) : UINT32_MAX);
    cc_write_le32(out + 12, fast.count);
    cc_write_le32(out + 16, slow.count);
    cc_write_le32(out + 20, keepalive_count);
    cc_write_le32(out + 24, max_keepalive_gap_us);

    if (stop_reason) {
        const size_t space = BENCH_TRACE_INFO_SIZE - 28;
        const size_t len = strlen(stop_reason);
        memcpy(out + 28, stop_reason, len < space ? len : space);
    }
}

static uint8_t *pack_floats(uint8_t *out, const float *values, unsigned count)
{
    for (unsigned i = 0; i < count; ++i, out += 4) cc_write_le_float(out, values[i]);
    return out;
}

bool bench_trace_pack_sample(uint8_t out[BENCH_TRACE_SAMPLE_SIZE],
                             const uint8_t request[BENCH_TRACE_REQUEST_SIZE])
{
    const unsigned stream = request[4];
    const unsigned index = request[5];
    const trace_ring_t *ring = stream == 0 ? &fast : &slow;
    if (state != TRACE_READY || cc_read_le32(request) != capture_id ||
        stream > 1 || index >= ring->count) return false;

    const unsigned slot = (ring->next + TRACE_CAPACITY - ring->count + index) % TRACE_CAPACITY;
    const trace_sample_t *sample = &ring->samples[slot];
    memcpy(out, request, BENCH_TRACE_REQUEST_SIZE);
    cc_write_le32(out + 6, sample->elapsed_us);
    cc_write_le32(out + 10, sample->keepalive_count);
    cc_write_le32(out + 14, sample->last_keepalive_us);
    cc_write_le32(out + 18, sample->keepalive_gap_us);
    out[22] = sample->mode;
    out[23] = sample->track;
    out[24] = sample->imu_status;
    out[25] = sample->feedback_mask;
    out[26] = sample->enable_mask;
    uint8_t *p = pack_floats(out + 27, sample->attitude, 4);
    p = pack_floats(p, sample->rate, WHEEL_AXIS_COUNT);
    p = pack_floats(p, sample->rpm, WHEEL_AXIS_COUNT);
    p = pack_floats(p, sample->torque_nm, WHEEL_AXIS_COUNT);
    p = pack_floats(p, sample->command_rpm, WHEEL_AXIS_COUNT);
    p = pack_floats(p, sample->feedforward_nm, WHEEL_AXIS_COUNT);
    p = pack_floats(p, sample->torque_limit_nm, WHEEL_AXIS_COUNT);
    for (unsigned axis = 0; axis < WHEEL_AXIS_COUNT; ++axis, p += 4) {
        cc_write_le32(p, sample->feedback_age_us[axis]);
    }
    return true;
}
#endif
