#pragma once

#ifdef CUBE_BENCH_TRACE
#include "cube_core3.h"
#include "wheel.h"

enum {
    TC_BENCH_TRACE = 0x8e,
    TM_BENCH_TRACE_INFO = 0x0e,
    TM_BENCH_TRACE_SAMPLE = 0x0f,
    BENCH_TRACE_TRACK = 1,
    BENCH_TRACE_MANUAL = 2,
    BENCH_TRACE_REQUEST_SIZE = 6,
    BENCH_TRACE_INFO_SIZE = 52,
    BENCH_TRACE_SAMPLE_SIZE = 127,
};

/* Called under the core mutex, including when reading back a trace. */
void bench_trace_start(uint64_t now, uint8_t kind, uint8_t axis);
void bench_trace_keepalive(uint64_t now);
void bench_trace_stop(uint64_t now, const char *reason);
void bench_trace_begin_cycle(void);
void bench_trace_torque(unsigned axis, float torque_nm);
void bench_trace_record(uint64_t now, const cc3_t *core, cc_imu_status_t imu_status,
                        const wheel_state_t wheels[WHEEL_AXIS_COUNT], const cc_out_t *commands);
void bench_trace_pack_info(uint8_t out[BENCH_TRACE_INFO_SIZE]);
bool bench_trace_pack_sample(uint8_t out[BENCH_TRACE_SAMPLE_SIZE],
                             const uint8_t request[BENCH_TRACE_REQUEST_SIZE]);
#endif
