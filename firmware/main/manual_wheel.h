#pragma once

#include "cube_core3.h"
#include "wheel.h"

#ifdef CUBE_WHEEL_MANUAL
enum {
    TC_WHEEL_MANUAL = 0x8c,
    TM_WHEEL_DIAGNOSTICS = 0x0c,
    TM_WHEEL_DIAGNOSTICS_SIZE = 91,
    MANUAL_WHEEL_VELOCITY = 0,
    MANUAL_WHEEL_TORQUE = 1
};

/* Access from the control and communications tasks requires the core mutex. */
bool track_live_busy(void);
bool manual_wheel_busy(void);
bool manual_wheel_arm(unsigned axis, uint8_t mode, uint64_t now);
bool manual_wheel_update(unsigned axis, uint8_t mode, float value, uint64_t now);
void manual_wheel_snapshot(const wheel_state_t wheels[WHEEL_AXIS_COUNT]);
void manual_wheel_pack_status(uint8_t out[TM_WHEEL_DIAGNOSTICS_SIZE], uint64_t now);
bool manual_wheel_step(uint64_t now, cc_imu_status_t imu_status,
                       const wheel_state_t wheels[WHEEL_AXIS_COUNT], cc3_out_t *out);
#endif
