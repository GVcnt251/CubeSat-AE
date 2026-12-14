#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "cube_core3.h"

/* Shared by control, camera and communications.
 * Every access after task creation must hold this mutex.
 */
extern cc3_t g_core;
extern SemaphoreHandle_t g_core_mtx;

#ifdef CUBE_TRACK_LIVE
enum { TC_TRACK_KEEPALIVE = 0x8A, TC_TRACK_STOP_REASON = 0x8D, TM_TRACK_STOP_REASON = 0x0D };
/* These functions require the core mutex. */
bool track_live_request(void);
bool track_live_keepalive(void);
const char *track_live_stop_reason(void);
#ifdef CUBE_GIMBAL_TEST
enum { TC_GIMBAL_TEST = 0x8B, TM_GIMBAL_TEST_RESULT = 0x0B, GIMBAL_TEST_RESULT_SIZE = 144 };
typedef enum {
    GIMBAL_TORQUE_RAMP = 'R', GIMBAL_BREAKAWAY = 'B', GIMBAL_CONTINUOUS_SPIN = 'S',
    GIMBAL_EXTERNAL_CUTOFF_SPIN = 'E', GIMBAL_SPIN_700 = 'H', GIMBAL_SPIN_1500 = 'F',
    GIMBAL_SPIN_5000 = 'U', GIMBAL_STEP_5000 = 'T', GIMBAL_STEP_5000_NO_ANGLE = 'J',
    GIMBAL_ROTATION_XYZ = 'A', GIMBAL_SPIN_2000_XYZ = 'D', GIMBAL_ATTITUDE_X = 'P'
} gimbal_test_profile_t;
bool track_live_gimbal_test(unsigned axis, gimbal_test_profile_t profile, unsigned profile_arg);
const char *track_live_gimbal_result(void);
#endif
#endif

#ifdef CUBE_TRACK_PROBE
enum { TC_TRACK_PROBE = 0x89 };
/* Called with the core mutex held. */
bool track_probe_arm(void);
#ifdef CUBE_TRACK_DIRECT
bool track_direct_request(void);
#endif
#endif

#ifdef CONFIG_CUBE_ALIGNMENT_BUZZER
enum { TC_ALIGNMENT_BUZZER = 0x8F };
void alignment_buzzer_init(void);
/* After initialization these functions run with the core mutex held. */
bool alignment_buzzer_enable(bool enabled);
bool alignment_buzzer_test(uint64_t now);
void alignment_buzzer_detection(uint64_t now, const cc_vision_t *vision);
void alignment_buzzer_update(uint64_t now, bool imu_valid, bool idle);
#endif

/* Telemetry configuration (TC_STREAM_CFG). */
extern volatile uint8_t g_state_hz, g_vision_hz, g_img_every;

#define CORE_LOCK()   xSemaphoreTake(g_core_mtx, portMAX_DELAY)
#define CORE_UNLOCK() xSemaphoreGive(g_core_mtx)
