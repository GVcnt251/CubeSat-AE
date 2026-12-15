"""Exercise the actual optical TRACK loop with a host clock and simulated CAN feedback."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
MAIN = ROOT / "firmware" / "main"

STUBS = r"""
#include <assert.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "track_pointing.h"
#include <stdlib.h>
#undef assert
#define assert(condition) do { if (!(condition)) { fprintf(stderr, "FAILED: %s\n", #condition); exit(1); } } while (0)
#define CONFIG_CUBE_MOTEUS_ID_X 1
#define CONFIG_CUBE_MOTEUS_ID_Y 1
#define ESP_LOGI(tag, ...) ((void)0)
#define ESP_LOGW(tag, ...) ((void)0)
static cc3_t g_core;
static uint64_t now_us, camera_last_frame_us;
static uint64_t esp_timer_get_time(void) { return now_us; }
static float ff[3], kd[3];
void wheel_track_feedforward(const float torque[3]) {
    if (torque) memcpy(ff, torque, sizeof ff);
    else { memset(ff, 0, sizeof ff); memset(kd, 0, sizeof kd); }
}
void wheel_track_hold_speed(unsigned axis, float gain) { kd[axis] = gain; }
"""

TEST = r"""
static wheel_state_t wheels[3];
static cc3_out_t out;
static float gyro_z;
static float pixel_y = 119.5f;
static void tick(float rate, int frame, float x, bool keepalive) {
    now_us += 5000;
    for (int i = 0; i < 3; i++) wheels[i].feedback_us = now_us;
    if (frame) {
        camera_last_frame_us = now_us;
        if (frame == 2) {
            cc_det_t d = {.found = 1, .x = x, .y = pixel_y, .area = 30, .contrast = 50};
            cc_vision_t vis;
            assert(cc3_on_detection(&g_core, now_us - 10000, now_us, &d, &vis));
        }
    }
    cc3_meas_t m = {.gyro = {0, rate, gyro_z}, .motor_valid_mask = 7};
    cc_imu_status_t status = cc3_step_with_imu(&g_core, now_us, &m, 1, &out);
    if (keepalive && s_live_lease_until) assert(track_live_keepalive());
    wheel_track_feedforward(NULL);
    track_live_step(now_us, status, wheels, &out);
}
static void start(void) {
    assert(cc3_init(&g_core, NULL));
    g_core.mode = CC_MODE_IDLE;
    g_core.calibrated = g_core.calibrated_once = 1;
    g_core.tlm.motor_valid_mask = 7;
    g_core.tlm.imu_status = CC_IMU_OK;
    s_live_stop_until = s_live_lease_until = 0;
    now_us = camera_last_frame_us = 1000000;
    for (int i = 0; i < 3; i++) wheels[i] = (wheel_state_t){.valid = true};
    assert(track_live_request());
    for (int i = 0; i < 200; i++) {
        tick(0, 1, 0, true);
        wheels[1].vel_rps = out.axis[1].wheel_cmd_rps;
    }
    assert(g_core.mode == CC_MODE_TRACK && g_core.trk == CC_TRK_SEARCH);
    assert(kd[1] > 0 && wheels[1].vel_rps > 0);
}
static void observe(int axis, float rate, float angle, bool visible) {
    gyro_z = axis == 2 ? rate : 0;
    float x = 159.5f - (axis == 2 ? 249*tanf(angle) : 0);
    pixel_y = 119.5f + (axis == 1 ? 249*tanf(angle) : 0);
    tick(axis == 1 ? rate : 0, visible ? 2 : 1, x, true);
    pixel_y = 119.5f;
}
static void check_return(int axis, int sign, bool visible) {
    start();
    for (int i=0; i<1000; ++i) tick(0, i%10 ? 0 : 2, 159.5f, true);
    assert(!s_return.ready);
    tick(0, 2, 159.5f, true);
    assert(s_return.ready);
    tick(0, 2, 159.5f, true);
    assert(s_return.ready);
    /* Prescribed external deflection over one second, then release at rest. */
    const float offset = sign * 25.0f * TRACK_RAD_PER_REV / 360.0f;
    for (int i=0; i<200; ++i) {
        observe(axis,offset,offset*i*.005f,visible);
        assert(g_core.mode == CC_MODE_TRACK && g_core.trk != CC_TRK_SEARCH);
    }
    assert(s_return.active);
    float angle = offset, rate = 0;
    for (int i=0; i<2750; ++i) {
        observe(axis,rate,angle,visible);
        assert(g_core.mode == CC_MODE_TRACK && g_core.trk != CC_TRK_SEARCH);
        angle += rate * .005f;
        rate -= ff[axis] * .005f / .020f;
        if (fabsf(angle) < TRACK_POINT_AXIS_HOLD_RAD && fabsf(rate)<.015f) break;
    }
    gyro_z = 0;
    printf("Axis %d, sign %d: residual %.3f deg, rate %.4f rad/s\n",axis,sign,angle*57.29578f,rate);
    assert(fabsf(angle) < TRACK_POINT_AXIS_HOLD_RAD && fabsf(rate)<.015f);
    tick(0,2,159.5f,true);
    assert(g_core.trk == CC_TRK_LOCKED && !s_return.active);
}
static void check_step(int axis, int sign) {
    start();
    const float rate=sign*.25f;
    for (int i=0;i<5;++i) observe(axis,rate,0,false);
    observe(axis,rate,.09f,true);
    assert(s_step.armed && !s_step.retracing);
    const uint64_t first=s_step.frame_us;
    for(int i=1;i<10;i++) tick(axis==1?rate:0,0,0,true);
    observe(axis,rate,.08f,true);
    assert(s_step.frame_us>first);
    unsigned k=(g_core.head+CC_HIST-3)%CC_HIST;
    assert(g_core.hist_t[k]==g_core.last_capture);
    assert(!memcmp(s_step.q,g_core.hist_q[k],sizeof s_step.q));
    float v=rate;
    bool reversed=false;
    for (int i=0;i<590;i++) {
        gyro_z=axis==2?v:0;
        tick(axis==1?v:0,i%10==0?1:0,0,true);
        assert(s_step.retracing && g_core.mode==CC_MODE_TRACK && g_core.trk==CC_TRK_COAST);
        float delta[3];
        cc3_rotation_error(g_core.q,s_step.q,delta);
        if (v*sign<0) reversed=true;
        if (reversed && fabsf(delta[axis])<.03f) break;
        v-=ff[axis]*.005f/.020f;
        assert(i<589);
    }
    assert(reversed);
    observe(axis,v,.10f,true);
    assert(!s_step.armed && !s_step.retracing && g_core.trk==CC_TRK_LOCKED);
    assert(fabsf(g_core.tlm.axis[axis].target_err)>TRACK_POINT_AXIS_HOLD_RAD);
    gyro_z=0;
    printf("PASS: last exposure, reversal, off-centre handover axis %d sign %d\n",axis,sign);
}
static void check_damping(int axis, int sign) {
    start();
    /* Prescribed rates from the bench trace. These check command selection,
       not a prediction of the physical response to torque. */
    const float rates[]={.8154f,1.1855f,1.0118f,1.25f};
    for (int i=0;i<4;i++) {
        float rate=sign*rates[i];
        observe(axis,rate,.09f,i%2==0);
        assert(g_core.mode==CC_MODE_TRACK && s_recovery.previous==TRACK_DAMP);
        assert(s_step.armed && s_step.retracing==(i!=0));
        assert(ff[axis]*rate>0 && fabsf(ff[axis])<=.018f && kd[axis]==0);
        assert(out.axis[axis].enable && out.axis[axis].torque_max_nm==fabsf(ff[axis]));
    }
    observe(axis,sign*.09f,0,false);
    assert(!s_recovery.fast_us && s_recovery.previous==TRACK_DAMP);
    assert(s_step.retracing && ff[axis]*sign>0);
    observe(axis,sign*.04f,.09f,true);
    assert(!s_step.armed && g_core.trk==CC_TRK_LOCKED);
    gyro_z=0;
    printf("PASS: damping, fast glimpse and recovery axis %d sign %d\n",axis,sign);
}
int main(void) {
    for(int axis=1;axis<=2;axis++) for(int sign=-1;sign<=1;sign+=2) check_damping(axis,sign);
    for(int axis=1;axis<=2;axis++) for(int sign=-1;sign<=1;sign+=2) check_step(axis,sign);
    start();
    observe(1,.03f,.12f,true);
    assert(!s_step.armed && g_core.trk==CC_TRK_LOCKED && ff[1]==0);
    start();
    observe(1,.03f,-.12f,true);
    assert(!s_step.armed && g_core.trk==CC_TRK_LOCKED && ff[1]!=0);
    start();
    observe(1,.16f,.12f,true);
    for(int i=1;i<600;i++) tick(0,1,0,true);
    assert(s_step.retracing && g_core.trk==CC_TRK_COAST);
    tick(0,1,0,true);
    assert(!s_step.armed && g_core.trk==CC_TRK_SEARCH);
    puts("PASS: slow handover and bounded search resumption");
    for (int axis=1; axis<=2; ++axis)
        for (int sign=-1; sign<=1; sign+=2) {
            check_return(axis,sign,false);
            check_return(axis,sign,true);
        }

    start();
    for (int i=0; i<=1000; ++i) tick(0,i%10 ? 0 : 2,159.5f,true);
    tick(0,1,0,true);
    const float angles[3] = {0, 0, .436332f};
    cc3_quat_from_euler(angles,g_core.q);
    for (int i=1; i<3000; ++i) {
        tick(0,1,0,true);
        assert(s_return.ready && g_core.trk != CC_TRK_SEARCH);
    }
    tick(0,1,0,true);
    assert(!s_return.ready && g_core.trk == CC_TRK_SEARCH);
    puts("PASS: 15 s timeout and resumption of scan");
    start();
    wheels[1].vel_rps = 65.0f;
    wheels[2].vel_rps = -22.0f;
    tick(.08f,2,159.5f,true);
    assert(out.axis[1].wheel_cmd_rps == 65 && out.axis[2].wheel_cmd_rps == -22);
    assert(kd[1] > 0 && kd[2] > 0 && !ff[1] && !ff[2]);
    for(int i=0;i<1100;i++) tick(0,i%10 ? 0 : 2,159.5f,true);
    assert(s_return.ready && out.axis[1].wheel_cmd_rps > 62 &&
           out.axis[1].wheel_cmd_rps < 65 && out.axis[2].wheel_cmd_rps == -22);
    puts("PASS: original speed latch and gradual unloading");
    start();
    assert(!s_return.active && !s_return.ready);
    for(int i=0;i<990;i++) tick(0,i%10 ? 0 : 2,159.5f,true);
    tick(0,1,0,true);
    for(int i=0;i<50;i++) tick(0,2,159.5f,true);
    assert(!s_return.ready);
    puts("PASS: interrupted lock does not arm recovery");
    start();
    for (int i = 0; i <= 400; i++) tick(.40f, 2, 159.5f, true);
    assert(g_core.mode == CC_MODE_IDLE && !strcmp(track_live_stop_reason(), "body_rate"));
    assert(!out.axis[1].enable && !out.axis[2].enable);
    start();
    wheels[0].valid = false;
    tick(0, 2, 159.5f, true);
    assert(g_core.mode == CC_MODE_IDLE && !strcmp(track_live_stop_reason(), "wheel_feedback"));
    start();
    for (int i = 0; i < 240; i++) tick(0, 2, 159.5f, false);
    assert(g_core.mode == CC_MODE_IDLE && !strcmp(track_live_stop_reason(), "link"));
    puts("PASS: original safety stops");
}
"""

if __name__ == "__main__":
    source = (MAIN / "app_main.c").read_text(encoding="utf-8")
    # Keep the actual live state and controller, excluding ESP-IDF boot and hardware tasks.
    live = source[source.index("#ifdef CUBE_TRACK_LIVE"):source.index("#ifdef CUBE_TRACK_PROBE")]
    with tempfile.TemporaryDirectory() as tmp:
        test = Path(tmp) / "handover.c"
        exe = Path(tmp) / "handover.exe"
        test.write_text(STUBS + live + TEST, encoding="utf-8")
        subprocess.run(["gcc", "-std=c99", "-Wall", "-Wextra", "-Werror",
                        "-DCUBE_TRACK_LIVE=1", "-DCUBE_TRACK_HORIZONTAL_ONLY=1",
                        "-DCUBE_TRACK_LIVE_AXES=6", "-DCONFIG_CUBE_REAL_WHEEL_READ_ONLY=1",
                        "-DCUBE_TRACK_HORIZONTAL_SIGN=-1", "-DCUBE_TRACK_Z_SIGN=-1",
                        "-Icore/include", "-Ifirmware/main", str(test), "firmware/main/track_pointing.c",
                        "core/src/cube_core3.c", "core/src/target_detect.c", "-lm", "-o", str(exe)],
                       cwd=ROOT, check=True)
        subprocess.run([str(exe)], check=True)
