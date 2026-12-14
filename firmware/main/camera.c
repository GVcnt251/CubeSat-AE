#include "camera.h"
#include <string.h>
#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "jpeg_decoder.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"
#include "app.h"
#include "comms.h"
#include "cc_proto.h"
#include "target_detect.h"

static const char *TAG = "camera";
uint64_t camera_last_frame_us;
static cc_det_ws_t s_ws;           /* workspace sÃ³ desta tarefa (o do nÃºcleo nÃ£o Ã© usado no firmware) */

typedef enum { CAM_GRAY_FAST, CAM_GRAY_20MHZ, CAM_JPEG_COMPAT, CAM_GRAY_COMPAT, CAM_MODE_COUNT } camera_mode_t;

static bool is_native_half(camera_mode_t mode)
{
    return mode == CAM_GRAY_FAST || mode == CAM_GRAY_20MHZ;
}

/* Seeed XIAO ESP32S3 Sense */
static camera_config_t cam_cfg(camera_mode_t mode)
{
    camera_config_t c = {
        .pin_pwdn = -1, .pin_reset = -1, .pin_xclk = 10, .pin_sccb_sda = 40, .pin_sccb_scl = 39,
        .pin_d7 = 48, .pin_d6 = 11, .pin_d5 = 12, .pin_d4 = 14, .pin_d3 = 16, .pin_d2 = 18, .pin_d1 = 17, .pin_d0 = 15,
        .pin_vsync = 38, .pin_href = 47, .pin_pclk = 13,
        .xclk_freq_hz = mode == CAM_GRAY_FAST ? 26666666 : 20000000,
        .ledc_timer = LEDC_TIMER_0, .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = mode == CAM_JPEG_COMPAT ? PIXFORMAT_JPEG : PIXFORMAT_GRAYSCALE,
        .frame_size = is_native_half(mode) ? FRAMESIZE_QQVGA : FRAMESIZE_QVGA,
        .jpeg_quality = 12, .fb_count = 2, .fb_location = CAMERA_FB_IN_PSRAM,
        .grab_mode = CAMERA_GRAB_LATEST,                                       /* sempre a imagem mais recente */
    };
    return c;
}

enum { JPEG_WORK_W = CC_IMG_W / 2, JPEG_WORK_H = CC_IMG_H / 2,
       JPEG_WORK_PIXELS = JPEG_WORK_W * JPEG_WORK_H };

static bool decode_gray(const camera_fb_t *fb, uint16_t *rgb, uint8_t *gray)
{
    esp_jpeg_image_cfg_t config = {
        .indata = fb->buf, .indata_size = fb->len,
        .outbuf = (uint8_t *)rgb, .outbuf_size = JPEG_WORK_PIXELS * sizeof(*rgb),
        .out_format = JPEG_IMAGE_FORMAT_RGB565, .out_scale = JPEG_IMAGE_SCALE_1_2,
    };
    esp_jpeg_image_output_t info;
    if (esp_jpeg_decode(&config, &info) != ESP_OK ||
        info.width != JPEG_WORK_W || info.height != JPEG_WORK_H) return false;

    for (unsigned i = 0; i < JPEG_WORK_PIXELS; ++i) {
        const uint16_t px = rgb[i];
        const unsigned r = (px >> 11) * 8;
        const unsigned g = ((px >> 5) & 63) * 4;
        const unsigned b = (px & 31) * 8;
        gray[i] = (uint8_t)((77 * r + 150 * g + 29 * b) >> 8);
    }
    return true;
}

static camera_mode_t start_camera(camera_mode_t first, uint16_t **rgb, uint8_t *gray)
{
    for (camera_mode_t mode = first; mode < CAM_MODE_COUNT; ++mode) {
        if (mode == CAM_JPEG_COMPAT) {
            if (!gray) continue;
            *rgb = heap_caps_malloc(JPEG_WORK_PIXELS * sizeof(**rgb), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (!*rgb) continue;
        }
        camera_config_t config = cam_cfg(mode);
        if (esp_camera_init(&config) == ESP_OK) {
            if (is_native_half(mode)) {
                sensor_t *sensor = esp_camera_sensor_get();
                /* Retain automatic exposure without the low-frame-rate night extension. */
                if (sensor && sensor->set_aec2) sensor->set_aec2(sensor, 0);
            }
            ESP_LOGI(TAG, "Captura %s %s XCLK=%d Hz", mode == CAM_JPEG_COMPAT ? "JPEG" : "cinzenta",
                     is_native_half(mode) ? "160x120" : "320x240", config.xclk_freq_hz);
            return mode;
        }
        heap_caps_free(*rgb);
        *rgb = NULL;
    }
    return CAM_MODE_COUNT;
}

void camera_task(void *arg)
{
    uint16_t *rgb = NULL;
    uint8_t *gray = heap_caps_malloc(JPEG_WORK_PIXELS, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!gray) gray = heap_caps_malloc(JPEG_WORK_PIXELS, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    camera_mode_t mode = start_camera(CAM_GRAY_FAST, &rgb, gray);
    if (mode == CAM_MODE_COUNT) {
        heap_caps_free(gray);
        ESP_LOGE(TAG, "esp_camera_init falhou: o cubo fica SEM visÃ£o (modos IDLE/WHEEL/RATE/HEADING continuam a funcionar)");
        vTaskDelete(NULL);
        return;
    }
    cc_det_cfg_t det_cfg;
    CORE_LOCK(); det_cfg = g_core.cfg.axis[2].det; CORE_UNLOCK();
#ifdef CUBE_TRACK_DARK_TARGET
    /* Bench profile for the matte black marker on the grey wall. */
    det_cfg.dark_ratio = 0.66f;
    det_cfg.min_rel_contrast = 0.35f;
#endif

    uint32_t n = 0;
    unsigned frame_errors = 0;
    for (;;) {
        camera_fb_t *fb = esp_camera_fb_get();
        const uint64_t t0 = (uint64_t)esp_timer_get_time();
        const bool jpeg = mode == CAM_JPEG_COMPAT;
        const unsigned width = is_native_half(mode) ? JPEG_WORK_W : CC_IMG_W;
        const unsigned height = is_native_half(mode) ? JPEG_WORK_H : CC_IMG_H;
        const bool valid = fb && fb->width == width && fb->height == height &&
            (jpeg ? fb->format == PIXFORMAT_JPEG && decode_gray(fb, rgb, gray)
                  : fb->format == PIXFORMAT_GRAYSCALE && fb->len == width * height);
        if (!valid) {
            if (fb) esp_camera_fb_return(fb);
            if (++frame_errors >= 5 && mode != CAM_GRAY_COMPAT) {
                ESP_LOGW(TAG, "Erros de captura consecutivos, a mudar de formato");
                esp_camera_deinit();
                heap_caps_free(rgb);
                rgb = NULL;
                mode = start_camera(mode + 1, &rgb, gray);
                frame_errors = 0;
                if (mode == CAM_MODE_COUNT) {
                    heap_caps_free(gray);
                    ESP_LOGE(TAG, "Nao foi possivel recuperar a camara");
                    vTaskDelete(NULL);
                    return;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        frame_errors = 0;
        const uint64_t frame_us = (uint64_t)fb->timestamp.tv_sec * 1000000ULL +
                                  (uint64_t)fb->timestamp.tv_usec;
        const uint64_t latency_us = frame_us && frame_us <= t0
            ? t0 - frame_us : (uint64_t)CONFIG_CUBE_CAM_LATENCY_MS * 1000ULL;
        if (t0 < latency_us) {
            esp_camera_fb_return(fb);
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        const uint64_t t_cap = t0 - latency_us;

        const bool half = mode != CAM_GRAY_COMPAT;
        if (is_native_half(mode) && gray) memcpy(gray, fb->buf, JPEG_WORK_PIXELS);
        const uint8_t *pixels = half && gray ? gray : fb->buf;
        cc_det_t det;
        if (half) cc_detect_half(&det_cfg, &s_ws, pixels, &det);
        else cc_detect(&det_cfg, &s_ws, pixels, &det);
        const uint32_t proc_us = (uint32_t)((uint64_t)esp_timer_get_time() - t0);

        cc_vision_t vis = { 0 };
        CORE_LOCK();
        camera_last_frame_us = (uint64_t)esp_timer_get_time();
        cc3_on_detection(&g_core, t_cap, camera_last_frame_us, &det, &vis);
#ifdef CONFIG_CUBE_ALIGNMENT_BUZZER
        alignment_buzzer_detection(camera_last_frame_us, &vis);
#endif
        CORE_UNLOCK();

        if (g_vision_hz) comms_send_vision(&vis, proc_us);
        if (g_img_every && (++n % g_img_every) == 0)
            comms_send_image(pixels, half ? JPEG_WORK_W : CC_IMG_W);
        esp_camera_fb_return(fb);
    }
}
