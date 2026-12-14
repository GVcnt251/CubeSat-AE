#include "sdkconfig.h"

#ifdef CONFIG_CUBE_ALIGNMENT_BUZZER
#include <math.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "app.h"
#include "board.h"

#define ALIGNMENT_LIMIT_RAD 0.034906585f /* 2 degrees */
#define ALIGNMENT_FRESH_US 500000u
#define BUZZER_TEST_US 1000000u

static bool s_ready;
static bool s_enabled;
static bool s_sounding;
static uint64_t s_aligned_at_us;
static uint64_t s_test_until_us;

static void set_output(bool sounding)
{
    if (s_sounding != sounding && gpio_set_level(PIN_BUZZER, sounding) == ESP_OK)
        s_sounding = sounding;
}

void alignment_buzzer_init(void)
{
    const gpio_config_t config = {
        .pin_bit_mask = 1ULL << PIN_BUZZER,
        .mode = GPIO_MODE_INPUT_OUTPUT,
    };
    s_ready = gpio_set_level(PIN_BUZZER, 0) == ESP_OK && gpio_config(&config) == ESP_OK
        && gpio_get_level(PIN_BUZZER) == 0;
    if (!s_ready) ESP_LOGE("buzzer", "Falha na configuração do GPIO %d", PIN_BUZZER);
}

bool alignment_buzzer_enable(bool enabled)
{
    if (!s_ready) return false;
    s_enabled = enabled;
    if (!enabled) {
        s_test_until_us = 0;
        set_output(false);
    }
    return true;
}

bool alignment_buzzer_test(uint64_t now)
{
    if (!s_ready || !s_enabled) return false;
    set_output(true);
    if (!gpio_get_level(PIN_BUZZER)) {
        set_output(false);
        return false;
    }
    s_test_until_us = now + BUZZER_TEST_US;
    return true;
}

void alignment_buzzer_detection(uint64_t now, const cc_vision_t *vision)
{
    const bool aligned = vision->found && vision->accepted &&
        fabsf(vision->err_x) <= ALIGNMENT_LIMIT_RAD && fabsf(vision->err_y) <= ALIGNMENT_LIMIT_RAD;
    s_aligned_at_us = aligned ? now : 0;
}

void alignment_buzzer_update(uint64_t now, bool imu_valid, bool idle)
{
    const bool aligned = imu_valid && s_aligned_at_us &&
        now >= s_aligned_at_us && now - s_aligned_at_us <= ALIGNMENT_FRESH_US;
    const bool testing = idle && now < s_test_until_us;
    if (!testing) s_test_until_us = 0;
    if (s_ready) set_output(s_enabled && (aligned || testing));
}
#endif
