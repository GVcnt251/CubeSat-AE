
#include "comms.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "lwip/sockets.h"
#include "sdkconfig.h"

#include "app.h"
#include "bench_trace.h"
#include "cc_proto3.h"
#include "manual_wheel.h"
#include "wire_le.h"

_Static_assert(CC3_TM_SIZE <= CC_MAX_PAYLOAD, "TM_STATE3 exceeds frame payload");

static const char *TAG = "comms";

volatile uint8_t g_state_hz = 20;
volatile uint8_t g_vision_hz = 20;
volatile uint8_t g_img_every = 1;

static int s_sock = -1;
static struct sockaddr_in s_client;
#ifdef CUBE_TRACK_LIVE
static struct sockaddr_in s_track_owner;
#endif
#ifdef CUBE_WHEEL_MANUAL
static struct sockaddr_in s_manual_owner;
static uint8_t s_manual_seq;
#endif

static volatile bool s_have_client = false;
static volatile bool s_ip_ok = false;

static SemaphoreHandle_t s_tx_mtx;
static uint8_t s_seq = 0;
static uint8_t s_img_id = 0;

/* ---------------------------------------------------
 * Eventos Wi-Fi
 * --------------------------------------------------- */

static void on_event(
    void *arg,
    esp_event_base_t base,
    int32_t id,
    void *data)
{
    if (base == WIFI_EVENT &&
        id == WIFI_EVENT_STA_START) {

        esp_wifi_connect();

    } else if (base == WIFI_EVENT &&
               id == WIFI_EVENT_STA_DISCONNECTED) {

        s_ip_ok = false;
        s_have_client = false;

        ESP_LOGW(TAG,
                 "Wi-Fi desligado, a tentar novamente");

        esp_wifi_connect();

    } else if (base == IP_EVENT &&
               id == IP_EVENT_STA_GOT_IP) {

        ip_event_got_ip_t *e =
            (ip_event_got_ip_t *)data;

        ESP_LOGI(
            TAG,
            "IP " IPSTR " - UDP %d",
            IP2STR(&e->ip_info.ip),
            CONFIG_CUBE_GS_PORT
        );

        s_ip_ok = true;
    }
}

/* ---------------------------------------------------
 * Inicializacao Wi-Fi
 * --------------------------------------------------- */

void comms_init(void)
{
    
    s_tx_mtx = xSemaphoreCreateMutex();
    configASSERT(s_tx_mtx != NULL);

    ESP_ERROR_CHECK(esp_netif_init());

    ESP_ERROR_CHECK(
        esp_event_loop_create_default()
    );

    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg =
        WIFI_INIT_CONFIG_DEFAULT();

    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(
        esp_event_handler_register(
            WIFI_EVENT,
            ESP_EVENT_ANY_ID,
            &on_event,
            NULL
        )
    );

    ESP_ERROR_CHECK(
        esp_event_handler_register(
            IP_EVENT,
            IP_EVENT_STA_GOT_IP,
            &on_event,
            NULL
        )
    );

    wifi_config_t wc = {0};

    strncpy(
        (char *)wc.sta.ssid,
        CONFIG_CUBE_WIFI_SSID,
        sizeof(wc.sta.ssid) - 1
    );

    strncpy(
        (char *)wc.sta.password,
        CONFIG_CUBE_WIFI_PASS,
        sizeof(wc.sta.password) - 1
    );

    ESP_ERROR_CHECK(
        esp_wifi_set_mode(WIFI_MODE_STA)
    );

    ESP_ERROR_CHECK(
        esp_wifi_set_config(WIFI_IF_STA, &wc)
    );

    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_ERROR_CHECK(
        esp_wifi_set_ps(WIFI_PS_NONE)
    );
}

/* ---------------------------------------------------
 * Envio de tramas TM
 * --------------------------------------------------- */

static bool send_udp_locked(const uint8_t *out, size_t size, const struct sockaddr_in *to)
{
    const int sent = sendto(s_sock, out, size, MSG_DONTWAIT, (const struct sockaddr *)to, sizeof(*to));
    if (sent >= 0 && (size_t)sent == size) return true;
    static int64_t next_warning_us;
    const int64_t now = esp_timer_get_time();
    if (now >= next_warning_us) {
        ESP_LOGW(TAG, "Falha no envio UDP");
        next_warning_us = now + 1000000;
    }
    return false;
}

static void send_frame_to(
    uint8_t type,
    const uint8_t *pl,
    uint8_t len,
    const struct sockaddr_in *to)
{
    if (len > CC_MAX_PAYLOAD) {
        ESP_LOGE(TAG, "Payload TM demasiado grande");
        return;
    }

    if (!s_tx_mtx) {
        return;
    }

    uint8_t out[
        CC_MAX_PAYLOAD + CC_FRAME_OVERHEAD
    ];

    xSemaphoreTake(s_tx_mtx, portMAX_DELAY);

    if ((!to && !s_have_client) || s_sock < 0 || !s_ip_ok) {
        xSemaphoreGive(s_tx_mtx);
        return;
    }

    size_t n = cc_frame_pack(
        out,
        type,
        ++s_seq,
        pl,
        len
    );

    if (n > 0 && n <= sizeof(out)) {
        send_udp_locked(out, n, to ? to : &s_client);
    }

    xSemaphoreGive(s_tx_mtx);
}

static void send_frame(uint8_t type, const uint8_t *pl, uint8_t len)
{
    send_frame_to(type, pl, len, NULL);
}

/* ---------------------------------------------------
 * Telemetria de visao
 * --------------------------------------------------- */

void comms_send_vision(
    const cc_vision_t *v,
    uint32_t proc_us)
{
    if (!v) {
        return;
    }

    uint8_t pl[64];

    size_t n = cc_pack_tm_vision(
        pl,
        v,
        proc_us
    );

    if (n <= sizeof(pl)) {
        send_frame(TM_VISION, pl, (uint8_t)n);
    }
}

/* ---------------------------------------------------
 * Envio de imagem
 * --------------------------------------------------- */

void comms_send_image(const uint8_t *gray, unsigned width)
{
    if (!gray || !s_tx_mtx || (width != CC_IMG_W && width != CC_IMG_W / 2)) return;
    enum { PREVIEW_W = 40, PREVIEW_H = 30,
           CHUNKS = PREVIEW_W * PREVIEW_H / CC_IMG_CHUNK };
    _Static_assert(PREVIEW_W * PREVIEW_H % CC_IMG_CHUNK == 0, "Whole preview chunks");
    _Static_assert(CHUNKS * (CC_IMG_CHUNK + 5 + CC_FRAME_OVERHEAD) <= 1472,
                   "Preview must fit a single UDP packet");
    uint8_t preview[PREVIEW_W * PREVIEW_H];
    uint8_t out[CHUNKS * (CC_IMG_CHUNK + 5 + CC_FRAME_OVERHEAD)];
    uint8_t pl[5 + CC_IMG_CHUNK];
    const unsigned block = width / PREVIEW_W;
    for (unsigned y = 0; y < PREVIEW_H; ++y) {
        for (unsigned x = 0; x < PREVIEW_W; ++x) {
            unsigned sum = 0;
            const uint8_t *pixel = gray + y * block * width + x * block;
            for (unsigned row = 0; row < block; ++row) {
                for (unsigned col = 0; col < block; ++col)
                    sum += pixel[row * width + col];
            }
            preview[y * PREVIEW_W + x] = (uint8_t)(sum / (block * block));
        }
    }

    xSemaphoreTake(s_tx_mtx, portMAX_DELAY);
    if (s_have_client && s_sock >= 0 && s_ip_ok) {
        size_t used = 0;
        pl[0] = ++s_img_id;
        pl[2] = CHUNKS;
        pl[3] = PREVIEW_W;
        pl[4] = PREVIEW_H;
        for (unsigned chunk = 0; chunk < CHUNKS; ++chunk) {
            pl[1] = (uint8_t)chunk;
            memcpy(pl + 5, preview + chunk * CC_IMG_CHUNK, CC_IMG_CHUNK);
            used += cc_frame_pack(out + used, TM_IMG, ++s_seq, pl, sizeof pl);
        }
        sendto(s_sock, out, used, MSG_DONTWAIT,
               (const struct sockaddr *)&s_client, sizeof(s_client));
    }
    xSemaphoreGive(s_tx_mtx);
}

/* ---------------------------------------------------
 * Processamento de telecomandos
 *
 * Comandos legados e de tres eixos usam o mesmo decoder do Core.
 * --------------------------------------------------- */

static void handle_tc(
    uint8_t type,
    uint8_t seq,
    const uint8_t *p,
    uint8_t len,
    const struct sockaddr_in *from)
{
    uint8_t status = ACK_OK;

    if (type == TC_PING) {

        if (len != 0) {
            status = ACK_BAD_LEN;
        }

#ifdef CUBE_BENCH_TRACE
    } else if (type == TC_BENCH_TRACE) {
        if (len == 0) {
            uint8_t info[BENCH_TRACE_INFO_SIZE];
            CORE_LOCK();
            bench_trace_pack_info(info);
            CORE_UNLOCK();
            send_frame_to(TM_BENCH_TRACE_INFO, info, sizeof info, from);
        } else if (len == BENCH_TRACE_REQUEST_SIZE) {
            uint8_t sample[BENCH_TRACE_SAMPLE_SIZE];
            CORE_LOCK();
            const bool available = bench_trace_pack_sample(sample, p);
            CORE_UNLOCK();
            if (available) send_frame_to(TM_BENCH_TRACE_SAMPLE, sample, sizeof sample, from);
            else status = ACK_BAD_ARG;
        } else {
            status = ACK_BAD_LEN;
        }
#endif
#ifdef CONFIG_CUBE_ALIGNMENT_BUZZER
    } else if (type == TC_ALIGNMENT_BUZZER) {
        if (len != 1) {
            status = ACK_BAD_LEN;
        } else {
            CORE_LOCK();
            if (p[0] <= 1) {
                status = alignment_buzzer_enable(p[0] != 0) ? ACK_OK : ACK_BAD_ARG;
            } else if (p[0] == 2 && g_core.mode == CC_MODE_IDLE) {
                const uint64_t now = (uint64_t)esp_timer_get_time();
                status = alignment_buzzer_test(now) ? ACK_OK : ACK_BAD_ARG;
            } else {
                status = ACK_BAD_ARG;
            }
            CORE_UNLOCK();
        }
#endif
    } else if (type == TC_STREAM_CFG) {

        if (len != 3) {
            status = ACK_BAD_LEN;

        } else {
            g_state_hz = p[0];
            g_vision_hz = p[1];
            g_img_every = p[2];
        }

#ifdef CUBE_WHEEL_MANUAL
    } else if (type == TC_WHEEL_MANUAL) {
        const uint64_t now = (uint64_t)esp_timer_get_time();
        if (len == 2) {
            CORE_LOCK();
            const bool armed = manual_wheel_arm(p[0], p[1], now);
            CORE_UNLOCK();
            if (armed) {
                s_manual_owner = *from;
                s_manual_seq = seq;
            } else {
                status = ACK_BAD_ARG;
            }
        } else if (len == 6) {
            const uint8_t distance = (uint8_t)(seq - s_manual_seq);
            if (from->sin_addr.s_addr != s_manual_owner.sin_addr.s_addr ||
                from->sin_port != s_manual_owner.sin_port || !distance || distance >= 128) {
                status = ACK_BAD_ARG;
            } else {
                CORE_LOCK();
                const bool applied = manual_wheel_update(p[0], p[1], cc_read_le_float(p + 2), now);
                CORE_UNLOCK();
                if (applied) s_manual_seq = seq;
                else status = ACK_BAD_ARG;
            }
        } else {
            status = ACK_BAD_LEN;
        }
#endif

#ifdef CONFIG_CUBE_REAL_WHEEL_READ_ONLY
    /* TRACK can run for evaluation. The read-only wheel driver sends only queries. */
#ifdef CUBE_TRACK_LIVE
    } else if (type == TC_SET_MODE && len == 1 && p[0] == CC_MODE_TRACK) {
        CORE_LOCK();
        const bool started = track_live_request();
        CORE_UNLOCK();
        if (started) s_track_owner = *from;
        else status = ACK_BAD_ARG;
#ifdef CUBE_GIMBAL_TEST
    } else if (type == TC_GIMBAL_TEST) {
        if (len == 0) {
            char result[GIMBAL_TEST_RESULT_SIZE];
            CORE_LOCK();
            size_t length = strlcpy(result, track_live_gimbal_result(), sizeof result);
            CORE_UNLOCK();
            send_frame(TM_GIMBAL_TEST_RESULT, (const uint8_t *)result, (uint8_t)length);
        } else if ((len != 2 && len != 3) ||
                   (len == 3 && p[0] != GIMBAL_ROTATION_XYZ &&
                    (p[0] != GIMBAL_ATTITUDE_X || (p[2] != '+' && p[2] != '-'))) ||
                   !((p[0] == GIMBAL_ROTATION_XYZ && (p[1] == 'A' || p[1] == 'X')) ||
                     (p[0] == GIMBAL_ATTITUDE_X && p[1] == 'X') ||
                     (p[0] == GIMBAL_SPIN_2000_XYZ && p[1] == 'A') ||
                     ((p[0] == GIMBAL_SPIN_1500 || p[0] == GIMBAL_STEP_5000 ||
                       p[0] == GIMBAL_STEP_5000_NO_ANGLE) && p[1] == 'X') ||
                     ((p[0] == GIMBAL_TORQUE_RAMP || p[0] == GIMBAL_SPIN_700 || p[0] == GIMBAL_SPIN_5000) &&
                      (p[1] == 'X' || p[1] == 'Z')) ||
                     ((p[0] == GIMBAL_BREAKAWAY || p[0] == GIMBAL_CONTINUOUS_SPIN ||
                       p[0] == GIMBAL_EXTERNAL_CUTOFF_SPIN) && p[1] == 'Z'))) {
            status = ACK_BAD_ARG;
        } else {
            CORE_LOCK();
            const bool started = track_live_gimbal_test(p[1] == 'X' ? 0u : 2u,
                                                       (gimbal_test_profile_t)p[0], len == 3 ? p[2] : 0);
            CORE_UNLOCK();
            if (started) s_track_owner = *from;
            else status = ACK_BAD_ARG;
        }
#endif
    } else if (type == TC_TRACK_STOP_REASON) {
        if (len != 0) {
            status = ACK_BAD_LEN;
        } else {
            CORE_LOCK();
            const char *reason = track_live_stop_reason();
            CORE_UNLOCK();
            send_frame(TM_TRACK_STOP_REASON, (const uint8_t *)reason, (uint8_t)strlen(reason));
        }
    } else if (type == TC_TRACK_KEEPALIVE) {
        if (len != 0) status = ACK_BAD_LEN;
        else if (from->sin_addr.s_addr != s_track_owner.sin_addr.s_addr ||
                 from->sin_port != s_track_owner.sin_port) status = ACK_BAD_ARG;
        else {
            CORE_LOCK();
            status = track_live_keepalive() ? ACK_OK : ACK_BAD_ARG;
            CORE_UNLOCK();
        }
#elif defined(CUBE_TRACK_DIRECT)
    } else if (type == TC_SET_MODE && len == 1 && p[0] == CC_MODE_TRACK) {
        CORE_LOCK();
        status = track_direct_request() ? ACK_OK : ACK_BAD_ARG;
        CORE_UNLOCK();
#elif defined(CUBE_TRACK_PROBE)
    } else if (type == TC_TRACK_PROBE) {
        if (len != 2 || p[0] != 'P' || p[1] != 'Z') {
            status = ACK_BAD_ARG;
        } else {
            CORE_LOCK();
            status = track_probe_arm() ? ACK_OK : ACK_BAD_ARG;
            CORE_UNLOCK();
        }
#endif
    } else if (type == TC_SET_MODE && len == 1 &&
               p[0] != CC_MODE_IDLE && p[0] != CC_MODE_TRACK) {
        status = ACK_BAD_ARG;
#endif
    } else {

        CORE_LOCK();
        status = cc3_apply_tc(&g_core, type, p, len);
        CORE_UNLOCK();
    }

    uint8_t ack[3];

    size_t n = cc_pack_tm_ack(
        ack,
        type,
        seq,
        status
    );

    if (n <= sizeof(ack)) {
        send_frame_to(TM_ACK, ack, (uint8_t)n, from);
    }
}

/* ---------------------------------------------------
 * Abertura do socket UDP
 * --------------------------------------------------- */

static void open_socket(void)
{
    int s = socket(
        AF_INET,
        SOCK_DGRAM,
        IPPROTO_IP
    );

    if (s < 0) {
        ESP_LOGE(TAG, "Falha ao criar socket");
        return;
    }

    struct sockaddr_in a = {
        .sin_family = AF_INET,
        .sin_port = htons(CONFIG_CUBE_GS_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY)
    };

    if (bind(
            s,
            (struct sockaddr *)&a,
            sizeof(a)
        ) != 0) {

        ESP_LOGE(TAG, "Falha no bind UDP");
        close(s);
        return;
    }

    s_sock = s;
}

/* ---------------------------------------------------
 * Tarefa principal de comunicacoes
 * --------------------------------------------------- */

void comms_task(void *arg)
{
    uint64_t next_state = 0;

    for (;;) {

        if (s_sock < 0 && s_ip_ok) {
            open_socket();
        }

        if (s_sock >= 0) {
            /* Drain short bursts before sending the next telemetry batch. */
            for (unsigned received = 0; received < 8; ++received) {
                uint8_t rx[512];
                struct sockaddr_in from;
                socklen_t fl = sizeof(from);
                int n = recvfrom(s_sock, rx, sizeof(rx), MSG_DONTWAIT,
                                 (struct sockaddr *)&from, &fl);
                if (n <= 0) break;

                cc_parser_t parser;
                cc_parser_init(&parser);

                bool valid = false;

                for (int i = 0; i < n; i++) {

                    if (cc_parser_feed(
                            &parser,
                            rx[i]
                        )) {

                        if (i != n - 1) {
                            valid = false;
                            break;
                        }

                        valid = true;
                    }
                }

                /*
                 * Uma trama completa por datagrama.
                 *
                 * Nao limitar os comandos a TC_RECAL:
                 * os novos tipos podem estar acima
                 * desse identificador.
                 *
                 * A validacao semantica e feita
                 * por cc3_apply_tc().
                 */
                if (
                    valid &&
                    n == parser.len + CC_FRAME_OVERHEAD &&
                    rx[0] == 0xA5 &&
                    rx[1] == 0x5A &&
                    parser.type >= TC_PING
                ) {

#ifdef CUBE_BENCH_TRACE
                    if (parser.type != TC_BENCH_TRACE)
#endif
                    {
                        xSemaphoreTake(s_tx_mtx, portMAX_DELAY);
                        s_client = from;
                        s_have_client = true;
                        xSemaphoreGive(s_tx_mtx);
                    }

                    handle_tc(
                        parser.type,
                        parser.seq,
                        parser.payload,
                        parser.len,
                        &from
                    );
                }
            }

            /* Telemetria periodica */
            uint64_t now =
                (uint64_t)esp_timer_get_time();

            if (
                g_state_hz &&
                now >= next_state
            ) {

                cc_tlm_t t;
                cc3_tlm_t t3;
#ifdef CUBE_WHEEL_MANUAL
                static uint64_t next_wheel_diagnostics;
                uint8_t wheel_diagnostics[TM_WHEEL_DIAGNOSTICS_SIZE];
                const bool send_wheel_diagnostics = now >= next_wheel_diagnostics;
#endif

                /* Um unico snapshot para os dois formatos de telemetria. */
                CORE_LOCK();
                cc3_get_legacy_tlm(&g_core, &t);
                cc3_get_tlm(&g_core, &t3);
#ifdef CUBE_WHEEL_MANUAL
                if (send_wheel_diagnostics) manual_wheel_pack_status(wheel_diagnostics, now);
#endif
                CORE_UNLOCK();

                uint8_t pl[CC3_TM_SIZE];

                size_t payload_len =
                    cc_pack_tm_state(pl, &t);

                if (payload_len <= sizeof(pl)) {

                    send_frame(
                        TM_STATE,
                        pl,
                        (uint8_t)payload_len
                    );
                }

                payload_len = cc3_pack_tm(pl, sizeof(pl), &t3);
                if (payload_len == CC3_TM_SIZE) {
                    send_frame(TM_STATE3, pl, (uint8_t)payload_len);
                }
#ifdef CUBE_WHEEL_MANUAL
                if (send_wheel_diagnostics) {
                    send_frame(TM_WHEEL_DIAGNOSTICS, wheel_diagnostics, sizeof wheel_diagnostics);
                    next_wheel_diagnostics = now + 100000;
                }
#endif

                next_state =
                    now + 1000000ULL / g_state_hz;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}
