#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

#include "dev_audio_codec.h"
#include "esp_ae_eq.h"
#include "esp_bit_defs.h"
#include "esp_board_manager.h"
#include "esp_codec_dev.h"
#include "esp_err.h"
#include "esp_gmf_alc.h"
#include "esp_gmf_audio_dec.h"
#include "esp_gmf_audio_helper.h"
#include "esp_gmf_audio_param.h"
#include "esp_gmf_element.h"
#include "esp_gmf_eq.h"
#include "esp_gmf_err.h"
#include "esp_gmf_io_codec_dev.h"
#include "esp_gmf_pipeline.h"
#include "esp_gmf_pool.h"
#include "esp_gmf_rate_cvt.h"
#include "esp_gmf_task.h"
#include "esp_log.h"

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"

#include "dap_player.h"
#include "gmf_loader_setup_defaults.h"

#define TAG "dap_player"

#define OUTPUT_SAMPLE_RATE  44100
#define GMF_TASK_TIMEOUT_MS 10000
#define PREGAIN -30

#define PIPELINE_FINISHED_BIT BIT(0)
#define PIPELINE_ERROR_BIT    BIT(1)
#define PIPELINE_STOPPED_BIT  BIT(2)
#define PIPELINE_TERMINAL_BITS \
    (PIPELINE_FINISHED_BIT | PIPELINE_ERROR_BIT | PIPELINE_STOPPED_BIT)

// ================= PRIVATE STATE =================

static esp_gmf_element_handle_t dec_el = NULL;
static esp_gmf_element_handle_t ch_cvt_el = NULL;
static esp_gmf_element_handle_t bit_cvt_el = NULL;
static esp_gmf_element_handle_t rate_cvt_el = NULL;
static esp_gmf_element_handle_t alc_el = NULL;
static esp_gmf_element_handle_t eq_el = NULL;

static esp_gmf_pool_handle_t pool = NULL;
static esp_gmf_pipeline_handle_t pipeline = NULL;
static EventGroupHandle_t pipe_sync_evt = NULL;
static esp_gmf_task_handle_t work_task = NULL;

static volatile bool pipeline_started = false;
static volatile bool pipeline_paused = false;
static volatile bool pipeline_pause_pending = false;
static bool pipeline_has_run = false;

static const uint16_t peq_default_frequencies[DAP_PLAYER_PEQ_FILTER_COUNT] = {
    31, 50, 80, 125, 250, 500, 1000, 2000, 4000, 8000, 12000, 16000,
};

static dap_player_peq_filter_t peq_filters[DAP_PLAYER_PEQ_FILTER_COUNT];
static bool peq_master_enabled = true;

// ================= PIPELINE EVENT HANDLER =================

static esp_gmf_err_t pipeline_event_callback(esp_gmf_event_pkt_t *event, void *ctx)
{
    if (event == NULL || ctx == NULL) {
        return ESP_GMF_ERR_INVALID_ARG;
    }

    EventGroupHandle_t event_group = (EventGroupHandle_t)ctx;

    ESP_LOGI(TAG,
             "Pipeline event: element=%s, type=0x%x, state=%s",
             event->from ? OBJ_GET_TAG(event->from) : "(null)",
             event->type,
             esp_gmf_event_get_state_str(event->sub));

    switch (event->sub) {
    case ESP_GMF_EVENT_STATE_FINISHED:
        pipeline_started = false;
        pipeline_paused = false;
        pipeline_pause_pending = false;
        xEventGroupSetBits(event_group, PIPELINE_FINISHED_BIT);
        break;

    case ESP_GMF_EVENT_STATE_ERROR:
        pipeline_started = false;
        pipeline_paused = false;
        pipeline_pause_pending = false;
        xEventGroupSetBits(event_group, PIPELINE_ERROR_BIT);
        break;

    case ESP_GMF_EVENT_STATE_STOPPED:
        pipeline_started = false;
        pipeline_paused = false;
        pipeline_pause_pending = false;
        xEventGroupSetBits(event_group, PIPELINE_STOPPED_BIT);
        break;

    default:
        break;
    }

    return ESP_GMF_ERR_OK;
}

// ================= INITIALIZATION =================

esp_gmf_err_t dap_player_init(void)
{
    esp_err_t ret;
    esp_gmf_err_t gmf_ret;
    dev_audio_codec_handles_t *codec_handle = NULL;

    peq_master_enabled = true;

    ret = esp_board_manager_get_device_handle("audio_out", (void **)&codec_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to retrieve audio codec handle: %s", esp_err_to_name(ret));
        return (esp_gmf_err_t)ret;
    }

    ESP_LOGI(TAG, "Initializing GMF pool");

    gmf_ret = esp_gmf_pool_init(&pool);
    if (gmf_ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "GMF pool initialization failed: 0x%x", (unsigned int)gmf_ret);
        return gmf_ret;
    }

    gmf_ret = gmf_loader_setup_all_defaults(pool);
    if (gmf_ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "GMF component setup failed: 0x%x", (unsigned int)gmf_ret);
        return gmf_ret;
    }

    const char *element_names[] = {
        "aud_dec",
        "aud_ch_cvt",
        "aud_bit_cvt",
        "aud_rate_cvt",
        "aud_alc",
        "aud_eq",
    };

    gmf_ret = esp_gmf_pool_new_pipeline(
        pool,
        "io_file",
        element_names,
        sizeof(element_names) / sizeof(element_names[0]),
        "io_codec_dev",
        &pipeline);

    if (gmf_ret != ESP_GMF_ERR_OK || pipeline == NULL) {
        ESP_LOGE(TAG, "Pipeline creation failed: 0x%x", (unsigned int)gmf_ret);
        return gmf_ret;
    }

    // Set the board codec device as the pipeline output.
    gmf_ret = esp_gmf_io_codec_dev_set_dev(
        ESP_GMF_PIPELINE_GET_OUT_INSTANCE(pipeline),
        codec_handle->codec_dev);
    if (gmf_ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "Failed to connect audio output: 0x%x", (unsigned int)gmf_ret);
        return gmf_ret;
    }

    esp_codec_dev_sample_info_t sample_info = {
        .sample_rate = OUTPUT_SAMPLE_RATE,
        .channel = 2,
        .bits_per_sample = 16,
    };

    ret = esp_codec_dev_open(codec_handle->codec_dev, &sample_info);
    if (ret != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "Failed to open audio codec: %d", ret);
        return (esp_gmf_err_t)ret;
    }

    ret = esp_codec_dev_set_out_vol(codec_handle->codec_dev, 100);
    if (ret != ESP_CODEC_DEV_OK) {
        ESP_LOGW(TAG, "Failed to set output volume: %d", ret);
    }

    gmf_ret = esp_gmf_pipeline_get_el_by_name(pipeline, "aud_dec", &dec_el);
    if (gmf_ret != ESP_GMF_ERR_OK || dec_el == NULL) {
        ESP_LOGE(TAG, "Could not get decoder element");
        return gmf_ret;
    }

    gmf_ret = esp_gmf_pipeline_get_el_by_name(pipeline, "aud_ch_cvt", &ch_cvt_el);
    if (gmf_ret != ESP_GMF_ERR_OK || ch_cvt_el == NULL) {
        ESP_LOGE(TAG, "Could not get channel converter element");
        return gmf_ret;
    }

    gmf_ret = esp_gmf_pipeline_get_el_by_name(pipeline, "aud_bit_cvt", &bit_cvt_el);
    if (gmf_ret != ESP_GMF_ERR_OK || bit_cvt_el == NULL) {
        ESP_LOGE(TAG, "Could not get bit-depth converter element");
        return gmf_ret;
    }

    gmf_ret = esp_gmf_pipeline_get_el_by_name(pipeline, "aud_rate_cvt", &rate_cvt_el);
    if (gmf_ret != ESP_GMF_ERR_OK || rate_cvt_el == NULL) {
        ESP_LOGE(TAG, "Could not get rate converter element");
        return gmf_ret;
    }

    gmf_ret = esp_gmf_rate_cvt_set_dest_rate(rate_cvt_el, OUTPUT_SAMPLE_RATE);
    if (gmf_ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "Failed to set output sample rate: 0x%x", (unsigned int)gmf_ret);
        return gmf_ret;
    }

    gmf_ret = esp_gmf_pipeline_get_el_by_name(pipeline, "aud_alc", &alc_el);
    if (gmf_ret != ESP_GMF_ERR_OK || alc_el == NULL) {
        ESP_LOGE(TAG, "Could not get ALC element");
        return gmf_ret;
    }

    gmf_ret = esp_gmf_audio_param_set_alc_gain(alc_el, PREGAIN);
    if (gmf_ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "Failed to set ALC gain: 0x%x", (unsigned int)gmf_ret);
        return gmf_ret;
    }

    gmf_ret = esp_gmf_pipeline_get_el_by_name(pipeline, "aud_eq", &eq_el);
    if (gmf_ret != ESP_GMF_ERR_OK || eq_el == NULL) {
        ESP_LOGE(TAG, "Could not get EQ element");
        return gmf_ret;
    }

    gmf_ret = esp_gmf_eq_set_filter_num(eq_el, DAP_PLAYER_PEQ_FILTER_COUNT);
    if (gmf_ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "Failed to allocate the 12-filter EQ bank");
        return gmf_ret;
    }

    /* Twelve independent peaking filters, initially flat and enabled. */
    for (uint8_t i = 0; i < DAP_PLAYER_PEQ_FILTER_COUNT; ++i) {
        peq_filters[i] = (dap_player_peq_filter_t) {
            .enabled = true,
            .type = DAP_PEQ_FILTER_PEAK,
            .frequency_hz = peq_default_frequencies[i],
            .gain_x2 = 0,
            .q_x10 = 10,
        };

        esp_ae_eq_filter_para_t para = {
            .filter_type = ESP_AE_EQ_FILTER_PEAK,
            .q = 1.0f,
            .fc = peq_filters[i].frequency_hz,
            .gain = 0.0f,
        };

        gmf_ret = esp_gmf_eq_set_para(eq_el, i, &para);
        if (gmf_ret != ESP_GMF_ERR_OK) {
            ESP_LOGE(TAG, "Failed to configure PEQ filter %u", (unsigned int)i);
            return gmf_ret;
        }
        gmf_ret = esp_gmf_eq_enable_filter(eq_el, i, true);
        if (gmf_ret != ESP_GMF_ERR_OK) {
            ESP_LOGE(TAG, "Failed to enable PEQ filter %u", (unsigned int)i);
            return gmf_ret;
        }
    }

    esp_gmf_task_cfg_t task_cfg = DEFAULT_ESP_GMF_TASK_CONFIG();
    task_cfg.thread.stack = 64 * 1024;
    task_cfg.thread.prio = 5;
    task_cfg.name = "dap_player_task";

    gmf_ret = esp_gmf_task_init(&task_cfg, &work_task);
    if (gmf_ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "GMF task initialization failed: 0x%x", (unsigned int)gmf_ret);
        return gmf_ret;
    }

    gmf_ret = esp_gmf_task_set_timeout(work_task, GMF_TASK_TIMEOUT_MS);
    if (gmf_ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "Failed to set GMF task timeout: 0x%x", (unsigned int)gmf_ret);
        return gmf_ret;
    }

    gmf_ret = esp_gmf_pipeline_bind_task(pipeline, work_task);
    if (gmf_ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "Failed to bind GMF task: 0x%x", (unsigned int)gmf_ret);
        return gmf_ret;
    }

    gmf_ret = esp_gmf_pipeline_loading_jobs(pipeline);
    if (gmf_ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "Failed to load pipeline jobs: 0x%x", (unsigned int)gmf_ret);
        return gmf_ret;
    }

    pipe_sync_evt = xEventGroupCreate();
    if (pipe_sync_evt == NULL) {
        ESP_LOGE(TAG, "Failed to create pipeline event group");
        return (esp_gmf_err_t)ESP_ERR_NO_MEM;
    }

    gmf_ret = esp_gmf_pipeline_set_event(pipeline, pipeline_event_callback, pipe_sync_evt);
    if (gmf_ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "Failed to register pipeline callback: 0x%x", (unsigned int)gmf_ret);
        return gmf_ret;
    }

    pipeline_started = false;
    pipeline_paused = false;
    pipeline_pause_pending = false;
    pipeline_has_run = false;

    ESP_LOGI(TAG, "Player initialization complete");
    return ESP_GMF_ERR_OK;
}

// ================= PLAYBACK CONTROL =================

esp_gmf_err_t dap_player_stop(void)
{
    if (pipeline == NULL || work_task == NULL || pipe_sync_evt == NULL) {
        return ESP_GMF_ERR_INVALID_ARG;
    }

    if (!pipeline_started) {
        return ESP_GMF_ERR_OK;
    }

    esp_gmf_err_t ret = esp_gmf_pipeline_stop(pipeline);
    if (ret == ESP_GMF_ERR_OK) {
        pipeline_started = false;
        pipeline_paused = false;
        pipeline_pause_pending = false;
        return ESP_GMF_ERR_OK;
    }

    if (ret == ESP_GMF_ERR_TIMEOUT) {
        /* A timed-out GMF stop continues in the background. Wait for the
         * terminal callback before resetting/reloading the pipeline. */
        ESP_LOGW(TAG, "Pipeline stop timed out; waiting for the stop event");
        const EventBits_t bits = xEventGroupWaitBits(
            pipe_sync_evt,
            PIPELINE_TERMINAL_BITS,
            pdTRUE,
            pdFALSE,
            portMAX_DELAY);
        if ((bits & PIPELINE_TERMINAL_BITS) != 0) {
            pipeline_started = false;
            pipeline_paused = false;
            pipeline_pause_pending = false;
            return ESP_GMF_ERR_OK;
        }
    }

    ESP_LOGE(TAG, "Pipeline stop failed: 0x%x", (unsigned int)ret);
    return ret;
}

esp_gmf_err_t dap_player_pause(void)
{
    if (pipeline == NULL || work_task == NULL) {
        return ESP_GMF_ERR_INVALID_ARG;
    }
    if (!pipeline_started) {
        return ESP_GMF_ERR_NOT_SUPPORT;
    }
    if (pipeline_paused) {
        return ESP_GMF_ERR_OK;
    }

    esp_gmf_err_t ret = esp_gmf_pipeline_pause(pipeline);
    if (ret == ESP_GMF_ERR_OK) {
        pipeline_paused = true;
        pipeline_pause_pending = false;
        return ESP_GMF_ERR_OK;
    }

    if (ret == ESP_GMF_ERR_TIMEOUT) {
        /* GMF keeps a timed-out pause request pending until the next job
         * boundary. Mark it pending so resume() waits for PAUSED first. */
        pipeline_paused = true;
        pipeline_pause_pending = true;
        ESP_LOGW(TAG, "Pause request is pending at the next GMF job boundary");
        return ESP_GMF_ERR_OK;
    }

    if (ret == ESP_GMF_ERR_NOT_SUPPORT) {
        esp_gmf_event_state_t state = ESP_GMF_EVENT_STATE_NONE;
        if (esp_gmf_task_get_state(work_task, &state) == ESP_GMF_ERR_OK &&
            state == ESP_GMF_EVENT_STATE_PAUSED) {
            pipeline_paused = true;
            pipeline_pause_pending = false;
            return ESP_GMF_ERR_OK;
        }
    }

    ESP_LOGE(TAG, "Pipeline pause failed: 0x%x", (unsigned int)ret);
    return ret;
}

esp_gmf_err_t dap_player_resume(void)
{
    if (pipeline == NULL || work_task == NULL) {
        return ESP_GMF_ERR_INVALID_ARG;
    }
    if (!pipeline_started || !pipeline_paused) {
        return ESP_GMF_ERR_NOT_SUPPORT;
    }

    /* A timed-out pause still completes asynchronously. Do not issue resume
     * while the task is still RUNNING, or the pending pause could take effect
     * after the resume request and leave playback unexpectedly paused. */
    if (pipeline_pause_pending) {
        bool reached_paused = false;
        for (unsigned int attempt = 0; attempt < 100; ++attempt) {
            esp_gmf_event_state_t state = ESP_GMF_EVENT_STATE_NONE;
            if (esp_gmf_task_get_state(work_task, &state) == ESP_GMF_ERR_OK) {
                if (state == ESP_GMF_EVENT_STATE_PAUSED) {
                    reached_paused = true;
                    break;
                }
                if (state != ESP_GMF_EVENT_STATE_RUNNING &&
                    state != ESP_GMF_EVENT_STATE_OPENING) {
                    pipeline_started = false;
                    pipeline_paused = false;
                    pipeline_pause_pending = false;
                    return ESP_GMF_ERR_NOT_SUPPORT;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        if (!reached_paused) {
            ESP_LOGW(TAG, "GMF has not reached PAUSED yet; retry resume after it settles");
            return ESP_GMF_ERR_TIMEOUT;
        }
        pipeline_pause_pending = false;
    }

    esp_gmf_err_t ret = esp_gmf_pipeline_resume(pipeline);
    if (ret == ESP_GMF_ERR_OK) {
        pipeline_paused = false;
        pipeline_pause_pending = false;
        return ESP_GMF_ERR_OK;
    }

    if (ret == ESP_GMF_ERR_TIMEOUT || ret == ESP_GMF_ERR_NOT_SUPPORT) {
        esp_gmf_event_state_t state = ESP_GMF_EVENT_STATE_NONE;
        if (esp_gmf_task_get_state(work_task, &state) == ESP_GMF_ERR_OK &&
            state == ESP_GMF_EVENT_STATE_RUNNING) {
            pipeline_paused = false;
            pipeline_pause_pending = false;
            return ESP_GMF_ERR_OK;
        }
    }

    ESP_LOGE(TAG, "Pipeline resume failed: 0x%x", (unsigned int)ret);
    return ret;
}

// ================= 12-FILTER PARAMETRIC EQ =================

#define DAP_PEQ_SAMPLE_RATE             (OUTPUT_SAMPLE_RATE)
#define DAP_PEQ_FREQUENCY_SWEEP_POINTS  (1024U)
#define DAP_PEQ_MAX_HEADROOM_DB         (24.0f)
#define DAP_PEQ_HEADROOM_MARGIN_DB      (1.0f)
#define DAP_PEQ_PI                      (3.14159265358979323846f)

/*
 * Estimate the cascaded peaking-filter magnitude using the standard RBJ
 * peaking-EQ biquad. The logarithmic sweep plus every filter centre catches
 * both narrow high-Q peaks and broad overlapping boosts. This value is used
 * only to reserve upstream ALC headroom; the actual EQ remains ESP-AE's EQ.
 */
typedef struct {
    bool active;
    float b0;
    float b1;
    float b2;
    float a0;
    float a1;
    float a2;
} peq_biquad_coefficients_t;

static void peq_build_coefficients(
    const dap_player_peq_filter_t *filter,
    peq_biquad_coefficients_t *coefficients)
{
    memset(coefficients, 0, sizeof(*coefficients));
    if (filter == NULL || !filter->enabled) {
        return;
    }

    const float q = (float)filter->q_x10 * 0.1f;
    const float omega = 2.0f * DAP_PEQ_PI * (float)filter->frequency_hz /
                       (float)DAP_PEQ_SAMPLE_RATE;
    const float cosine = cosf(omega);
    const float sine = sinf(omega);
    const float alpha = sine / (2.0f * q);

    switch (filter->type) {
    case DAP_PEQ_FILTER_PEAK: {
        const float gain_db = (float)filter->gain_x2 * 0.5f;
        const float a = powf(10.0f, gain_db / 40.0f);
        coefficients->b0 = 1.0f + alpha * a;
        coefficients->b1 = -2.0f * cosine;
        coefficients->b2 = 1.0f - alpha * a;
        coefficients->a0 = 1.0f + alpha / a;
        coefficients->a1 = -2.0f * cosine;
        coefficients->a2 = 1.0f - alpha / a;
        break;
    }

    case DAP_PEQ_FILTER_LOW_PASS:
        coefficients->b0 = (1.0f - cosine) * 0.5f;
        coefficients->b1 = 1.0f - cosine;
        coefficients->b2 = (1.0f - cosine) * 0.5f;
        coefficients->a0 = 1.0f + alpha;
        coefficients->a1 = -2.0f * cosine;
        coefficients->a2 = 1.0f - alpha;
        break;

    case DAP_PEQ_FILTER_HIGH_PASS:
        coefficients->b0 = (1.0f + cosine) * 0.5f;
        coefficients->b1 = -(1.0f + cosine);
        coefficients->b2 = (1.0f + cosine) * 0.5f;
        coefficients->a0 = 1.0f + alpha;
        coefficients->a1 = -2.0f * cosine;
        coefficients->a2 = 1.0f - alpha;
        break;

    case DAP_PEQ_FILTER_LOW_SHELF:
    case DAP_PEQ_FILTER_HIGH_SHELF: {
        const float gain_db = (float)filter->gain_x2 * 0.5f;
        const float a = powf(10.0f, gain_db / 40.0f);
        const float sqrt_a = sqrtf(a);

        /* ESP-AE exposes Q for shelf filters. Map Q=0.707 to the standard
         * RBJ S=1 shelf; larger Q values produce a steeper transition. */
        float shelf_s = 1.0f / (2.0f * q * q);
        if (shelf_s < 0.05f) shelf_s = 0.05f;
        if (shelf_s > 1.0f) shelf_s = 1.0f;
        const float shelf_alpha = (sine * 0.5f) *
            sqrtf((a + (1.0f / a)) * ((1.0f / shelf_s) - 1.0f) + 2.0f);
        const float two_sqrt_a_alpha = 2.0f * sqrt_a * shelf_alpha;

        if (filter->type == DAP_PEQ_FILTER_LOW_SHELF) {
            coefficients->b0 = a * ((a + 1.0f) - (a - 1.0f) * cosine + two_sqrt_a_alpha);
            coefficients->b1 = 2.0f * a * ((a - 1.0f) - (a + 1.0f) * cosine);
            coefficients->b2 = a * ((a + 1.0f) - (a - 1.0f) * cosine - two_sqrt_a_alpha);
            coefficients->a0 = (a + 1.0f) + (a - 1.0f) * cosine + two_sqrt_a_alpha;
            coefficients->a1 = -2.0f * ((a - 1.0f) + (a + 1.0f) * cosine);
            coefficients->a2 = (a + 1.0f) + (a - 1.0f) * cosine - two_sqrt_a_alpha;
        } else {
            coefficients->b0 = a * ((a + 1.0f) + (a - 1.0f) * cosine + two_sqrt_a_alpha);
            coefficients->b1 = -2.0f * a * ((a - 1.0f) + (a + 1.0f) * cosine);
            coefficients->b2 = a * ((a + 1.0f) + (a - 1.0f) * cosine - two_sqrt_a_alpha);
            coefficients->a0 = (a + 1.0f) - (a - 1.0f) * cosine + two_sqrt_a_alpha;
            coefficients->a1 = 2.0f * ((a - 1.0f) - (a + 1.0f) * cosine);
            coefficients->a2 = (a + 1.0f) - (a - 1.0f) * cosine - two_sqrt_a_alpha;
        }
        break;
    }

    default:
        return;
    }

    coefficients->active = true;
}

static float peq_biquad_response_db(
    const peq_biquad_coefficients_t *coefficients,
    float cosine,
    float sine)
{
    if (coefficients == NULL || !coefficients->active) {
        return 0.0f;
    }

    const float cosine2 = (2.0f * cosine * cosine) - 1.0f;
    const float sine2 = 2.0f * sine * cosine;
    const float num_real = coefficients->b0 + coefficients->b1 * cosine +
                           coefficients->b2 * cosine2;
    const float num_imag = -(coefficients->b1 * sine + coefficients->b2 * sine2);
    const float den_real = coefficients->a0 + coefficients->a1 * cosine +
                           coefficients->a2 * cosine2;
    const float den_imag = -(coefficients->a1 * sine + coefficients->a2 * sine2);
    const float numerator = num_real * num_real + num_imag * num_imag;
    const float denominator = den_real * den_real + den_imag * den_imag;

    if (denominator <= 1.0e-20f || numerator <= 1.0e-20f) {
        return 0.0f;
    }
    return 10.0f * log10f(numerator / denominator);
}

static float peq_response_at_frequency_db(
    const peq_biquad_coefficients_t coefficients[DAP_PLAYER_PEQ_FILTER_COUNT],
    float frequency_hz)
{
    const float omega = 2.0f * DAP_PEQ_PI * frequency_hz /
                       (float)DAP_PEQ_SAMPLE_RATE;
    const float cosine = cosf(omega);
    const float sine = sinf(omega);
    float total_db = 0.0f;

    for (uint8_t i = 0; i < DAP_PLAYER_PEQ_FILTER_COUNT; ++i) {
        total_db += peq_biquad_response_db(&coefficients[i], cosine, sine);
    }
    return total_db;
}

static float peq_estimate_max_boost_db(
    const dap_player_peq_filter_t filters[DAP_PLAYER_PEQ_FILTER_COUNT])
{
    peq_biquad_coefficients_t coefficients[DAP_PLAYER_PEQ_FILTER_COUNT];
    for (uint8_t i = 0; i < DAP_PLAYER_PEQ_FILTER_COUNT; ++i) {
        peq_build_coefficients(&filters[i], &coefficients[i]);
    }

    float max_boost_db = 0.0f;
    for (uint32_t point = 0; point < DAP_PEQ_FREQUENCY_SWEEP_POINTS; ++point) {
        const float ratio = (float)point / (float)(DAP_PEQ_FREQUENCY_SWEEP_POINTS - 1U);
        const float nyquist_hz = (float)DAP_PEQ_SAMPLE_RATE * 0.5f;
        const float frequency = (float)DAP_PLAYER_PEQ_MIN_FREQ_HZ *
            powf(nyquist_hz / (float)DAP_PLAYER_PEQ_MIN_FREQ_HZ, ratio);
        const float total_db = peq_response_at_frequency_db(coefficients, frequency);
        if (total_db > max_boost_db) {
            max_boost_db = total_db;
        }
    }

    /* Check each configured centre exactly in case a narrow peak lies between sweep points. */
    for (uint8_t i = 0; i < DAP_PLAYER_PEQ_FILTER_COUNT; ++i) {
        if (!filters[i].enabled) {
            continue;
        }
        const float total_db = peq_response_at_frequency_db(
            coefficients, (float)filters[i].frequency_hz);
        if (total_db > max_boost_db) {
            max_boost_db = total_db;
        }
    }

    return max_boost_db;
}

static float peq_required_headroom_db(
    const dap_player_peq_filter_t filters[DAP_PLAYER_PEQ_FILTER_COUNT],
    bool eq_enabled)
{
    if (!eq_enabled) {
        return 0.0f;
    }

    const float max_boost_db = peq_estimate_max_boost_db(filters);
    return max_boost_db > 0.0f
        ? ceilf(max_boost_db + DAP_PEQ_HEADROOM_MARGIN_DB)
        : 0.0f;
}

static bool peq_filter_bank_valid(
    const dap_player_peq_filter_t filters[DAP_PLAYER_PEQ_FILTER_COUNT])
{
    if (filters == NULL) {
        return false;
    }

    for (uint8_t i = 0; i < DAP_PLAYER_PEQ_FILTER_COUNT; ++i) {
        if (filters[i].frequency_hz < DAP_PLAYER_PEQ_MIN_FREQ_HZ ||
            filters[i].frequency_hz > DAP_PLAYER_PEQ_MAX_FREQ_HZ ||
            filters[i].gain_x2 < DAP_PLAYER_PEQ_MIN_GAIN_X2 ||
            filters[i].gain_x2 > DAP_PLAYER_PEQ_MAX_GAIN_X2 ||
            filters[i].q_x10 < DAP_PLAYER_PEQ_MIN_Q_X10 ||
            filters[i].q_x10 > DAP_PLAYER_PEQ_MAX_Q_X10 ||
            filters[i].type >= DAP_PEQ_FILTER_TYPE_COUNT) {
            return false;
        }
    }
    return true;
}

esp_gmf_err_t dap_player_set_peq(
    const dap_player_peq_filter_t filters[DAP_PLAYER_PEQ_FILTER_COUNT])
{
    if (eq_el == NULL || alc_el == NULL) {
        return ESP_GMF_ERR_INVALID_STATE;
    }
    if (!peq_filter_bank_valid(filters)) {
        return ESP_GMF_ERR_INVALID_ARG;
    }

    const float max_boost_db = peq_estimate_max_boost_db(filters);
    const float required_headroom_db = peq_required_headroom_db(
        filters, peq_master_enabled);

    /* ALC accepts no less than -64 dB; reserve the original -40 dB baseline. */
    if (required_headroom_db > DAP_PEQ_MAX_HEADROOM_DB) {
        ESP_LOGW(TAG, "PEQ rejected: combined boost %.1f dB exceeds available headroom",
                 max_boost_db);
        return ESP_GMF_ERR_INVALID_ARG;
    }

    esp_gmf_err_t ret = esp_gmf_audio_param_set_alc_gain(
        alc_el, -40 - (int)required_headroom_db);
    if (ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "Failed to reserve PEQ headroom in ALC: 0x%x", (unsigned int)ret);
        return ret;
    }

    for (uint8_t i = 0; i < DAP_PLAYER_PEQ_FILTER_COUNT; ++i) {
        const bool gain_supported =
            filters[i].type == DAP_PEQ_FILTER_PEAK ||
            filters[i].type == DAP_PEQ_FILTER_LOW_SHELF ||
            filters[i].type == DAP_PEQ_FILTER_HIGH_SHELF;
        esp_ae_eq_filter_para_t para = {
            .filter_type = ESP_AE_EQ_FILTER_PEAK,
            .q = (float)filters[i].q_x10 * 0.1f,
            .fc = filters[i].frequency_hz,
            .gain = gain_supported ? (float)filters[i].gain_x2 * 0.5f : 0.0f,
        };
        switch (filters[i].type) {
        case DAP_PEQ_FILTER_PEAK: para.filter_type = ESP_AE_EQ_FILTER_PEAK; break;
        case DAP_PEQ_FILTER_LOW_SHELF: para.filter_type = ESP_AE_EQ_FILTER_LOW_SHELF; break;
        case DAP_PEQ_FILTER_HIGH_SHELF: para.filter_type = ESP_AE_EQ_FILTER_HIGH_SHELF; break;
        case DAP_PEQ_FILTER_LOW_PASS: para.filter_type = ESP_AE_EQ_FILTER_LOW_PASS; break;
        case DAP_PEQ_FILTER_HIGH_PASS: para.filter_type = ESP_AE_EQ_FILTER_HIGH_PASS; break;
        default: return ESP_GMF_ERR_INVALID_ARG;
        }

        ret = esp_gmf_eq_set_para(eq_el, i, &para);
        if (ret != ESP_GMF_ERR_OK) {
            ESP_LOGE(TAG, "Failed to update PEQ filter %u: 0x%x", (unsigned int)i, (unsigned int)ret);
            return ret;
        }
        ret = esp_gmf_eq_enable_filter(
            eq_el, i, peq_master_enabled && filters[i].enabled);
        if (ret != ESP_GMF_ERR_OK) {
            ESP_LOGE(TAG, "Failed to set PEQ filter %u enable state: 0x%x",
                     (unsigned int)i, (unsigned int)ret);
            return ret;
        }
    }

    for (uint8_t i = 0; i < DAP_PLAYER_PEQ_FILTER_COUNT; ++i) {
        peq_filters[i] = filters[i];
    }

    ESP_LOGI(TAG, "PEQ updated: 12 filters with selectable types, combined peak %.1f dB, ALC gain %d dB",
             max_boost_db, -40 - (int)required_headroom_db);
    return ESP_GMF_ERR_OK;
}

void dap_player_get_peq(
    dap_player_peq_filter_t filters[DAP_PLAYER_PEQ_FILTER_COUNT])
{
    if (filters == NULL) {
        return;
    }
    for (uint8_t i = 0; i < DAP_PLAYER_PEQ_FILTER_COUNT; ++i) {
        filters[i] = peq_filters[i];
    }
}

esp_gmf_err_t dap_player_set_eq_enabled(bool enabled)
{
    if (eq_el == NULL || alc_el == NULL) {
        return ESP_GMF_ERR_INVALID_STATE;
    }
    if (enabled == peq_master_enabled) {
        return ESP_GMF_ERR_OK;
    }

    const float required_headroom_db = peq_required_headroom_db(
        peq_filters, enabled);
    if (required_headroom_db > DAP_PEQ_MAX_HEADROOM_DB) {
        ESP_LOGW(TAG, "EQ enable rejected: saved PEQ requires %.1f dB of headroom",
                 required_headroom_db);
        return ESP_GMF_ERR_INVALID_ARG;
    }

    const int new_alc_gain_db = PREGAIN - (int)required_headroom_db;
    esp_gmf_err_t ret = esp_gmf_audio_param_set_alc_gain(alc_el, new_alc_gain_db);
    if (ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "Failed to update ALC gain for EQ state: 0x%x", (unsigned int)ret);
        return ret;
    }

    for (uint8_t i = 0; i < DAP_PLAYER_PEQ_FILTER_COUNT; ++i) {
        ret = esp_gmf_eq_enable_filter(
            eq_el, i, enabled && peq_filters[i].enabled);
        if (ret != ESP_GMF_ERR_OK) {
            ESP_LOGE(TAG, "Failed to %s PEQ filter %u: 0x%x",
                     enabled ? "enable" : "bypass",
                     (unsigned int)i,
                     (unsigned int)ret);

            /* Roll back the whole bank and ALC gain if a band update fails. */
            const float previous_headroom_db = peq_required_headroom_db(
                peq_filters, peq_master_enabled);
            (void)esp_gmf_audio_param_set_alc_gain(
                alc_el, -40 - (int)previous_headroom_db);
            for (uint8_t rollback = 0; rollback < DAP_PLAYER_PEQ_FILTER_COUNT; ++rollback) {
                (void)esp_gmf_eq_enable_filter(
                    eq_el, rollback,
                    peq_master_enabled && peq_filters[rollback].enabled);
            }
            return ret;
        }
    }

    peq_master_enabled = enabled;
    ESP_LOGI(TAG, "Parametric EQ %s; ALC gain set to %d dB",
             enabled ? "enabled" : "bypassed", new_alc_gain_db);
    return ESP_GMF_ERR_OK;
}

bool dap_player_get_eq_enabled(void)
{
    return peq_master_enabled;
}

// ================= PLAYBACK =================

esp_gmf_err_t dap_player_play(const char *path)
{
    if (path == NULL || pipeline == NULL || dec_el == NULL ||
        work_task == NULL || pipe_sync_evt == NULL) {
        return ESP_GMF_ERR_INVALID_ARG;
    }

    /* Original lifecycle: reset and reload jobs after the first run. */
    if (pipeline_has_run) {
        esp_gmf_err_t ret = dap_player_stop();
        if (ret != ESP_GMF_ERR_OK) {
            return ret;
        }

        ret = esp_gmf_pipeline_reset(pipeline);
        if (ret != ESP_GMF_ERR_OK) {
            ESP_LOGE(TAG, "Pipeline reset failed: 0x%x", (unsigned int)ret);
            return ret;
        }

        ret = esp_gmf_pipeline_loading_jobs(pipeline);
        if (ret != ESP_GMF_ERR_OK) {
            ESP_LOGE(TAG, "Failed to reload pipeline jobs: 0x%x", (unsigned int)ret);
            return ret;
        }

        pipeline_started = false;
        pipeline_paused = false;
        pipeline_pause_pending = false;
    }

    xEventGroupClearBits(pipe_sync_evt, PIPELINE_TERMINAL_BITS);

    esp_gmf_info_sound_t sound_info = {0};

    esp_gmf_err_t gmf_ret = esp_gmf_audio_helper_get_audio_type_by_uri(
        path, &sound_info.format_id);
    if (gmf_ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "Unsupported audio file: %s", path);
        return gmf_ret;
    }

    gmf_ret = esp_gmf_audio_dec_reconfig_by_sound_info(dec_el, &sound_info);
    if (gmf_ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "Decoder reconfiguration failed: 0x%x", (unsigned int)gmf_ret);
        return gmf_ret;
    }

    gmf_ret = esp_gmf_pipeline_set_in_uri(pipeline, path);
    if (gmf_ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "Failed to set input URI: 0x%x", (unsigned int)gmf_ret);
        return gmf_ret;
    }

    /* Match the old implementation: mark the pipeline as used before run(). */
    pipeline_has_run = true;

    ESP_LOGI(TAG, "Starting playback: %s", path);
    gmf_ret = esp_gmf_pipeline_run(pipeline);

    if (gmf_ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "Pipeline run returned: 0x%x", (unsigned int)gmf_ret);

        esp_gmf_event_state_t state = ESP_GMF_EVENT_STATE_NONE;
        esp_gmf_err_t state_ret = esp_gmf_task_get_state(work_task, &state);

        /* Preserve the original timeout handling behavior. */
        if (gmf_ret == ESP_GMF_ERR_TIMEOUT && state_ret == ESP_GMF_ERR_OK &&
            state != ESP_GMF_EVENT_STATE_INITIALIZED) {
            if (state == ESP_GMF_EVENT_STATE_OPENING ||
                state == ESP_GMF_EVENT_STATE_RUNNING ||
                state == ESP_GMF_EVENT_STATE_PAUSED) {
                pipeline_started = true;
                pipeline_paused = (state == ESP_GMF_EVENT_STATE_PAUSED);
            }
            return ESP_GMF_ERR_OK;
        }

        return gmf_ret;
    }

    pipeline_started = true;
    pipeline_paused = false;
    pipeline_pause_pending = false;
    return ESP_GMF_ERR_OK;
}

// ================= EVENT WAIT =================

dap_player_event_t dap_player_wait_for_event_timeout(uint32_t timeout_ms)
{
    if (pipe_sync_evt == NULL) {
        return DAP_PLAYER_EVENT_NONE;
    }

    EventBits_t bits = xEventGroupWaitBits(
        pipe_sync_evt,
        PIPELINE_TERMINAL_BITS,
        pdTRUE,
        pdFALSE,
        pdMS_TO_TICKS(timeout_ms));

    if ((bits & PIPELINE_TERMINAL_BITS) == 0) {
        return DAP_PLAYER_EVENT_NONE;
    }

    pipeline_started = false;
    pipeline_paused = false;
    pipeline_pause_pending = false;

    if (bits & PIPELINE_ERROR_BIT) {
        return DAP_PLAYER_EVENT_ERROR;
    }
    if (bits & PIPELINE_FINISHED_BIT) {
        return DAP_PLAYER_EVENT_FINISHED;
    }
    return DAP_PLAYER_EVENT_STOPPED;
}

dap_player_event_t dap_player_wait_for_event(void)
{
    if (pipe_sync_evt == NULL) {
        return DAP_PLAYER_EVENT_NONE;
    }

    EventBits_t bits = xEventGroupWaitBits(
        pipe_sync_evt,
        PIPELINE_TERMINAL_BITS,
        pdTRUE,
        pdFALSE,
        portMAX_DELAY);

    pipeline_started = false;
    pipeline_paused = false;
    pipeline_pause_pending = false;

    if (bits & PIPELINE_ERROR_BIT) {
        return DAP_PLAYER_EVENT_ERROR;
    }
    if (bits & PIPELINE_FINISHED_BIT) {
        return DAP_PLAYER_EVENT_FINISHED;
    }
    return DAP_PLAYER_EVENT_STOPPED;
}

// ================= DEINITIALIZATION =================

esp_gmf_err_t dap_player_deinit(void)
{
    esp_gmf_err_t gmf_ret = ESP_GMF_ERR_OK;

    if (pipeline != NULL && pipeline_started) {
        gmf_ret = dap_player_stop();
        if (gmf_ret != ESP_GMF_ERR_OK) {
            ESP_LOGE(TAG, "Failed to stop pipeline during deinit: 0x%x", (unsigned int)gmf_ret);
            return gmf_ret;
        }
    }

    if (pipeline != NULL) {
        esp_gmf_pipeline_destroy(pipeline);
        pipeline = NULL;
    }

    if (work_task != NULL) {
        esp_gmf_task_deinit(work_task);
        work_task = NULL;
    }

    if (pool != NULL) {
        esp_gmf_pool_deinit(pool);
        pool = NULL;
    }

    if (pipe_sync_evt != NULL) {
        vEventGroupDelete(pipe_sync_evt);
        pipe_sync_evt = NULL;
    }

    dec_el = NULL;
    ch_cvt_el = NULL;
    bit_cvt_el = NULL;
    rate_cvt_el = NULL;
    alc_el = NULL;
    eq_el = NULL;
    pipeline_started = false;
    pipeline_paused = false;
    pipeline_pause_pending = false;
    pipeline_has_run = false;

    ESP_LOGI(TAG, "Player cleanup complete");
    return ESP_GMF_ERR_OK;
}
