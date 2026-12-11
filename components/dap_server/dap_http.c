#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

#include "dev_audio_codec.h"
#include "esp_board_manager.h"
#include "esp_codec_dev.h"
#include "esp_err.h"
#include "esp_gmf_err.h"
#include "esp_http_server.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "nvs.h"
#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "dap_library.h"
#include "dap_player.h"
#include "dap_http.h"
#include "dap_playback.h"
#include "dap_rgb_led.h"

#define TAG "dap_http"
#define DAP_HTTP_BODY_MAX       512
#define DAP_HTTP_PATH_MAX       384
#define DAP_VOLUME_MIN          0
#define DAP_VOLUME_MAX          100
#define DAP_RGB_BODY_MAX         96
#define DAP_RGB_URI              "/api/led/rgb"
#define DAP_RGB_SAVE_URI         "/api/led/rgb/save"
#define DAP_PEQ_BODY_MAX         1024
#define DAP_EQ_NVS_NAMESPACE     "dap_eq"
#define DAP_EQ_NVS_KEY           "peq"
#define DAP_EQ_NVS_ENABLED_KEY   "eq_on"
#define DAP_EQ_NVS_VERSION       3U

typedef struct {
    uint8_t version;
    uint8_t enabled[DAP_PLAYER_PEQ_FILTER_COUNT];
    uint8_t filter_type[DAP_PLAYER_PEQ_FILTER_COUNT];
    uint16_t frequency_hz[DAP_PLAYER_PEQ_FILTER_COUNT];
    int8_t gain_x2[DAP_PLAYER_PEQ_FILTER_COUNT];
    uint8_t q_x10[DAP_PLAYER_PEQ_FILTER_COUNT];
} dap_peq_nvs_settings_t;

/* Previous v2 saved profiles contained only peak filters. They are migrated
 * in-place by assigning DAP_PEQ_FILTER_PEAK to every slot. */
typedef struct {
    uint8_t version;
    uint8_t enabled[DAP_PLAYER_PEQ_FILTER_COUNT];
    uint16_t frequency_hz[DAP_PLAYER_PEQ_FILTER_COUNT];
    int8_t gain_x2[DAP_PLAYER_PEQ_FILTER_COUNT];
    uint8_t q_x10[DAP_PLAYER_PEQ_FILTER_COUNT];
} dap_peq_nvs_settings_v2_t;

static httpd_handle_t s_http_server;
static esp_codec_dev_handle_t s_output_codec;
static int s_output_volume = 100;
static bool s_eq_settings_saved;
static bool s_eq_restore_attempted;

static void set_cors_headers(httpd_req_t *req);
static esp_err_t send_json_error(httpd_req_t *req, const char *status, const char *message);

/* A test-only worker is used so the HTTP server task can return the HTTP
 * response before the watchdog timeout is deliberately allowed to occur. */
static portMUX_TYPE s_wdt_test_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_wdt_test_active;

#if defined(CONFIG_ESP_TASK_WDT_TIMEOUT_S) && (CONFIG_ESP_TASK_WDT_TIMEOUT_S > 0)
#define DAP_WDT_TEST_WAIT_MS \
    (((uint32_t)CONFIG_ESP_TASK_WDT_TIMEOUT_S * 1000U) + 1500U)
#else
/* Fallback for projects whose TWDT is initialized at runtime. Ensure that
 * this exceeds the actual runtime-configured TWDT timeout. */
#define DAP_WDT_TEST_WAIT_MS 15000U
#endif
#define DAP_WDT_TEST_RESPONSE_DELAY_MS 500U
#define DAP_WDT_TEST_TASK_STACK_SIZE 3072U
#define DAP_WDT_TEST_TASK_PRIORITY 5U

static bool watchdog_test_claim(void)
{
    bool claimed = false;

    portENTER_CRITICAL(&s_wdt_test_mux);
    if (!s_wdt_test_active) {
        s_wdt_test_active = true;
        claimed = true;
    }
    portEXIT_CRITICAL(&s_wdt_test_mux);

    return claimed;
}

static void watchdog_test_release(void)
{
    portENTER_CRITICAL(&s_wdt_test_mux);
    s_wdt_test_active = false;
    portEXIT_CRITICAL(&s_wdt_test_mux);
}

static void watchdog_test_task(void *arg)
{
    (void)arg;

    /* Give the HTTPD task time to send the acknowledgement first. */
    vTaskDelay(pdMS_TO_TICKS(DAP_WDT_TEST_RESPONSE_DELAY_MS));

    esp_err_t ret = esp_task_wdt_add(NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG,
                 "Could not subscribe watchdog test task to TWDT: %s",
                 esp_err_to_name(ret));
        watchdog_test_release();
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGW(TAG,
             "Manual TWDT test started. This task will not feed the watchdog for %u ms.",
             (unsigned int)DAP_WDT_TEST_WAIT_MS);

    /* Deliberately remain blocked beyond the configured TWDT timeout. This
     * yields CPU time to all other tasks while still missing this task's WDT
     * deadline. With CONFIG_ESP_TASK_WDT_PANIC enabled, the panic handler
     * should reset the ESP32. Otherwise, TWDT reports the timeout and this
     * task cleans itself up after the test window. */
    vTaskDelay(pdMS_TO_TICKS(DAP_WDT_TEST_WAIT_MS));

    ret = esp_task_wdt_delete(NULL);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Could not unsubscribe watchdog test task: %s",
                 esp_err_to_name(ret));
    } else {
        ESP_LOGW(TAG,
                 "TWDT test window elapsed without a panic reset. "
                 "Check CONFIG_ESP_TASK_WDT_PANIC and the runtime TWDT timeout.");
    }

    watchdog_test_release();
    vTaskDelete(NULL);
}

static esp_err_t watchdog_test_post_handler(httpd_req_t *req)
{
    set_cors_headers(req);

    /* status() distinguishes an initialized TWDT (ESP_OK or ESP_ERR_NOT_FOUND)
     * from a TWDT that has never been initialized (ESP_ERR_INVALID_STATE). */
    esp_err_t wdt_status = esp_task_wdt_status(NULL);
    if (wdt_status == ESP_ERR_INVALID_STATE) {
        return send_json_error(
            req, "503 Service Unavailable",
            "Task watchdog is not initialized. Enable and initialize TWDT first.");
    }
    if (wdt_status != ESP_OK && wdt_status != ESP_ERR_NOT_FOUND) {
        ESP_LOGE(TAG, "Could not query Task WDT state: %s", esp_err_to_name(wdt_status));
        return send_json_error(req, "500 Internal Server Error",
                               "Could not query Task Watchdog state");
    }

    if (!watchdog_test_claim()) {
        return send_json_error(req, "409 Conflict",
                               "A watchdog test is already running");
    }

    BaseType_t task_ret = xTaskCreate(
        watchdog_test_task,
        "dap_wdt_test",
        DAP_WDT_TEST_TASK_STACK_SIZE,
        NULL,
        DAP_WDT_TEST_TASK_PRIORITY,
        NULL);
    if (task_ret != pdPASS) {
        watchdog_test_release();
        ESP_LOGE(TAG, "Could not create watchdog test task");
        return send_json_error(req, "500 Internal Server Error",
                               "Could not create watchdog test task");
    }

    char response[160];
    int length = snprintf(
        response, sizeof(response),
        "{\"status\":\"scheduled\",\"watchdog\":\"TWDT\",\"test_window_ms\":%u}",
        (unsigned int)DAP_WDT_TEST_WAIT_MS);
    if (length < 0 || (size_t)length >= sizeof(response)) {
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, response, (size_t)length);
}

static esp_codec_dev_handle_t get_output_codec(void)
{
    if (s_output_codec != NULL) {
        return s_output_codec;
    }

    dev_audio_codec_handles_t *codec_handles = NULL;
    esp_err_t ret = esp_board_manager_get_device_handle(
        "audio_out", (void **)&codec_handles);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Could not get audio_out handle: %s", esp_err_to_name(ret));
        return NULL;
    }

    if (codec_handles == NULL || codec_handles->codec_dev == NULL) {
        ESP_LOGE(TAG, "audio_out codec_dev handle is NULL");
        return NULL;
    }

    s_output_codec = codec_handles->codec_dev;
    return s_output_codec;
}

static void set_cors_headers(httpd_req_t *req)
{
    /* The UI is opened as a local file on the laptop (Origin: null).
     * This API has no cookies or credentials, so wildcard CORS is appropriate.
     */
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");
    httpd_resp_set_hdr(req, "Access-Control-Max-Age", "600");
    /* Needed by browsers that perform a Private Network Access preflight. */
    httpd_resp_set_hdr(req, "Access-Control-Allow-Private-Network", "true");
}

static esp_err_t options_handler(httpd_req_t *req)
{
    set_cors_headers(req);
    httpd_resp_set_status(req, "204 No Content");
    return httpd_resp_send(req, NULL, 0);
}

static esp_err_t send_json_error(
    httpd_req_t *req,
    const char *status,
    const char *message)
{
    char body[256];
    int length = snprintf(body, sizeof(body), "{\"error\":\"%s\"}", message);
    if (length < 0 || (size_t)length >= sizeof(body)) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        httpd_resp_set_type(req, "text/plain");
        return httpd_resp_sendstr(req, "Internal error");
    }

    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, body, (size_t)length);
}

static esp_err_t receive_request_body(
    httpd_req_t *req,
    char *body,
    size_t body_capacity)
{
    if (req == NULL || body == NULL || body_capacity < 2 || req->content_len <= 0) {
        return ESP_ERR_INVALID_ARG;
    }

    if ((size_t)req->content_len >= body_capacity) {
        return ESP_ERR_INVALID_SIZE;
    }

    size_t received_total = 0;
    const size_t expected = (size_t)req->content_len;
    while (received_total < expected) {
        int received = httpd_req_recv(
            req,
            body + received_total,
            expected - received_total);
        if (received <= 0) {
            ESP_LOGW(TAG, "Request body receive failed (received=%u/%u)",
                     (unsigned int)received_total, (unsigned int)expected);
            return ESP_FAIL;
        }
        received_total += (size_t)received;
    }

    body[received_total] = '\0';
    return ESP_OK;
}

static const char *json_find_field_value(const char *json, const char *field)
{
    if (json == NULL || field == NULL) {
        return NULL;
    }

    char key[48];
    int key_len = snprintf(key, sizeof(key), "\"%s\"", field);
    if (key_len <= 0 || (size_t)key_len >= sizeof(key)) {
        return NULL;
    }

    const char *cursor = strstr(json, key);
    if (cursor == NULL) {
        return NULL;
    }

    cursor += key_len;
    while (isspace((unsigned char)*cursor)) {
        ++cursor;
    }
    if (*cursor++ != ':') {
        return NULL;
    }
    while (isspace((unsigned char)*cursor)) {
        ++cursor;
    }
    return cursor;
}

static bool json_parse_uint_field(
    const char *json,
    const char *field,
    unsigned long *value_out)
{
    const char *value = json_find_field_value(json, field);
    if (value == NULL || value_out == NULL || !isdigit((unsigned char)*value)) {
        return false;
    }

    char *end = NULL;
    unsigned long parsed = strtoul(value, &end, 10);
    if (end == value) {
        return false;
    }
    while (isspace((unsigned char)*end)) {
        ++end;
    }
    if (*end != ',' && *end != '}') {
        return false;
    }

    *value_out = parsed;
    return true;
}

static bool json_parse_bool_field(
    const char *json,
    const char *field,
    bool *value_out)
{
    const char *value = json_find_field_value(json, field);
    if (value == NULL || value_out == NULL) {
        return false;
    }

    if (strncmp(value, "true", 4) == 0 &&
        (value[4] == ',' || value[4] == '}' || isspace((unsigned char)value[4]))) {
        *value_out = true;
        return true;
    }
    if (strncmp(value, "false", 5) == 0 &&
        (value[5] == ',' || value[5] == '}' || isspace((unsigned char)value[5]))) {
        *value_out = false;
        return true;
    }
    return false;
}

static bool json_parse_int_field(
    const char *json,
    const char *field,
    int *value_out)
{
    const char *value = json_find_field_value(json, field);
    if (value == NULL || value_out == NULL) {
        return false;
    }

    char *end = NULL;
    long parsed = strtol(value, &end, 10);
    if (end == value || parsed < INT32_MIN || parsed > INT32_MAX) {
        return false;
    }
    while (isspace((unsigned char)*end)) {
        ++end;
    }
    if (*end != ',' && *end != '}') {
        return false;
    }

    *value_out = (int)parsed;
    return true;
}

static bool append_utf8(
    char *output,
    size_t capacity,
    size_t *length,
    uint32_t codepoint)
{
    uint8_t bytes[4];
    size_t count;

    if (codepoint <= 0x7F) {
        bytes[0] = (uint8_t)codepoint;
        count = 1;
    } else if (codepoint <= 0x7FF) {
        bytes[0] = 0xC0U | (uint8_t)(codepoint >> 6);
        bytes[1] = 0x80U | (uint8_t)(codepoint & 0x3FU);
        count = 2;
    } else if (codepoint <= 0xFFFF) {
        bytes[0] = 0xE0U | (uint8_t)(codepoint >> 12);
        bytes[1] = 0x80U | (uint8_t)((codepoint >> 6) & 0x3FU);
        bytes[2] = 0x80U | (uint8_t)(codepoint & 0x3FU);
        count = 3;
    } else if (codepoint <= 0x10FFFF) {
        bytes[0] = 0xF0U | (uint8_t)(codepoint >> 18);
        bytes[1] = 0x80U | (uint8_t)((codepoint >> 12) & 0x3FU);
        bytes[2] = 0x80U | (uint8_t)((codepoint >> 6) & 0x3FU);
        bytes[3] = 0x80U | (uint8_t)(codepoint & 0x3FU);
        count = 4;
    } else {
        return false;
    }

    if (*length + count >= capacity) {
        return false;
    }
    memcpy(output + *length, bytes, count);
    *length += count;
    return true;
}

static bool parse_hex4(const char *text, uint32_t *value_out)
{
    uint32_t value = 0;
    for (unsigned int i = 0; i < 4; ++i) {
        unsigned char c = (unsigned char)text[i];
        value <<= 4;
        if (c >= '0' && c <= '9') {
            value |= (uint32_t)(c - '0');
        } else if (c >= 'a' && c <= 'f') {
            value |= (uint32_t)(c - 'a' + 10);
        } else if (c >= 'A' && c <= 'F') {
            value |= (uint32_t)(c - 'A' + 10);
        } else {
            return false;
        }
    }
    *value_out = value;
    return true;
}

static bool json_parse_string_field(
    const char *json,
    const char *field,
    char *output,
    size_t output_capacity)
{
    const char *cursor = json_find_field_value(json, field);
    if (cursor == NULL || output == NULL || output_capacity < 2 || *cursor++ != '"') {
        return false;
    }

    size_t length = 0;
    while (*cursor != '\0' && *cursor != '"') {
        uint32_t codepoint;
        unsigned char c = (unsigned char)*cursor++;

        if (c == '\\') {
            char escaped = *cursor++;
            switch (escaped) {
            case '"': codepoint = '"'; break;
            case '\\': codepoint = '\\'; break;
            case '/': codepoint = '/'; break;
            case 'b': codepoint = '\b'; break;
            case 'f': codepoint = '\f'; break;
            case 'n': codepoint = '\n'; break;
            case 'r': codepoint = '\r'; break;
            case 't': codepoint = '\t'; break;
            case 'u': {
                if (strlen(cursor) < 4 || !parse_hex4(cursor, &codepoint)) {
                    return false;
                }
                cursor += 4;
                if (codepoint >= 0xD800 && codepoint <= 0xDBFF) {
                    if (cursor[0] != '\\' || cursor[1] != 'u' || strlen(cursor + 2) < 4) {
                        return false;
                    }
                    uint32_t low;
                    if (!parse_hex4(cursor + 2, &low) || low < 0xDC00 || low > 0xDFFF) {
                        return false;
                    }
                    cursor += 6;
                    codepoint = 0x10000 + (((codepoint - 0xD800) << 10) | (low - 0xDC00));
                } else if (codepoint >= 0xDC00 && codepoint <= 0xDFFF) {
                    return false;
                }
                break;
            }
            default:
                return false;
            }
        } else {
            if (c < 0x20) {
                return false;
            }
            /* JSON may carry UTF-8 bytes directly; copy them without re-encoding. */
            if (c >= 0x80) {
                if (length + 1 >= output_capacity) {
                    return false;
                }
                output[length++] = (char)c;
                continue;
            }
            codepoint = c;
        }

        if (!append_utf8(output, output_capacity, &length, codepoint)) {
            return false;
        }
    }

    if (*cursor != '"') {
        return false;
    }
    output[length] = '\0';
    return true;
}

static bool find_library_track_index(const char *requested_path, size_t *index_out)
{
    if (requested_path == NULL || index_out == NULL) {
        return false;
    }

    const size_t count = dap_library_get_count();
    for (size_t i = 0; i < count; ++i) {
        const char *track = dap_library_get_track(i);
        if (track != NULL && strcmp(track, requested_path) == 0) {
            *index_out = i;
            return true;
        }
    }
    return false;
}

static esp_err_t send_json_string_chunk(httpd_req_t *req, const char *text)
{
    char chunk[128];
    size_t used = 0;
    chunk[used++] = '"';

    for (const unsigned char *cursor = (const unsigned char *)text; *cursor; ++cursor) {
        char escaped[7];
        size_t escaped_length = 1;

        switch (*cursor) {
        case '"': escaped[0] = '\\'; escaped[1] = '"'; escaped_length = 2; break;
        case '\\': escaped[0] = '\\'; escaped[1] = '\\'; escaped_length = 2; break;
        case '\b': escaped[0] = '\\'; escaped[1] = 'b'; escaped_length = 2; break;
        case '\f': escaped[0] = '\\'; escaped[1] = 'f'; escaped_length = 2; break;
        case '\n': escaped[0] = '\\'; escaped[1] = 'n'; escaped_length = 2; break;
        case '\r': escaped[0] = '\\'; escaped[1] = 'r'; escaped_length = 2; break;
        case '\t': escaped[0] = '\\'; escaped[1] = 't'; escaped_length = 2; break;
        default:
            if (*cursor < 0x20) {
                int n = snprintf(escaped, sizeof(escaped), "\\u%04x", (unsigned int)*cursor);
                if (n != 6) {
                    return ESP_FAIL;
                }
                escaped_length = 6;
            } else {
                escaped[0] = (char)*cursor;
            }
            break;
        }

        if (used + escaped_length > sizeof(chunk) - 1) {
            esp_err_t ret = httpd_resp_send_chunk(req, chunk, used);
            if (ret != ESP_OK) {
                return ret;
            }
            used = 0;
        }
        memcpy(chunk + used, escaped, escaped_length);
        used += escaped_length;
    }

    if (used == sizeof(chunk)) {
        esp_err_t ret = httpd_resp_send_chunk(req, chunk, used);
        if (ret != ESP_OK) {
            return ret;
        }
        used = 0;
    }
    chunk[used++] = '"';
    return httpd_resp_send_chunk(req, chunk, used);
}

static esp_err_t library_get_handler(httpd_req_t *req)
{
    set_cors_headers(req);
    const size_t count = dap_library_get_count();
    char chunk[80];
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    int written = snprintf(chunk, sizeof(chunk), "{\"count\":%u,\"tracks\":[",
                           (unsigned int)count);
    if (written < 0 || (size_t)written >= sizeof(chunk)) {
        return ESP_FAIL;
    }

    esp_err_t ret = httpd_resp_send_chunk(req, chunk, (size_t)written);
    if (ret != ESP_OK) {
        return ret;
    }

    bool first = true;
    for (size_t i = 0; i < count; ++i) {
        const char *path = dap_library_get_track(i);
        if (path == NULL) {
            ESP_LOGW(TAG, "Library returned NULL path at index %u", (unsigned int)i);
            continue;
        }

        written = snprintf(chunk, sizeof(chunk), "%s{\"index\":%u,\"path\":",
                           first ? "" : ",", (unsigned int)i);
        if (written < 0 || (size_t)written >= sizeof(chunk)) {
            return ESP_FAIL;
        }
        ret = httpd_resp_send_chunk(req, chunk, (size_t)written);
        if (ret != ESP_OK) {
            return ret;
        }

        ret = send_json_string_chunk(req, path);
        if (ret != ESP_OK) {
            return ret;
        }
        ret = httpd_resp_sendstr_chunk(req, "}");
        if (ret != ESP_OK) {
            return ret;
        }
        first = false;
    }

    ret = httpd_resp_sendstr_chunk(req, "]}");
    if (ret != ESP_OK) {
        return ret;
    }
    return httpd_resp_sendstr_chunk(req, NULL);
}

static esp_err_t playback_status_get_handler(httpd_req_t *req)
{
    set_cors_headers(req);

    dap_playback_status_t status;
    dap_playback_get_status(&status);

    const char *state_name = "idle";
    if (status.state == DAP_PLAYBACK_STATE_PLAYING) {
        state_name = "playing";
    } else if (status.state == DAP_PLAYBACK_STATE_PAUSED) {
        state_name = "paused";
    }

    const char *path = status.has_current
        ? dap_library_get_track(status.current_index)
        : NULL;

    char prefix[192];
    const int prefix_length = snprintf(
        prefix,
        sizeof(prefix),
        "{\"state\":\"%s\",\"shuffle\":%s,\"repeat_track\":%s,\"has_track\":%s,\"index\":",
        state_name,
        status.shuffle_enabled ? "true" : "false",
        status.repeat_track ? "true" : "false",
        (status.has_current && path != NULL) ? "true" : "false");
    if (prefix_length < 0 || (size_t)prefix_length >= sizeof(prefix)) {
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    esp_err_t ret = httpd_resp_send_chunk(req, prefix, (size_t)prefix_length);
    if (ret != ESP_OK) return ret;

    char metadata[96];
    char index_text[24];
    if (status.has_current && path != NULL) {
        const int index_length = snprintf(index_text, sizeof(index_text), "%u",
                                          (unsigned int)status.current_index);
        if (index_length < 0 || (size_t)index_length >= sizeof(index_text)) {
            return ESP_FAIL;
        }
    } else {
        memcpy(index_text, "null", 5);
    }
    const int metadata_length = snprintf(
        metadata,
        sizeof(metadata),
        "%s,\"count\":%u,\"path\":",
        index_text,
        (unsigned int)status.library_count);
    if (metadata_length < 0 || (size_t)metadata_length >= sizeof(metadata)) {
        return ESP_FAIL;
    }
    ret = httpd_resp_send_chunk(req, metadata, (size_t)metadata_length);
    if (ret != ESP_OK) return ret;

    if (path != NULL) {
        ret = send_json_string_chunk(req, path);
    } else {
        ret = httpd_resp_sendstr_chunk(req, "null");
    }
    if (ret != ESP_OK) return ret;

    ret = httpd_resp_sendstr_chunk(req, "}");
    if (ret != ESP_OK) return ret;
    return httpd_resp_sendstr_chunk(req, NULL);
}

static esp_err_t play_post_handler(httpd_req_t *req)
{
    set_cors_headers(req);
    char body[DAP_HTTP_BODY_MAX];
    esp_err_t ret = receive_request_body(req, body, sizeof(body));
    if (ret != ESP_OK) {
        return send_json_error(req,
                               ret == ESP_ERR_INVALID_SIZE ? "413 Payload Too Large" : "400 Bad Request",
                               "Expected a JSON body containing index or path");
    }

    size_t track_index = 0;
    unsigned long requested_index = 0;
    char requested_path[DAP_HTTP_PATH_MAX];

    if (json_parse_uint_field(body, "index", &requested_index)) {
        if (requested_index >= dap_library_get_count()) {
            return send_json_error(req, "404 Not Found", "Track index is outside the library");
        }
        track_index = (size_t)requested_index;
    } else if (json_parse_string_field(body, "path", requested_path, sizeof(requested_path))) {
        if (!find_library_track_index(requested_path, &track_index)) {
            return send_json_error(req, "404 Not Found", "Path is not present in the indexed library");
        }
    } else {
        return send_json_error(req, "400 Bad Request", "Expected integer index or string path");
    }

    const char *track_path = dap_library_get_track(track_index);
    if (track_path == NULL) {
        return send_json_error(req, "404 Not Found", "Selected library entry is unavailable");
    }

    ESP_LOGI(TAG, "HTTP request: play track %u: %s", (unsigned int)track_index, track_path);

    /* All transport operations are queued for the single playback-control task. */
    esp_err_t queue_ret = dap_playback_request_play(track_index);
    if (queue_ret != ESP_OK) {
        ESP_LOGW(TAG, "Could not queue selected track %u: %s",
                 (unsigned int)track_index, esp_err_to_name(queue_ret));
        return send_json_error(req,
                               queue_ret == ESP_ERR_TIMEOUT ? "503 Service Unavailable" : "500 Internal Server Error",
                               "Playback controller could not accept the request");
    }

    httpd_resp_set_type(req, "application/json");
    char prefix[80];
    int prefix_length = snprintf(prefix, sizeof(prefix),
                                 "{\"status\":\"queued\",\"index\":%u,\"path\":",
                                 (unsigned int)track_index);
    if (prefix_length < 0 || (size_t)prefix_length >= sizeof(prefix)) {
        return ESP_FAIL;
    }
    ret = httpd_resp_send_chunk(req, prefix, (size_t)prefix_length);
    if (ret == ESP_OK) {
        ret = send_json_string_chunk(req, track_path);
    }
    if (ret == ESP_OK) {
        ret = httpd_resp_sendstr_chunk(req, "}");
    }
    if (ret == ESP_OK) {
        ret = httpd_resp_sendstr_chunk(req, NULL);
    }
    return ret;
}

static esp_err_t playback_control_post_handler(httpd_req_t *req)
{
    set_cors_headers(req);

    char body[128];
    esp_err_t ret = receive_request_body(req, body, sizeof(body));
    if (ret != ESP_OK) {
        return send_json_error(req, "400 Bad Request",
                               "Expected {\"action\":\"toggle|next|rewind|shuffle|repeat\"}");
    }

    char action[24];
    if (!json_parse_string_field(body, "action", action, sizeof(action))) {
        return send_json_error(req, "400 Bad Request", "action must be a string");
    }

    if (strcmp(action, "toggle") == 0) {
        ret = dap_playback_request_toggle();
    } else if (strcmp(action, "next") == 0 || strcmp(action, "skip") == 0) {
        ret = dap_playback_request_next();
    } else if (strcmp(action, "rewind") == 0 || strcmp(action, "restart") == 0) {
        ret = dap_playback_request_rewind();
    } else if (strcmp(action, "shuffle") == 0) {
        bool enabled;
        if (!json_parse_bool_field(body, "enabled", &enabled)) {
            return send_json_error(req, "400 Bad Request", "shuffle requires boolean enabled");
        }
        ret = dap_playback_request_shuffle(enabled);
    } else if (strcmp(action, "repeat") == 0) {
        bool enabled;
        if (!json_parse_bool_field(body, "enabled", &enabled)) {
            return send_json_error(req, "400 Bad Request", "repeat requires boolean enabled");
        }
        ret = dap_playback_set_repeat_track(enabled);
    } else {
        return send_json_error(req, "400 Bad Request", "Unknown playback action");
    }

    if (ret != ESP_OK) {
        return send_json_error(req,
                               ret == ESP_ERR_TIMEOUT ? "503 Service Unavailable" : "500 Internal Server Error",
                               "Playback controller could not apply the requested action");
    }

    char response[96];
    int length;
    if (strcmp(action, "shuffle") == 0 || strcmp(action, "repeat") == 0) {
        bool enabled = false;
        (void)json_parse_bool_field(body, "enabled", &enabled);
        const char *result_status = strcmp(action, "repeat") == 0 ? "updated" : "queued";
        length = snprintf(response, sizeof(response),
                          "{\"status\":\"%s\",\"action\":\"%s\",\"enabled\":%s}",
                          result_status, action, enabled ? "true" : "false");
    } else {
        length = snprintf(response, sizeof(response),
                          "{\"status\":\"queued\",\"action\":\"%s\"}", action);
    }
    if (length < 0 || (size_t)length >= sizeof(response)) {
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, response, (size_t)length);
}

static esp_err_t volume_get_handler(httpd_req_t *req)
{
    set_cors_headers(req);
    if (get_output_codec() == NULL) {
        return send_json_error(req, "503 Service Unavailable", "Audio output codec is unavailable");
    }

    char response[80];
    int length = snprintf(response, sizeof(response),
                          "{\"volume\":%d,\"min\":%d,\"max\":%d}",
                          s_output_volume, DAP_VOLUME_MIN, DAP_VOLUME_MAX);
    if (length < 0 || (size_t)length >= sizeof(response)) {
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, response, (size_t)length);
}

static esp_err_t volume_post_handler(httpd_req_t *req)
{
    set_cors_headers(req);
    char body[64];
    esp_err_t ret = receive_request_body(req, body, sizeof(body));
    if (ret != ESP_OK) {
        return send_json_error(req, "400 Bad Request", "Expected JSON body: {\"volume\":0..100}");
    }

    int volume = -1;
    if (!json_parse_int_field(body, "volume", &volume) ||
        volume < DAP_VOLUME_MIN || volume > DAP_VOLUME_MAX) {
        return send_json_error(req, "400 Bad Request", "volume must be an integer from 0 to 100");
    }

    esp_codec_dev_handle_t codec = get_output_codec();
    if (codec == NULL) {
        return send_json_error(req, "503 Service Unavailable", "Audio output codec is unavailable");
    }

    ret = esp_codec_dev_set_out_vol(codec, volume);
    if (ret != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "esp_codec_dev_set_out_vol(%d) failed: %d", volume, ret);
        return send_json_error(req, "500 Internal Server Error", "Codec rejected the volume change");
    }

    s_output_volume = volume;
    ESP_LOGI(TAG, "Output volume set to %d%%", volume);

    char response[80];
    int length = snprintf(response, sizeof(response),
                          "{\"volume\":%d,\"min\":%d,\"max\":%d}",
                          s_output_volume, DAP_VOLUME_MIN, DAP_VOLUME_MAX);
    if (length < 0 || (size_t)length >= sizeof(response)) {
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, response, (size_t)length);
}


static esp_err_t rgb_get_handler(httpd_req_t *req)
{
    set_cors_headers(req);

    dap_rgb_color_t color;
    esp_err_t ret = dap_rgb_led_get(&color);
    if (ret != ESP_OK) {
        return send_json_error(req, "503 Service Unavailable", "RGB LED is not initialized");
    }

    char response[96];
    int length = snprintf(response, sizeof(response),
                          "{\"ok\":true,\"r\":%u,\"g\":%u,\"b\":%u}",
                          (unsigned int)color.r,
                          (unsigned int)color.g,
                          (unsigned int)color.b);
    if (length < 0 || (size_t)length >= sizeof(response)) {
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, response, (size_t)length);
}

static esp_err_t rgb_post_handler(httpd_req_t *req)
{
    set_cors_headers(req);

    char body[DAP_RGB_BODY_MAX];
    esp_err_t ret = receive_request_body(req, body, sizeof(body));
    if (ret != ESP_OK) {
        return send_json_error(
            req,
            ret == ESP_ERR_INVALID_SIZE ? "413 Payload Too Large" : "400 Bad Request",
            "Expected JSON body with integer r, g and b fields");
    }

    int red = -1;
    int green = -1;
    int blue = -1;
    if (!json_parse_int_field(body, "r", &red) ||
        !json_parse_int_field(body, "g", &green) ||
        !json_parse_int_field(body, "b", &blue) ||
        red < 0 || red > 255 ||
        green < 0 || green > 255 ||
        blue < 0 || blue > 255) {
        return send_json_error(
            req,
            "400 Bad Request",
            "RGB values must be integers from 0 to 255");
    }

    ret = dap_rgb_led_set((uint8_t)red, (uint8_t)green, (uint8_t)blue);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Could not apply RGB colour: %s", esp_err_to_name(ret));
        return send_json_error(
            req,
            "503 Service Unavailable",
            "RGB LED could not apply the requested colour");
    }

    const bool save = (strcmp(req->uri, DAP_RGB_SAVE_URI) == 0);
    if (save) {
        ret = dap_rgb_led_save();
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Could not save RGB colour to NVS: %s", esp_err_to_name(ret));
            return send_json_error(
                req,
                "500 Internal Server Error",
                "Colour was applied, but saving it to NVS failed");
        }
    }

    char response[112];
    int length = snprintf(response, sizeof(response),
                          "{\"ok\":true,\"saved\":%s,\"r\":%d,\"g\":%d,\"b\":%d}",
                          save ? "true" : "false", red, green, blue);
    if (length < 0 || (size_t)length >= sizeof(response)) {
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, response, (size_t)length);
}

static const char *peq_filter_type_name(dap_player_peq_filter_type_t type)
{
    switch (type) {
    case DAP_PEQ_FILTER_PEAK: return "peak";
    case DAP_PEQ_FILTER_LOW_SHELF: return "low_shelf";
    case DAP_PEQ_FILTER_HIGH_SHELF: return "high_shelf";
    case DAP_PEQ_FILTER_LOW_PASS: return "low_pass";
    case DAP_PEQ_FILTER_HIGH_PASS: return "high_pass";
    default: return "peak";
    }
}

static bool peq_filter_type_from_name(
    const char *name,
    dap_player_peq_filter_type_t *type_out)
{
    if (name == NULL || type_out == NULL) return false;
    if (strcmp(name, "peak") == 0) *type_out = DAP_PEQ_FILTER_PEAK;
    else if (strcmp(name, "low_shelf") == 0) *type_out = DAP_PEQ_FILTER_LOW_SHELF;
    else if (strcmp(name, "high_shelf") == 0) *type_out = DAP_PEQ_FILTER_HIGH_SHELF;
    else if (strcmp(name, "low_pass") == 0) *type_out = DAP_PEQ_FILTER_LOW_PASS;
    else if (strcmp(name, "high_pass") == 0) *type_out = DAP_PEQ_FILTER_HIGH_PASS;
    else return false;
    return true;
}

static bool peq_settings_valid(const dap_peq_nvs_settings_t *settings)
{
    if (settings == NULL || settings->version != DAP_EQ_NVS_VERSION) {
        return false;
    }

    for (uint8_t i = 0; i < DAP_PLAYER_PEQ_FILTER_COUNT; ++i) {
        if (settings->enabled[i] > 1U ||
            settings->filter_type[i] >= DAP_PEQ_FILTER_TYPE_COUNT ||
            settings->frequency_hz[i] < DAP_PLAYER_PEQ_MIN_FREQ_HZ ||
            settings->frequency_hz[i] > DAP_PLAYER_PEQ_MAX_FREQ_HZ ||
            settings->gain_x2[i] < DAP_PLAYER_PEQ_MIN_GAIN_X2 ||
            settings->gain_x2[i] > DAP_PLAYER_PEQ_MAX_GAIN_X2 ||
            settings->q_x10[i] < DAP_PLAYER_PEQ_MIN_Q_X10 ||
            settings->q_x10[i] > DAP_PLAYER_PEQ_MAX_Q_X10) {
            return false;
        }
    }
    return true;
}

static void peq_settings_to_player(
    const dap_peq_nvs_settings_t *settings,
    dap_player_peq_filter_t filters[DAP_PLAYER_PEQ_FILTER_COUNT])
{
    for (uint8_t i = 0; i < DAP_PLAYER_PEQ_FILTER_COUNT; ++i) {
        filters[i].enabled = settings->enabled[i] != 0U;
        filters[i].type = (dap_player_peq_filter_type_t)settings->filter_type[i];
        filters[i].frequency_hz = settings->frequency_hz[i];
        filters[i].gain_x2 = settings->gain_x2[i];
        filters[i].q_x10 = settings->q_x10[i];
    }
}

static void peq_player_to_settings(
    const dap_player_peq_filter_t filters[DAP_PLAYER_PEQ_FILTER_COUNT],
    dap_peq_nvs_settings_t *settings)
{
    memset(settings, 0, sizeof(*settings));
    settings->version = DAP_EQ_NVS_VERSION;
    for (uint8_t i = 0; i < DAP_PLAYER_PEQ_FILTER_COUNT; ++i) {
        settings->enabled[i] = filters[i].enabled ? 1U : 0U;
        settings->filter_type[i] = (uint8_t)filters[i].type;
        settings->frequency_hz[i] = filters[i].frequency_hz;
        settings->gain_x2[i] = filters[i].gain_x2;
        settings->q_x10[i] = filters[i].q_x10;
    }
}

static esp_err_t save_eq_settings_to_nvs(
    const dap_player_peq_filter_t filters[DAP_PLAYER_PEQ_FILTER_COUNT]);

static esp_err_t load_eq_settings_from_nvs(
    dap_player_peq_filter_t filters[DAP_PLAYER_PEQ_FILTER_COUNT],
    bool *migrated_v2)
{
    if (filters == NULL || migrated_v2 == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    *migrated_v2 = false;

    nvs_handle_t nvs;
    esp_err_t ret = nvs_open(DAP_EQ_NVS_NAMESPACE, NVS_READONLY, &nvs);
    if (ret != ESP_OK) {
        return ret;
    }

    size_t stored_length = 0;
    ret = nvs_get_blob(nvs, DAP_EQ_NVS_KEY, NULL, &stored_length);
    if (ret != ESP_OK) {
        nvs_close(nvs);
        return ret;
    }

    if (stored_length == sizeof(dap_peq_nvs_settings_t)) {
        dap_peq_nvs_settings_t settings = {0};
        size_t length = sizeof(settings);
        ret = nvs_get_blob(nvs, DAP_EQ_NVS_KEY, &settings, &length);
        nvs_close(nvs);
        if (ret != ESP_OK) {
            return ret;
        }
        if (length != sizeof(settings) || !peq_settings_valid(&settings)) {
            return ESP_ERR_INVALID_STATE;
        }
        peq_settings_to_player(&settings, filters);
        return ESP_OK;
    }

    if (stored_length == sizeof(dap_peq_nvs_settings_v2_t)) {
        dap_peq_nvs_settings_v2_t old_settings = {0};
        size_t length = sizeof(old_settings);
        ret = nvs_get_blob(nvs, DAP_EQ_NVS_KEY, &old_settings, &length);
        nvs_close(nvs);
        if (ret != ESP_OK) {
            return ret;
        }
        if (length != sizeof(old_settings) || old_settings.version != 2U) {
            return ESP_ERR_INVALID_STATE;
        }

        for (uint8_t i = 0; i < DAP_PLAYER_PEQ_FILTER_COUNT; ++i) {
            if (old_settings.enabled[i] > 1U ||
                old_settings.frequency_hz[i] < DAP_PLAYER_PEQ_MIN_FREQ_HZ ||
                old_settings.frequency_hz[i] > DAP_PLAYER_PEQ_MAX_FREQ_HZ ||
                old_settings.gain_x2[i] < DAP_PLAYER_PEQ_MIN_GAIN_X2 ||
                old_settings.gain_x2[i] > DAP_PLAYER_PEQ_MAX_GAIN_X2 ||
                old_settings.q_x10[i] < DAP_PLAYER_PEQ_MIN_Q_X10 ||
                old_settings.q_x10[i] > DAP_PLAYER_PEQ_MAX_Q_X10) {
                return ESP_ERR_INVALID_STATE;
            }

            filters[i].enabled = old_settings.enabled[i] != 0U;
            filters[i].type = DAP_PEQ_FILTER_PEAK;
            filters[i].frequency_hz = old_settings.frequency_hz[i];
            filters[i].gain_x2 = old_settings.gain_x2[i];
            filters[i].q_x10 = old_settings.q_x10[i];
        }

        *migrated_v2 = true;
        return ESP_OK;
    }

    nvs_close(nvs);
    return ESP_ERR_INVALID_SIZE;
}

static void restore_eq_master_state_from_nvs(void)
{
    nvs_handle_t nvs;
    esp_err_t ret = nvs_open(DAP_EQ_NVS_NAMESPACE, NVS_READONLY, &nvs);
    if (ret == ESP_ERR_NVS_NOT_FOUND) {
        return;
    }
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Could not open EQ state in NVS: %s", esp_err_to_name(ret));
        return;
    }

    uint8_t enabled = 1U;
    ret = nvs_get_u8(nvs, DAP_EQ_NVS_ENABLED_KEY, &enabled);
    nvs_close(nvs);

    if (ret == ESP_ERR_NVS_NOT_FOUND) {
        return; /* Existing devices default to EQ enabled. */
    }
    if (ret != ESP_OK || enabled > 1U) {
        ESP_LOGW(TAG, "Ignoring invalid saved EQ master state");
        return;
    }

    esp_gmf_err_t gmf_ret = dap_player_set_eq_enabled(enabled != 0U);
    if (gmf_ret != ESP_GMF_ERR_OK) {
        ESP_LOGW(TAG, "Could not restore EQ master state (GMF error 0x%x)",
                 (unsigned int)gmf_ret);
    } else {
        ESP_LOGI(TAG, "Restored EQ master state: %s", enabled ? "enabled" : "bypassed");
    }
}

static esp_err_t save_eq_master_state_to_nvs(bool enabled)
{
    nvs_handle_t nvs;
    esp_err_t ret = nvs_open(DAP_EQ_NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = nvs_set_u8(nvs, DAP_EQ_NVS_ENABLED_KEY, enabled ? 1U : 0U);
    if (ret == ESP_OK) {
        ret = nvs_commit(nvs);
    }
    nvs_close(nvs);
    return ret;
}

/* Called after NVS and the GMF EQ element have both been initialized. */
void dap_http_restore_eq_settings_from_nvs(void)
{
    if (s_eq_restore_attempted) {
        return;
    }

    restore_eq_master_state_from_nvs();

    dap_player_peq_filter_t filters[DAP_PLAYER_PEQ_FILTER_COUNT];
    bool migrated_v2 = false;
    esp_err_t ret = load_eq_settings_from_nvs(filters, &migrated_v2);
    if (ret == ESP_ERR_NVS_NOT_INITIALIZED) {
        ESP_LOGW(TAG, "NVS is not initialized; keeping the default PEQ curve");
        return;
    }
    if (ret == ESP_ERR_NVS_NOT_FOUND) {
        s_eq_restore_attempted = true;
        s_eq_settings_saved = false;
        ESP_LOGI(TAG, "No saved PEQ settings; using the flat default curve");
        return;
    }
    if (ret != ESP_OK) {
        if (ret == ESP_ERR_INVALID_STATE || ret == ESP_ERR_INVALID_SIZE) {
            s_eq_restore_attempted = true;
        }
        s_eq_settings_saved = false;
        ESP_LOGW(TAG, "Could not load saved PEQ settings: %s", esp_err_to_name(ret));
        return;
    }

    s_eq_restore_attempted = true;
    esp_gmf_err_t gmf_ret = dap_player_set_peq(filters);
    if (gmf_ret != ESP_GMF_ERR_OK) {
        s_eq_settings_saved = false;
        ESP_LOGW(TAG, "Could not restore PEQ from NVS (GMF error 0x%x)",
                 (unsigned int)gmf_ret);
        return;
    }

    s_eq_settings_saved = true;
    if (migrated_v2) {
        esp_err_t migration_ret = save_eq_settings_to_nvs(filters);
        if (migration_ret == ESP_OK) {
            ESP_LOGI(TAG, "Migrated saved PEQ v2 profile to filter-type-aware v3 format");
        } else {
            s_eq_settings_saved = false;
            ESP_LOGW(TAG, "PEQ v2 profile loaded, but migration save failed: %s",
                     esp_err_to_name(migration_ret));
        }
    } else {
        ESP_LOGI(TAG, "Restored 12-filter PEQ v3 profile from NVS");
    }
}

static esp_err_t save_eq_settings_to_nvs(
    const dap_player_peq_filter_t filters[DAP_PLAYER_PEQ_FILTER_COUNT])
{
    dap_peq_nvs_settings_t settings;
    peq_player_to_settings(filters, &settings);

    nvs_handle_t nvs;
    esp_err_t ret = nvs_open(DAP_EQ_NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = nvs_set_blob(nvs, DAP_EQ_NVS_KEY, &settings, sizeof(settings));
    if (ret == ESP_OK) {
        ret = nvs_commit(nvs);
    }

    nvs_close(nvs);
    return ret;
}

static esp_err_t send_peq_json(httpd_req_t *req)
{
    dap_player_peq_filter_t filters[DAP_PLAYER_PEQ_FILTER_COUNT];
    dap_player_get_peq(filters);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    esp_err_t ret = httpd_resp_sendstr_chunk(req, "{\"filters\":[");
    if (ret != ESP_OK) {
        return ret;
    }

    char chunk[176];
    for (uint8_t i = 0; i < DAP_PLAYER_PEQ_FILTER_COUNT; ++i) {
        const int written = snprintf(
            chunk,
            sizeof(chunk),
            "%s{\"enabled\":%s,\"type\":\"%s\",\"frequency\":%u,\"gain_x2\":%d,\"q_x10\":%u}",
            i == 0 ? "" : ",",
            filters[i].enabled ? "true" : "false",
            peq_filter_type_name(filters[i].type),
            (unsigned int)filters[i].frequency_hz,
            (int)filters[i].gain_x2,
            (unsigned int)filters[i].q_x10);
        if (written < 0 || (size_t)written >= sizeof(chunk)) {
            return ESP_FAIL;
        }

        ret = httpd_resp_send_chunk(req, chunk, (size_t)written);
        if (ret != ESP_OK) {
            return ret;
        }
    }

    char suffix[64];
    const int suffix_length = snprintf(
        suffix, sizeof(suffix), "],\"saved\":%s,\"eq_enabled\":%s}",
        s_eq_settings_saved ? "true" : "false",
        dap_player_get_eq_enabled() ? "true" : "false");
    if (suffix_length < 0 || (size_t)suffix_length >= sizeof(suffix)) {
        return ESP_FAIL;
    }

    ret = httpd_resp_send_chunk(req, suffix, (size_t)suffix_length);
    if (ret != ESP_OK) {
        return ret;
    }
    return httpd_resp_sendstr_chunk(req, NULL);
}

static esp_err_t load_saved_peq_and_respond(httpd_req_t *req)
{
    dap_player_peq_filter_t filters[DAP_PLAYER_PEQ_FILTER_COUNT];
    bool migrated_v2 = false;
    esp_err_t ret = load_eq_settings_from_nvs(filters, &migrated_v2);
    if (ret == ESP_ERR_NVS_NOT_FOUND) {
        return send_json_error(req, "404 Not Found",
                               "No saved PEQ preset exists on this device");
    }
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Could not load saved PEQ preset: %s", esp_err_to_name(ret));
        return send_json_error(req, "500 Internal Server Error",
                               "Could not read a valid saved PEQ preset from NVS");
    }

    esp_gmf_err_t gmf_ret = dap_player_set_peq(filters);
    if (gmf_ret != ESP_GMF_ERR_OK) {
        if (gmf_ret == ESP_GMF_ERR_INVALID_ARG) {
            return send_json_error(req, "400 Bad Request",
                                   "Saved PEQ preset exceeds available audio headroom");
        }
        ESP_LOGE(TAG, "Could not apply saved PEQ preset (GMF error 0x%x)",
                 (unsigned int)gmf_ret);
        return send_json_error(req, "500 Internal Server Error",
                               "Audio equalizer rejected the saved preset");
    }

    s_eq_restore_attempted = true;
    s_eq_settings_saved = true;
    if (migrated_v2) {
        ret = save_eq_settings_to_nvs(filters);
        if (ret != ESP_OK) {
            /* The v2 preset is still valid and remains stored; migration is best-effort. */
            ESP_LOGW(TAG, "Loaded legacy PEQ v2 preset, but migration save failed: %s",
                     esp_err_to_name(ret));
        } else {
            ESP_LOGI(TAG, "Loaded and migrated saved PEQ v2 preset to v3");
        }
    } else {
        ESP_LOGI(TAG, "Loaded saved PEQ preset from NVS");
    }

    return send_peq_json(req);
}

static esp_err_t eq_get_handler(httpd_req_t *req)
{
    set_cors_headers(req);
    return send_peq_json(req);
}

static esp_err_t eq_post_handler(httpd_req_t *req)
{
    set_cors_headers(req);

    char body[DAP_PEQ_BODY_MAX];
    esp_err_t ret = receive_request_body(req, body, sizeof(body));
    if (ret != ESP_OK) {
        return send_json_error(req, "400 Bad Request",
                               "Expected 12 PEQ filters with type, frequency, gain, Q, and optional save flag");
    }

    char action[24];
    if (json_parse_string_field(body, "action", action, sizeof(action))) {
        if (strcmp(action, "load_saved") == 0) {
            return load_saved_peq_and_respond(req);
        }
        if (strcmp(action, "set_enabled") == 0) {
            bool enabled = false;
            if (!json_parse_bool_field(body, "enabled", &enabled)) {
                return send_json_error(req, "400 Bad Request",
                                       "set_enabled requires a boolean enabled field");
            }

            const bool previous_enabled = dap_player_get_eq_enabled();
            esp_gmf_err_t gmf_ret = dap_player_set_eq_enabled(enabled);
            if (gmf_ret != ESP_GMF_ERR_OK) {
                if (gmf_ret == ESP_GMF_ERR_INVALID_ARG) {
                    return send_json_error(
                        req, "400 Bad Request",
                        "Combined EQ boost exceeds available headroom; reduce overlapping boosts");
                }
                ESP_LOGE(TAG, "Could not change EQ master state (GMF error 0x%x)",
                         (unsigned int)gmf_ret);
                return send_json_error(req, "500 Internal Server Error",
                                       "Audio equalizer could not change its master state");
            }

            ret = save_eq_master_state_to_nvs(enabled);
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "EQ state changed, but NVS save failed: %s", esp_err_to_name(ret));
                esp_gmf_err_t rollback_ret = dap_player_set_eq_enabled(previous_enabled);
                if (rollback_ret != ESP_GMF_ERR_OK) {
                    ESP_LOGE(TAG, "Could not roll back EQ state after NVS failure (GMF error 0x%x)",
                             (unsigned int)rollback_ret);
                }
                return send_json_error(req, "500 Internal Server Error",
                                       "EQ state was not saved; previous state restored");
            }

            ESP_LOGI(TAG, "Saved EQ master state: %s", enabled ? "enabled" : "bypassed");
            return send_peq_json(req);
        }
        return send_json_error(req, "400 Bad Request", "Unsupported PEQ action");
    }

    dap_player_peq_filter_t filters[DAP_PLAYER_PEQ_FILTER_COUNT];
    for (uint8_t i = 0; i < DAP_PLAYER_PEQ_FILTER_COUNT; ++i) {
        char enabled_field[16];
        char type_field[16];
        char frequency_field[16];
        char gain_field[20];
        char q_field[16];
        char type_name[20];
        bool enabled = false;
        int frequency = 0;
        int gain_x2 = 0;
        int q_x10 = 0;
        dap_player_peq_filter_type_t filter_type;

        (void)snprintf(enabled_field, sizeof(enabled_field), "enabled%u", (unsigned int)i);
        (void)snprintf(type_field, sizeof(type_field), "type%u", (unsigned int)i);
        (void)snprintf(frequency_field, sizeof(frequency_field), "freq%u", (unsigned int)i);
        (void)snprintf(gain_field, sizeof(gain_field), "gain_x2_%u", (unsigned int)i);
        (void)snprintf(q_field, sizeof(q_field), "q_x10_%u", (unsigned int)i);

        if (!json_parse_bool_field(body, enabled_field, &enabled) ||
            !json_parse_string_field(body, type_field, type_name, sizeof(type_name)) ||
            !peq_filter_type_from_name(type_name, &filter_type) ||
            !json_parse_int_field(body, frequency_field, &frequency) ||
            !json_parse_int_field(body, gain_field, &gain_x2) ||
            !json_parse_int_field(body, q_field, &q_x10) ||
            frequency < (int)DAP_PLAYER_PEQ_MIN_FREQ_HZ ||
            frequency > (int)DAP_PLAYER_PEQ_MAX_FREQ_HZ ||
            gain_x2 < DAP_PLAYER_PEQ_MIN_GAIN_X2 ||
            gain_x2 > DAP_PLAYER_PEQ_MAX_GAIN_X2 ||
            q_x10 < (int)DAP_PLAYER_PEQ_MIN_Q_X10 ||
            q_x10 > (int)DAP_PLAYER_PEQ_MAX_Q_X10) {
            return send_json_error(
                req, "400 Bad Request",
                "PEQ requires a supported filter type, 20-20000 Hz, -15 to +15 dB, and Q 0.1 to 10.0");
        }

        filters[i].enabled = enabled;
        filters[i].type = filter_type;
        filters[i].frequency_hz = (uint16_t)frequency;
        const bool gain_supported = filter_type == DAP_PEQ_FILTER_PEAK ||
                                    filter_type == DAP_PEQ_FILTER_LOW_SHELF ||
                                    filter_type == DAP_PEQ_FILTER_HIGH_SHELF;
        filters[i].gain_x2 = gain_supported ? (int8_t)gain_x2 : 0;
        filters[i].q_x10 = (uint8_t)q_x10;
    }

    bool save_requested = false;
    if (strstr(body, "\"save\"") != NULL) {
        unsigned long save_flag = 0;
        if (!json_parse_uint_field(body, "save", &save_flag) || save_flag > 1U) {
            return send_json_error(req, "400 Bad Request", "save must be 0 or 1");
        }
        save_requested = (save_flag == 1U);
    }

    esp_gmf_err_t eq_ret = dap_player_set_peq(filters);
    if (eq_ret != ESP_GMF_ERR_OK) {
        if (eq_ret == ESP_GMF_ERR_INVALID_ARG) {
            return send_json_error(
                req, "400 Bad Request",
                "Combined EQ boost exceeds available headroom; reduce overlapping boosts");
        }
        ESP_LOGE(TAG, "Could not update PEQ (GMF error 0x%x)", (unsigned int)eq_ret);
        return send_json_error(req, "500 Internal Server Error",
                               "Audio equalizer rejected the settings");
    }

    s_eq_settings_saved = false;
    if (save_requested) {
        ret = save_eq_settings_to_nvs(filters);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "PEQ applied but NVS save failed: %s", esp_err_to_name(ret));
            return send_json_error(req, "500 Internal Server Error",
                                   "PEQ was applied, but saving it to NVS failed");
        }
        s_eq_settings_saved = true;
        ESP_LOGI(TAG, "Saved 12-filter PEQ settings to NVS");
    }

    return send_peq_json(req);
}

static esp_err_t register_handler(const httpd_uri_t *uri)
{
    esp_err_t ret = httpd_register_uri_handler(s_http_server, uri);
    if (ret != ESP_OK) {
        const char *method_name = "UNKNOWN";
        if (uri->method == HTTP_GET) method_name = "GET";
        else if (uri->method == HTTP_POST) method_name = "POST";
        else if (uri->method == HTTP_OPTIONS) method_name = "OPTIONS";
        ESP_LOGE(TAG, "Failed to register %s %s: %s",
                 method_name, uri->uri, esp_err_to_name(ret));
    }
    return ret;
}

esp_err_t dap_http_start(void)
{
    if (s_http_server != NULL) {
        return ESP_OK;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.stack_size = 4096;
    config.max_uri_handlers = 24;
    config.recv_wait_timeout = 10;
    config.send_wait_timeout = 10;
    config.lru_purge_enable = true;

    ESP_LOGI(TAG,
             "Starting HTTPD: internal heap=%u bytes, largest internal block=%u bytes",
             (unsigned int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));

    esp_err_t ret = httpd_start(&s_http_server, &config);
    if (ret != ESP_OK) {
        s_http_server = NULL;
        ESP_LOGE(TAG,
                 "httpd_start failed: %s (0x%x); internal heap=%u bytes, largest block=%u bytes",
                 esp_err_to_name(ret), (unsigned int)ret,
                 (unsigned int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                 (unsigned int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        return ret;
    }

    const httpd_uri_t routes[] = {
        { .uri = "/api/library", .method = HTTP_GET, .handler = library_get_handler, .user_ctx = NULL },
        { .uri = "/api/play", .method = HTTP_POST, .handler = play_post_handler, .user_ctx = NULL },
        { .uri = "/api/status", .method = HTTP_GET, .handler = playback_status_get_handler, .user_ctx = NULL },
        { .uri = "/api/control", .method = HTTP_POST, .handler = playback_control_post_handler, .user_ctx = NULL },
        { .uri = "/api/volume", .method = HTTP_GET, .handler = volume_get_handler, .user_ctx = NULL },
        { .uri = "/api/volume", .method = HTTP_POST, .handler = volume_post_handler, .user_ctx = NULL },
        { .uri = "/api/library", .method = HTTP_OPTIONS, .handler = options_handler, .user_ctx = NULL },
        { .uri = "/api/play", .method = HTTP_OPTIONS, .handler = options_handler, .user_ctx = NULL },
        { .uri = "/api/status", .method = HTTP_OPTIONS, .handler = options_handler, .user_ctx = NULL },
        { .uri = "/api/control", .method = HTTP_OPTIONS, .handler = options_handler, .user_ctx = NULL },
        { .uri = "/api/volume", .method = HTTP_OPTIONS, .handler = options_handler, .user_ctx = NULL },
        { .uri = DAP_RGB_URI, .method = HTTP_GET, .handler = rgb_get_handler, .user_ctx = NULL },
        { .uri = DAP_RGB_URI, .method = HTTP_POST, .handler = rgb_post_handler, .user_ctx = NULL },
        { .uri = DAP_RGB_SAVE_URI, .method = HTTP_POST, .handler = rgb_post_handler, .user_ctx = NULL },
        { .uri = DAP_RGB_URI, .method = HTTP_OPTIONS, .handler = options_handler, .user_ctx = NULL },
        { .uri = DAP_RGB_SAVE_URI, .method = HTTP_OPTIONS, .handler = options_handler, .user_ctx = NULL },
        { .uri = "/api/eq", .method = HTTP_GET, .handler = eq_get_handler, .user_ctx = NULL },
        { .uri = "/api/eq", .method = HTTP_POST, .handler = eq_post_handler, .user_ctx = NULL },
        { .uri = "/api/eq", .method = HTTP_OPTIONS, .handler = options_handler, .user_ctx = NULL },
        { .uri = "/api/watchdog/test", .method = HTTP_POST, .handler = watchdog_test_post_handler, .user_ctx = NULL },
        { .uri = "/api/watchdog/test", .method = HTTP_OPTIONS, .handler = options_handler, .user_ctx = NULL },
    };

    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); ++i) {
        ret = register_handler(&routes[i]);
        if (ret != ESP_OK) {
            httpd_stop(s_http_server);
            s_http_server = NULL;
            return ret;
        }
    }

    ESP_LOGI(TAG, "DAP API listening on port %u (web UI is served separately)",
             (unsigned int)config.server_port);
    return ESP_OK;
}
