#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_heap_caps.h"

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "dap_library.h"
#include "dap_player.h"
#include "dap_playback.h"

#define TAG "dap_playback"

#define PLAYBACK_QUEUE_LENGTH       8
#define PLAYBACK_TASK_STACK         4096
#define PLAYBACK_TASK_PRIORITY      5
#define PLAYBACK_POLL_INTERVAL_MS   80

typedef enum {
    PLAYBACK_CMD_START,
    PLAYBACK_CMD_PLAY_INDEX,
    PLAYBACK_CMD_TOGGLE,
    PLAYBACK_CMD_NEXT,
    PLAYBACK_CMD_REWIND,
    PLAYBACK_CMD_SET_SHUFFLE,
} playback_command_type_t;

typedef struct {
    playback_command_type_t type;
    size_t track_index;
    bool enabled;
} playback_command_t;

static QueueHandle_t s_command_queue;
static bool s_task_created;
static bool s_stack_watermark_logged;
static size_t *s_track_order;
static size_t s_track_count;
static size_t s_order_position;
static bool s_has_order_position;

/* These fields are owned exclusively by the playback task, except the repeat
 * flag, which is shared with HTTP handlers and always guarded by s_status_mux. */
static dap_playback_state_t s_state = DAP_PLAYBACK_STATE_IDLE;
static size_t s_current_index;
static bool s_has_current;
static bool s_shuffle_enabled = true;
static bool s_repeat_track;

/* Separate published snapshot: HTTP handlers only read these under the spinlock. */
static dap_playback_state_t s_status_state = DAP_PLAYBACK_STATE_IDLE;
static size_t s_status_current_index;
static bool s_status_has_current;
static bool s_status_shuffle_enabled = true;
static portMUX_TYPE s_status_mux = portMUX_INITIALIZER_UNLOCKED;

static void publish_state(
    dap_playback_state_t state,
    bool has_current,
    size_t current_index,
    bool shuffle_enabled)
{
    /* Called only by the playback-control task; keep its private state in sync. */
    s_state = state;

    portENTER_CRITICAL(&s_status_mux);
    s_status_state = state;
    s_status_has_current = has_current;
    s_status_current_index = current_index;
    s_status_shuffle_enabled = shuffle_enabled;
    portEXIT_CRITICAL(&s_status_mux);
}

static uint32_t random_bounded(uint32_t upper_exclusive)
{
    if (upper_exclusive <= 1U) {
        return 0U;
    }
    return esp_random() % upper_exclusive;
}

static void shuffle_range(size_t first, size_t count)
{
    if (s_track_order == NULL || count <= 1 || first >= count) {
        return;
    }

    for (size_t i = count - 1; i > first; --i) {
        const size_t span = i - first + 1;
        const size_t j = first + (size_t)random_bounded((uint32_t)span);
        const size_t temporary = s_track_order[i];
        s_track_order[i] = s_track_order[j];
        s_track_order[j] = temporary;
    }
}

/* Rebuild the order while keeping the active track at the front if requested. */
static void rebuild_order(bool keep_current_first)
{
    for (size_t i = 0; i < s_track_count; ++i) {
        s_track_order[i] = i;
    }

    if (!s_shuffle_enabled) {
        s_has_order_position = false;
        if (s_has_current) {
            s_order_position = s_current_index;
            s_has_order_position = true;
        }
        return;
    }

    shuffle_range(0, s_track_count);

    if (keep_current_first && s_has_current && s_track_count > 1) {
        size_t current_position = 0;
        while (current_position < s_track_count &&
               s_track_order[current_position] != s_current_index) {
            ++current_position;
        }
        if (current_position < s_track_count && current_position != 0) {
            const size_t temporary = s_track_order[0];
            s_track_order[0] = s_track_order[current_position];
            s_track_order[current_position] = temporary;
        }
        s_order_position = 0;
        s_has_order_position = true;
    } else {
        s_has_order_position = false;
    }
}

static void set_order_position_for_index(size_t track_index)
{
    for (size_t i = 0; i < s_track_count; ++i) {
        if (s_track_order[i] == track_index) {
            s_order_position = i;
            s_has_order_position = true;
            return;
        }
    }

    /* The order is a permutation of the library; this is a defensive fallback. */
    s_order_position = 0;
    s_has_order_position = true;
}

static size_t advance_order(void)
{
    if (s_track_count == 0) {
        return SIZE_MAX;
    }

    if (!s_has_order_position) {
        s_order_position = 0;
        s_has_order_position = true;
        return s_track_order[s_order_position];
    }

    if (s_order_position + 1 < s_track_count) {
        ++s_order_position;
        return s_track_order[s_order_position];
    }

    /* End of a cycle: wrap in library order or reshuffle for a fresh cycle. */
    if (s_shuffle_enabled) {
        rebuild_order(false);
        if (s_has_current && s_track_count > 1 && s_track_order[0] == s_current_index) {
            const size_t temporary = s_track_order[0];
            s_track_order[0] = s_track_order[1];
            s_track_order[1] = temporary;
        }
        s_order_position = 0;
        s_has_order_position = true;
    } else {
        s_order_position = 0;
        s_has_order_position = true;
    }

    return s_track_order[s_order_position];
}

static bool start_track(size_t track_index)
{
    const char *path = dap_library_get_track(track_index);
    if (path == NULL) {
        ESP_LOGE(TAG, "Library returned NULL for track index %u", (unsigned int)track_index);
        publish_state(DAP_PLAYBACK_STATE_IDLE, s_has_current, s_current_index, s_shuffle_enabled);
        return false;
    }

    ESP_LOGI(TAG, "Starting track %u/%u: %s",
             (unsigned int)(track_index + 1),
             (unsigned int)s_track_count,
             path);

    /* Keep the playlist cursor aligned even when this file cannot be decoded. */
    s_current_index = track_index;
    s_has_current = true;
    set_order_position_for_index(track_index);

    const esp_gmf_err_t ret = dap_player_play(path);
    if (ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "Could not start track %u (GMF error 0x%x)",
                 (unsigned int)track_index, (unsigned int)ret);
        publish_state(DAP_PLAYBACK_STATE_IDLE, true, track_index, s_shuffle_enabled);
        return false;
    }

    publish_state(DAP_PLAYBACK_STATE_PLAYING, true, track_index, s_shuffle_enabled);
    if (!s_stack_watermark_logged) {
        ESP_LOGI(TAG, "Playback task stack high-water mark after starting a track: %u words",
                 (unsigned int)uxTaskGetStackHighWaterMark(NULL));
        s_stack_watermark_logged = true;
    }
    return true;
}

/* Try each library item at most once; a corrupt file cannot trap the player. */
static void start_next_track(void)
{
    if (s_track_count == 0) {
        publish_state(DAP_PLAYBACK_STATE_IDLE, false, 0, s_shuffle_enabled);
        return;
    }

    for (size_t attempt = 0; attempt < s_track_count; ++attempt) {
        const size_t next_index = advance_order();
        if (next_index == SIZE_MAX) {
            break;
        }
        if (start_track(next_index)) {
            return;
        }
    }

    ESP_LOGE(TAG, "Unable to start any track in the library");
    publish_state(DAP_PLAYBACK_STATE_IDLE, s_has_current, s_current_index, s_shuffle_enabled);
}

static void handle_toggle(void)
{
    if (s_state == DAP_PLAYBACK_STATE_PLAYING) {
        const esp_gmf_err_t ret = dap_player_pause();
        if (ret == ESP_GMF_ERR_OK) {
            publish_state(DAP_PLAYBACK_STATE_PAUSED, s_has_current, s_current_index, s_shuffle_enabled);
            ESP_LOGI(TAG, "Playback paused");
        } else {
            ESP_LOGW(TAG, "Pause request failed: 0x%x", (unsigned int)ret);
        }
        return;
    }

    if (s_state == DAP_PLAYBACK_STATE_PAUSED) {
        const esp_gmf_err_t ret = dap_player_resume();
        if (ret == ESP_GMF_ERR_OK) {
            publish_state(DAP_PLAYBACK_STATE_PLAYING, s_has_current, s_current_index, s_shuffle_enabled);
            ESP_LOGI(TAG, "Playback resumed");
        } else {
            ESP_LOGW(TAG, "Resume request failed: 0x%x", (unsigned int)ret);
        }
        return;
    }

    if (s_has_current) {
        if (!start_track(s_current_index)) {
            start_next_track();
        }
    } else {
        start_next_track();
    }
}

static void handle_command(const playback_command_t *command)
{
    if (command == NULL) {
        return;
    }

    switch (command->type) {
    case PLAYBACK_CMD_START:
        if (s_track_count > 0 && !s_has_current) {
            start_next_track();
        }
        break;

    case PLAYBACK_CMD_PLAY_INDEX:
        if (command->track_index < s_track_count &&
            !start_track(command->track_index)) {
            start_next_track();
        }
        break;

    case PLAYBACK_CMD_TOGGLE:
        handle_toggle();
        break;

    case PLAYBACK_CMD_NEXT:
        start_next_track();
        break;

    case PLAYBACK_CMD_REWIND:
        if (s_has_current) {
            if (!start_track(s_current_index)) {
                start_next_track();
            }
        } else {
            start_next_track();
        }
        break;

    case PLAYBACK_CMD_SET_SHUFFLE:
        s_shuffle_enabled = command->enabled;
        rebuild_order(true);
        publish_state(s_state, s_has_current, s_current_index, s_shuffle_enabled);
        ESP_LOGI(TAG, "Shuffle %s", s_shuffle_enabled ? "enabled" : "disabled");
        break;

    default:
        break;
    }
}

static void playback_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Playback-control task started");

    for (;;) {
        playback_command_t command;
        if (xQueueReceive(s_command_queue, &command,
                          pdMS_TO_TICKS(PLAYBACK_POLL_INTERVAL_MS)) == pdTRUE) {
            handle_command(&command);
        }

        /* Poll the event group without blocking so transport commands stay responsive. */
        const dap_player_event_t event = dap_player_wait_for_event_timeout(0);
        if (event == DAP_PLAYER_EVENT_FINISHED && s_state == DAP_PLAYBACK_STATE_PLAYING) {
            bool repeat_track;
            portENTER_CRITICAL(&s_status_mux);
            repeat_track = s_repeat_track;
            portEXIT_CRITICAL(&s_status_mux);
            if (repeat_track && s_has_current) {
                ESP_LOGI(TAG, "Track finished; repeating current track");
                if (!start_track(s_current_index)) {
                    ESP_LOGW(TAG, "Could not repeat current track; advancing playlist");
                    start_next_track();
                }
            } else {
                ESP_LOGI(TAG, "Track finished; advancing playlist");
                start_next_track();
            }
        } else if (event == DAP_PLAYER_EVENT_ERROR && s_state == DAP_PLAYBACK_STATE_PLAYING) {
            ESP_LOGW(TAG, "Playback error; attempting the next track");
            start_next_track();
        } else if (event == DAP_PLAYER_EVENT_STOPPED && s_state != DAP_PLAYBACK_STATE_IDLE) {
            publish_state(DAP_PLAYBACK_STATE_IDLE, s_has_current, s_current_index, s_shuffle_enabled);
        }
    }
}

static esp_err_t enqueue_command(playback_command_type_t type, size_t track_index, bool enabled)
{
    if (s_command_queue == NULL || !s_task_created) {
        return ESP_ERR_INVALID_STATE;
    }

    const playback_command_t command = {
        .type = type,
        .track_index = track_index,
        .enabled = enabled,
    };

    if (xQueueSend(s_command_queue, &command, 0) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

esp_err_t dap_playback_init(void)
{
    if (s_command_queue != NULL) {
        return ESP_OK;
    }

    s_track_count = dap_library_get_count();
    s_shuffle_enabled = true;
    s_repeat_track = false;
    s_has_current = false;
    s_has_order_position = false;
    s_state = DAP_PLAYBACK_STATE_IDLE;
    s_status_state = DAP_PLAYBACK_STATE_IDLE;
    s_status_has_current = false;
    s_status_current_index = 0;
    s_status_shuffle_enabled = true;

    /* Create only the small command queue here. The controller task and
     * shuffle array are allocated after Wi-Fi/NVS initialization in start(). */
    s_command_queue = xQueueCreate(PLAYBACK_QUEUE_LENGTH, sizeof(playback_command_t));
    if (s_command_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }

    if (s_track_count == 0) {
        ESP_LOGW(TAG, "No tracks available; playback controller will remain idle");
    }

    return ESP_OK;
}

esp_err_t dap_playback_start(void)
{
    if (s_command_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_track_count == 0) {
        ESP_LOGW(TAG, "Cannot start playback because the library is empty");
        return ESP_OK;
    }

    if (!s_task_created) {
        ESP_LOGI(TAG,
                 "Allocating playback controller: internal heap=%u bytes, largest block=%u bytes",
                 (unsigned int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                 (unsigned int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));

        s_track_order = calloc(s_track_count, sizeof(*s_track_order));
        if (s_track_order == NULL) {
            ESP_LOGE(TAG, "Could not allocate shuffle order for %u tracks",
                     (unsigned int)s_track_count);
            return ESP_ERR_NO_MEM;
        }
        rebuild_order(false);

        if (xTaskCreate(playback_task, "dap_playback", PLAYBACK_TASK_STACK,
                        NULL, PLAYBACK_TASK_PRIORITY, NULL) != pdPASS) {
            ESP_LOGE(TAG,
                     "Playback task creation failed; internal heap=%u bytes, largest block=%u bytes",
                     (unsigned int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                     (unsigned int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
            free(s_track_order);
            s_track_order = NULL;
            return ESP_ERR_NO_MEM;
        }
        s_task_created = true;

        ESP_LOGI(TAG,
                 "Playback controller ready: internal heap=%u bytes, largest block=%u bytes",
                 (unsigned int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                 (unsigned int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    }

    return enqueue_command(PLAYBACK_CMD_START, 0, false);
}

esp_err_t dap_playback_request_play(size_t track_index)
{
    if (track_index >= dap_library_get_count()) {
        return ESP_ERR_INVALID_ARG;
    }
    return enqueue_command(PLAYBACK_CMD_PLAY_INDEX, track_index, false);
}

esp_err_t dap_playback_request_toggle(void)
{
    return enqueue_command(PLAYBACK_CMD_TOGGLE, 0, false);
}

esp_err_t dap_playback_request_next(void)
{
    return enqueue_command(PLAYBACK_CMD_NEXT, 0, false);
}

esp_err_t dap_playback_request_rewind(void)
{
    return enqueue_command(PLAYBACK_CMD_REWIND, 0, false);
}

esp_err_t dap_playback_request_shuffle(bool enabled)
{
    return enqueue_command(PLAYBACK_CMD_SET_SHUFFLE, 0, enabled);
}

esp_err_t dap_playback_set_repeat_track(bool enabled)
{
    if (s_command_queue == NULL || !s_task_created) {
        return ESP_ERR_INVALID_STATE;
    }

    portENTER_CRITICAL(&s_status_mux);
    s_repeat_track = enabled;
    portEXIT_CRITICAL(&s_status_mux);

    ESP_LOGI(TAG, "Repeat current track %s", enabled ? "enabled" : "disabled");
    return ESP_OK;
}

void dap_playback_get_status(dap_playback_status_t *status)
{
    if (status == NULL) {
        return;
    }

    portENTER_CRITICAL(&s_status_mux);
    status->state = s_status_state;
    status->library_count = s_track_count;
    status->current_index = s_status_current_index;
    status->has_current = s_status_has_current;
    status->shuffle_enabled = s_status_shuffle_enabled;
    status->repeat_track = s_repeat_track;
    portEXIT_CRITICAL(&s_status_mux);
}
