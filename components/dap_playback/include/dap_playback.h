#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "esp_err.h"

typedef enum {
    DAP_PLAYBACK_STATE_IDLE = 0,
    DAP_PLAYBACK_STATE_PLAYING,
    DAP_PLAYBACK_STATE_PAUSED,
} dap_playback_state_t;

typedef struct {
    dap_playback_state_t state;
    size_t library_count;
    size_t current_index;
    bool has_current;
    bool shuffle_enabled;
    bool repeat_track;
} dap_playback_status_t;

/** Prepare the playback command queue. No worker task is allocated yet. */
esp_err_t dap_playback_init(void);

/** Allocate the worker, then begin automatic playback (shuffle is enabled by default). */
esp_err_t dap_playback_start(void);

/** Queue a request to play a library entry by index. */
esp_err_t dap_playback_request_play(size_t track_index);

/** Queue a play/pause toggle. Idle playback starts/restarts the current track. */
esp_err_t dap_playback_request_toggle(void);

/** Queue a request to advance to the next track. */
esp_err_t dap_playback_request_next(void);

/** Queue a request to restart the current track from its beginning. */
esp_err_t dap_playback_request_rewind(void);

/** Queue a shuffle enable/disable request. */
esp_err_t dap_playback_request_shuffle(bool enabled);

/** Set the repeat-current-track flag directly; this does not use the command queue. */
esp_err_t dap_playback_set_repeat_track(bool enabled);

/** Copy a consistent playback-state snapshot for HTTP status responses. */
void dap_playback_get_status(dap_playback_status_t *status);
