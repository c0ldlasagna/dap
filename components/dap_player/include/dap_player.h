#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_gmf_err.h"

typedef enum {
    DAP_PLAYER_EVENT_FINISHED,
    DAP_PLAYER_EVENT_ERROR,
    DAP_PLAYER_EVENT_STOPPED,
    DAP_PLAYER_EVENT_NONE
} dap_player_event_t;

esp_gmf_err_t dap_player_init(void);
esp_gmf_err_t dap_player_play(const char *path);
esp_gmf_err_t dap_player_stop(void);
esp_gmf_err_t dap_player_pause(void);
esp_gmf_err_t dap_player_resume(void);

#define DAP_PLAYER_PEQ_FILTER_COUNT       (12U)
#define DAP_PLAYER_PEQ_MIN_FREQ_HZ        (20U)
#define DAP_PLAYER_PEQ_MAX_FREQ_HZ        (20000U)
#define DAP_PLAYER_PEQ_MIN_GAIN_X2        (-30) /* -15.0 dB */
#define DAP_PLAYER_PEQ_MAX_GAIN_X2        (30)  /* +15.0 dB */
#define DAP_PLAYER_PEQ_MIN_Q_X10          (1U)  /* 0.1 */
#define DAP_PLAYER_PEQ_MAX_Q_X10          (100U) /* 10.0 */

typedef enum {
    DAP_PEQ_FILTER_PEAK = 0,
    DAP_PEQ_FILTER_LOW_SHELF,
    DAP_PEQ_FILTER_HIGH_SHELF,
    DAP_PEQ_FILTER_LOW_PASS,
    DAP_PEQ_FILTER_HIGH_PASS,
    DAP_PEQ_FILTER_TYPE_COUNT
} dap_player_peq_filter_type_t;

typedef struct {
    bool enabled;
    dap_player_peq_filter_type_t type;
    uint16_t frequency_hz;
    int8_t gain_x2; /* gain in 0.5 dB units */
    uint8_t q_x10;  /* Q in 0.1 units */
} dap_player_peq_filter_t;

/** Apply all 12 configured filters while respecting the master EQ state. */
esp_gmf_err_t dap_player_set_peq(
    const dap_player_peq_filter_t filters[DAP_PLAYER_PEQ_FILTER_COUNT]);

/** Copy the currently applied 12-filter EQ bank to the caller's array. */
void dap_player_get_peq(
    dap_player_peq_filter_t filters[DAP_PLAYER_PEQ_FILTER_COUNT]);

/** Enable or bypass the complete EQ bank without changing individual band settings. */
esp_gmf_err_t dap_player_set_eq_enabled(bool enabled);

/** Return whether the complete EQ bank is currently enabled. */
bool dap_player_get_eq_enabled(void);
esp_gmf_err_t dap_player_deinit(void);

dap_player_event_t dap_player_wait_for_event(void);
/** Return DAP_PLAYER_EVENT_NONE when no terminal event arrives before timeout_ms. */
dap_player_event_t dap_player_wait_for_event_timeout(uint32_t timeout_ms);
