#pragma once

#include "esp_err.h"

/** Start the DAP HTTP API after the station network is ready. */
esp_err_t dap_http_start(void);

/** Restore saved EQ settings after NVS and the audio player are initialized. */
void dap_http_restore_eq_settings_from_nvs(void);
