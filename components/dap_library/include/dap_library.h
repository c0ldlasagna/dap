#pragma once

#include <stddef.h>
#include "esp_err.h"

esp_err_t dap_library_init(void);
esp_err_t dap_library_scan(const char *root);
void dap_library_deinit(void);

size_t dap_library_get_count(void);
const char *dap_library_get_track(size_t index);
const char *dap_library_get_next(void);

void dap_library_reset(void);