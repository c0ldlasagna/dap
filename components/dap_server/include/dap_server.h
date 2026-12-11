#pragma once

#include "esp_err.h"

/**
 * Initialize the DAP network interface.
 *
 * Starts Wi-Fi in station mode. The HTTP API is started asynchronously after
 * the station receives an IP address.
 */
esp_err_t dap_server_init(void);
