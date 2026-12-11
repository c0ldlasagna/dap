#pragma once

#include <stdint.h>
#include "esp_err.h"

typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} dap_rgb_color_t;

/**
 * Configure the three LEDC PWM channels and restore the last saved colour
 * from NVS. NVS must already have been initialized with nvs_flash_init().
 */
esp_err_t dap_rgb_led_init(void);

/** Apply a colour immediately in RAM. Does not write to flash. */
esp_err_t dap_rgb_led_set(uint8_t r, uint8_t g, uint8_t b);

/** Read the currently applied colour. */
esp_err_t dap_rgb_led_get(dap_rgb_color_t *out_color);

/** Persist the currently applied colour to NVS. Call only on explicit Save. */
esp_err_t dap_rgb_led_save(void);
