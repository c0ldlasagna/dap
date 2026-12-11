#include "dap_rgb_led.h"

#include <stdbool.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "nvs.h"

// ======================= USER CONFIGURATION =======================
// Replace these with three free GPIOs after checking your actual pin map.
#define DAP_RGB_RED_GPIO    10  
#define DAP_RGB_GREEN_GPIO  11   
#define DAP_RGB_BLUE_GPIO   12   

// 0 = common cathode (common pin to GND)
// 1 = common anode (common pin to 3V3; PWM polarity is inverted)
#define DAP_RGB_COMMON_ANODE   0
// ===================================================================

#define DAP_RGB_LEDC_MODE        LEDC_LOW_SPEED_MODE
#define DAP_RGB_LEDC_TIMER       LEDC_TIMER_0
#define DAP_RGB_LEDC_FREQUENCY   5000
#define DAP_RGB_LEDC_RESOLUTION  LEDC_TIMER_8_BIT

#define DAP_RGB_RED_CHANNEL      LEDC_CHANNEL_0
#define DAP_RGB_GREEN_CHANNEL    LEDC_CHANNEL_1
#define DAP_RGB_BLUE_CHANNEL     LEDC_CHANNEL_2

#define DAP_RGB_NVS_NAMESPACE    "dap_led"
#define DAP_RGB_NVS_KEY          "rgb"

static const char *TAG = "dap_rgb_led";
static bool s_initialized;
static dap_rgb_color_t s_current_color = { .r = 0, .g = 0, .b = 0 };

static uint32_t brightness_to_duty(uint8_t brightness)
{
#if DAP_RGB_COMMON_ANODE
    return (uint32_t)(255U - brightness);
#else
    return (uint32_t)brightness;
#endif
}

static esp_err_t configure_channel(gpio_num_t gpio, ledc_channel_t channel)
{
    const ledc_channel_config_t config = {
        .gpio_num = gpio,
        .speed_mode = DAP_RGB_LEDC_MODE,
        .channel = channel,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = DAP_RGB_LEDC_TIMER,
        .duty = brightness_to_duty(0),
        .hpoint = 0,
    };

    return ledc_channel_config(&config);
}

static esp_err_t set_channel(ledc_channel_t channel, uint8_t brightness)
{
    esp_err_t err = ledc_set_duty(
        DAP_RGB_LEDC_MODE,
        channel,
        brightness_to_duty(brightness)
    );
    if (err != ESP_OK) {
        return err;
    }

    return ledc_update_duty(DAP_RGB_LEDC_MODE, channel);
}

static esp_err_t apply_color(const dap_rgb_color_t *color)
{
    esp_err_t err;

    err = set_channel(DAP_RGB_RED_CHANNEL, color->r);
    if (err != ESP_OK) return err;

    err = set_channel(DAP_RGB_GREEN_CHANNEL, color->g);
    if (err != ESP_OK) return err;

    return set_channel(DAP_RGB_BLUE_CHANNEL, color->b);
}

static esp_err_t load_saved_color(dap_rgb_color_t *color)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(DAP_RGB_NVS_NAMESPACE, NVS_READONLY, &nvs);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        // First boot / no saved LED colour yet.
        *color = (dap_rgb_color_t){ .r = 0, .g = 0, .b = 0 };
        return ESP_OK;
    }
    if (err != ESP_OK) {
        return err;
    }

    size_t length = sizeof(*color);
    err = nvs_get_blob(nvs, DAP_RGB_NVS_KEY, color, &length);
    nvs_close(nvs);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        *color = (dap_rgb_color_t){ .r = 0, .g = 0, .b = 0 };
        return ESP_OK;
    }
    if (err != ESP_OK) {
        return err;
    }
    if (length != sizeof(*color)) {
        ESP_LOGW(TAG, "Saved RGB setting has unexpected length; using off");
        *color = (dap_rgb_color_t){ .r = 0, .g = 0, .b = 0 };
    }

    return ESP_OK;
}

esp_err_t dap_rgb_led_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    const ledc_timer_config_t timer_config = {
        .speed_mode = DAP_RGB_LEDC_MODE,
        .duty_resolution = DAP_RGB_LEDC_RESOLUTION,
        .timer_num = DAP_RGB_LEDC_TIMER,
        .freq_hz = DAP_RGB_LEDC_FREQUENCY,
        .clk_cfg = LEDC_AUTO_CLK,
    };

    esp_err_t err = ledc_timer_config(&timer_config);
    if (err != ESP_OK) return err;

    err = configure_channel(DAP_RGB_RED_GPIO, DAP_RGB_RED_CHANNEL);
    if (err != ESP_OK) return err;

    err = configure_channel(DAP_RGB_GREEN_GPIO, DAP_RGB_GREEN_CHANNEL);
    if (err != ESP_OK) return err;

    err = configure_channel(DAP_RGB_BLUE_GPIO, DAP_RGB_BLUE_CHANNEL);
    if (err != ESP_OK) return err;

    // NVS is initialized centrally in app_main before this module is called.
    err = load_saved_color(&s_current_color);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not load saved LED colour from NVS: %s", esp_err_to_name(err));
        return err;
    }

    s_initialized = true;
    err = apply_color(&s_current_color);
    if (err != ESP_OK) {
        s_initialized = false;
        return err;
    }

    ESP_LOGI(TAG, "Restored RGB colour: #%02X%02X%02X",
             s_current_color.r, s_current_color.g, s_current_color.b);
    return ESP_OK;
}

esp_err_t dap_rgb_led_set(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    const dap_rgb_color_t next = { .r = r, .g = g, .b = b };
    esp_err_t err = apply_color(&next);
    if (err != ESP_OK) {
        return err;
    }

    s_current_color = next;
    return ESP_OK;
}

esp_err_t dap_rgb_led_get(dap_rgb_color_t *out_color)
{
    if (out_color == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    *out_color = s_current_color;
    return ESP_OK;
}

esp_err_t dap_rgb_led_save(void)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    nvs_handle_t nvs;
    esp_err_t err = nvs_open(DAP_RGB_NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        return err;
    }

    err = nvs_set_blob(nvs, DAP_RGB_NVS_KEY, &s_current_color, sizeof(s_current_color));
    if (err == ESP_OK) {
        err = nvs_commit(nvs);
    }

    nvs_close(nvs);
    return err;
}
