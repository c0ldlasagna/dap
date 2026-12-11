#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dev_led_strip.h"
#include "esp_board_manager.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "led_strip.h"

#include "dap_led.h"

#define TAG "dap_led"
#define DAP_LED_TASK_STACK_BYTES 2048
#define DAP_LED_TASK_PRIORITY   1
#define DAP_LED_FRAME_MS        40
#define DAP_LED_MIN_BRIGHTNESS  5
#define DAP_LED_MAX_BRIGHTNESS  38

static led_strip_handle_t s_strip;
static TaskHandle_t s_led_task;

static void hsv_to_rgb(
    uint8_t hue,
    uint8_t saturation,
    uint8_t value,
    uint8_t *red,
    uint8_t *green,
    uint8_t *blue)
{
    const uint8_t region = hue / 43U;
    const uint8_t remainder = (uint8_t)((hue - (region * 43U)) * 6U);
    const uint8_t p = (uint8_t)(((uint16_t)value * (255U - saturation)) / 255U);
    const uint8_t q = (uint8_t)(((uint16_t)value *
                                (255U - (((uint16_t)saturation * remainder) / 255U))) / 255U);
    const uint8_t t = (uint8_t)(((uint16_t)value *
                                (255U - (((uint16_t)saturation * (255U - remainder)) / 255U))) / 255U);

    switch (region) {
    case 0: *red = value; *green = t; *blue = p; break;
    case 1: *red = q; *green = value; *blue = p; break;
    case 2: *red = p; *green = value; *blue = t; break;
    case 3: *red = p; *green = q; *blue = value; break;
    case 4: *red = t; *green = p; *blue = value; break;
    default: *red = value; *green = p; *blue = q; break;
    }
}

static void led_animation_task(void *arg)
{
    (void)arg;
    uint8_t hue = 0;
    uint8_t breathe_phase = 0;

    ESP_LOGI(TAG, "Starting single-pixel rainbow/breathing animation");

    for (;;) {
        /* Triangle wave keeps the single onboard pixel intentionally dim. */
        const uint8_t triangle = (breathe_phase < 128U)
                                     ? breathe_phase
                                     : (uint8_t)(255U - breathe_phase);
        const uint8_t brightness = (uint8_t)(DAP_LED_MIN_BRIGHTNESS +
            (((uint16_t)triangle * (DAP_LED_MAX_BRIGHTNESS - DAP_LED_MIN_BRIGHTNESS)) / 127U));

        uint8_t red, green, blue;
        hsv_to_rgb(hue, 245U, brightness, &red, &green, &blue);

        esp_err_t ret = led_strip_set_pixel(s_strip, 0, red, green, blue);
        if (ret == ESP_OK) {
            ret = led_strip_refresh(s_strip);
        }
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "LED update failed: %s", esp_err_to_name(ret));
        }

        hue = (uint8_t)(hue + 3U);
        breathe_phase = (uint8_t)(breathe_phase + 3U);
        vTaskDelay(pdMS_TO_TICKS(DAP_LED_FRAME_MS));
    }
}

esp_err_t dap_led_init(void)
{
    if (s_led_task != NULL) {
        return ESP_OK;
    }

    dev_led_strip_handles_t *handles = NULL;
    esp_err_t ret = esp_board_manager_get_device_handle("led_strip", (void **)&handles);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Board Manager LED device unavailable: %s", esp_err_to_name(ret));
        return ret;
    }

    if (handles == NULL || handles->strip_handle == NULL) {
        ESP_LOGW(TAG, "Board Manager returned a NULL LED-strip handle");
        return ESP_ERR_INVALID_STATE;
    }

    s_strip = handles->strip_handle;
    ret = led_strip_clear(s_strip);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Could not clear LED strip: %s", esp_err_to_name(ret));
        s_strip = NULL;
        return ret;
    }

    BaseType_t task_ret = xTaskCreate(
        led_animation_task,
        "dap_led_fx",
        DAP_LED_TASK_STACK_BYTES,
        NULL,
        DAP_LED_TASK_PRIORITY,
        &s_led_task);
    if (task_ret != pdPASS) {
        s_led_task = NULL;
        s_strip = NULL;
        ESP_LOGW(TAG, "Could not create LED animation task");
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}
