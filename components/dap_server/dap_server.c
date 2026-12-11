#include "esp_log.h"

#include "dap_led.h"
#include "dap_server.h"
#include "dap_wifi.h"

#define TAG "dap_server"

esp_err_t dap_server_init(void)
{
    /* LED failure is non-fatal; network and playback should still start. */
    esp_err_t led_ret = dap_led_init();
    if (led_ret != ESP_OK) {
        ESP_LOGW(TAG, "Onboard LED effect unavailable: %s", esp_err_to_name(led_ret));
    }

    return dap_wifi_start();
}
