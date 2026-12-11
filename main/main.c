#include <stddef.h>

#include "esp_board_manager.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_gmf_err.h"

#include "dap_library.h"
#include "dap_player.h"
#include "dap_playback.h"
#include "dap_server.h"
#include "dap_http.h"

#define TAG "MAIN"
#define MUSIC_DIRECTORY "/sdcard/"

void app_main(void)
{
    esp_err_t ret;

    ESP_LOGI(TAG, "Initializing board manager");
    ret = esp_board_manager_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Board initialization failed: %s", esp_err_to_name(ret));
        return;
    }

    ESP_LOGI(TAG, "Initializing SD-card music library");
    ret = dap_library_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Library initialization failed: %s", esp_err_to_name(ret));
        return;
    }

    ESP_LOGI(TAG, "Scanning music directory: %s", MUSIC_DIRECTORY);
    ret = dap_library_scan(MUSIC_DIRECTORY);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Library scan failed: %s", esp_err_to_name(ret));
        dap_library_deinit();
        return;
    }

    const size_t track_count = dap_library_get_count();
    ESP_LOGI(TAG, "Library scan complete: %u tracks", (unsigned int)track_count);
    if (track_count == 0) {
        ESP_LOGW(TAG, "No supported audio tracks found; playback will remain idle");
    }

    ESP_LOGI(TAG, "Initializing audio player");
    esp_gmf_err_t gmf_ret = dap_player_init();
    if (gmf_ret != ESP_GMF_ERR_OK) {
        ESP_LOGE(TAG, "Player initialization failed: 0x%x", (unsigned int)gmf_ret);
        dap_library_deinit();
        return;
    }

    /* Create the small command queue before exposing HTTP endpoints. The
     * playback worker and shuffle buffer are deliberately allocated later,
     * after Wi-Fi/NVS initialization, to avoid competing with Wi-Fi startup. */
    ret = dap_playback_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Playback controller initialization failed: %s", esp_err_to_name(ret));
        dap_player_deinit();
        dap_library_deinit();
        return;
    }

    /* Initialize NVS/network services before starting audio. Wi-Fi startup
     * initializes NVS synchronously; the HTTP server itself waits for an IP. */
    ESP_LOGI(TAG, "Starting DAP network interface");
    ret = dap_server_init();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "DAP network interface failed: %s; local playback remains active",
                 esp_err_to_name(ret));
    }

    /* Load EQ now, not on the later GOT_IP event, so offline playback still
     * uses the saved curve whenever NVS initialized successfully. */
    dap_http_restore_eq_settings_from_nvs();

    /* Start local playback independently of the later Wi-Fi/IP event. The
     * controller task is created here, after the Wi-Fi driver has initialized. */
    ret = dap_playback_start();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Could not start playback: %s", esp_err_to_name(ret));
    }

    ESP_LOGI(TAG, "Initialization complete; playback is managed by the ESP32");
}
