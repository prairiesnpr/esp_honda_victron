#include <stdio.h>
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_pm.h"
#include "esp_sleep.h"
#include "esp_ota_ops.h"
#include "board_hw.h"
#include "app_config.h"
#include "bridge_state.h"
#include "event_log.h"
#include "wifi_mgr.h"
#include "honda_ble.h"
#include "modbus_dse.h"
#include "web_portal.h"
#include "maint.h"
#include "shelly_rpc.h"

static const char *TAG = "main";

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    board_hw_init();
    event_log_init();
    ESP_ERROR_CHECK(app_config_init());
    bridge_state_init();
    maint_init();

    esp_sleep_wakeup_cause_t wake = esp_sleep_get_wakeup_cause();
    if (wake == ESP_SLEEP_WAKEUP_TIMER) {
        app_config_t cfg;
        app_config_get(&cfg);
        ESP_LOGI(TAG, "Storage-mode timer wake: quick BLE-only scan (WiFi OFF)");
        bool seen = honda_ble_quick_probe_for_configured(6000);
        if (!seen && cfg.storage.enabled) {
            uint16_t wm = cfg.storage.wake_min > 0 ? cfg.storage.wake_min : 5;
            ESP_LOGI(TAG, "Honda not advertising; back to deep sleep for %u min", (unsigned)wm);
            esp_sleep_enable_timer_wakeup((uint64_t)wm * 60ULL * 1000000ULL);
            esp_deep_sleep_start();
        }
        event_log_add("PWR", "Honda detected on storage-mode wake; full boot");
    } else {
        event_log_add("SYS", "Booted (%s)", board_hw_name());
    }

    esp_pm_config_t pm = {
        .max_freq_mhz = 80,
        .min_freq_mhz = 40,
        .light_sleep_enable = false,
    };
    esp_pm_configure(&pm);

    ESP_LOGI(TAG, "Honda EU3200i -> Victron GX DSE 4620 Bridge (%s)", board_hw_name());

    ESP_ERROR_CHECK(wifi_mgr_start());
    shelly_rpc_init();
    ESP_ERROR_CHECK(web_portal_start());
    ESP_ERROR_CHECK(modbus_dse_start());
    ESP_ERROR_CHECK(honda_ble_start());

    /* Confirm this image only after every subsystem started, so a bad OTA that
     * crashes or fails during startup is rolled back by the bootloader. */
    esp_ota_mark_app_valid_cancel_rollback();
}
