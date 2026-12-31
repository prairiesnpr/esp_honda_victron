#include "storage_sleep.h"
#include "app_config.h"
#include "bridge_state.h"
#include "event_log.h"
#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#if !CONFIG_BRIDGE_NET_USB_NIC
#include "esp_wifi.h"
#endif

static const char *TAG = "storage";

static void enter_storage_deep_sleep(uint16_t wake_min)
{
    if (wake_min < 1) wake_min = 1;
    event_log_add("PWR", "Storage sleep: no Honda seen; waking in %u min for BLE scan", (unsigned)wake_min);
    ESP_LOGI(TAG, "Entering storage deep sleep for %u min", (unsigned)wake_min);
    vTaskDelay(pdMS_TO_TICKS(200));
#if !CONFIG_BRIDGE_NET_USB_NIC
    esp_wifi_stop();
#endif
    esp_sleep_enable_timer_wakeup((uint64_t)wake_min * 60ULL * 1000000ULL);
    esp_deep_sleep_start();
}

void storage_sleep_check(bool wifi_transport)
{
    app_config_t cfg;
    app_config_get(&cfg);
    if (!cfg.storage.enabled || !cfg.gen.configured) return;

    if (wifi_transport) {
        int order[APP_MAX_WIFI_NETS];
        if (app_config_wifi_order(&cfg, order) == 0) return;
    }

    bridge_state_t snap;
    bridge_state_snapshot(&snap);
    if (snap.honda_connected || snap.engine_running || snap.ota_in_progress ||
        snap.ui_scan_active || snap.ap_clients > 0) {
        return;
    }

    int64_t now_ms = esp_timer_get_time() / 1000;
    int64_t idle_ms = now_ms - snap.last_honda_seen_ms;
    int64_t limit_ms = (int64_t)cfg.storage.idle_min * 60LL * 1000LL;
    if (limit_ms < 60000LL) limit_ms = 60000LL;

    if (idle_ms >= limit_ms) {
        enter_storage_deep_sleep(cfg.storage.wake_min);
    }
}
