#include "app_config.h"
#include <string.h>
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "app_config";
static const char *NVS_NS = "bridge_cfg";
static const char *NVS_KEY = "cfg_blob_v2";

static app_config_t s_cfg;
static SemaphoreHandle_t s_lock = NULL;

static void set_defaults(app_config_t *c)
{
    memset(c, 0, sizeof(*c));
    strlcpy(c->admin_pass, "bridge", sizeof(c->admin_pass));
    strlcpy(c->gen.password, "00000000", sizeof(c->gen.password));
    c->gen.last_fuel_pct = 255;
    c->oil.interval_hours = 100;
    c->oil.last_change_hours = 0;
    /* Trigger storage deep sleep on no Honda seen for 2 hours (120 min), regardless of WiFi;
       periodic wake every 5 min for a quick BLE-only scan.
       Off by default on USB NIC builds: deep sleep drops the USB link, so the genset
       disappears from the GX, and the bridge already runs on GX USB power. */
#if CONFIG_BRIDGE_NET_USB_NIC
    c->storage.enabled = false;
#else
    c->storage.enabled = true;
#endif
    c->storage.idle_min = 120;
    c->storage.wake_min = 5;
    c->storage.max_wake_min = 5;
}

static bool normalize_wifi_locked(void);

static esp_err_t save_locked(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_blob(h, NVS_KEY, &s_cfg, sizeof(s_cfg));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

esp_err_t app_config_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    set_defaults(&s_cfg);

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    size_t sz = sizeof(app_config_t);
    app_config_t loaded;
    err = nvs_get_blob(h, NVS_KEY, &loaded, &sz);
    if (err == ESP_OK && sz == sizeof(app_config_t)) {
        s_cfg = loaded;
        if (s_cfg.oil.interval_hours == 0) s_cfg.oil.interval_hours = 100;
        if (s_cfg.storage.idle_min == 0) s_cfg.storage.idle_min = 120;
        if (s_cfg.storage.wake_min == 0) s_cfg.storage.wake_min = 5;
        if (s_cfg.storage.max_wake_min == 0) s_cfg.storage.max_wake_min = s_cfg.storage.wake_min;
        normalize_wifi_locked();
        ESP_LOGI(TAG, "Loaded NVS config (gen=%d, oil=%u/%uh, storage=%d/%um/%um)",
                 s_cfg.gen.configured, (unsigned)s_cfg.oil.last_change_hours,
                 (unsigned)s_cfg.oil.interval_hours, s_cfg.storage.enabled,
                 s_cfg.storage.idle_min, s_cfg.storage.wake_min);
    } else {
        ESP_LOGI(TAG, "Using default config");
    }
    nvs_close(h);
    return ESP_OK;
}

void app_config_get(app_config_t *out)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_cfg;
    xSemaphoreGive(s_lock);
}

bool app_config_has_wifi(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool any = false;
    for (int i = 0; i < APP_MAX_WIFI_NETS; i++) if (s_cfg.wifi[i].valid) { any = true; break; }
    xSemaphoreGive(s_lock);
    return any;
}

/* Stable insertion sort of valid slots by priority (lower = higher priority). */
static int order_of(const app_config_t *c, int order[APP_MAX_WIFI_NETS])
{
    int n = 0;
    for (int i = 0; i < APP_MAX_WIFI_NETS; i++) {
        if (!c->wifi[i].valid) continue;
        int k = n++;
        while (k > 0 && c->wifi[order[k - 1]].priority > c->wifi[i].priority) {
            order[k] = order[k - 1];
            k--;
        }
        order[k] = i;
    }
    return n;
}

/* Renumber priorities to 0..n-1 following the current order. Returns true if changed. */
static bool normalize_wifi_locked(void)
{
    int order[APP_MAX_WIFI_NETS];
    int n = order_of(&s_cfg, order);
    bool changed = false;
    for (int k = 0; k < n; k++) {
        if (s_cfg.wifi[order[k]].priority != (uint8_t)k) {
            s_cfg.wifi[order[k]].priority = (uint8_t)k;
            changed = true;
        }
    }
    return changed;
}

int app_config_wifi_order(const app_config_t *cfg, int order[APP_MAX_WIFI_NETS])
{
    return order_of(cfg, order);
}

esp_err_t app_config_normalize_wifi_priorities(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    esp_err_t err = normalize_wifi_locked() ? save_locked() : ESP_OK;
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t app_config_upsert_wifi(const char *ssid, const char *pass, uint8_t priority)
{
    if (!ssid || ssid[0] == '\0') return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    normalize_wifi_locked();
    int slot = -1;
    for (int i = 0; i < APP_MAX_WIFI_NETS; i++) {
        if (s_cfg.wifi[i].valid && strcmp(s_cfg.wifi[i].ssid, ssid) == 0) { slot = i; break; }
    }
    bool is_new = (slot < 0);
    if (is_new) {
        for (int i = 0; i < APP_MAX_WIFI_NETS; i++) if (!s_cfg.wifi[i].valid) { slot = i; break; }
    }
    if (slot < 0) { xSemaphoreGive(s_lock); return ESP_ERR_NO_MEM; }
    strlcpy(s_cfg.wifi[slot].ssid, ssid, sizeof(s_cfg.wifi[slot].ssid));
    strlcpy(s_cfg.wifi[slot].pass, pass ? pass : "", sizeof(s_cfg.wifi[slot].pass));
    if (is_new) {
        /* New networks go to the end of the priority list unless an explicit
           priority (0..APP_MAX_WIFI_NETS-1) was requested. */
        int n = 0;
        for (int i = 0; i < APP_MAX_WIFI_NETS; i++) if (s_cfg.wifi[i].valid) n++;
        s_cfg.wifi[slot].priority = (priority < APP_MAX_WIFI_NETS) ? priority : (uint8_t)n;
        if (priority < APP_MAX_WIFI_NETS) {
            /* make room: bump others at/after the requested rank */
            for (int i = 0; i < APP_MAX_WIFI_NETS; i++) {
                if (i != slot && s_cfg.wifi[i].valid && s_cfg.wifi[i].priority >= priority)
                    s_cfg.wifi[i].priority++;
            }
        }
    }
    /* Updating an existing SSID keeps its current priority. */
    s_cfg.wifi[slot].valid = true;
    normalize_wifi_locked();
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t app_config_move_wifi(const char *ssid, int dir)
{
    if (!ssid || ssid[0] == '\0' || dir == 0) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    normalize_wifi_locked();
    int order[APP_MAX_WIFI_NETS];
    int n = order_of(&s_cfg, order);
    int pos = -1;
    for (int k = 0; k < n; k++) {
        if (strcmp(s_cfg.wifi[order[k]].ssid, ssid) == 0) { pos = k; break; }
    }
    esp_err_t err = ESP_OK;
    if (pos < 0) {
        err = ESP_ERR_NOT_FOUND;
    } else {
        int other = (dir < 0) ? pos - 1 : pos + 1;
        if (other >= 0 && other < n) {
            uint8_t t = s_cfg.wifi[order[pos]].priority;
            s_cfg.wifi[order[pos]].priority = s_cfg.wifi[order[other]].priority;
            s_cfg.wifi[order[other]].priority = t;
            err = save_locked();
        }
    }
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t app_config_delete_wifi(const char *ssid)
{
    if (!ssid) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < APP_MAX_WIFI_NETS; i++) {
        if (s_cfg.wifi[i].valid && strcmp(s_cfg.wifi[i].ssid, ssid) == 0) {
            memset(&s_cfg.wifi[i], 0, sizeof(s_cfg.wifi[i]));
        }
    }
    normalize_wifi_locked();
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t app_config_set_generator(const uint8_t mac[6], uint8_t addr_type,
                                   const char *name, const char *password)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cfg.gen.configured = true;
    memcpy(s_cfg.gen.mac, mac, 6);
    s_cfg.gen.addr_type = addr_type;
    strlcpy(s_cfg.gen.name, name ? name : "EU3200i", sizeof(s_cfg.gen.name));
    strlcpy(s_cfg.gen.password, (password && password[0]) ? password : "00000000", sizeof(s_cfg.gen.password));
    s_cfg.gen.auth_failures = 0;
    s_cfg.gen.auth_locked = false;
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t app_config_update_gen_password(const char *password)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_cfg.gen.configured) {
        xSemaphoreGive(s_lock);
        return ESP_ERR_INVALID_STATE;
    }
    if (password) {
        strlcpy(s_cfg.gen.password, password[0] ? password : "00000000", sizeof(s_cfg.gen.password));
    }
    s_cfg.gen.auth_failures = 0;
    s_cfg.gen.auth_locked = false;
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t app_config_clear_generator(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    memset(&s_cfg.gen, 0, sizeof(s_cfg.gen));
    strlcpy(s_cfg.gen.password, "00000000", sizeof(s_cfg.gen.password));
    s_cfg.gen.last_fuel_pct = 255;
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t app_config_record_auth_failure(bool *now_locked)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cfg.gen.auth_failures++;
    if (s_cfg.gen.auth_failures >= APP_MAX_AUTH_FAILS) s_cfg.gen.auth_locked = true;
    if (now_locked) *now_locked = s_cfg.gen.auth_locked;
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t app_config_reset_auth_lock(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool changed = (s_cfg.gen.auth_failures != 0 || s_cfg.gen.auth_locked);
    s_cfg.gen.auth_failures = 0;
    s_cfg.gen.auth_locked = false;
    esp_err_t err = changed ? save_locked() : ESP_OK;
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t app_config_update_cached_metrics(uint32_t runtime_hours, uint8_t fuel_pct)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool changed = false;
    if (runtime_hours > 0 && runtime_hours != s_cfg.gen.last_runtime_hours) {
        s_cfg.gen.last_runtime_hours = runtime_hours;
        changed = true;
    }
    if (fuel_pct <= 100 && fuel_pct != s_cfg.gen.last_fuel_pct) {
        s_cfg.gen.last_fuel_pct = fuel_pct;
        changed = true;
    }
    esp_err_t err = changed ? save_locked() : ESP_OK;
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t app_config_reset_oil(uint32_t current_hours, uint16_t interval_hours)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cfg.oil.last_change_hours = current_hours;
    if (interval_hours >= 10 && interval_hours <= 500) s_cfg.oil.interval_hours = interval_hours;
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t app_config_set_storage(bool enabled, uint16_t idle_min, uint16_t wake_min, uint16_t max_wake_min)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cfg.storage.enabled = enabled;
    if (idle_min >= 5 && idle_min <= 1440) s_cfg.storage.idle_min = idle_min;
    if (wake_min >= 1 && wake_min <= 60) s_cfg.storage.wake_min = wake_min;
    if (max_wake_min >= 1 && max_wake_min <= 60) s_cfg.storage.max_wake_min = max_wake_min;
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t app_config_set_admin_pass(const char *new_pass)
{
    if (!new_pass || strlen(new_pass) < 4) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    strlcpy(s_cfg.admin_pass, new_pass, sizeof(s_cfg.admin_pass));
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    return err;
}
