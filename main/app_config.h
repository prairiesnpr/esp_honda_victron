#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define APP_MAX_WIFI_NETS   6
#define APP_SSID_MAX_LEN    32
#define APP_PASS_MAX_LEN    64
#define APP_GEN_PASS_MAX    8
#define APP_GEN_NAME_MAX    31
#define APP_ADMIN_PASS_MAX  32
#define APP_MAX_AUTH_FAILS  2

typedef struct {
    char ssid[APP_SSID_MAX_LEN + 1];
    char pass[APP_PASS_MAX_LEN + 1];
    uint8_t priority;
    bool valid;
} wifi_net_cfg_t;

typedef struct {
    bool configured;
    uint8_t mac[6];
    uint8_t addr_type;
    char name[APP_GEN_NAME_MAX + 1];
    char password[APP_GEN_PASS_MAX + 1];
    uint8_t auth_failures;
    bool auth_locked;
    uint32_t last_runtime_hours;
    uint8_t last_fuel_pct;
} gen_cfg_t;

typedef struct {
    uint32_t last_change_hours;
    uint16_t interval_hours; /* default 100h */
} oil_cfg_t;

typedef struct {
    bool enabled;             /* default true */
    uint16_t idle_min;        /* minutes without seeing the Honda before deep sleep (default 120) */
    uint16_t wake_min;        /* deep-sleep interval between BLE scans in min (default 5) */
    uint16_t max_wake_min;    /* unused, kept so the NVS blob size does not change */
} storage_cfg_t;

typedef struct {
    wifi_net_cfg_t wifi[APP_MAX_WIFI_NETS];
    gen_cfg_t gen;
    oil_cfg_t oil;
    storage_cfg_t storage;
    char admin_pass[APP_ADMIN_PASS_MAX + 1];
} app_config_t;

/* NVS blob layout must never change size, or the saved WiFi list and
 * generator pairing would be dropped on load. Keep new persistent data
 * (e.g. the maintenance tracker) in separate NVS keys. */
_Static_assert(sizeof(app_config_t) == 712, "app_config_t must stay 712 bytes");

esp_err_t app_config_init(void);
void app_config_get(app_config_t *out);
bool app_config_has_wifi(void);
esp_err_t app_config_upsert_wifi(const char *ssid, const char *pass, uint8_t priority);
esp_err_t app_config_delete_wifi(const char *ssid);
/* Fill order[] with slot indices of valid WiFi entries sorted by priority
   (lower number first; ties keep slot order). Returns count. */
int app_config_wifi_order(const app_config_t *cfg, int order[APP_MAX_WIFI_NETS]);
/* Move ssid one step up (dir < 0) or down (dir > 0) in priority order. */
esp_err_t app_config_move_wifi(const char *ssid, int dir);
/* Normalize stored priorities to 0..n-1 in current order (no-op if already). */
esp_err_t app_config_normalize_wifi_priorities(void);
/* Update BT code on the already-paired generator (keeps MAC/name/addr_type),
   reset auth failure counter and lock. password NULL keeps the stored code. */
esp_err_t app_config_update_gen_password(const char *password);
esp_err_t app_config_set_generator(const uint8_t mac[6], uint8_t addr_type,
                                   const char *name, const char *password);
esp_err_t app_config_clear_generator(void);
esp_err_t app_config_record_auth_failure(bool *now_locked);
esp_err_t app_config_reset_auth_lock(void);
esp_err_t app_config_update_cached_metrics(uint32_t runtime_hours, uint8_t fuel_pct);
esp_err_t app_config_reset_oil(uint32_t current_hours, uint16_t interval_hours);
esp_err_t app_config_set_storage(bool enabled, uint16_t idle_min, uint16_t wake_min, uint16_t max_wake_min);
esp_err_t app_config_set_admin_pass(const char *new_pass);
