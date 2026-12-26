#include "bridge_state.h"
#include "app_config.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static bridge_state_t s_state;
static SemaphoreHandle_t s_mtx;

void bridge_state_init(void)
{
    s_mtx = xSemaphoreCreateMutex();
    memset(&s_state, 0, sizeof(s_state));
    s_state.auto_mode_enabled = true;
    strlcpy(s_state.ble_detail, "Waiting for generator", sizeof(s_state.ble_detail));
    strlcpy(s_state.last_gx_cmd, "None", sizeof(s_state.last_gx_cmd));

    app_config_t cfg;
    app_config_get(&cfg);
    s_state.runtime_hours = cfg.gen.last_runtime_hours;
    s_state.fuel_pct = cfg.gen.last_fuel_pct;
    /* 255 is the "no fuel data yet" default, not a real percentage */
    s_state.fuel_valid = (cfg.gen.last_fuel_pct <= 100);
    if (cfg.gen.auth_locked) {
        s_state.ble_state = BLE_ST_AUTH_LOCKED;
        strlcpy(s_state.ble_detail, "Paused after 2 auth failures", sizeof(s_state.ble_detail));
    }
    bridge_state_recompute_warnings();
}

void bridge_state_lock(void) { xSemaphoreTake(s_mtx, portMAX_DELAY); }
void bridge_state_unlock(void) { xSemaphoreGive(s_mtx); }
bridge_state_t *bridge_state_ptr(void) { return &s_state; }

void bridge_state_recompute_warnings(void)
{
    app_config_t cfg;
    app_config_get(&cfg);
    bridge_state_lock();
    s_state.oil_due = (cfg.oil.interval_hours > 0) &&
                      (s_state.runtime_hours >= cfg.oil.last_change_hours + cfg.oil.interval_hours);
    s_state.low_fuel_warn = s_state.fuel_valid && (s_state.fuel_pct <= LOW_FUEL_WARN_PCT);
    uint16_t ov_thresh = (s_state.max_power_watts > 0)
                             ? (uint16_t)((s_state.max_power_watts * 7u) / 8u)
                             : OVERLOAD_WARN_W;
    s_state.overload_warn = s_state.honda_connected && s_state.engine_running &&
                            (s_state.power_watts >= ov_thresh);
    bridge_state_unlock();
}

void bridge_state_snapshot(bridge_state_t *out)
{
    bridge_state_lock();
    memcpy(out, &s_state, sizeof(*out));
    bridge_state_unlock();
}

const char *ble_state_name(ble_state_t st)
{
    switch (st) {
    case BLE_ST_IDLE: return "idle";
    case BLE_ST_SCANNING: return "scanning";
    case BLE_ST_CONNECTING: return "connecting";
    case BLE_ST_PAIRING: return "pairing";
    case BLE_ST_AUTHENTICATING: return "authenticating";
    case BLE_ST_STREAMING: return "connected";
    case BLE_ST_AUTH_LOCKED: return "auth_locked";
    case BLE_ST_ERROR: return "error";
    default: return "unknown";
    }
}
