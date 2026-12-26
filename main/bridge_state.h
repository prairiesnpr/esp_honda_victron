#pragma once
#include <stdbool.h>
#include <stdint.h>

#define MAX_SCAN_RESULTS   8
#define LOW_FUEL_WARN_PCT  15
#define OVERLOAD_WARN_W    2800

typedef enum {
    BLE_ST_IDLE = 0,
    BLE_ST_SCANNING,
    BLE_ST_CONNECTING,
    BLE_ST_PAIRING,
    BLE_ST_AUTHENTICATING,
    BLE_ST_STREAMING,
    BLE_ST_AUTH_LOCKED,
    BLE_ST_ERROR,
} ble_state_t;

typedef struct {
    uint8_t mac[6];
    uint8_t addr_type;
    int8_t rssi;
    char name[32];
} ble_scan_item_t;

typedef struct {
    /* BLE / Honda telemetry */
    ble_state_t ble_state;
    char ble_detail[64];
    bool honda_connected;
    char serial[24];
    char model[16];
    bool is_poll_protocol;
    uint16_t max_power_watts;
    bool supports_remote_start;
    bool supports_eco_control;
    uint8_t poll_engine_unit; /* 0=none/Z45A, 1=Z44A, 2=Z37A, 3=Z23W */
    uint8_t engine_mode;
    bool engine_running;
    bool eco_mode;
    uint16_t power_watts;
    uint16_t voltage_v;
    float current_a;
    uint16_t voltage_setting_v;
    uint32_t runtime_hours;
    uint16_t fuel_ml;
    uint16_t fuel_remaining_min;
    uint8_t fuel_level_discrete;
    uint8_t fuel_pct;
    bool fuel_valid;
    uint64_t ecu_error_mask;
    uint64_t inv_error_mask;
    uint64_t bt_error_mask;
    uint64_t poll_warnings_mask;
    uint64_t poll_faults_mask;
    int64_t last_telemetry_ms;
    int64_t last_honda_seen_ms;

    /* Derived warnings mapped to DSE4xxx alarms */
    bool oil_due;
    bool low_fuel_warn;
    bool overload_warn;

    /* WiFi & Storage */
    bool wifi_connected;
    bool ap_mode;
    uint8_t ap_clients;
    char wifi_ssid[33];
    char ip_str[16];
    int8_t wifi_rssi;
    bool ota_in_progress;

    /* Modbus / GX */
    uint32_t modbus_requests;
    uint32_t modbus_clients;
    char last_gx_cmd[64];
    int64_t last_gx_cmd_ms;
    bool auto_mode_enabled;

    /* On-demand BLE scan results */
    bool ui_scan_active;
    uint8_t scan_count;
    ble_scan_item_t scan_items[MAX_SCAN_RESULTS];
} bridge_state_t;

void bridge_state_init(void);
void bridge_state_lock(void);
void bridge_state_unlock(void);
bridge_state_t *bridge_state_ptr(void);
void bridge_state_snapshot(bridge_state_t *out);
void bridge_state_recompute_warnings(void);
const char *ble_state_name(ble_state_t st);
