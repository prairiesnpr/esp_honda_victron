#include "web_portal.h"
#include "shelly_rpc.h"
#include "app_config.h"
#include "bridge_state.h"
#include "honda_ble.h"
#include "wifi_mgr.h"
#include "event_log.h"
#include "honda_alerts.h"
#include "maint.h"
#include <time.h>
#include <strings.h>
#include "lwip/sockets.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "mbedtls/base64.h"
#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_chip_info.h"
#include "sdkconfig.h"

static const char *TAG = "web_portal";

static bool check_basic_auth(httpd_req_t *req)
{
    char hdr[160] = {0};
    if (httpd_req_get_hdr_value_str(req, "Authorization", hdr, sizeof(hdr)) != ESP_OK ||
        strncmp(hdr, "Basic ", 6) != 0) {
        httpd_resp_set_status(req, "401 Unauthorized");
        httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"Honda-Victron Bridge\"");
        httpd_resp_sendstr(req, "Auth required");
        return false;
    }
    unsigned char dec[128] = {0};
    size_t dlen = 0;
    if (mbedtls_base64_decode(dec, sizeof(dec) - 1, &dlen,
                              (const unsigned char *)(hdr + 6), strlen(hdr + 6)) != 0) {
        httpd_resp_set_status(req, "401 Unauthorized");
        httpd_resp_sendstr(req, "Bad auth");
        return false;
    }
    app_config_t cfg;
    app_config_get(&cfg);
    char expected[96];
    snprintf(expected, sizeof(expected), "admin:%s", cfg.admin_pass);
    if (strcmp((const char *)dec, expected) != 0) {
        httpd_resp_set_status(req, "401 Unauthorized");
        httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"Honda-Victron Bridge\"");
        httpd_resp_sendstr(req, "Invalid credentials");
        return false;
    }
    return true;
}

static cJSON *read_json_body(httpd_req_t *req)
{
    int len = req->content_len;
    if (len <= 0 || len > 2048) return NULL;
    char *buf = malloc(len + 1);
    if (!buf) return NULL;
    int got = 0;
    while (got < len) {
        int r = httpd_req_recv(req, buf + got, len - got);
        if (r <= 0) { free(buf); return NULL; }
        got += r;
    }
    buf[len] = '\0';
    cJSON *j = cJSON_Parse(buf);
    free(buf);
    return j;
}

static const char *ble_state_str(ble_state_t s)
{
    switch (s) {
    case BLE_ST_IDLE: return "Idle";
    case BLE_ST_SCANNING: return "Scanning";
    case BLE_ST_CONNECTING: return "Connecting";
    case BLE_ST_PAIRING: return "Pairing";
    case BLE_ST_AUTHENTICATING: return "Authenticating";
    case BLE_ST_STREAMING: return "Streaming";
    case BLE_ST_AUTH_LOCKED: return "Auth Locked";
    default: return "Error";
    }
}

static uint32_t current_hours(const bridge_state_t *bs, const app_config_t *cfg)
{
    return bs->runtime_hours > 0 ? bs->runtime_hours : cfg->gen.last_runtime_hours;
}

static void add_alerts_json(cJSON *root, const bridge_state_t *bs)
{
    uint8_t act[HONDA_ALERT_MAX];
    size_t n = bs->honda_connected ? honda_alerts_active(bs, act) : 0;
    cJSON *arr = cJSON_AddArrayToObject(root, "alerts");
    unsigned faults = 0, warns = 0;
    for (size_t i = 0; i < n; i++) {
        const honda_alert_def_t *d = honda_alerts_def(act[i]);
        cJSON *it = cJSON_CreateObject();
        char idh[8];
        snprintf(idh, sizeof(idh), "0x%03X", honda_alert_src_can_id(d->src));
        cJSON_AddStringToObject(it, "code", d->code);
        cJSON_AddStringToObject(it, "name", d->name);
        cJSON_AddStringToObject(it, "severity", honda_alert_sev_name(d->sev));
        cJSON_AddStringToObject(it, "source", honda_alert_src_name(d->src));
        cJSON_AddStringToObject(it, "can_id", idh);
        cJSON_AddNumberToObject(it, "bit", d->bit);
        if (d->dse >= 0) {
            cJSON_AddNumberToObject(it, "dse_alarm", dse_alarm_id((dse_alarm_t)d->dse));
            cJSON_AddStringToObject(it, "dse_name", dse_alarm_name((dse_alarm_t)d->dse));
        } else {
            cJSON_AddNullToObject(it, "dse_alarm");
        }
        if (d->sev == ALERT_SEV_FAULT) faults++; else warns++;
        cJSON_AddItemToArray(arr, it);
    }
    cJSON_AddNumberToObject(root, "alert_count", (double)n);
    cJSON_AddNumberToObject(root, "alert_faults", faults);
    cJSON_AddNumberToObject(root, "alert_warnings", warns);
    cJSON_AddNumberToObject(root, "alerts_known", (double)honda_alerts_def_count());
    char m[20];
    snprintf(m, sizeof(m), "%08lx%08lx", (unsigned long)(bs->ecu_error_mask >> 32), (unsigned long)bs->ecu_error_mask);
    cJSON_AddStringToObject(root, "ecu_alert_mask", m);
    snprintf(m, sizeof(m), "%08lx%08lx", (unsigned long)(bs->inv_error_mask >> 32), (unsigned long)bs->inv_error_mask);
    cJSON_AddStringToObject(root, "inv_alert_mask", m);
    snprintf(m, sizeof(m), "%08lx%08lx", (unsigned long)(bs->bt_error_mask >> 32), (unsigned long)bs->bt_error_mask);
    cJSON_AddStringToObject(root, "bt_alert_mask", m);
}

static void add_maint_json(cJSON *root, uint32_t hours)
{
    maint_item_t items[MAINT_MAX_ITEMS];
    size_t n = maint_get_all(hours, items, MAINT_MAX_ITEMS);
    cJSON *arr = cJSON_AddArrayToObject(root, "maintenance");
    unsigned overdue = 0;
    for (size_t i = 0; i < n; i++) {
        const maint_item_t *m = &items[i];
        cJSON *it = cJSON_CreateObject();
        cJSON_AddStringToObject(it, "id", m->def->id);
        cJSON_AddStringToObject(it, "name", m->def->name);
        cJSON_AddNumberToObject(it, "interval_h", m->def->interval_h);
        cJSON_AddNumberToObject(it, "interval_days", m->def->interval_days);
        cJSON_AddBoolToObject(it, "one_time", m->def->one_time);
        cJSON_AddBoolToObject(it, "dealer", m->def->dealer);
        cJSON_AddBoolToObject(it, "done", m->done);
        cJSON_AddNumberToObject(it, "last_done_h", m->last_done_h);
        if (m->last_done_epoch > 0) cJSON_AddNumberToObject(it, "last_done_epoch", (double)m->last_done_epoch);
        else cJSON_AddNullToObject(it, "last_done_epoch");
        if (m->hours_tracked) cJSON_AddNumberToObject(it, "due_in_h", m->due_in_h);
        else cJSON_AddNullToObject(it, "due_in_h");
        if (m->calendar_tracked) cJSON_AddNumberToObject(it, "due_in_days", m->due_in_days);
        else cJSON_AddNullToObject(it, "due_in_days");
        cJSON_AddBoolToObject(it, "overdue", m->overdue);
        if (m->overdue) overdue++;
        cJSON_AddItemToArray(arr, it);
    }
    cJSON_AddNumberToObject(root, "maint_overdue", overdue);
    cJSON_AddBoolToObject(root, "clock_synced", maint_clock_synced());
}

static esp_err_t handle_maint(httpd_req_t *req)
{
    bridge_state_t bs;
    bridge_state_snapshot(&bs);
    app_config_t cfg;
    app_config_get(&cfg);
    uint32_t hours = current_hours(&bs, &cfg);
    cJSON *root = cJSON_CreateObject();
    cJSON_AddNumberToObject(root, "runtime_h", hours);
    add_maint_json(root, hours);
    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, out ? out : "{}");
    free(out);
    return ESP_OK;
}

static esp_err_t handle_maint_reset(httpd_req_t *req)
{
    if (!check_basic_auth(req)) return ESP_OK;
    char id[24] = "";
    cJSON *j = read_json_body(req);
    if (j) {
        const char *s = cJSON_GetStringValue(cJSON_GetObjectItem(j, "id"));
        if (!s) s = cJSON_GetStringValue(cJSON_GetObjectItem(j, "item"));
        if (s) strlcpy(id, s, sizeof(id));
        cJSON_Delete(j);
    }
    if (!id[0]) {
        char q[96];
        if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
            httpd_query_key_value(q, "id", id, sizeof(id));
        }
    }
    if (!id[0]) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "id required");
        return ESP_OK;
    }
    bridge_state_t bs;
    bridge_state_snapshot(&bs);
    app_config_t cfg;
    app_config_get(&cfg);
    uint32_t hours = current_hours(&bs, &cfg);
    esp_err_t err = maint_reset(id, hours);
    if (err == ESP_ERR_NOT_FOUND) {
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Unknown maintenance item");
        return ESP_OK;
    }
    if (err != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Save failed");
        return ESP_OK;
    }
    /* Keep the legacy oil counter in step with the oil items. */
    if (strcmp(id, "oil") == 0 || strcmp(id, "oil_first") == 0) {
        app_config_reset_oil(hours, cfg.oil.interval_hours);
    }
    bridge_state_recompute_warnings();
    event_log_add("MAINT", "Maintenance item %s marked done at %u h", id, (unsigned)hours);
    httpd_resp_sendstr(req, "{\"ok\":true}");
    return ESP_OK;
}

static bool parse_bool_str(const char *v, bool *out)
{
    if (!v) return false;
    if (!strcasecmp(v, "true") || !strcmp(v, "1") || !strcasecmp(v, "on")) { *out = true; return true; }
    if (!strcasecmp(v, "false") || !strcmp(v, "0") || !strcasecmp(v, "off")) { *out = false; return true; }
    return false;
}

static esp_err_t handle_eco(httpd_req_t *req)
{
    if (!check_basic_auth(req)) return ESP_OK;
    bool on = false, have = false;
    cJSON *j = read_json_body(req);
    if (j) {
        cJSON *e = cJSON_GetObjectItem(j, "eco");
        if (cJSON_IsBool(e)) { on = cJSON_IsTrue(e); have = true; }
        else if (cJSON_IsNumber(e)) { on = e->valueint != 0; have = true; }
        else if (cJSON_IsString(e)) have = parse_bool_str(e->valuestring, &on);
        cJSON_Delete(j);
    }
    if (!have) {
        char q[96], v[8];
        if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
            httpd_query_key_value(q, "eco", v, sizeof(v)) == ESP_OK) {
            have = parse_bool_str(v, &on);
        }
    }
    if (!have) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "eco true/false required");
        return ESP_OK;
    }
    bridge_state_t bs;
    bridge_state_snapshot(&bs);
    if (!bs.honda_connected || !bs.engine_running) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Generator not running");
        return ESP_OK;
    }
    honda_ble_set_eco(on, "WebUI");
    event_log_add("ECO", "Eco %s requested (WebUI)", on ? "ON" : "OFF (Regular)");
    httpd_resp_sendstr(req, on ? "{\"ok\":true,\"eco\":true}" : "{\"ok\":true,\"eco\":false}");
    return ESP_OK;
}

static esp_err_t handle_status(httpd_req_t *req)
{
    bridge_state_t bs;
    bridge_state_snapshot(&bs);
    app_config_t cfg;
    app_config_get(&cfg);

    uint32_t hours = bs.runtime_hours > 0 ? bs.runtime_hours : cfg.gen.last_runtime_hours;
    int32_t since_oil = (hours >= cfg.oil.last_change_hours) ? (int32_t)(hours - cfg.oil.last_change_hours) : 0;
    int32_t rem_oil = (int32_t)cfg.oil.interval_hours - since_oil;

    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "honda_connected", bs.honda_connected);
    cJSON_AddStringToObject(root, "ble_state", ble_state_str(bs.ble_state));
    cJSON_AddStringToObject(root, "ble_detail", bs.ble_detail);
    cJSON_AddBoolToObject(root, "engine_running", bs.engine_running);
    cJSON_AddBoolToObject(root, "eco_mode", bs.eco_mode);
    cJSON *eco = cJSON_AddObjectToObject(root, "eco");
    cJSON_AddBoolToObject(eco, "enabled", bs.eco_mode);
    cJSON_AddBoolToObject(eco, "controllable", bs.honda_connected && bs.engine_running);
    cJSON_AddStringToObject(eco, "endpoint", "POST /api/eco {\"eco\":true|false}");
    cJSON_AddNumberToObject(root, "power_w", bs.power_watts);
    cJSON_AddNumberToObject(root, "voltage_v", bs.voltage_v);
    cJSON_AddNumberToObject(root, "current_a", bs.current_a);
    cJSON_AddNumberToObject(root, "runtime_h", hours);
    if (bs.fuel_valid && bs.fuel_pct <= 100) {
        cJSON_AddNumberToObject(root, "fuel_pct", bs.fuel_pct);
    } else {
        cJSON_AddNullToObject(root, "fuel_pct");
    }
    cJSON_AddBoolToObject(root, "fuel_valid", bs.fuel_valid && bs.fuel_pct <= 100);
    cJSON_AddNumberToObject(root, "fuel_rem_min", bs.fuel_remaining_min);
    cJSON_AddStringToObject(root, "serial", bs.serial);
    cJSON_AddBoolToObject(root, "low_fuel_warn", bs.low_fuel_warn);
    cJSON_AddBoolToObject(root, "oil_due", bs.oil_due);
    cJSON_AddBoolToObject(root, "overload_warn", bs.overload_warn);
    cJSON_AddNumberToObject(root, "oil_since_h", since_oil);
    cJSON_AddNumberToObject(root, "oil_rem_h", rem_oil);
    cJSON_AddNumberToObject(root, "oil_interval_h", cfg.oil.interval_hours);

    cJSON_AddBoolToObject(root, "wifi_connected", bs.wifi_connected);
    cJSON_AddBoolToObject(root, "wifi_ap_mode", bs.ap_mode);
    cJSON_AddStringToObject(root, "wifi_ssid", bs.wifi_ssid);
    cJSON_AddStringToObject(root, "wifi_ip", bs.ip_str);
    cJSON_AddNumberToObject(root, "wifi_rssi", bs.wifi_rssi);
    cJSON *fw = cJSON_AddObjectToObject(root, "firmware");
    const esp_app_desc_t *ad = esp_app_get_description();
    cJSON_AddStringToObject(fw, "version", ad ? ad->version : "");
    cJSON_AddStringToObject(fw, "project", ad ? ad->project_name : "");
    char built[40] = "";
    if (ad) snprintf(built, sizeof(built), "%s %s", ad->date, ad->time);
    cJSON_AddStringToObject(fw, "built", built);
    cJSON_AddStringToObject(fw, "idf", ad ? ad->idf_ver : "");
    const esp_partition_t *run = esp_ota_get_running_partition();
    cJSON_AddStringToObject(fw, "partition", run ? run->label : "");
#if CONFIG_IDF_TARGET_ESP32S3
    cJSON_AddStringToObject(fw, "chip", "ESP32-S3");
#elif CONFIG_IDF_TARGET_ESP32C6
    cJSON_AddStringToObject(fw, "chip", "ESP32-C6");
#else
    cJSON_AddStringToObject(fw, "chip", CONFIG_IDF_TARGET);
#endif
#if CONFIG_BRIDGE_NET_USB_NIC
    cJSON_AddStringToObject(fw, "transport", "USB NIC");
#else
    cJSON_AddStringToObject(fw, "transport", "WiFi");
#endif

    cJSON_AddNumberToObject(root, "modbus_clients", bs.modbus_clients);
    cJSON_AddNumberToObject(root, "modbus_requests", (double)bs.modbus_requests);
    cJSON_AddStringToObject(root, "last_gx_cmd", bs.last_gx_cmd);
    add_alerts_json(root, &bs);
    add_maint_json(root, hours);

    cJSON *st = cJSON_AddObjectToObject(root, "storage");
    cJSON_AddBoolToObject(st, "enabled", cfg.storage.enabled);
    cJSON_AddNumberToObject(st, "idle_min", cfg.storage.idle_min);
    cJSON_AddNumberToObject(st, "wake_min", cfg.storage.wake_min);
    int64_t idle_s = (esp_timer_get_time() / 1000 - bs.last_honda_seen_ms) / 1000;
    cJSON_AddNumberToObject(st, "no_honda_s", (double)(idle_s > 0 ? idle_s : 0));

    cJSON *wifis = cJSON_AddArrayToObject(root, "wifi_list");
    int order[APP_MAX_WIFI_NETS];
    int n_wifi = app_config_wifi_order(&cfg, order);
    for (int k = 0; k < n_wifi; k++) cJSON_AddItemToArray(wifis, cJSON_CreateString(cfg.wifi[order[k]].ssid));

    char mac_str[18] = "";
    if (cfg.gen.configured) {
        snprintf(mac_str, sizeof(mac_str), "%02X:%02X:%02X:%02X:%02X:%02X",
                 cfg.gen.mac[5], cfg.gen.mac[4], cfg.gen.mac[3],
                 cfg.gen.mac[2], cfg.gen.mac[1], cfg.gen.mac[0]);
    }
    cJSON_AddStringToObject(root, "paired_mac", mac_str);
    cJSON_AddStringToObject(root, "paired_name", cfg.gen.name);
    cJSON_AddBoolToObject(root, "paired", cfg.gen.configured);
    cJSON_AddNumberToObject(root, "paired_addr_type", cfg.gen.addr_type);
    {
        bool ltk = false;
        int gb = cfg.gen.configured ? honda_ble_gen_bond_present(cfg.gen.mac, &ltk) : 0;
        cJSON_AddNumberToObject(root, "bond_count", honda_ble_bond_count());
        cJSON_AddNumberToObject(root, "gen_bond", gb);
        cJSON_AddBoolToObject(root, "gen_bond_ltk", ltk);
        size_t plen = strnlen(cfg.gen.password, sizeof(cfg.gen.password));
        cJSON_AddNumberToObject(root, "gen_code_len", (double)plen);
        cJSON_AddBoolToObject(root, "gen_code_default", strcmp(cfg.gen.password, "00000000") == 0);
    }

    cJSON *scan = cJSON_AddArrayToObject(root, "scan_items");
    for (int i = 0; i < bs.scan_count; i++) {
        cJSON *it = cJSON_CreateObject();
        char m[18];
        snprintf(m, sizeof(m), "%02X:%02X:%02X:%02X:%02X:%02X",
                 bs.scan_items[i].mac[5], bs.scan_items[i].mac[4], bs.scan_items[i].mac[3],
                 bs.scan_items[i].mac[2], bs.scan_items[i].mac[1], bs.scan_items[i].mac[0]);
        cJSON_AddStringToObject(it, "mac", m);
        cJSON_AddNumberToObject(it, "addr_type", bs.scan_items[i].addr_type);
        cJSON_AddNumberToObject(it, "rssi", bs.scan_items[i].rssi);
        cJSON_AddStringToObject(it, "name", bs.scan_items[i].name);
        cJSON_AddItemToArray(scan, it);
    }

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, out);
    free(out);
    return ESP_OK;
}

static void hex_json(char *out, size_t outsz, const uint8_t *p, size_t n)
{
    size_t o = 0;
    if (outsz) out[0] = '\0';
    for (size_t i = 0; i < n && o + 3 < outsz; i++) {
        o += (size_t)snprintf(out + o, outsz - o, "%s%02x", i ? " " : "", p[i]);
    }
}

static esp_err_t handle_can_debug(httpd_req_t *req)
{
    /* Same access as /api/status (no basic auth). Never includes credentials. */
    can_debug_snapshot_t *d = malloc(sizeof(can_debug_snapshot_t));
    if (!d) { httpd_resp_send_500(req); return ESP_OK; }
    honda_ble_can_debug_snapshot(d);

    cJSON *root = cJSON_CreateObject();
    cJSON *tot = cJSON_AddObjectToObject(root, "total_rx");
    cJSON_AddNumberToObject(tot, "resp", d->total[0]);
    cJSON_AddNumberToObject(tot, "can", d->total[1]);
    cJSON_AddNumberToObject(tot, "err", d->total[2]);
    cJSON_AddNumberToObject(tot, "other", d->total[3]);
    cJSON_AddNumberToObject(root, "dropped_slots", d->dropped_slots);

    char hex[3 * 32 + 1];
    char idh[8];
    cJSON *by = cJSON_AddArrayToObject(root, "by_id");
    for (uint32_t i = 0; i < d->slot_count; i++) {
        cJSON *it = cJSON_CreateObject();
        cJSON_AddStringToObject(it, "ch", honda_ble_can_channel_name(d->slots[i].ch));
        snprintf(idh, sizeof(idh), "0x%03X", d->slots[i].can_id);
        cJSON_AddStringToObject(it, "id_hex", idh);
        cJSON_AddNumberToObject(it, "count", d->slots[i].count);
        cJSON_AddNumberToObject(it, "last_len", d->slots[i].last_len);
        cJSON_AddNumberToObject(it, "last_ms", (double)d->slots[i].last_ts_ms);
        hex_json(hex, sizeof(hex), d->slots[i].raw, d->slots[i].raw_len);
        cJSON_AddStringToObject(it, "last_hex", hex);
        cJSON_AddItemToArray(by, it);
    }
    cJSON *rec = cJSON_AddArrayToObject(root, "recent");
    for (uint32_t i = 0; i < d->recent_count; i++) {
        cJSON *it = cJSON_CreateObject();
        cJSON_AddNumberToObject(it, "ms", (double)d->recent[i].ts_ms);
        cJSON_AddStringToObject(it, "ch", honda_ble_can_channel_name(d->recent[i].ch));
        cJSON_AddNumberToObject(it, "handle", d->recent[i].handle);
        cJSON_AddNumberToObject(it, "len", d->recent[i].len);
        snprintf(idh, sizeof(idh), "0x%03X", d->recent[i].can_id);
        cJSON_AddStringToObject(it, "id_hex", idh);
        hex_json(hex, sizeof(hex), d->recent[i].raw, d->recent[i].raw_len);
        cJSON_AddStringToObject(it, "hex", hex);
        cJSON_AddItemToArray(rec, it);
    }
    free(d);
    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, out ? out : "{}");
    free(out);
    return ESP_OK;
}

static esp_err_t handle_events(httpd_req_t *req)
{
    event_log_entry_t *arr = malloc(sizeof(event_log_entry_t) * EVENT_LOG_CAP);
    if (!arr) { httpd_resp_send_500(req); return ESP_OK; }
    size_t n = event_log_copy(arr, EVENT_LOG_CAP);
    cJSON *root = cJSON_CreateArray();
    for (size_t i = 0; i < n; i++) {
        cJSON *it = cJSON_CreateObject();
        cJSON_AddStringToObject(it, "ts", arr[i].ts);
        cJSON_AddStringToObject(it, "tag", arr[i].cat);
        cJSON_AddStringToObject(it, "msg", arr[i].msg);
        cJSON_AddItemToArray(root, it);
    }
    free(arr);
    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, out);
    free(out);
    return ESP_OK;
}

static esp_err_t handle_wifi_add(httpd_req_t *req)
{
    if (!check_basic_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    if (!j) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad JSON"); return ESP_OK; }
    const char *ssid = cJSON_GetStringValue(cJSON_GetObjectItem(j, "ssid"));
    const char *pass = cJSON_GetStringValue(cJSON_GetObjectItem(j, "password"));
    if (!ssid || ssid[0] == '\0') { cJSON_Delete(j); httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "SSID required"); return ESP_OK; }

    cJSON *pj = cJSON_GetObjectItem(j, "priority");
    uint8_t prio = (cJSON_IsNumber(pj) && pj->valueint >= 0 && pj->valueint < APP_MAX_WIFI_NETS)
                       ? (uint8_t)pj->valueint : 0xFF; /* 0xFF = append at end */
    char ssid_copy[APP_SSID_MAX_LEN + 1];
    strlcpy(ssid_copy, ssid, sizeof(ssid_copy));
    char pass_copy[APP_PASS_MAX_LEN + 1];
    strlcpy(pass_copy, pass ? pass : "", sizeof(pass_copy));
    cJSON_Delete(j);

    esp_err_t err = app_config_upsert_wifi(ssid_copy, pass_copy, prio);
    if (err != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, err == ESP_ERR_NO_MEM ? "WiFi list full" : "Save failed");
        return ESP_OK;
    }
    event_log_add("CFG", "Saved WiFi SSID %s", ssid_copy);

    bridge_state_t bs;
    bridge_state_snapshot(&bs);
    httpd_resp_sendstr(req, "{\"ok\":true}");
    /* Keep the active STA session when already connected; only (re)connect when
       we are in fallback AP mode, after the response has gone out. */
    if (!bs.wifi_connected) {
        wifi_mgr_schedule_reconnect(400);
    }
    return ESP_OK;
}

static esp_err_t handle_wifi_del(httpd_req_t *req)
{
    if (!check_basic_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    if (!j) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad JSON"); return ESP_OK; }
    const char *ssid = cJSON_GetStringValue(cJSON_GetObjectItem(j, "ssid"));
    char ssid_copy[APP_SSID_MAX_LEN + 1] = "";
    if (ssid) strlcpy(ssid_copy, ssid, sizeof(ssid_copy));
    cJSON_Delete(j);

    bool drop = false;
    if (ssid_copy[0]) {
        bridge_state_t bs;
        bridge_state_snapshot(&bs);
        drop = bs.wifi_connected && strcmp(bs.wifi_ssid, ssid_copy) == 0;
        app_config_delete_wifi(ssid_copy);
        event_log_add("CFG", "Removed WiFi SSID %s", ssid_copy);
    }
    httpd_resp_sendstr(req, "{\"ok\":true}");
    if (drop) wifi_mgr_schedule_reconnect(400);
    return ESP_OK;
}

static esp_err_t handle_wifi_move(httpd_req_t *req)
{
    if (!check_basic_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    if (!j) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad JSON"); return ESP_OK; }
    const char *ssid = cJSON_GetStringValue(cJSON_GetObjectItem(j, "ssid"));
    cJSON *dj = cJSON_GetObjectItem(j, "dir");
    char ssid_copy[APP_SSID_MAX_LEN + 1] = "";
    if (ssid) strlcpy(ssid_copy, ssid, sizeof(ssid_copy));
    int dir = cJSON_IsNumber(dj) ? dj->valueint : 0;
    cJSON_Delete(j);
    if (!ssid_copy[0] || dir == 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "ssid and dir (-1|+1) required");
        return ESP_OK;
    }
    esp_err_t err = app_config_move_wifi(ssid_copy, dir);
    if (err != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "SSID not found");
        return ESP_OK;
    }
    event_log_add("CFG", "WiFi priority: moved %s %s", ssid_copy, dir < 0 ? "up" : "down");
    httpd_resp_sendstr(req, "{\"ok\":true}");
    return ESP_OK;
}

static esp_err_t handle_wifi_reconnect(httpd_req_t *req)
{
    if (!check_basic_auth(req)) return ESP_OK;
    event_log_add("WIFI", "Manual reconnect / priority check requested");
    httpd_resp_sendstr(req, "{\"ok\":true}");
    wifi_mgr_request_priority_check();
    return ESP_OK;
}

static esp_err_t handle_ble_password(httpd_req_t *req)
{
    if (!check_basic_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    const char *pwd = NULL;
    char pwd_copy[APP_GEN_PASS_MAX + 1] = "";
    bool have_pwd = false;
    if (j) {
        cJSON *p = cJSON_GetObjectItem(j, "password");
        pwd = cJSON_GetStringValue(p);
        if (pwd) {
            have_pwd = true;
            strlcpy(pwd_copy, pwd, sizeof(pwd_copy));
        }
        cJSON_Delete(j);
    }
    /* omitted/null password -> keep stored code; "" -> use 00000000 */
    esp_err_t err = app_config_update_gen_password(have_pwd ? pwd_copy : NULL);
    if (err != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No generator paired");
        return ESP_OK;
    }
    event_log_add("CFG", "Updated BT password / retrying auth");
    honda_ble_trigger_reconnect();
    httpd_resp_sendstr(req, "{\"ok\":true}");
    return ESP_OK;
}

static esp_err_t handle_ble_scan(httpd_req_t *req)
{
    if (!check_basic_auth(req)) return ESP_OK;
    honda_ble_start_ui_scan();
    httpd_resp_sendstr(req, "{\"ok\":true}");
    return ESP_OK;
}

static esp_err_t handle_ble_pair(httpd_req_t *req)
{
    if (!check_basic_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    if (!j) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad JSON"); return ESP_OK; }
    const char *mac = cJSON_GetStringValue(cJSON_GetObjectItem(j, "mac"));
    const char *name = cJSON_GetStringValue(cJSON_GetObjectItem(j, "name"));
    const char *pwd = cJSON_GetStringValue(cJSON_GetObjectItem(j, "password"));
    int addr_type = cJSON_GetObjectItem(j, "addr_type") ? cJSON_GetObjectItem(j, "addr_type")->valueint : 0;

    unsigned int b[6];
    if (!mac || sscanf(mac, "%x:%x:%x:%x:%x:%x", &b[5], &b[4], &b[3], &b[2], &b[1], &b[0]) != 6) {
        cJSON_Delete(j);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid MAC");
        return ESP_OK;
    }
    uint8_t mac_b[6];
    for (int i = 0; i < 6; i++) mac_b[i] = (uint8_t)b[i];
    char name_copy[APP_GEN_NAME_MAX + 1];
    strlcpy(name_copy, (name && name[0]) ? name : "EU3200i", sizeof(name_copy));
    char mac_copy[24];
    strlcpy(mac_copy, mac, sizeof(mac_copy));
    app_config_set_generator(mac_b, (uint8_t)addr_type, name, pwd);
    cJSON_Delete(j);
    event_log_add("CFG", "Paired generator %s (%s, addr_type=%d)", name_copy, mac_copy, addr_type);
    honda_ble_trigger_reconnect();
    httpd_resp_sendstr(req, "{\"ok\":true}");
    return ESP_OK;
}

#if CONFIG_BRIDGE_NET_USB_NIC
static bool forget_client_on_usb_subnet(httpd_req_t *req)
{
    struct sockaddr_storage ss;
    socklen_t sl = sizeof(ss);
    int fd = httpd_req_to_sockfd(req);
    if (fd < 0 || getpeername(fd, (struct sockaddr *)&ss, &sl) != 0) return false;
    uint32_t ip = 0;
    if (ss.ss_family == AF_INET) {
        ip = ntohl(((struct sockaddr_in *)&ss)->sin_addr.s_addr);
    } else if (ss.ss_family == AF_INET6) {
        const uint8_t *a = ((struct sockaddr_in6 *)&ss)->sin6_addr.s6_addr;
        static const uint8_t mapped[12] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xff, 0xff };
        if (memcmp(a, mapped, sizeof(mapped)) != 0) return false;
        ip = ((uint32_t)a[12] << 24) | ((uint32_t)a[13] << 16) | ((uint32_t)a[14] << 8) | a[15];
    } else {
        return false;
    }
    return (ip & 0xFFFFFF00u) == ((172u << 24) | (25u << 16) | (25u << 8));
}

#endif

static esp_err_t handle_gen_forget(httpd_req_t *req)
{
    if (!check_basic_auth(req)) return ESP_OK;
#if CONFIG_BRIDGE_NET_USB_NIC
    if (!forget_client_on_usb_subnet(req)) {
        httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Forbidden");
        return ESP_OK;
    }
#endif
    int rc = honda_ble_forget();
    if (rc != 0) {
        event_log_add("CFG", "Forget generator failed rc=%d", rc);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Forget generator failed");
        return ESP_OK;
    }
    httpd_resp_sendstr(req, "{\"ok\":true,\"rebooting\":true}");
    return ESP_OK;
}

static esp_err_t handle_gen_stop(httpd_req_t *req)
{
    if (!check_basic_auth(req)) return ESP_OK;
    bridge_state_t bs;
    bridge_state_snapshot(&bs);
    if (!bs.honda_connected || !bs.engine_running) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Generator not running");
        return ESP_OK;
    }
    honda_ble_request_stop("WebUI");
    httpd_resp_sendstr(req, "{\"ok\":true}");
    return ESP_OK;
}

static esp_err_t handle_oil_reset(httpd_req_t *req)
{
    if (!check_basic_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    app_config_t cfg;
    app_config_get(&cfg);
    bridge_state_t bs;
    bridge_state_snapshot(&bs);
    uint32_t hours = bs.runtime_hours > 0 ? bs.runtime_hours : cfg.gen.last_runtime_hours;
    uint16_t iv = cfg.oil.interval_hours;
    if (j && cJSON_GetObjectItem(j, "interval_h")) iv = (uint16_t)cJSON_GetObjectItem(j, "interval_h")->valueint;
    if (j) cJSON_Delete(j);
    app_config_reset_oil(hours, iv);
    app_config_get(&cfg);
    bridge_state_recompute_warnings();
    event_log_add("OIL", "Oil counter reset at %u h (interval %u h)", (unsigned)hours, (unsigned)cfg.oil.interval_hours);
    httpd_resp_sendstr(req, "{\"ok\":true}");
    return ESP_OK;
}

static esp_err_t handle_storage_cfg(httpd_req_t *req)
{
    if (!check_basic_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    if (!j) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad JSON"); return ESP_OK; }
    app_config_t cfg;
    app_config_get(&cfg);
    cJSON *en = cJSON_GetObjectItem(j, "enabled");
    cJSON *im = cJSON_GetObjectItem(j, "idle_min");
    cJSON *wm = cJSON_GetObjectItem(j, "wake_min");
    bool en_v = cJSON_IsBool(en) ? cJSON_IsTrue(en) : cfg.storage.enabled;
    uint16_t im_v = cJSON_IsNumber(im) ? (uint16_t)im->valueint : cfg.storage.idle_min;
    uint16_t wm_v = cJSON_IsNumber(wm) ? (uint16_t)wm->valueint : cfg.storage.wake_min;
    cJSON_Delete(j);
    app_config_set_storage(en_v, im_v, wm_v, wm_v);
    app_config_get(&cfg);
    event_log_add("CFG", "Storage mode: %s, idle=%um, wake=%um",
                  cfg.storage.enabled ? "ON" : "OFF", cfg.storage.idle_min, cfg.storage.wake_min);
    char resp[96];
    snprintf(resp, sizeof(resp), "{\"ok\":true,\"enabled\":%s,\"idle_min\":%u,\"wake_min\":%u}",
             cfg.storage.enabled ? "true" : "false", cfg.storage.idle_min, cfg.storage.wake_min);
    httpd_resp_sendstr(req, resp);
    return ESP_OK;
}

static esp_err_t handle_ota(httpd_req_t *req)
{
    if (!check_basic_auth(req)) return ESP_OK;
    if (req->content_len <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty firmware");
        return ESP_OK;
    }
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No OTA partition");
        return ESP_OK;
    }
    bridge_state_lock();
    bridge_state_ptr()->ota_in_progress = true;
    bridge_state_unlock();
    event_log_add("OTA", "Starting OTA (%d bytes -> %s)", req->content_len, part->label);

    esp_ota_handle_t oh = 0;
    esp_err_t err = esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &oh);
    if (err != ESP_OK) {
        bridge_state_lock(); bridge_state_ptr()->ota_in_progress = false; bridge_state_unlock();
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota_begin failed");
        return ESP_OK;
    }

    uint8_t *buf = malloc(4096);
    if (!buf) {
        esp_ota_abort(oh);
        bridge_state_lock(); bridge_state_ptr()->ota_in_progress = false; bridge_state_unlock();
        httpd_resp_send_500(req);
        return ESP_OK;
    }

    int rem = req->content_len;
    int timeouts = 0;
    while (rem > 0) {
        int r = httpd_req_recv(req, (char *)buf, rem > 4096 ? 4096 : rem);
        if (r <= 0) {
            /* Give up after 3 timeouts in a row so a stalled upload can't hold the server. */
            if (r == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < 3) continue;
            err = ESP_FAIL;
            break;
        }
        timeouts = 0;
        err = esp_ota_write(oh, buf, r);
        if (err != ESP_OK) break;
        rem -= r;
    }
    free(buf);

    if (err == ESP_OK) err = esp_ota_end(oh);
    else esp_ota_abort(oh);

    if (err == ESP_OK) err = esp_ota_set_boot_partition(part);
    bridge_state_lock();
    bridge_state_ptr()->ota_in_progress = false;
    bridge_state_unlock();

    if (err != ESP_OK) {
        event_log_add("OTA", "OTA failed (0x%x)", err);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OTA failed");
        return ESP_OK;
    }

    event_log_add("OTA", "OTA succeeded; rebooting");
    httpd_resp_sendstr(req, "{\"ok\":true,\"rebooting\":true}");
    vTaskDelay(pdMS_TO_TICKS(800));
    esp_restart();
    return ESP_OK;
}

static esp_err_t handle_admin_pass(httpd_req_t *req)
{
    if (!check_basic_auth(req)) return ESP_OK;
    cJSON *j = read_json_body(req);
    if (!j) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad JSON"); return ESP_OK; }
    const char *np = cJSON_GetStringValue(cJSON_GetObjectItem(j, "password"));
    if (!np || strlen(np) < 4) {
        cJSON_Delete(j);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Password must be at least 4 characters");
        return ESP_OK;
    }
    esp_err_t err = app_config_set_admin_pass(np);
    cJSON_Delete(j);
    if (err != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Save failed");
        return ESP_OK;
    }
    httpd_resp_sendstr(req, "{\"ok\":true}");
    return ESP_OK;
}

static const char INDEX_HTML[] =
"<!doctype html><html><head><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
"<title>Honda-Victron Bridge</title>"
"<style>body{font-family:system-ui,sans-serif;background:#111;color:#eee;max-width:720px;margin:16px auto;padding:0 12px}"
".card{background:#1d1d22;border-radius:10px;padding:14px;margin-bottom:12px}"
"h1{font-size:20px;margin:0 0 10px}h2{font-size:15px;margin:0 0 8px;color:#9cf}"
".grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}.k{color:#999;font-size:12px}.v{font-size:18px;font-weight:600}"
"input,button{padding:7px 10px;border-radius:6px;border:1px solid #444;background:#26262c;color:#eee;margin:3px 2px}"
"button{background:#2d6cdf;border:none;cursor:pointer}button.red{background:#b83232}button.sec{background:#444}"
".warn{background:#523300;color:#ffd27d;padding:6px 10px;border-radius:6px;margin-top:6px;font-size:13px}"
".fault{background:#5a1414;color:#ffb3b3;padding:6px 10px;border-radius:6px;margin-top:6px;font-size:14px;font-weight:600}"
"table{border-collapse:collapse;width:100%;font-size:13px}td,th{padding:4px 6px;border-bottom:1px solid #333;text-align:left}tr.od td{color:#ffb3b3;font-weight:600}"
"pre{background:#131317;padding:8px;border-radius:6px;max-height:220px;overflow:auto;font-size:12px;white-space:pre-wrap}"
".tabs{display:flex;gap:4px;margin:0 0 12px;position:sticky;top:0;background:#111;padding:6px 0;z-index:5}"
".tabs button{flex:1;background:#26262c;color:#bbb;margin:0;padding:9px 4px;font-size:14px;border-radius:8px}"
".tabs button.on{background:#2d6cdf;color:#fff;font-weight:600}"
".badge{display:inline-block;min-width:16px;padding:0 5px;margin-left:4px;border-radius:9px;background:#b83232;color:#fff;font-size:11px;line-height:17px}"
".tab{display:none}.tab.on{display:block}"
"@media(max-width:420px){.tabs button{font-size:13px}input{max-width:100%;box-sizing:border-box}}"
".ok{color:#7d7}"
"</style></head><body><h1>Honda EU3200i &rarr; Victron GX</h1><div class=k id=fw_hdr></div>"
"<nav class=tabs>"
"<button id=tb_status class=on onclick=\"showTab('status')\">Status<span class=badge id=bd_alerts style=display:none></span></button>"
"<button id=tb_maint onclick=\"showTab('maint')\">Maintenance<span class=badge id=bd_maint style='display:none;background:#b06a00'></span></button>"
"<button id=tb_settings onclick=\"showTab('settings')\">Settings</button>"
"<button id=tb_logs onclick=\"showTab('logs')\">Logs</button></nav>"
"<div class='tab on' id=tab_status>"
"<div class=card><h2>Live Status</h2><div class=grid id=st>Loading...</div><div id=warns></div>"
"<div style='margin-top:8px'><button onclick='setEco(true)'>Eco ON</button> <button class=sec onclick='setEco(false)'>Regular</button> "
"<button class=red onclick='stopGen()'>Stop Generator</button></div></div>"
"<div class=card id=alert_card><h2>Generator Alerts</h2><div id=alerts></div></div>"
"</div>"
"<div class=tab id=tab_maint>"
"<div class=card><h2>Oil Change Counter</h2><div id=oil></div>"
"<input id=oil_iv type=number min=10 max=500 value=100 style='width:80px'> h interval "
"<button onclick='oilReset()'>Reset Oil Counter</button></div>"
"<div class=card><h2>Maintenance</h2><div class=k id=maint_info></div><div id=maint style='overflow-x:auto'></div>"
"<div class=k>Intervals follow the EU3200i manual (hours or calendar, whichever comes first). Calendar tracking starts once the clock syncs over WiFi. Dealer items are marked (D).</div></div>"
"</div>"
"<div class=tab id=tab_settings>"
"<div class=card><h2>Bluetooth Generator</h2><div id=gen_info></div>"
"<button onclick='bleScan()'>Scan BLE (10s)</button><div id=scan_list></div>"
"<input id=g_mac placeholder='MAC AA:BB:CC:DD:EE:FF'><input id=g_name placeholder='Name'>"
"<input id=g_pwd placeholder='8-char BT code (00000000)'><input id=g_addr type=hidden value=0>"
"<button onclick='blePair()'>Save &amp; Pair</button>"
"<div style='margin-top:6px'><input id=g_retry_pwd placeholder='New BT code (blank = keep current)'>"
"<button class=sec id=btn_retry onclick='bleRetry()'>Update Code &amp; Retry</button></div>"
"<div style='margin-top:6px'><button class=sec onclick='bleForget()'>Forget generator</button><span id=forget_msg></span></div></div>"
"<div class=card><h2>WiFi Priority List</h2><div id=wifi_list></div>"
"<input id=w_ssid placeholder='SSID'><input id=w_pass type=password placeholder='Password'>"
"<button onclick='wifiAdd()'>Add / Update</button> "
"<button class=sec onclick='wifiReconnect()'>Reconnect WiFi</button>"
"<div class=k>Top = highest priority. Use the arrows to reorder.</div></div>"
"<div class=card><h2>Storage Mode (Deep Sleep)</h2>"
"<div>Storage mode: <b id=st_state>...</b></div>"
"<label><input type=checkbox id=st_en> Enabled</label> "
"No-Honda idle (min): <input id=st_idle type=number min=5 max=1440 style='width:70px'> "
"Wake BLE scan (min): <input id=st_wake type=number min=1 max=60 style='width:60px'> "
"<button onclick='saveStorage()'>Save</button> <span id=st_save class=k></span><div class=k id=st_info></div></div>"
"<div class=card><h2>Firmware OTA Update</h2><div class=k id=fw_info></div>"
"<input id=ota_file type=file accept='.bin'><button onclick='doOta()'>Upload &amp; Flash</button>"
"<div class=k id=ota_st></div></div>"
"<div class=card><h2>Admin Password</h2><input id=a_pass type=password placeholder='New admin pass'>"
"<button onclick='setPass()'>Change</button></div>"
"</div>"
"<div class=tab id=tab_logs>"
"<div class=card><h2>Event Log</h2><button class=sec onclick='refresh()'>Refresh</button><pre id=evlog>Loading...</pre></div>"
"</div>"
"<script>"
"function showTab(t){var n=['status','maint','settings','logs'];if(n.indexOf(t)<0)t='status';"
"n.forEach(function(x){document.getElementById('tab_'+x).className='tab'+(x==t?' on':'');document.getElementById('tb_'+x).className=(x==t?'on':'');});"
"try{localStorage.setItem('bridgeTab',t);}catch(e){}window.scrollTo(0,0);}"
"function setBadge(id,n){var b=document.getElementById(id);b.textContent=n;b.style.display=n>0?'':'none';}"
"async function api(p,b){var o=b?{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b)}:{};"
"var r=await fetch(p,o);if(!r.ok)alert(await r.text());return r.ok?r.json():null;}"
"var storageLoaded=false;var wifiNames=[];var scanItems=[];"
"function fwText(d){var f=d.firmware||{};return 'Firmware '+(f.version||'?')+' | built '+(f.built||'?')+' | '+(f.partition||'?')+' | '+(f.chip||'?')+' | '+(f.transport||'?');}"
"async function refresh(){var d=await api('/api/status');if(!d)return;"
"var fwt=fwText(d);document.getElementById('fw_hdr').textContent=fwt;document.getElementById('fw_info').textContent='Running: '+fwt;"
"document.getElementById('st').innerHTML="
"'<div><div class=k>Engine</div><div class=v>'+(d.engine_running?'RUNNING':'STOPPED')+'</div></div>'"
"+'<div><div class=k>Power</div><div class=v>'+d.power_w+' W ('+d.voltage_v+'V / '+d.current_a.toFixed(1)+'A)</div></div>'"
"+'<div><div class=k>Fuel</div><div class=v>'+((d.fuel_valid&&d.fuel_pct!==null&&d.fuel_pct<=100)?d.fuel_pct+'%':'N/A')+' ('+d.fuel_rem_min+'m)</div></div>'"
"+'<div><div class=k>Hours / Eco</div><div class=v>'+d.runtime_h+' h / '+(d.eco_mode?'ECO':'STD')+'</div></div>'"
"+'<div><div class=k>BLE</div><div class=v>'+d.ble_state+'</div><div class=k>'+d.ble_detail+'</div></div>'"
"+'<div><div class=k>WiFi / Modbus</div><div class=v>'+d.wifi_ip+'</div><div class=k>'+d.wifi_ssid+' ('+d.wifi_rssi+'dBm) | GX req: '+d.modbus_requests+' ('+d.last_gx_cmd+')</div></div>';"
"var w='';if(d.low_fuel_warn)w+='<div class=warn>WARNING: Low Fuel (&le;15%)</div>';"
"if(d.oil_due)w+='<div class=warn>WARNING: Oil Change Due</div>';"
"if(d.overload_warn)w+='<div class=warn>WARNING: Overload (&ge;2800W) -&gt; DSE 0x105D</div>';"
"document.getElementById('warns').innerHTML=w;renderAlerts(d);renderMaint(d);"
"document.getElementById('oil').innerHTML='Since last change: <b>'+d.oil_since_h+' h</b> | Remaining: <b>'+d.oil_rem_h+' h</b> (interval '+d.oil_interval_h+' h)';"
"if(!storageLoaded){document.getElementById('st_en').checked=d.storage.enabled;document.getElementById('st_idle').value=d.storage.idle_min;document.getElementById('st_wake').value=d.storage.wake_min;storageLoaded=true;}"
"document.getElementById('st_info').textContent='No Honda seen for '+Math.floor(d.storage.no_honda_s/60)+' min (threshold '+d.storage.idle_min+' min)';"
"var ss=document.getElementById('st_state');ss.textContent=d.storage.enabled?'ON':'OFF';ss.style.color=d.storage.enabled?'#7d7':'#f99';"
"document.getElementById('gen_info').innerHTML='Paired: <b>'+eh(d.paired_name||'None')+'</b> ('+(d.paired_mac||'-')+') ';"
"document.getElementById('scan_list').innerHTML=(d.scan_items||[]).map(function(x,i){scanItems[i]=x;return '<div>'+eh(x.name||'(no name)')+' '+x.mac+' ('+x.rssi+'dBm) <button class=sec onclick=\"pickScan('+i+')\">Use</button></div>';}).join('');"
"function eh(s){return String(s).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/\"/g,'&quot;');}"
"wifiNames=d.wifi_list||[];"
"document.getElementById('wifi_list').innerHTML=wifiNames.map(function(s,i,a){return '<div>'+(i+1)+'. '+eh(s)+' <button class=sec '+(i==0?'disabled ':'')+'onclick=\"wifiMove('+i+',-1)\">&#8593;</button> <button class=sec '+(i==a.length-1?'disabled ':'')+'onclick=\"wifiMove('+i+',1)\">&#8595;</button> <button class=sec onclick=\"wifiDel('+i+')\">Remove</button></div>';}).join('');"
"document.getElementById('btn_retry').disabled=!d.paired;"
"var ev=await api('/api/events');if(ev)document.getElementById('evlog').textContent=ev.slice().reverse().map(function(e){return '['+e.ts+'] ['+e.tag+'] '+e.msg;}).join('\\n');}"
"function pickScan(i){var x=scanItems[i]||{};g_mac.value=x.mac||'';g_name.value=x.name||'';g_addr.value=(x.addr_type===undefined?0:x.addr_type);}"
"async function bleScan(){await api('/api/ble/scan',{});}"
"async function blePair(){await api('/api/ble/pair',{mac:g_mac.value,name:g_name.value,password:g_pwd.value,addr_type:parseInt(g_addr.value)||0});refresh();}"
"async function bleForget(){if(!confirm('Forget the generator, its Bluetooth code and all BLE bonds? The bridge will restart.'))return;var r=await api('/api/gen/forget',{});if(r&&r.ok){g_mac.value='';g_name.value='';g_pwd.value='';g_retry_pwd.value='';g_addr.value=0;document.getElementById('forget_msg').textContent='Forgotten. Bridge restarting...';setTimeout(function(){location.reload();},8000);}}"
"async function bleRetry(){var p=g_retry_pwd.value;await api('/api/ble/password',p===''?{}:{password:p});g_retry_pwd.value='';refresh();}"
"async function wifiAdd(){await api('/api/wifi/add',{ssid:w_ssid.value,password:w_pass.value});w_pass.value='';refresh();}"
"async function wifiDel(i){await api('/api/wifi/del',{ssid:wifiNames[i]});refresh();}"
"async function wifiMove(i,d){await api('/api/wifi/move',{ssid:wifiNames[i],dir:d});refresh();}"
"async function wifiReconnect(){await api('/api/wifi/reconnect',{});}"
"function renderAlerts(d){var a=d.alerts||[];var h='';"
"if(!d.honda_connected)h='<div class=k>Generator not connected over Bluetooth.</div>';"
"else if(!a.length)h='<div style=\"color:#7d7\">No active alerts ('+(d.alerts_known||0)+' codes monitored).</div>';"
"a.forEach(function(x){h+='<div class='+(x.severity=='fault'?'fault':'warn')+'>'+(x.severity=='fault'?'FAULT ':'WARNING ')+x.code+' - '+x.name+' <span class=k>('+x.source+' '+x.can_id+(x.dse_alarm?' -> DSE '+x.dse_alarm+' '+x.dse_name:'')+')</span></div>';});"
"document.getElementById('alerts').innerHTML=h;setBadge('bd_alerts',a.length);}"
"function renderMaint(d){var m=d.maintenance||[];"
"document.getElementById('maint_info').textContent='Engine hours: '+d.runtime_h+' h | Overdue: '+(d.maint_overdue||0)+(d.clock_synced?'':' | Clock not synced: calendar intervals inactive');"
"var h='<table><tr><th>Item</th><th>Interval</th><th>Last done</th><th>Due in</th><th></th></tr>';"
"m.forEach(function(x){var iv=[];if(x.interval_h)iv.push(x.interval_h+' h');if(x.interval_days)iv.push(Math.round(x.interval_days/30.4)+' mo');"
"var due=[];if(x.one_time&&x.done)due.push('done');else{if(x.due_in_h!==null)due.push(x.due_in_h+' h');if(x.due_in_days!==null)due.push(x.due_in_days+' d');}"
"var ld=x.last_done_h+' h';if(x.last_done_epoch)ld+=' ('+new Date(x.last_done_epoch*1000).toLocaleDateString()+')';"
"h+='<tr'+(x.overdue?' class=od':'')+'><td>'+x.name+(x.dealer?' (D)':'')+(x.overdue?' - OVERDUE':'')+'</td><td>'+iv.join(' / ')+'</td><td>'+ld+'</td><td>'+(due.join(' / ')||'-')+'</td>'"
"+'<td><button class=sec onclick=\"maintReset(\\''+x.id+'\\',\\''+x.name.replace(/'/g,'')+'\\')\">Reset</button></td></tr>';});"
"document.getElementById('maint').innerHTML=h+'</table>';setBadge('bd_maint',d.maint_overdue||0);}"
"async function maintReset(id,name){if(confirm('Mark \"'+name+'\" done now?')){await api('/api/maint/reset',{id:id});refresh();}}"
"async function setEco(on){if(confirm(on?'Turn Eco ON?':'Switch to Regular (Eco OFF)?')){await api('/api/eco',{eco:on});refresh();}}"
"async function stopGen(){if(confirm('Send BLE stop to Honda generator?'))await api('/api/gen/stop',{});}"
"async function oilReset(){await api('/api/oil/reset',{interval_h:parseInt(oil_iv.value)||100});refresh();}"
"async function saveStorage(){var m=document.getElementById('st_save');m.textContent='Saving...';m.style.color='';"
"var r=await api('/api/storage',{enabled:st_en.checked,idle_min:parseInt(st_idle.value)||120,wake_min:parseInt(st_wake.value)||5});"
"if(r&&r.ok){m.style.color='#7d7';m.textContent='Saved: storage mode '+(r.enabled?'ON':'OFF')+' (idle '+r.idle_min+' min, wake '+r.wake_min+' min)';storageLoaded=false;}"
"else{m.style.color='#f99';m.textContent='Save failed';}refresh();}"
"async function setPass(){await api('/api/admin/pass',{password:a_pass.value});a_pass.value='';}"
"async function doOta(){var f=ota_file.files[0];if(!f){alert('Choose .bin');return;}"
"ota_st.textContent='Uploading...';"
"try{var r=await fetch('/api/ota',{method:'POST',body:f});"
"ota_st.textContent=r.ok?'Flashed! Rebooting... Check the firmware version in the header after it comes back.':'Failed: '+await r.text();}"
"catch(e){ota_st.textContent='Failed: connection lost during upload ('+(e&&e.message?e.message:'network error')+'). The firmware was not confirmed; check the event log and firmware version after reconnecting.';}}"
"var t0='status';try{t0=(location.hash||'').slice(1)||localStorage.getItem('bridgeTab')||'status';}catch(e){}showTab(t0);refresh();setInterval(refresh,3000);</script></body></html>";

static esp_err_t handle_index(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_sendstr(req, INDEX_HTML);
}

esp_err_t web_portal_start(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 32;
    cfg.uri_match_fn = httpd_uri_match_wildcard;
    cfg.lru_purge_enable = true;
    cfg.max_open_sockets = 9;
    cfg.keep_alive_enable = true;
    cfg.stack_size = 6144;
    cfg.recv_wait_timeout = 30;
    httpd_handle_t srv = NULL;
    esp_err_t err = httpd_start(&srv, &cfg);
    if (err != ESP_OK) return err;

    const httpd_uri_t uris[] = {
        { "/", HTTP_GET, handle_index, NULL, false, false, NULL },
        { "/api/status", HTTP_GET, handle_status, NULL, false, false, NULL },
        { "/api/events", HTTP_GET, handle_events, NULL, false, false, NULL },
        { "/api/can_debug", HTTP_GET, handle_can_debug, NULL, false, false, NULL },
        { "/api/wifi/add", HTTP_POST, handle_wifi_add, NULL, false, false, NULL },
        { "/api/wifi/del", HTTP_POST, handle_wifi_del, NULL, false, false, NULL },
        { "/api/wifi/move", HTTP_POST, handle_wifi_move, NULL, false, false, NULL },
        { "/api/wifi/reconnect", HTTP_POST, handle_wifi_reconnect, NULL, false, false, NULL },
        { "/api/ble/password", HTTP_POST, handle_ble_password, NULL, false, false, NULL },
        { "/api/ble/scan", HTTP_POST, handle_ble_scan, NULL, false, false, NULL },
        { "/api/ble/pair", HTTP_POST, handle_ble_pair, NULL, false, false, NULL },
        { "/api/gen/forget", HTTP_POST, handle_gen_forget, NULL, false, false, NULL },
        { "/api/gen/stop", HTTP_POST, handle_gen_stop, NULL, false, false, NULL },
        { "/api/eco", HTTP_POST, handle_eco, NULL, false, false, NULL },
        { "/api/maint", HTTP_GET, handle_maint, NULL, false, false, NULL },
        { "/api/maint/reset", HTTP_POST, handle_maint_reset, NULL, false, false, NULL },
        { "/api/oil/reset", HTTP_POST, handle_oil_reset, NULL, false, false, NULL },
        { "/api/storage", HTTP_POST, handle_storage_cfg, NULL, false, false, NULL },
        { "/api/ota", HTTP_POST, handle_ota, NULL, false, false, NULL },
        { "/api/admin/pass", HTTP_POST, handle_admin_pass, NULL, false, false, NULL },
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        httpd_register_uri_handler(srv, &uris[i]);
    }
    shelly_rpc_register(srv);
    ESP_LOGI(TAG, "Web portal started on port 80");
    return ESP_OK;
}
