#include "shelly_rpc.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "cJSON.h"
#include "mdns.h"
#include "sdkconfig.h"
#include "lwip/sockets.h"

#include "bridge_state.h"
#include "event_log.h"
#include "honda_ble.h"

static const char *TAG = "shelly";

#define SHELLY_MODEL        "SNSW-102P16EU"   /* Shelly Plus 2PM model id */
#define SHELLY_APP          "Plus2PM"
#define SHELLY_FW_ID        "20230913-112003/1.0.0-g0000000"
#define SHELLY_VER          "1.0.0"
#define SHELLY_MAX_WS       3
#define SHELLY_MAX_FRAME    1024
#define SHELLY_NAME_LEN     32
#define SHELLY_POLL_MS      500

/* Shelly RPC error codes (Gen2+ API) */
#define RPC_ERR_NOT_FOUND   404
#define RPC_ERR_BAD_REQ     -103
#define RPC_ERR_BAD_ARGS    -105

static httpd_handle_t s_server;
static SemaphoreHandle_t s_mtx;
static uint8_t s_mac[6];
static char s_mac_hex[13];      /* AABBCCDDEEFF (device info "mac") */
static char s_mac_lower[13];    /* aabbccddeeff (id / hostname) */
static char s_dev_id[32];       /* shellyplus2pm-aabbccddeeff */
static char s_host[40];         /* shellyplus2pm-aabbccddeeff */
static char s_names[2][SHELLY_NAME_LEN] = { "Honda Eco", "Honda Stop" };
static int s_ws_fds[SHELLY_MAX_WS];
static int s_ws_count;
static bool s_last_eco;
static bool s_mdns_ok;
static bool s_mdns_sta_up;
static bool s_mdns_logged;
static volatile bool s_mdns_got_ip_once;
static volatile bool s_mdns_reannounce;

/* ---------------------------------------------------------------- identity */

static void shelly_identity_init(void)
{
    if (esp_read_mac(s_mac, ESP_MAC_WIFI_STA) != ESP_OK) memset(s_mac, 0, sizeof(s_mac));
    snprintf(s_mac_hex, sizeof(s_mac_hex), "%02X%02X%02X%02X%02X%02X",
             s_mac[0], s_mac[1], s_mac[2], s_mac[3], s_mac[4], s_mac[5]);
    snprintf(s_mac_lower, sizeof(s_mac_lower), "%02x%02x%02x%02x%02x%02x",
             s_mac[0], s_mac[1], s_mac[2], s_mac[3], s_mac[4], s_mac[5]);
    /* dbus-shelly mDNS filter: ^shelly[\d\w\-]+-[0-9a-f]{12}\._shelly\._tcp\.local\.$
     * and serial = server hostname label after the last '-'. */
    snprintf(s_dev_id, sizeof(s_dev_id), "shellyplus2pm-%s", s_mac_lower);
    strlcpy(s_host, s_dev_id, sizeof(s_host));
}

/* ---------------------------------------------------------------- state */

static void shelly_snapshot(bool *eco, bool *running)
{
    bridge_state_t bs;
    bridge_state_snapshot(&bs);
    *eco = bs.honda_connected && bs.eco_mode;
    *running = bs.honda_connected && bs.engine_running;
}

/* switch:0 = Eco (live), switch:1 = Stop (momentary, always reported off). */
static bool switch_output(int id, bool eco)
{
    return id == 0 ? eco : false;
}

static cJSON *device_info_json(bool for_http_shelly)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "name", "Honda EU3200i Bridge");
    cJSON_AddStringToObject(o, "id", s_dev_id);
    cJSON_AddStringToObject(o, "mac", s_mac_hex);
    cJSON_AddNumberToObject(o, "slot", 0);
    cJSON_AddStringToObject(o, "model", SHELLY_MODEL);
    cJSON_AddNumberToObject(o, "gen", 2);
    cJSON_AddStringToObject(o, "fw_id", SHELLY_FW_ID);
    cJSON_AddStringToObject(o, "ver", SHELLY_VER);
    cJSON_AddStringToObject(o, "app", SHELLY_APP);
    if (for_http_shelly) cJSON_AddBoolToObject(o, "auth", false);
    cJSON_AddBoolToObject(o, "auth_en", false);
    cJSON_AddStringToObject(o, "auth_domain", s_dev_id);
    if (!for_http_shelly) cJSON_AddStringToObject(o, "profile", "switch");
    return o;
}

static cJSON *switch_status_json(int id, bool eco)
{
    /* No "aenergy": dbus-shelly treats a switch with aenergy as an energy meter. */
    cJSON *o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "id", id);
    cJSON_AddStringToObject(o, "source", "init");
    cJSON_AddBoolToObject(o, "output", switch_output(id, eco));
    return o;
}

static cJSON *switch_config_json(int id)
{
    cJSON *o = cJSON_CreateObject();
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    cJSON_AddNumberToObject(o, "id", id);
    cJSON_AddStringToObject(o, "name", s_names[id]);
    xSemaphoreGive(s_mtx);
    cJSON_AddStringToObject(o, "in_mode", "follow");
    cJSON_AddStringToObject(o, "initial_state", "off");
    cJSON_AddBoolToObject(o, "auto_on", false);
    cJSON_AddNumberToObject(o, "auto_on_delay", 60);
    cJSON_AddBoolToObject(o, "auto_off", false);
    cJSON_AddNumberToObject(o, "auto_off_delay", 60);
    return o;
}

static cJSON *sys_status_json(void)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "mac", s_mac_hex);
    cJSON_AddNullToObject(o, "restart_required");
    cJSON_AddNumberToObject(o, "uptime", (double)(esp_timer_get_time() / 1000000));
    cJSON_AddNumberToObject(o, "ram_size", 0);
    cJSON_AddNumberToObject(o, "ram_free", 0);
    cJSON_AddNumberToObject(o, "fs_size", 0);
    cJSON_AddNumberToObject(o, "fs_free", 0);
    cJSON_AddNumberToObject(o, "cfg_rev", 1);
    return o;
}

static cJSON *sys_config_json(void)
{
    cJSON *o = cJSON_CreateObject();
    cJSON *dev = cJSON_AddObjectToObject(o, "device");
    cJSON_AddStringToObject(dev, "name", "Honda EU3200i Bridge");
    cJSON_AddStringToObject(dev, "mac", s_mac_hex);
    cJSON_AddStringToObject(dev, "fw_id", SHELLY_FW_ID);
    cJSON_AddBoolToObject(dev, "discoverable", true);
    cJSON_AddBoolToObject(dev, "eco_mode", false);
    cJSON_AddStringToObject(dev, "profile", "switch");
    return o;
}

static cJSON *full_status_json(void)
{
    bool eco, running;
    shelly_snapshot(&eco, &running);
    cJSON *o = cJSON_CreateObject();
    cJSON_AddItemToObject(o, "sys", sys_status_json());
    cJSON_AddItemToObject(o, "switch:0", switch_status_json(0, eco));
    cJSON_AddItemToObject(o, "switch:1", switch_status_json(1, eco));
    return o;
}

static cJSON *full_config_json(void)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddItemToObject(o, "sys", sys_config_json());
    cJSON_AddItemToObject(o, "switch:0", switch_config_json(0));
    cJSON_AddItemToObject(o, "switch:1", switch_config_json(1));
    return o;
}

/* ---------------------------------------------------------------- notify */

typedef struct {
    int fd;
    char *payload;
} ws_send_t;

static void ws_send_work(void *arg)
{
    ws_send_t *w = arg;
    httpd_ws_frame_t f = {
        .final = true,
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)w->payload,
        .len = strlen(w->payload),
    };
    if (httpd_ws_send_frame_async(s_server, w->fd, &f) != ESP_OK) {
        ESP_LOGD(TAG, "ws send to fd %d failed", w->fd);
    }
    free(w->payload);
    free(w);
}

static void ws_forget(int fd)
{
    for (int i = 0; i < s_ws_count; i++) {
        if (s_ws_fds[i] == fd) {
            s_ws_fds[i] = s_ws_fds[--s_ws_count];
            return;
        }
    }
}

/* Drop tracked WS fds whose socket is gone. Caller holds s_mtx. */
static void ws_prune_locked(void)
{
    if (!s_server || s_ws_count == 0) return;
    size_t n = 16;
    int fds[16];
    if (httpd_get_client_list(s_server, &n, fds) != ESP_OK) return;
    for (int i = s_ws_count - 1; i >= 0; i--) {
        bool alive = false;
        for (size_t k = 0; k < n; k++) if (fds[k] == s_ws_fds[i]) { alive = true; break; }
        if (!alive) {
            ESP_LOGI(TAG, "WS client gone (fd %d)", s_ws_fds[i]);
            event_log_add("SHELLY", "GX/Shelly client disconnected");
            s_ws_fds[i] = s_ws_fds[--s_ws_count];
        }
    }
}

/* Broadcast a notification frame to all WS clients (copied per client). */
static void ws_broadcast(cJSON *frame)
{
    char *txt = cJSON_PrintUnformatted(frame);
    if (!txt) return;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    ws_prune_locked();
    for (int i = 0; i < s_ws_count; i++) {
        ws_send_t *w = calloc(1, sizeof(*w));
        if (!w) break;
        w->fd = s_ws_fds[i];
        w->payload = strdup(txt);
        if (!w->payload || httpd_queue_work(s_server, ws_send_work, w) != ESP_OK) {
            free(w->payload);
            free(w);
        }
    }
    xSemaphoreGive(s_mtx);
    free(txt);
}

static void notify_switch(int id, bool eco)
{
    cJSON *f = cJSON_CreateObject();
    cJSON_AddStringToObject(f, "src", s_dev_id);
    cJSON_AddStringToObject(f, "dst", "unknown");
    cJSON_AddStringToObject(f, "method", "NotifyStatus");
    cJSON *p = cJSON_AddObjectToObject(f, "params");
    cJSON_AddNumberToObject(p, "ts", (double)time(NULL));
    char key[12];
    snprintf(key, sizeof(key), "switch:%d", id);
    cJSON *sw = switch_status_json(id, eco);
    cJSON_AddItemToObject(p, key, sw);
    ws_broadcast(f);
    cJSON_Delete(f);
}

/* ---------------------------------------------------------------- RPC */

static cJSON *rpc_error(cJSON *id, int code, const char *msg)
{
    cJSON *r = cJSON_CreateObject();
    if (id) cJSON_AddItemToObject(r, "id", cJSON_Duplicate(id, true));
    else cJSON_AddNullToObject(r, "id");
    cJSON_AddStringToObject(r, "src", s_dev_id);
    cJSON *e = cJSON_AddObjectToObject(r, "error");
    cJSON_AddNumberToObject(e, "code", code);
    cJSON_AddStringToObject(e, "message", msg);
    return r;
}

static cJSON *rpc_result(cJSON *id, cJSON *result)
{
    cJSON *r = cJSON_CreateObject();
    if (id) cJSON_AddItemToObject(r, "id", cJSON_Duplicate(id, true));
    else cJSON_AddNullToObject(r, "id");
    cJSON_AddStringToObject(r, "src", s_dev_id);
    cJSON_AddItemToObject(r, "result", result ? result : cJSON_CreateObject());
    return r;
}

static bool param_id(cJSON *params, int *id)
{
    cJSON *i = params ? cJSON_GetObjectItem(params, "id") : NULL;
    if (!cJSON_IsNumber(i)) return false;
    *id = i->valueint;
    return *id == 0 || *id == 1;
}

static bool param_bool(cJSON *v, bool *out)
{
    if (cJSON_IsBool(v)) { *out = cJSON_IsTrue(v); return true; }
    if (cJSON_IsNumber(v)) { *out = v->valueint != 0; return true; }
    return false;
}

static cJSON *components_json(cJSON *params)
{
    cJSON *dyn = params ? cJSON_GetObjectItem(params, "dynamic_only") : NULL;
    cJSON *off = params ? cJSON_GetObjectItem(params, "offset") : NULL;
    int offset = cJSON_IsNumber(off) ? off->valueint : 0;
    cJSON *res = cJSON_CreateObject();
    cJSON *arr = cJSON_AddArrayToObject(res, "components");
    int total = 0;
    if (!cJSON_IsTrue(dyn)) {
        /* Fixed components, in a stable order. */
        const char *keys[] = { "sys", "switch:0", "switch:1" };
        total = 3;
        cJSON *inc = params ? cJSON_GetObjectItem(params, "include") : NULL;
        bool want_status = false, want_config = false;
        if (cJSON_IsArray(inc)) {
            cJSON *it;
            cJSON_ArrayForEach(it, inc) {
                if (cJSON_IsString(it) && !strcmp(it->valuestring, "status")) want_status = true;
                if (cJSON_IsString(it) && !strcmp(it->valuestring, "config")) want_config = true;
            }
        }
        bool eco, running;
        shelly_snapshot(&eco, &running);
        for (int i = offset < 0 ? 0 : offset; i < total; i++) {
            cJSON *c = cJSON_CreateObject();
            cJSON_AddStringToObject(c, "key", keys[i]);
            if (want_status) {
                cJSON_AddItemToObject(c, "status", i == 0 ? sys_status_json() : switch_status_json(i - 1, eco));
            }
            if (want_config) {
                cJSON_AddItemToObject(c, "config", i == 0 ? sys_config_json() : switch_config_json(i - 1));
            }
            cJSON_AddItemToArray(arr, c);
        }
    }
    cJSON_AddNumberToObject(res, "cfg_rev", 1);
    cJSON_AddNumberToObject(res, "offset", offset);
    cJSON_AddNumberToObject(res, "total", total);
    return res;
}

static void handle_switch_set(int id, bool on)
{
    bool eco, running;
    shelly_snapshot(&eco, &running);
    if (id == 0) {
        if (!running) {
            event_log_add("SHELLY", "Eco %s ignored: generator not running", on ? "ON" : "OFF");
            notify_switch(0, eco);
            return;
        }
        if (on == eco) {
            event_log_add("SHELLY", "Eco already %s", on ? "ON" : "OFF (Regular)");
            return;
        }
        honda_ble_set_eco(on, "Shelly-GX");
        event_log_add("SHELLY", "Eco %s requested (Shelly-GX)", on ? "ON" : "OFF (Regular)");
        return;
    }
    /* switch:1 Honda Stop: momentary */
    if (on) {
        if (running) {
            honda_ble_request_stop("Shelly-GX");
            event_log_add("SHELLY", "Stop requested (Shelly-GX)");
        } else {
            event_log_add("SHELLY", "Stop ignored: generator not running");
        }
    }
    notify_switch(1, eco);
}

static bool method_changes_state(const char *method)
{
    return !strcasecmp(method, "Switch.Set") || !strcasecmp(method, "Switch.SetConfig");
}

#if CONFIG_BRIDGE_NET_USB_NIC
/* USB NIC builds: only the Cerbo on the USB subnet (172.25.25.0/24) may control. */
static bool client_on_usb_subnet(httpd_req_t *http)
{
    struct sockaddr_storage ss;
    socklen_t sl = sizeof(ss);
    int fd = httpd_req_to_sockfd(http);
    if (fd < 0 || getpeername(fd, (struct sockaddr *)&ss, &sl) != 0) return false;
    uint32_t ip = 0; /* host order */
    if (ss.ss_family == AF_INET) {
        ip = ntohl(((struct sockaddr_in *)&ss)->sin_addr.s_addr);
    } else if (ss.ss_family == AF_INET6) {
        /* httpd listens on a dual-stack IPv6 socket: IPv4 peers are v4-mapped. */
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

/* Returns a response object, or NULL for notifications (no id).
 * http: the HTTP request (peer address); get_form: Shelly HTTP GET /rpc/<Method> form. */
static cJSON *rpc_dispatch(cJSON *req, httpd_req_t *http, bool get_form)
{
    cJSON *id = cJSON_GetObjectItem(req, "id");
    cJSON *m = cJSON_GetObjectItem(req, "method");
    cJSON *params = cJSON_GetObjectItem(req, "params");
    if (!cJSON_IsString(m)) return rpc_error(id, RPC_ERR_BAD_REQ, "Missing method");
    const char *method = m->valuestring;
    if (!id) return NULL; /* notification */
    (void)http;

    if (method_changes_state(method)) {
        if (get_form) {
            return rpc_error(id, RPC_ERR_BAD_REQ, "Use POST or WebSocket for control");
        }
#if CONFIG_BRIDGE_NET_USB_NIC
        if (!client_on_usb_subnet(http)) {
            event_log_add("SHELLY", "Rejected %s from outside the USB subnet", method);
            return rpc_error(id, RPC_ERR_BAD_REQ, "Control only allowed from the USB link");
        }
#endif
    }

    if (!strcasecmp(method, "Shelly.GetDeviceInfo")) return rpc_result(id, device_info_json(false));
    if (!strcasecmp(method, "Shelly.GetStatus")) return rpc_result(id, full_status_json());
    if (!strcasecmp(method, "Shelly.GetConfig")) return rpc_result(id, full_config_json());
    if (!strcasecmp(method, "Shelly.GetComponents")) return rpc_result(id, components_json(params));
    if (!strcasecmp(method, "Shelly.ListMethods")) {
        static const char *methods[] = {
            "Shelly.GetDeviceInfo", "Shelly.GetStatus", "Shelly.GetConfig", "Shelly.GetComponents",
            "Shelly.ListMethods", "Sys.GetConfig", "Sys.GetStatus",
            "Switch.GetStatus", "Switch.GetConfig", "Switch.SetConfig", "Switch.Set",
        };
        cJSON *r = cJSON_CreateObject();
        cJSON *a = cJSON_AddArrayToObject(r, "methods");
        for (size_t i = 0; i < sizeof(methods) / sizeof(methods[0]); i++) {
            cJSON_AddItemToArray(a, cJSON_CreateString(methods[i]));
        }
        return rpc_result(id, r);
    }
    if (!strcasecmp(method, "Sys.GetConfig")) return rpc_result(id, sys_config_json());
    if (!strcasecmp(method, "Sys.GetStatus")) return rpc_result(id, sys_status_json());

    if (!strncasecmp(method, "Switch.", 7)) {
        int sid;
        if (!param_id(params, &sid)) return rpc_error(id, RPC_ERR_BAD_ARGS, "Invalid or missing id");
        const char *sub = method + 7;
        bool eco, running;
        if (!strcasecmp(sub, "GetStatus")) {
            shelly_snapshot(&eco, &running);
            return rpc_result(id, switch_status_json(sid, eco));
        }
        if (!strcasecmp(sub, "GetConfig")) return rpc_result(id, switch_config_json(sid));
        if (!strcasecmp(sub, "SetConfig")) {
            cJSON *cfg = cJSON_GetObjectItem(params, "config");
            cJSON *nm = cfg ? cJSON_GetObjectItem(cfg, "name") : NULL;
            cJSON *r = cJSON_CreateObject();
            cJSON_AddBoolToObject(r, "restart_required", false);
            if (cJSON_IsString(nm) && nm->valuestring[0]) {
                xSemaphoreTake(s_mtx, portMAX_DELAY);
                strlcpy(s_names[sid], nm->valuestring, SHELLY_NAME_LEN);
                xSemaphoreGive(s_mtx);
            }
            return rpc_result(id, r);
        }
        if (!strcasecmp(sub, "Set")) {
            bool on;
            if (!param_bool(cJSON_GetObjectItem(params, "on"), &on)) {
                return rpc_error(id, RPC_ERR_BAD_ARGS, "Missing on");
            }
            shelly_snapshot(&eco, &running);
            cJSON *r = cJSON_CreateObject();
            cJSON_AddBoolToObject(r, "was_on", switch_output(sid, eco));
            handle_switch_set(sid, on);
            return rpc_result(id, r);
        }
    }
    return rpc_error(id, RPC_ERR_NOT_FOUND, "No handler for method");
}

static char *rpc_handle_text(httpd_req_t *http, const char *txt)
{
    cJSON *req = cJSON_Parse(txt);
    cJSON *resp;
    if (!req) resp = rpc_error(NULL, RPC_ERR_BAD_REQ, "Invalid JSON");
    else {
        resp = rpc_dispatch(req, http, false);
    }
    char *out = resp ? cJSON_PrintUnformatted(resp) : NULL;
    if (resp) cJSON_Delete(resp);
    if (req) cJSON_Delete(req);
    return out;
}

/* ---------------------------------------------------------------- HTTP */

static esp_err_t send_json_str(httpd_req_t *req, char *s)
{
    httpd_resp_set_type(req, "application/json");
    esp_err_t e = httpd_resp_sendstr(req, s ? s : "{}");
    free(s);
    return e;
}

static esp_err_t handle_shelly_info(httpd_req_t *req)
{
    cJSON *o = device_info_json(true);
    char *s = cJSON_PrintUnformatted(o);
    cJSON_Delete(o);
    return send_json_str(req, s);
}

static esp_err_t handle_rpc_post(httpd_req_t *req)
{
    int len = req->content_len;
    if (len <= 0 || len > SHELLY_MAX_FRAME) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad length");
        return ESP_OK;
    }
    char *buf = malloc(len + 1);
    if (!buf) { httpd_resp_send_500(req); return ESP_OK; }
    int got = 0;
    while (got < len) {
        int r = httpd_req_recv(req, buf + got, len - got);
        if (r <= 0) { free(buf); return ESP_FAIL; }
        got += r;
    }
    buf[len] = '\0';
    char *out = rpc_handle_text(req, buf);
    free(buf);
    return send_json_str(req, out);
}

/* GET /rpc/<Method>?id=N&on=true  (Shelly HTTP RPC form) */
static esp_err_t handle_rpc_get(httpd_req_t *req)
{
    const char *uri = req->uri;
    if (!strncmp(uri, "/rpc/", 5) && uri[5] == '\0') uri = "/rpc";
    if (!strcmp(uri, "/rpc")) {
        /* Plain GET without upgrade: report device info. */
        return handle_shelly_info(req);
    }
    char method[48];
    strlcpy(method, uri + 5, sizeof(method));
    char *q = strchr(method, '?');
    if (q) *q = '\0';

    cJSON *frame = cJSON_CreateObject();
    cJSON_AddNumberToObject(frame, "id", 1);
    cJSON_AddStringToObject(frame, "method", method);
    cJSON *params = cJSON_AddObjectToObject(frame, "params");
    char qs[128];
    if (httpd_req_get_url_query_str(req, qs, sizeof(qs)) == ESP_OK) {
        char v[SHELLY_NAME_LEN];
        if (httpd_query_key_value(qs, "id", v, sizeof(v)) == ESP_OK) {
            cJSON_AddNumberToObject(params, "id", atoi(v));
        }
        if (httpd_query_key_value(qs, "on", v, sizeof(v)) == ESP_OK) {
            cJSON_AddBoolToObject(params, "on", !strcasecmp(v, "true") || !strcmp(v, "1"));
        }
        if (httpd_query_key_value(qs, "offset", v, sizeof(v)) == ESP_OK) {
            cJSON_AddNumberToObject(params, "offset", atoi(v));
        }
    }
    cJSON *resp = rpc_dispatch(frame, req, true);
    cJSON_Delete(frame);
    /* HTTP GET form returns the bare result (or error object), like a Shelly. */
    cJSON *body = NULL;
    int status_err = 0;
    if (resp) {
        cJSON *e = cJSON_GetObjectItem(resp, "error");
        if (e) { body = cJSON_Duplicate(e, true); status_err = 1; }
        else body = cJSON_Duplicate(cJSON_GetObjectItem(resp, "result"), true);
        cJSON_Delete(resp);
    }
    if (status_err) httpd_resp_set_status(req, "404 Not Found");
    char *s = body ? cJSON_PrintUnformatted(body) : NULL;
    if (body) cJSON_Delete(body);
    return send_json_str(req, s);
}

/* ---------------------------------------------------------------- WebSocket */

static void ws_track(int fd)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    ws_prune_locked();
    bool known = false;
    for (int i = 0; i < s_ws_count; i++) if (s_ws_fds[i] == fd) known = true;
    if (!known) {
        if (s_ws_count >= SHELLY_MAX_WS) {
            /* Replace the oldest tracked client. */
            memmove(&s_ws_fds[0], &s_ws_fds[1], sizeof(int) * (SHELLY_MAX_WS - 1));
            s_ws_count = SHELLY_MAX_WS - 1;
        }
        s_ws_fds[s_ws_count++] = fd;
        xSemaphoreGive(s_mtx);
        ESP_LOGI(TAG, "WS client connected (fd %d)", fd);
        event_log_add("SHELLY", "GX/Shelly client connected");
        return;
    }
    xSemaphoreGive(s_mtx);
}

static esp_err_t handle_ws(httpd_req_t *req)
{
    int fd = httpd_req_to_sockfd(req);
    if (req->method == HTTP_GET) {
        ws_track(fd);
        return ESP_OK;
    }
    httpd_ws_frame_t f;
    memset(&f, 0, sizeof(f));
    f.type = HTTPD_WS_TYPE_TEXT;
    esp_err_t ret = httpd_ws_recv_frame(req, &f, 0);
    if (ret != ESP_OK) return ret;
    if (f.len > SHELLY_MAX_FRAME) {
        ESP_LOGW(TAG, "WS frame too large (%u)", (unsigned)f.len);
        return ESP_FAIL;
    }
    uint8_t *buf = calloc(1, f.len + 1);
    if (!buf) return ESP_ERR_NO_MEM;
    if (f.len) {
        f.payload = buf;
        ret = httpd_ws_recv_frame(req, &f, f.len);
        if (ret != ESP_OK) { free(buf); return ret; }
    }
    if (f.type == HTTPD_WS_TYPE_PING) {
        httpd_ws_frame_t pong = { .final = true, .type = HTTPD_WS_TYPE_PONG, .payload = buf, .len = f.len };
        ret = httpd_ws_send_frame(req, &pong);
        free(buf);
        return ret;
    }
    if (f.type == HTTPD_WS_TYPE_CLOSE) {
        xSemaphoreTake(s_mtx, portMAX_DELAY);
        int before = s_ws_count;
        ws_forget(fd);
        int after = s_ws_count;
        xSemaphoreGive(s_mtx);
        if (before != after) event_log_add("SHELLY", "GX/Shelly client disconnected");
        free(buf);
        return ESP_OK;
    }
    if (f.type != HTTPD_WS_TYPE_TEXT) { free(buf); return ESP_OK; }

    ws_track(fd);
    char *out = rpc_handle_text(req, (const char *)buf);
    free(buf);
    if (out) {
        httpd_ws_frame_t r = { .final = true, .type = HTTPD_WS_TYPE_TEXT, .payload = (uint8_t *)out, .len = strlen(out) };
        ret = httpd_ws_send_frame(req, &r);
        free(out);
    }
    return ret;
}


#if CONFIG_BRIDGE_NET_USB_NIC
#define NET_IFKEY   "USB_NIC"
#define NET_NAME    "USB NIC"
#else
#define NET_IFKEY   "WIFI_STA_DEF"
#define NET_NAME    "WiFi"
#endif

/* Predefined STA handling only enables mDNS on events after mdns_init(), so drive it
 * from the WiFi state: enable when connected, disable when disconnected.
 * On the USB NIC transport the custom netif is registered with mDNS and enabled
 * once at start (bridge_state marks the link up). */
static void mdns_sync_sta(void)
{
    if (!s_mdns_ok) return;
    bridge_state_t bs;
    bridge_state_snapshot(&bs);
    bool up = bs.wifi_connected && !bs.ap_mode;
    if (up == s_mdns_sta_up) return;
    esp_netif_t *sta = esp_netif_get_handle_from_ifkey(NET_IFKEY);
    if (!sta) return;
    esp_err_t e = mdns_netif_action(sta, up ? MDNS_EVENT_ENABLE_IP4 : MDNS_EVENT_DISABLE_IP4);
    if (e == ESP_OK) s_mdns_sta_up = up;
    static int64_t last_log_ms = 0;
    int64_t now_log_ms = esp_timer_get_time() / 1000;
    if (!s_mdns_logged || (e != ESP_OK && now_log_ms - last_log_ms >= 60000)) {
        s_mdns_logged = true;
        last_log_ms = now_log_ms;
        event_log_add("SHELLY", "mDNS %s on %s: %s", up ? "enable" : "disable", NET_NAME, esp_err_to_name(e));
    }
}

/* Track STA IP acquisitions so a reconnect can trigger an mDNS re-announce. */
static void shelly_ip_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)base; (void)id; (void)data;
    if (s_mdns_got_ip_once) {
        s_mdns_reannounce = true;
    } else {
        s_mdns_got_ip_once = true;
    }
}

#if CONFIG_BRIDGE_NET_USB_NIC
static void shelly_lease_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)base; (void)id; (void)data;
    s_mdns_reannounce = true;
}
#endif

/* Re-announce _shelly._tcp after a WiFi reconnect so dbus-shelly rediscovers us
 * even if it gave up while we were offline. */
static void mdns_reannounce_if_pending(void)
{
    if (!s_mdns_reannounce || !s_mdns_ok || !s_mdns_sta_up) return;
    esp_netif_t *sta = esp_netif_get_handle_from_ifkey(NET_IFKEY);
    if (!sta) return;
    s_mdns_reannounce = false;
    esp_err_t e = mdns_netif_action(sta, MDNS_EVENT_ANNOUNCE_IP4);
    event_log_add("SHELLY", "mDNS re-announce after %s reconnect: %s", NET_NAME, esp_err_to_name(e));
}

/* ---------------------------------------------------------------- monitor */

static void shelly_monitor_task(void *arg)
{
    {
        bool running;
        shelly_snapshot(&s_last_eco, &running);
    }
    int prune_tick = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(SHELLY_POLL_MS));
        bool eco, running;
        shelly_snapshot(&eco, &running);
        if (eco != s_last_eco) {
            s_last_eco = eco;
            notify_switch(0, eco);
        }
        mdns_sync_sta();
        mdns_reannounce_if_pending();
        if (++prune_tick >= 10) {
            prune_tick = 0;
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            ws_prune_locked();
            xSemaphoreGive(s_mtx);
        }
    }
}

/* ---------------------------------------------------------------- init */

static void mdns_start(void)
{
    esp_err_t e = mdns_init();
    if (e != ESP_OK) {
        ESP_LOGW(TAG, "mdns_init failed: %s", esp_err_to_name(e));
        return;
    }
    mdns_hostname_set(s_host);
    mdns_instance_name_set("Honda EU3200i Bridge");
    mdns_txt_item_t txt[] = {
        { "gen", "2" },
        { "app", SHELLY_APP },
        { "ver", SHELLY_VER },
        { "fw_id", SHELLY_FW_ID },
        { "auth_en", "false" },
    };
    e = mdns_service_add(s_dev_id, "_shelly", "_tcp", 80, txt, sizeof(txt) / sizeof(txt[0]));
    if (e != ESP_OK) {
        ESP_LOGW(TAG, "mdns_service_add failed: %s", esp_err_to_name(e));
        return;
    }
    s_mdns_ok = true;
    ESP_LOGI(TAG, "mDNS: %s._shelly._tcp port 80, host %s.local", s_dev_id, s_host);
}

esp_err_t shelly_rpc_init(void)
{
    if (s_mtx) return ESP_OK;
    s_mtx = xSemaphoreCreateMutex();
    if (!s_mtx) return ESP_ERR_NO_MEM;
    shelly_identity_init();
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &shelly_ip_event_handler, NULL);
#if CONFIG_BRIDGE_NET_USB_NIC
    /* On the USB NIC the boot-time announce goes out before the GX has opened the
     * link, so re-announce whenever our DHCP server leases the GX an address
     * (boot, replug, GX reboot). */
    esp_event_handler_register(IP_EVENT, IP_EVENT_AP_STAIPASSIGNED, &shelly_lease_event_handler, NULL);
#endif
    mdns_start();
#if CONFIG_BRIDGE_NET_USB_NIC
    if (s_mdns_ok) {
        esp_netif_t *usb = esp_netif_get_handle_from_ifkey(NET_IFKEY);
        if (usb) {
            esp_err_t re = mdns_register_netif(usb);
            if (re != ESP_OK) ESP_LOGW(TAG, "mdns_register_netif(USB NIC) failed: %s", esp_err_to_name(re));
        }
    }
#endif
    if (xTaskCreate(shelly_monitor_task, "shelly_mon", 4096, NULL, 3, NULL) != pdPASS) {
        ESP_LOGW(TAG, "monitor task create failed");
    }
    mdns_sync_sta();
    ESP_LOGI(TAG, "Shelly RPC ready: id %s mac %s mdns %s", s_dev_id, s_mac_hex, s_mdns_ok ? "on" : "off");
    return ESP_OK;
}

esp_err_t shelly_rpc_register(httpd_handle_t server)
{
    if (!server || !s_mtx) return ESP_ERR_INVALID_STATE;
    s_server = server;
    const httpd_uri_t shelly = { .uri = "/shelly", .method = HTTP_GET, .handler = handle_shelly_info };
    const httpd_uri_t rpc_post = { .uri = "/rpc", .method = HTTP_POST, .handler = handle_rpc_post };
    const httpd_uri_t rpc_ws = { .uri = "/rpc", .method = HTTP_GET, .handler = handle_ws, .is_websocket = true, .handle_ws_control_frames = true };
    const httpd_uri_t rpc_get = { .uri = "/rpc/*", .method = HTTP_GET, .handler = handle_rpc_get };
    esp_err_t e = ESP_OK;
    e |= httpd_register_uri_handler(server, &shelly);
    e |= httpd_register_uri_handler(server, &rpc_post);
    e |= httpd_register_uri_handler(server, &rpc_ws);
    e |= httpd_register_uri_handler(server, &rpc_get);
    if (e != ESP_OK) ESP_LOGW(TAG, "failed to register Shelly URIs");
    return e == ESP_OK ? ESP_OK : ESP_FAIL;
}
