#include "wifi_mgr.h"
#include "app_config.h"
#include "bridge_state.h"
#include "event_log.h"
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_coexist.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_sntp.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_log.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"

static const char *TAG = "wifi_mgr";

#define BIT_GOT_IP      BIT0
#define BIT_DISCONN     BIT1
#define BIT_SCAN_DONE   BIT2
#define BIT_RECONNECT   BIT3
#define BIT_FORCE_PRIO  BIT4

static esp_timer_handle_t s_reconn_timer = NULL;

static EventGroupHandle_t s_ev;
static esp_netif_t *s_sta_netif = NULL;
static esp_netif_t *s_ap_netif = NULL;
static bool s_ap_active = false;
static bool s_sntp_started = false;
static int s_connected_prio = 999;
static volatile bool s_ever_connected = false;  /* STA got IP at least once since boot */
static volatile bool s_outage_logged = false;

static void start_sntp_once(void)
{
    if (s_sntp_started) return;
    esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, "pool.ntp.org");
    esp_sntp_init();
    s_sntp_started = true;
}

static void dns_captive_task(void *arg)
{
    (void)arg;
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) vTaskDelete(NULL);

    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(53),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        close(sock);
        vTaskDelete(NULL);
    }

    uint8_t buf[512];
    struct sockaddr_in from;
    socklen_t flen;
    while (1) {
        flen = sizeof(from);
        int n = recvfrom(sock, buf, sizeof(buf), 0, (struct sockaddr *)&from, &flen);
        if (n < 12 || !s_ap_active) continue;

        uint8_t resp[512];
        if (n + 16 > (int)sizeof(resp)) continue;
        memcpy(resp, buf, n);
        resp[2] = 0x81; resp[3] = 0x80;
        resp[6] = 0x00; resp[7] = 0x01;
        resp[8] = 0x00; resp[9] = 0x00;
        resp[10] = 0x00; resp[11] = 0x00;
        int pos = n;
        resp[pos++] = 0xC0; resp[pos++] = 0x0C;
        resp[pos++] = 0x00; resp[pos++] = 0x01;
        resp[pos++] = 0x00; resp[pos++] = 0x01;
        resp[pos++] = 0x00; resp[pos++] = 0x00; resp[pos++] = 0x00; resp[pos++] = 0x3C;
        resp[pos++] = 0x00; resp[pos++] = 0x04;
        resp[pos++] = 192; resp[pos++] = 168; resp[pos++] = 4; resp[pos++] = 1;
        sendto(sock, resp, pos, 0, (struct sockaddr *)&from, flen);
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT) {
        if (id == WIFI_EVENT_STA_DISCONNECTED) {
            xEventGroupClearBits(s_ev, BIT_GOT_IP);
            xEventGroupSetBits(s_ev, BIT_DISCONN);
            bridge_state_lock();
            bridge_state_t *bs = bridge_state_ptr();
            if (bs->wifi_connected) {
                bs->wifi_connected = false;
                bs->ip_str[0] = '\0';
            }
            bridge_state_unlock();
            s_connected_prio = 999;
            if (s_ever_connected && !s_outage_logged) {
                const wifi_event_sta_disconnected_t *d = (const wifi_event_sta_disconnected_t *)data;
                s_outage_logged = true;
                event_log_add("WIFI", "Disconnected (reason %d), retrying STA", d ? d->reason : -1);
            }
        } else if (id == WIFI_EVENT_SCAN_DONE) {
            xEventGroupSetBits(s_ev, BIT_SCAN_DONE);
        } else if (id == WIFI_EVENT_AP_STACONNECTED) {
            bridge_state_lock();
            bridge_state_ptr()->ap_clients++;
            bridge_state_unlock();
        } else if (id == WIFI_EVENT_AP_STADISCONNECTED) {
            bridge_state_lock();
            if (bridge_state_ptr()->ap_clients > 0) bridge_state_ptr()->ap_clients--;
            bridge_state_unlock();
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        char ip[16];
        snprintf(ip, sizeof(ip), IPSTR, IP2STR(&ev->ip_info.ip));
        wifi_ap_record_t ap;
        int8_t rssi = 0;
        char ssid[33] = {0};
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            rssi = ap.rssi;
            strlcpy(ssid, (const char *)ap.ssid, sizeof(ssid));
        }
        bridge_state_lock();
        bridge_state_t *bs = bridge_state_ptr();
        bs->wifi_connected = true;
        bs->ap_mode = false;
        strlcpy(bs->wifi_ssid, ssid, sizeof(bs->wifi_ssid));
        strlcpy(bs->ip_str, ip, sizeof(bs->ip_str));
        bs->wifi_rssi = rssi;
        bridge_state_unlock();
        s_ever_connected = true;
        s_outage_logged = false;
        start_sntp_once();
        event_log_add("WIFI", "Connected to %s (%s, %d dBm)", ssid, ip, rssi);
        xEventGroupSetBits(s_ev, BIT_GOT_IP);
    }
}

/* Keep STA on 802.11b/g/n (no 11ax); re-applied after every mode change. */
static void apply_sta_protocol(void)
{
    esp_err_t err = esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
    if (err != ESP_OK) ESP_LOGW(TAG, "set STA protocol b/g/n failed: %s", esp_err_to_name(err));
}

static void start_fallback_ap(void)
{
    if (s_ap_active) return;
    wifi_config_t ap_cfg = {
        .ap = {
            .ssid = "Honda-Victron-Bridge",
            .ssid_len = 20,
            .channel = 6,
            .max_connection = 4,
            .authmode = WIFI_AUTH_OPEN,
        },
    };
    esp_wifi_set_mode(WIFI_MODE_APSTA);
    apply_sta_protocol();
    esp_wifi_set_config(WIFI_IF_AP, &ap_cfg);
    s_ap_active = true;
    bridge_state_lock();
    bridge_state_t *bs = bridge_state_ptr();
    bs->ap_mode = true;
    bs->wifi_connected = false;
    strlcpy(bs->wifi_ssid, "Honda-Victron-Bridge (AP)", sizeof(bs->wifi_ssid));
    strlcpy(bs->ip_str, "192.168.4.1", sizeof(bs->ip_str));
    bridge_state_unlock();
    event_log_add("WIFI", "Fallback AP active at 192.168.4.1");
}

static void stop_fallback_ap(void)
{
    if (!s_ap_active) return;
    esp_wifi_set_mode(WIFI_MODE_STA);
    apply_sta_protocol();
    s_ap_active = false;
    bridge_state_lock();
    bridge_state_ptr()->ap_mode = false;
    bridge_state_ptr()->ap_clients = 0;
    bridge_state_unlock();
}

static bool try_connect_entry(const wifi_net_cfg_t *e, int prio)
{
    wifi_config_t wc;
    memset(&wc, 0, sizeof(wc));
    strlcpy((char *)wc.sta.ssid, e->ssid, sizeof(wc.sta.ssid));
    strlcpy((char *)wc.sta.password, e->pass, sizeof(wc.sta.password));
    wc.sta.threshold.authmode = (e->pass[0] == '\0') ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
    wc.sta.listen_interval = 1;  /* wake every beacon (~102 ms) for Cerbo 802.11bg AP */

    xEventGroupClearBits(s_ev, BIT_GOT_IP | BIT_DISCONN);
    esp_wifi_disconnect();
    esp_wifi_set_config(WIFI_IF_STA, &wc);
    esp_wifi_connect();

    EventBits_t b = xEventGroupWaitBits(s_ev, BIT_GOT_IP | BIT_DISCONN, pdFALSE, pdFALSE, pdMS_TO_TICKS(12000));
    if (b & BIT_GOT_IP) {
        s_connected_prio = prio;
        esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
        stop_fallback_ap();
        return true;
    }
    return false;
}

static int collect_sorted_wifi(const app_config_t *cfg, wifi_net_cfg_t out[APP_MAX_WIFI_NETS])
{
    int order[APP_MAX_WIFI_NETS];
    int n = app_config_wifi_order(cfg, order);
    for (int k = 0; k < n; k++) out[k] = cfg->wifi[order[k]];
    return n;
}

/* Scan and pick the highest-priority saved network that is visible.
   Returns index into nets[] or -1. Falls back to -1 if scan fails. */
static int best_visible_network(const wifi_net_cfg_t *nets, int n, int limit)
{
    wifi_scan_config_t sc = { .show_hidden = false };
    xEventGroupClearBits(s_ev, BIT_SCAN_DONE);
    if (esp_wifi_scan_start(&sc, false) != ESP_OK) return -1;
    xEventGroupWaitBits(s_ev, BIT_SCAN_DONE, pdTRUE, pdFALSE, pdMS_TO_TICKS(8000));
    uint16_t num = 16;
    static wifi_ap_record_t recs[16];
    if (esp_wifi_scan_get_ap_records(&num, recs) != ESP_OK) return -1;
    if (limit > n) limit = n;
    for (int p = 0; p < limit; p++) {
        for (int r = 0; r < num; r++) {
            if (strcmp((const char *)recs[r].ssid, nets[p].ssid) == 0) return p;
        }
    }
    return -1;
}

static const char *snap_ssid(void);

static void enter_storage_deep_sleep(uint16_t wake_min)
{
    if (wake_min < 1) wake_min = 1;
    event_log_add("PWR", "Storage sleep: no Honda seen; waking in %u min for BLE scan", (unsigned)wake_min);
    ESP_LOGI(TAG, "Entering storage deep sleep for %u min", (unsigned)wake_min);
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_wifi_stop();
    esp_sleep_enable_timer_wakeup((uint64_t)wake_min * 60ULL * 1000000ULL);
    esp_deep_sleep_start();
}

static void check_storage_sleep(const app_config_t *cfg, int wifi_count)
{
    if (!cfg->storage.enabled || !cfg->gen.configured || wifi_count == 0) return;

    bridge_state_t snap;
    bridge_state_snapshot(&snap);
    if (snap.honda_connected || snap.engine_running || snap.ota_in_progress ||
        snap.ui_scan_active || snap.ap_clients > 0) {
        return;
    }

    int64_t now_ms = esp_timer_get_time() / 1000;
    int64_t idle_ms = now_ms - snap.last_honda_seen_ms;
    int64_t limit_ms = (int64_t)cfg->storage.idle_min * 60LL * 1000LL;
    if (limit_ms < 60000LL) limit_ms = 60000LL;

    if (idle_ms >= limit_ms) {
        enter_storage_deep_sleep(cfg->storage.wake_min);
    }
}

static void wifi_mgr_task(void *arg)
{
    (void)arg;
    int64_t last_higher_scan_ms = 0;

    while (1) {
        app_config_t cfg;
        app_config_get(&cfg);
        wifi_net_cfg_t nets[APP_MAX_WIFI_NETS];
        int n = collect_sorted_wifi(&cfg, nets);

        check_storage_sleep(&cfg, n);

        if (n == 0) {
            start_fallback_ap();
            xEventGroupWaitBits(s_ev, BIT_RECONNECT, pdTRUE, pdFALSE, pdMS_TO_TICKS(5000));
            continue;
        }

        EventBits_t cur = xEventGroupGetBits(s_ev);
        if (!(cur & BIT_GOT_IP)) {
            bool ok = false;
            /* Prefer the highest-priority saved network that is actually visible. */
            int best = best_visible_network(nets, n, n);
            if (best >= 0) ok = try_connect_entry(&nets[best], best);
            if (!ok) {
                /* Hidden SSIDs / scan failure: fall back to trying each in priority order. */
                for (int i = 0; i < n; i++) {
                    if (i == best) continue;
                    if (try_connect_entry(&nets[i], i)) {
                        ok = true;
                        break;
                    }
                }
            }
            if (!ok && !s_ever_connected) {
                /* Boot only: fallback AP for setup if no saved network connects. */
                start_fallback_ap();
                xEventGroupWaitBits(s_ev, BIT_RECONNECT, pdTRUE, pdFALSE, pdMS_TO_TICKS(20000));
            } else if (!ok) {
                /* Already connected once since boot: stay pure STA and retry promptly. */
                if (s_ap_active) stop_fallback_ap();
                xEventGroupWaitBits(s_ev, BIT_RECONNECT, pdTRUE, pdFALSE, pdMS_TO_TICKS(2000));
            }
        } else {
            /* Recompute current priority by SSID (list may have been reordered). */
            int cur_prio = n;
            for (int i = 0; i < n; i++) {
                if (strcmp(nets[i].ssid, snap_ssid()) == 0) { cur_prio = i; break; }
            }
            s_connected_prio = cur_prio;

            bool forced = (xEventGroupGetBits(s_ev) & BIT_FORCE_PRIO) != 0;
            if (forced) xEventGroupClearBits(s_ev, BIT_FORCE_PRIO);

            int64_t now_ms = esp_timer_get_time() / 1000;
            if (cur_prio > 0 && (forced || (now_ms - last_higher_scan_ms) > 120000)) {
                last_higher_scan_ms = now_ms;
                int best = best_visible_network(nets, n, cur_prio);
                if (best >= 0 && best < cur_prio) {
                    event_log_add("WIFI", "Switching to higher-priority SSID %s", nets[best].ssid);
                    try_connect_entry(&nets[best], best);
                } else if (forced) {
                    event_log_add("WIFI", "Reconnect: already on highest-priority visible network");
                }
            } else if (forced) {
                event_log_add("WIFI", "Reconnect: already on highest-priority network");
            }
            wifi_ap_record_t ap;
            if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
                bridge_state_lock();
                bridge_state_ptr()->wifi_rssi = ap.rssi;
                bridge_state_unlock();
            }
            xEventGroupWaitBits(s_ev, BIT_DISCONN | BIT_RECONNECT | BIT_FORCE_PRIO, pdFALSE, pdFALSE, pdMS_TO_TICKS(10000));
            xEventGroupClearBits(s_ev, BIT_DISCONN | BIT_RECONNECT);
        }
    }
}

esp_err_t wifi_mgr_start(void)
{
    s_ev = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    s_sta_netif = esp_netif_create_default_wifi_sta();
    esp_err_t hn_err = esp_netif_set_hostname(s_sta_netif, "honda-bridge");
    if (hn_err != ESP_OK) ESP_LOGW(TAG, "set hostname failed: %s", esp_err_to_name(hn_err));
    s_ap_netif = esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    apply_sta_protocol();
    esp_err_t coex_err = esp_coex_preference_set(ESP_COEX_PREFER_WIFI);
    if (coex_err != ESP_OK) ESP_LOGW(TAG, "coex prefer WiFi failed: %s", esp_err_to_name(coex_err));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_MIN_MODEM));

    xTaskCreate(dns_captive_task, "dns_cap", 4096, NULL, 3, NULL);
    xTaskCreate(wifi_mgr_task, "wifi_mgr", 8192, NULL, 4, NULL);
    return ESP_OK;
}

/* Copy of the currently connected SSID (bridge_state is mutex protected). */
static const char *snap_ssid(void)
{
    static char ssid[33];
    bridge_state_t snap;
    bridge_state_snapshot(&snap);
    strlcpy(ssid, snap.wifi_ssid, sizeof(ssid));
    return ssid;
}

void wifi_mgr_trigger_reconnect(void)
{
    if (s_ev) {
        esp_wifi_disconnect();
        xEventGroupSetBits(s_ev, BIT_RECONNECT);
    }
}

static void reconn_timer_cb(void *arg)
{
    (void)arg;
    wifi_mgr_trigger_reconnect();
}

void wifi_mgr_schedule_reconnect(uint32_t delay_ms)
{
    if (!s_reconn_timer) {
        const esp_timer_create_args_t args = {
            .callback = reconn_timer_cb,
            .name = "wifi_reconn",
        };
        if (esp_timer_create(&args, &s_reconn_timer) != ESP_OK) {
            wifi_mgr_trigger_reconnect();
            return;
        }
    }
    esp_timer_stop(s_reconn_timer);
    esp_timer_start_once(s_reconn_timer, (uint64_t)delay_ms * 1000ULL);
}

void wifi_mgr_request_priority_check(void)
{
    if (!s_ev) return;
    bridge_state_t snap;
    bridge_state_snapshot(&snap);
    if (snap.wifi_connected) {
        xEventGroupSetBits(s_ev, BIT_FORCE_PRIO);
    } else {
        wifi_mgr_trigger_reconnect();
    }
}
