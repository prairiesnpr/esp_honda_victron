#include "modbus_dse.h"
#include "bridge_state.h"
#include "honda_ble.h"
#include "event_log.h"
#include "honda_alerts.h"
#include <string.h>
#include <stdio.h>
#include <errno.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_mac.h"
#include "sdkconfig.h"

#if CONFIG_BRIDGE_MODBUS_TCP_ENABLE
#include "lwip/sockets.h"
#endif

#if CONFIG_BRIDGE_MODBUS_RTU_ENABLE
#include "driver/uart.h"
#endif

static const char *TAG = "modbus_dse";

/* Deep Sea Electronics (DSE 4620) GenComm Modbus register map
 * Cross-checked against:
 *   - victronenergy/dbus-modbus-client/dse.py (DSE4xxx_Generator, model '1-4620')
 *   - victronenergy/dse-modbus-simulator/dse.py, dse_registers.json, dse_alarms.json
 *
 * DSE4xxx old alarm table (reg 2049..2073, 4 nibbles/reg, offset 0x1000 = 4096):
 *   - Index 26 (0x101A / 4122): "Low fuel level"        -> reg 2055, nibble 2 (bits 7..4)  (not raised, see below)
 *   - Index 41 (0x1029 / 4137): "Maintenance due"       -> reg 2059, nibble 1 (bits 11..8)  (not raised, see below)
 *   - Index 93 (0x105D / 4189): "Generator kW Overload" -> reg 2072, nibble 1 (bits 11..8)
 *   Values: 1 = Not active, 2 = Warning ('w'), 3 = Shutdown ('e')
 */
#define DSE_MANUF_CODE         1
#define DSE_MODEL_4620         4620

#define SCF_SELECT_AUTO_MODE   35701
#define SCF_TELEMETRY_START    35732
#define SCF_TELEMETRY_STOP     35733

#define DSE_UNIMPL_U16         0xFFFFu
#define DSE_UNIMPL_S16         0x7FFFu

#define MAX_MODBUS_CLIENTS     4

static uint32_t s_fallback_serial = 3200001;

/* DSE4xxx alarm table: alarm id 4096+i lives in reg 2049 + i/4.
 * Within a register the first alarm (i%4 == 0) is the top nibble (bits 15..12),
 * so shift = (3 - i%4) * 4. Values: 1 = not active, 2 = warning, 3 = shutdown.
 * Derived alarm raised here:
 *   4189 Generator kW Overload -> reg 2072 bits 11..8
 *
 * Intentionally NOT raised:
 *   4122 Low fuel level (reg 2055 bits 7..4) and 4137 Maintenance due (reg 2059 bits 11..8).
 * Victron dbus-generator treats any non-empty genset /Error/0/Id, including 'w-'
 * warnings, as Error #2 (Remote in fault condition) and stops controlling
 * generator start/stop, which blocks auto-stop at the SOC target. Low fuel and
 * maintenance due are shown in the web UI instead; for low-fuel alerts use a VRM
 * alarm rule on the generator fuel tank level.
 *
 * Honda EU3200i alerts are mapped onto the closest DSE alarms by honda_alerts.c:
 *   low oil -> 4097, oil sensor -> 4113, overheat -> 4098, RPM -> 4101,
 *   starter -> 4102, overvoltage/voltage fault -> 4106, overcurrent -> 4109,
 *   ground fault -> 4110, overload -> 4189, CO/check engine/inverter/comm -> 4173.
 */
static void alarm_set(uint16_t *regs, uint16_t alarm_id, uint8_t level)
{
    uint16_t i = (uint16_t)(alarm_id - 4096);
    uint16_t reg = (uint16_t)(2049 + i / 4);
    unsigned shift = (3u - (i % 4u)) * 4u;
    uint16_t *v = &regs[reg - 2049];
    uint16_t cur = (uint16_t)((*v >> shift) & 0xFu);
    if (level > cur) *v = (uint16_t)((*v & ~(0xFu << shift)) | ((uint16_t)level << shift));
}

static void build_dse_alarm_regs(const bridge_state_t *st, uint16_t regs[25])
{
    for (int i = 0; i < 25; i++) regs[i] = 0x1111u;
    /* 4122 low fuel and 4137 maintenance due are deliberately not raised (see above). */
    if (st->overload_warn) alarm_set(regs, 4189, 2);

    uint8_t lv[DSE_ALM_COUNT];
    honda_alerts_dse_levels(st, lv);
    for (int a = 0; a < DSE_ALM_COUNT; a++) {
        if (lv[a] > 1) alarm_set(regs, dse_alarm_id((dse_alarm_t)a), lv[a]);
    }
}

static uint16_t read_dse_alarm_reg(uint16_t addr, const bridge_state_t *st)
{
    uint16_t regs[25];
    build_dse_alarm_regs(st, regs);
    return regs[addr - 2049];
}

static uint16_t read_dse_reg(uint16_t addr, const bridge_state_t *st)
{
    bool running = st->honda_connected && st->engine_running;
    /* Keep the DSE serial constant (ESP32 WiFi MAC-derived) so Venus OS sees one
     * genset across boots and BLE connect/disconnect; st->serial changes when
     * the Honda connects. */
    uint32_t serial32 = s_fallback_serial;
    uint32_t op_secs = st->runtime_hours * 3600u;
    int32_t power_w = running ? (int32_t)st->power_watts : 0;
    uint32_t l1_v_x10 = running ? ((uint32_t)st->voltage_v * 10u) : 0u;
    uint32_t l1_a_x10 = running ? (uint32_t)lroundf(st->current_a * 10.0f) : 0u;
    uint16_t freq_x10 = running ? 600u : 0u;
    int16_t load_x10 = running ? (int16_t)((power_w * 1000L) / 3200L) : 0;
    if (load_x10 > 1000) load_x10 = 1000;

    switch (addr) {
    case 768:  return DSE_MANUF_CODE;
    case 769:  return DSE_MODEL_4620;
    case 770:  return (uint16_t)(serial32 >> 16);
    case 771:  return (uint16_t)(serial32 & 0xFFFF);
    case 772:  return st->auto_mode_enabled ? 1 : 0;
    case 1408: return running ? 3 : 0;

    case 1024: return DSE_UNIMPL_U16;
    case 1025: return DSE_UNIMPL_S16;
    case 1026: return DSE_UNIMPL_S16;
    case 1027: return st->fuel_valid ? (uint16_t)st->fuel_pct : 0;
    case 1029: return DSE_UNIMPL_U16;
    case 1030: return DSE_UNIMPL_U16;
    case 1031: return freq_x10;

    case 1032: return (uint16_t)(l1_v_x10 >> 16);
    case 1033: return (uint16_t)(l1_v_x10 & 0xFFFF);
    case 1034: case 1035: case 1036: case 1037: return 0xFFFFu;

    case 1044: return (uint16_t)(l1_a_x10 >> 16);
    case 1045: return (uint16_t)(l1_a_x10 & 0xFFFF);
    case 1046: case 1047: case 1048: case 1049: return 0xFFFFu;

    case 1052: return (uint16_t)((uint32_t)power_w >> 16);
    case 1053: return (uint16_t)((uint32_t)power_w & 0xFFFF);
    case 1054: case 1056: return 0x7FFFu;
    case 1055: case 1057: return 0xFFFFu;

    case 1536: return (uint16_t)((uint32_t)power_w >> 16);
    case 1537: return (uint16_t)((uint32_t)power_w & 0xFFFF);
    case 1558: return (uint16_t)load_x10;

    case 1798: return (uint16_t)(op_secs >> 16);
    case 1799: return (uint16_t)(op_secs & 0xFFFF);
    case 1800: case 1801: return 0xFFFFu;
    case 1808: case 1809: return 0xFFFFu;

    case 4096: return 0x4000u; /* SCF_SELECT_AUTO_MODE (35701) */
    case 4098: return 0xC000u; /* SCF_TELEMETRY_START (35732) + STOP (35733) */
    case 4097: case 4099: case 4100: case 4101: case 4102: case 4103:
        return 0x0000u;

    default:
        if (addr >= 2049 && addr < 2049 + 25) {
            return read_dse_alarm_reg(addr, st);
        }
        return 0x0000u;
    }
}

/* GX STOP debounce.
 * Victron dbus_generator enable() (run whenever dbus-modbus-client re-adds
 * genset/41 after a Modbus/WiFi drop) initializes the genset state to STOPPED
 * and writes SCF_TELEMETRY_STOP before its first tick() evaluates SOC and
 * writes SCF_TELEMETRY_START 1-4 s later. On a pull-start Honda that STOP
 * kills a running generator. So a GX STOP is held for 10 s; a GX START within
 * that window cancels it. A real stop (e.g. SOC stop point) just happens 10 s
 * later. Web UI and Shelly stops call honda_ble_request_stop() directly and
 * stay instant.
 *
 * Threading: the pending flag/deadline are guarded by bridge_state_lock(),
 * which is a FreeRTOS mutex, so esp_timer_* calls under it are fine. The
 * esp_timer callback runs in the esp_timer task; it only snapshots state,
 * logs, and calls honda_ble_request_stop(), which just sets a flag and
 * notifies the BLE worker task (non-blocking, tiny stack use).
 */
#define GX_STOP_DEBOUNCE_US   (10ULL * 1000000ULL)
#define GX_STOP_EARLY_SLACK_US 100000LL

static esp_timer_handle_t s_gx_stop_timer;
static bool s_gx_stop_pending;
static int64_t s_gx_stop_deadline_us;

static void gx_stop_debounce_cb(void *arg)
{
    (void)arg;
    bridge_state_t snap;
    bridge_state_snapshot(&snap);

    bridge_state_lock();
    if (!s_gx_stop_pending) {
        /* Canceled by a GX START (or already handled). */
        bridge_state_unlock();
        return;
    }
    if (esp_timer_get_time() + GX_STOP_EARLY_SLACK_US < s_gx_stop_deadline_us) {
        /* Stale callback from an earlier, canceled debounce. */
        bridge_state_unlock();
        return;
    }
    s_gx_stop_pending = false;
    bridge_state_t *st = bridge_state_ptr();
    bool send = snap.honda_connected && snap.engine_running;
    strlcpy(st->last_gx_cmd,
            send ? "STOP from GX -> sent after 10s debounce"
                 : "STOP from GX skipped (already stopped/offline)",
            sizeof(st->last_gx_cmd));
    bridge_state_unlock();

    if (send) {
        event_log_add("GX", "Pending GX STOP elapsed -> sending Honda BLE stop");
        honda_ble_request_stop("Modbus-GX");
    } else {
        event_log_add("GX", "Pending GX STOP elapsed -> skipped (already stopped/offline)");
    }
}

/* Stop safety: ONLY send Honda BLE stop on an explicit validated GX write of
 * SCF_TELEMETRY_STOP (35733 + ones'-complement 29802) while the Honda is
 * connected and running. Never on boot, reconnect, timeout, or stale value.
 */
static void handle_scf_command(uint16_t key, uint16_t comp)
{
    if (comp != (uint16_t)(65535u - key)) {
        event_log_add("GX", "Rejected SCF write: bad complement (%u/%u)", key, comp);
        return;
    }
    int64_t now_ms = esp_timer_get_time() / 1000;
    bridge_state_t snap;
    bridge_state_snapshot(&snap);

    bridge_state_lock();
    bridge_state_t *st = bridge_state_ptr();
    st->last_gx_cmd_ms = now_ms;

    if (key == SCF_TELEMETRY_STOP) {
        if (snap.honda_connected && snap.engine_running) {
            if (s_gx_stop_pending) {
                /* Leave the running debounce alone so repeated STOP writes
                 * don't push a real stop further out. */
                strlcpy(st->last_gx_cmd, "STOP from GX (debounce already pending)", sizeof(st->last_gx_cmd));
                bridge_state_unlock();
                event_log_add("GX", "Explicit GX STOP (35733) ignored: 10s debounce already pending");
            } else if (s_gx_stop_timer == NULL) {
                /* Debounce timer unavailable: keep the old immediate behavior. */
                strlcpy(st->last_gx_cmd, "STOP from GX -> sending BLE stop", sizeof(st->last_gx_cmd));
                bridge_state_unlock();
                event_log_add("GX", "Explicit GX STOP (35733) -> sending Honda BLE stop (no debounce timer)");
                honda_ble_request_stop("Modbus-GX");
            } else {
                s_gx_stop_pending = true;
                s_gx_stop_deadline_us = esp_timer_get_time() + (int64_t)GX_STOP_DEBOUNCE_US;
                esp_timer_stop(s_gx_stop_timer); /* ignore: not running */
                esp_err_t terr = esp_timer_start_once(s_gx_stop_timer, GX_STOP_DEBOUNCE_US);
                if (terr != ESP_OK) {
                    s_gx_stop_pending = false;
                    strlcpy(st->last_gx_cmd, "STOP from GX -> sending BLE stop", sizeof(st->last_gx_cmd));
                    bridge_state_unlock();
                    event_log_add("GX", "Explicit GX STOP (35733) -> debounce start failed (%s), sending Honda BLE stop",
                                  esp_err_to_name(terr));
                    honda_ble_request_stop("Modbus-GX");
                } else {
                    strlcpy(st->last_gx_cmd, "STOP from GX -> 10s debounce pending", sizeof(st->last_gx_cmd));
                    bridge_state_unlock();
                    event_log_add("GX", "Explicit GX STOP (35733) -> 10s debounce started (canceled if GX START follows)");
                }
            }
        } else {
            strlcpy(st->last_gx_cmd, "STOP from GX (already stopped/offline)", sizeof(st->last_gx_cmd));
            bridge_state_unlock();
            event_log_add("GX", "GX STOP (35733) ignored: generator already stopped/offline");
        }
    } else if (key == SCF_TELEMETRY_START) {
        if (s_gx_stop_pending) {
            s_gx_stop_pending = false;
            if (s_gx_stop_timer) esp_timer_stop(s_gx_stop_timer);
            strlcpy(st->last_gx_cmd, "START from GX -> canceled pending STOP", sizeof(st->last_gx_cmd));
            bridge_state_unlock();
            event_log_add("GX", "GX START (35732) -> canceled pending GX STOP");
        } else {
#ifdef CONFIG_BRIDGE_ALLOW_REMOTE_START
            if (honda_ble_can_remote_start()) {
                strlcpy(st->last_gx_cmd, "START from GX -> sending BLE start", sizeof(st->last_gx_cmd));
                bridge_state_unlock();
                event_log_add("GX", "GX START (35732) -> sending BLE remote start");
                honda_ble_request_start("Modbus-GX");
            } else {
                strlcpy(st->last_gx_cmd, "START from GX (ignored: pull-start)", sizeof(st->last_gx_cmd));
                bridge_state_unlock();
                event_log_add("GX", "GX START (35732) ignored (pull-start generator)");
            }
#else
            if (honda_ble_can_remote_start()) {
                strlcpy(st->last_gx_cmd, "START from GX (ignored: disabled in Kconfig)", sizeof(st->last_gx_cmd));
                bridge_state_unlock();
                event_log_add("GX", "GX START (35732) ignored (BRIDGE_ALLOW_REMOTE_START=n)");
            } else {
                strlcpy(st->last_gx_cmd, "START from GX (ignored: pull-start)", sizeof(st->last_gx_cmd));
                bridge_state_unlock();
                event_log_add("GX", "GX START (35732) ignored (pull-start generator)");
            }
#endif
        }
    } else if (key == SCF_SELECT_AUTO_MODE) {
        st->auto_mode_enabled = true;
        strlcpy(st->last_gx_cmd, "SELECT_AUTO_MODE (35701)", sizeof(st->last_gx_cmd));
        bridge_state_unlock();
        event_log_add("GX", "GX SELECT_AUTO_MODE (35701)");
    } else {
        snprintf(st->last_gx_cmd, sizeof(st->last_gx_cmd), "Unknown SCF key %u", key);
        bridge_state_unlock();
        event_log_add("GX", "Unknown GX SCF key %u", key);
    }
}

/* Transport-independent Modbus PDU processor (input/output start at FC byte) */
static int process_pdu_core(const uint8_t *pdu, int pdu_len, uint8_t *out)
{
    if (pdu_len < 1) return 0;
    uint8_t fc = pdu[0];

    bridge_state_lock();
    bridge_state_ptr()->modbus_requests++;
    bridge_state_unlock();

    if ((fc == 0x03 || fc == 0x04) && pdu_len >= 5) {
        uint16_t start = ((uint16_t)pdu[1] << 8) | pdu[2];
        uint16_t count = ((uint16_t)pdu[3] << 8) | pdu[4];
        if (count == 0 || count > 125) {
            out[0] = fc | 0x80; out[1] = 0x03;
            return 2;
        }
        bridge_state_t snap;
        bridge_state_snapshot(&snap);
        out[0] = fc;
        out[1] = (uint8_t)(count * 2);
        for (uint16_t i = 0; i < count; i++) {
            uint16_t v = read_dse_reg((uint16_t)(start + i), &snap);
            out[2 + i * 2] = v >> 8;
            out[3 + i * 2] = v & 0xFF;
        }
        return 2 + count * 2;
    } else if (fc == 0x10 && pdu_len >= 6) {
        uint16_t start = ((uint16_t)pdu[1] << 8) | pdu[2];
        uint16_t count = ((uint16_t)pdu[3] << 8) | pdu[4];
        uint8_t bc = pdu[5];
        if (count == 0 || bc != count * 2 || pdu_len < 6 + bc) {
            out[0] = fc | 0x80; out[1] = 0x03;
            return 2;
        }
        if (start == 4104 && count == 2) {
            uint16_t k = ((uint16_t)pdu[6] << 8) | pdu[7];
            uint16_t c = ((uint16_t)pdu[8] << 8) | pdu[9];
            handle_scf_command(k, c);
        }
        out[0] = fc;
        out[1] = pdu[1]; out[2] = pdu[2];
        out[3] = pdu[3]; out[4] = pdu[4];
        return 5;
    } else if (fc == 0x06 && pdu_len >= 5) {
        memcpy(out, pdu, 5);
        return 5;
    }

    out[0] = fc | 0x80;
    out[1] = 0x01; /* Illegal function */
    return 2;
}

#if CONFIG_BRIDGE_MODBUS_TCP_ENABLE
static int process_modbus_tcp(const uint8_t *req, int req_len, uint8_t *resp)
{
    if (req_len < 8) return 0;
    uint16_t proto = ((uint16_t)req[2] << 8) | req[3];
    uint8_t unit_id = req[6];
    if (proto != 0) return 0;
    /* Victron dbus-modbus-client probes DSE controllers on unit IDs 1 and 10. */
    if (unit_id != CONFIG_BRIDGE_MODBUS_UNIT_ID && unit_id != 10 &&
        unit_id != 0 && unit_id != 255) return 0;

    int out_pdu = process_pdu_core(req + 7, req_len - 7, resp + 7);
    if (out_pdu <= 0) return 0;
    uint16_t mbap_len = (uint16_t)(1 + out_pdu);
    resp[0] = req[0]; resp[1] = req[1];
    resp[2] = 0; resp[3] = 0;
    resp[4] = mbap_len >> 8; resp[5] = mbap_len & 0xFF;
    resp[6] = unit_id;
    return 7 + out_pdu;
}

typedef struct {
    int fd;
    uint8_t rx[520];
    int rx_len;
    char peer[16];
} modbus_client_t;

static void modbus_client_close(modbus_client_t *c)
{
    if (c->fd >= 0) close(c->fd);
    c->fd = -1;
    c->rx_len = 0;
}

static void modbus_tcp_task(void *arg)
{
    (void)arg;
    int srv = -1;
    static modbus_client_t clients[MAX_MODBUS_CLIENTS];
    for (int i = 0; i < MAX_MODBUS_CLIENTS; i++) { clients[i].fd = -1; clients[i].rx_len = 0; }

    while (1) {
        if (srv < 0) {
            srv = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
            if (srv < 0) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
            int opt = 1;
            setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
            struct sockaddr_in addr = {
                .sin_family = AF_INET,
                .sin_port = htons(CONFIG_BRIDGE_MODBUS_PORT),
                .sin_addr.s_addr = htonl(INADDR_ANY),
            };
            if (bind(srv, (struct sockaddr *)&addr, sizeof(addr)) < 0 || listen(srv, 4) < 0) {
                close(srv); srv = -1;
                vTaskDelay(pdMS_TO_TICKS(1000)); continue;
            }
            ESP_LOGI(TAG, "DSE 4620 Modbus TCP listening on port %d (unit %d)",
                     CONFIG_BRIDGE_MODBUS_PORT, CONFIG_BRIDGE_MODBUS_UNIT_ID);
        }

        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(srv, &rfds);
        int maxfd = srv;
        uint32_t active = 0;
        for (int i = 0; i < MAX_MODBUS_CLIENTS; i++) {
            if (clients[i].fd >= 0) {
                FD_SET(clients[i].fd, &rfds);
                if (clients[i].fd > maxfd) maxfd = clients[i].fd;
                active++;
            }
        }
        bridge_state_lock();
        bridge_state_ptr()->modbus_clients = active;
        bridge_state_unlock();

        struct timeval tv = { .tv_sec = 1, .tv_usec = 0 };
        int ret = select(maxfd + 1, &rfds, NULL, NULL, &tv);
        if (ret <= 0) continue;

        if (FD_ISSET(srv, &rfds)) {
            struct sockaddr_in cli;
            socklen_t clilen = sizeof(cli);
            int fd = accept(srv, (struct sockaddr *)&cli, &clilen);
            if (fd >= 0) {
                char peer[16] = "?";
                inet_ntoa_r(cli.sin_addr, peer, sizeof(peer));
                int keep = 1;
                setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &keep, sizeof(keep));
                int idle = 30, intvl = 10, cnt = 3;
                setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
                setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
                setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
                int nodelay = 1;
                setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
                int slot = -1;
                for (int i = 0; i < MAX_MODBUS_CLIENTS; i++) {
                    if (clients[i].fd < 0) { slot = i; break; }
                }
                if (slot < 0) {
                    slot = 0;
                    event_log_add("MODBUS", "Client %s evicted (table full)", clients[0].peer);
                    modbus_client_close(&clients[0]);
                }
                clients[slot].fd = fd;
                clients[slot].rx_len = 0;
                strlcpy(clients[slot].peer, peer, sizeof(clients[slot].peer));
                event_log_add("MODBUS", "Client %s connected", peer);
            }
        }

        uint8_t tx[260];
        for (int i = 0; i < MAX_MODBUS_CLIENTS; i++) {
            modbus_client_t *c = &clients[i];
            if (c->fd < 0 || !FD_ISSET(c->fd, &rfds)) continue;
            int space = (int)sizeof(c->rx) - c->rx_len;
            if (space <= 0) {
                event_log_add("MODBUS", "Client %s rx buffer full, closing", c->peer);
                modbus_client_close(c);
                continue;
            }
            int n = recv(c->fd, c->rx + c->rx_len, space, 0);
            if (n <= 0) {
                if (n == 0) {
                    event_log_add("MODBUS", "Client %s disconnected (%s)", c->peer, "EOF");
                } else {
                    char why[24];
                    snprintf(why, sizeof(why), "errno=%d", errno);
                    event_log_add("MODBUS", "Client %s disconnected (%s)", c->peer, why);
                }
                modbus_client_close(c);
                continue;
            }
            c->rx_len += n;

            while (c->rx_len >= 6) {
                uint16_t mbap_len = ((uint16_t)c->rx[4] << 8) | c->rx[5];
                int frame_len = 6 + mbap_len;
                if (mbap_len < 2 || mbap_len > 254) {
                    event_log_add("MODBUS", "Client %s bad MBAP len %u, closing",
                                  c->peer, (unsigned)mbap_len);
                    modbus_client_close(c);
                    break;
                }
                if (c->rx_len < frame_len) break; /* partial frame: keep for next recv */
                int tlen = process_modbus_tcp(c->rx, frame_len, tx);
                if (tlen > 0) {
                    int sent = 0;
                    while (sent < tlen) {
                        int w = send(c->fd, tx + sent, tlen - sent, 0);
                        if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) continue;
                        if (w <= 0) break;
                        sent += w;
                    }
                    if (sent < tlen) {
                        event_log_add("MODBUS", "Client %s send error (errno=%d), closing", c->peer, errno);
                        modbus_client_close(c);
                        break;
                    }
                }
                memmove(c->rx, c->rx + frame_len, c->rx_len - frame_len);
                c->rx_len -= frame_len;
            }
        }
    }
}
#endif

#if CONFIG_BRIDGE_MODBUS_RTU_ENABLE
static uint16_t modbus_crc16(const uint8_t *buf, int len)
{
    uint16_t crc = 0xFFFF;
    for (int pos = 0; pos < len; pos++) {
        crc ^= buf[pos];
        for (int i = 0; i < 8; i++) {
            if (crc & 1) crc = (crc >> 1) ^ 0xA001;
            else crc >>= 1;
        }
    }
    return crc;
}

static void modbus_rtu_task(void *arg)
{
    (void)arg;
    uart_config_t ucfg = {
        .baud_rate = CONFIG_BRIDGE_MODBUS_RTU_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    uart_driver_install(CONFIG_BRIDGE_MODBUS_RTU_UART_NUM, 512, 512, 0, NULL, 0);
    uart_param_config(CONFIG_BRIDGE_MODBUS_RTU_UART_NUM, &ucfg);
    uart_set_pin(CONFIG_BRIDGE_MODBUS_RTU_UART_NUM,
                 CONFIG_BRIDGE_MODBUS_RTU_TX_GPIO,
                 CONFIG_BRIDGE_MODBUS_RTU_RX_GPIO,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    ESP_LOGI(TAG, "DSE 4620 Modbus RTU active on UART%d (%d bps, unit %d, auto-dir RS485)",
             CONFIG_BRIDGE_MODBUS_RTU_UART_NUM, CONFIG_BRIDGE_MODBUS_RTU_BAUD, CONFIG_BRIDGE_MODBUS_UNIT_ID);

    uint8_t rx[260], tx[260];
    while (1) {
        int n = uart_read_bytes(CONFIG_BRIDGE_MODBUS_RTU_UART_NUM, rx, sizeof(rx), pdMS_TO_TICKS(50));
        if (n < 4) continue;
        uint16_t rx_crc = (uint16_t)rx[n - 2] | ((uint16_t)rx[n - 1] << 8);
        if (modbus_crc16(rx, n - 2) != rx_crc) continue;
        if (rx[0] != CONFIG_BRIDGE_MODBUS_UNIT_ID) continue;

        tx[0] = rx[0];
        int out_pdu = process_pdu_core(rx + 1, n - 3, tx + 1);
        if (out_pdu <= 0) continue;
        uint16_t crc = modbus_crc16(tx, 1 + out_pdu);
        tx[1 + out_pdu] = crc & 0xFF;
        tx[2 + out_pdu] = crc >> 8;
        uart_write_bytes(CONFIG_BRIDGE_MODBUS_RTU_UART_NUM, tx, 3 + out_pdu);
    }
}
#endif

esp_err_t modbus_dse_start(void)
{
    uint8_t mac[6];
    const esp_timer_create_args_t gx_stop_args = {
        .callback = gx_stop_debounce_cb,
        .name = "gx_stop_dbnc",
    };
    if (esp_timer_create(&gx_stop_args, &s_gx_stop_timer) != ESP_OK) {
        s_gx_stop_timer = NULL;
        ESP_LOGW(TAG, "GX STOP debounce timer create failed; GX STOP will act immediately");
    }
    if (esp_read_mac(mac, ESP_MAC_WIFI_STA) == ESP_OK) {
        s_fallback_serial = ((uint32_t)mac[2] << 24) | ((uint32_t)mac[3] << 16) |
                            ((uint32_t)mac[4] << 8) | mac[5];
    }
#if CONFIG_BRIDGE_MODBUS_TCP_ENABLE
    xTaskCreate(modbus_tcp_task, "modbus_tcp", 6144, NULL, 5, NULL);
#endif
#if CONFIG_BRIDGE_MODBUS_RTU_ENABLE
    xTaskCreate(modbus_rtu_task, "modbus_rtu", 6144, NULL, 5, NULL);
#endif
    return ESP_OK;
}
