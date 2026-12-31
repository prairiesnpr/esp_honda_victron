#include "honda_ble.h"
#include "app_config.h"
#include "bridge_state.h"
#include "board_hw.h"
#include "event_log.h"
#include "honda_alerts.h"
#include <string.h>
#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"
#include "host/ble_store.h"
#include "nvs.h"
#include "esp_system.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"

void ble_store_config_init(void);

static const char *TAG = "honda_ble";

static const ble_uuid128_t UUID_GEN_DATA_SVC =
    BLE_UUID128_INIT(0xc7, 0xee, 0xfa, 0xca, 0x03, 0x51, 0xbf, 0xb8,
                     0x56, 0x4c, 0x5a, 0x87, 0x01, 0x00, 0xb6, 0x01);
static const ble_uuid128_t UUID_GEN_DATA_REQ =
    BLE_UUID128_INIT(0xc7, 0xee, 0xfa, 0xca, 0x03, 0x51, 0xbf, 0xb8,
                     0x56, 0x4c, 0x5a, 0x87, 0x02, 0x00, 0xb6, 0x01);
static const ble_uuid128_t UUID_GEN_DATA_RESP =
    BLE_UUID128_INIT(0xc7, 0xee, 0xfa, 0xca, 0x03, 0x51, 0xbf, 0xb8,
                     0x56, 0x4c, 0x5a, 0x87, 0x03, 0x00, 0xb6, 0x01);
static const ble_uuid128_t UUID_GEN_CAN_DATA =
    BLE_UUID128_INIT(0xc7, 0xee, 0xfa, 0xca, 0x03, 0x51, 0xbf, 0xb8,
                     0x56, 0x4c, 0x5a, 0x87, 0x04, 0x00, 0xb6, 0x01);
static const ble_uuid128_t UUID_GEN_ERR_WARN =
    BLE_UUID128_INIT(0xc7, 0xee, 0xfa, 0xca, 0x03, 0x51, 0xbf, 0xb8,
                     0x56, 0x4c, 0x5a, 0x87, 0x05, 0x00, 0xb6, 0x01);

static const ble_uuid128_t UUID_BT_UNIT_SVC =
    BLE_UUID128_INIT(0xde, 0xaa, 0xc7, 0x4a, 0x2c, 0xc9, 0x3c, 0xa7,
                     0x99, 0x45, 0x59, 0x4f, 0x01, 0x00, 0xcd, 0x92);
static const ble_uuid128_t UUID_BT_AUTH_CHR =
    BLE_UUID128_INIT(0xde, 0xaa, 0xc7, 0x4a, 0x2c, 0xc9, 0x3c, 0xa7,
                     0x99, 0x45, 0x59, 0x4f, 0x02, 0x00, 0xcd, 0x92);
static const ble_uuid128_t UUID_BT_SERIAL_CHR =
    BLE_UUID128_INIT(0xde, 0xaa, 0xc7, 0x4a, 0x2c, 0xc9, 0x3c, 0xa7,
                     0x99, 0x45, 0x59, 0x4f, 0x07, 0x00, 0xcd, 0x92);

static const ble_uuid16_t UUID_CCCD = BLE_UUID16_INIT(0x2902);

#define CAN_ECU_STATUS     0x312
#define CAN_INV_INFO       0x332
#define CAN_INV_INFO2      0x352
#define CAN_ECU_INFO_ETC   0x362
#define CAN_OUTPUT_SETTING 0x5D2
#define CAN_ECU_ERROR      0x3A2
#define CAN_INV_ERROR      0x3B2
#define CAN_BT_ERROR       0x3A5

#define CAN_FUNC_COMMAND_RES 0x7B2
#define CAN_FUNC_COMMAND   0x07C0

/* EU3200i function commands (Honda My Generator, GeneratorDataRequest.getParam):
 * 01 08 00 00 07 C0 40 00 00 00 00 00 <func_hi> <func_lo>, CAN 0x07C0 FUNC_COMMAND.
 * The reply arrives on 01B60003 as CAN 0x7B2 FUNC_COMMAND_RES; its byte 0 is the
 * result: 0x00 NO_ERROR, 0x01 UART_ERROR, 0x02 ECU_RESPONSE_ERROR. */
#define FUNC_ENGINE_STOP   0x0402
#define FUNC_ECO_ON        0x0403
#define FUNC_ECO_OFF       0x0404
#define STOP_CMD_TRIES     4
#define ECO_CMD_TRIES      2
#define CMD_REPLY_WAIT_MS  1500
#define EU3200I_TANK_ML    4700.0f

typedef struct {
    uint16_t val_handle;
    uint16_t cccd_handle;
    uint8_t properties;
} chr_info_t;

static struct {
    uint16_t conn_handle;
    bool nimble_inited;
    bool synced;
    bool connected;
    bool stream_active;
    bool stop_requested;
    char stop_source[24];
    bool ui_scan_requested;
    bool reconnect_requested;
    bool target_seen;
    bool quick_probe_mode;
    ble_addr_t target_addr;

    uint16_t gen_svc_start, gen_svc_end;
    uint16_t bt_svc_start, bt_svc_end;
    chr_info_t chr_req, chr_resp, chr_can, chr_err, chr_auth, chr_serial;

    SemaphoreHandle_t op_sem;
    int op_status;
    uint8_t read_buf[32];
    uint16_t read_len;
    int64_t last_req_write_ms;
    int eco_requested;          /* -1 none, 0 Eco OFF (Regular), 1 Eco ON */
    char eco_source[24];
    volatile uint32_t cmd_res_seq; /* incremented on each 0x7B2 reply */
    volatile uint8_t cmd_res_status;
    uint8_t cmd_res_raw[16];
    uint8_t cmd_res_len;
} s_ble;

/* Honda BT unit paces chr_req writes (~250 ms); faster writes get ATT 0x03 (rc=259). */
#define REQ_WRITE_SPACING_MS   350
#define REQ_WRITE_RETRY_MS     400
#define REQ_WRITE_ATTEMPTS     3
#define REQ_RC_WRITE_NOT_PERMITTED 259

static uint8_t s_own_addr_type;
static volatile int s_diag_adv_rssi = 127;
static volatile int64_t s_diag_attempt_ms;
static volatile int64_t s_diag_connect_ms;
static inline int64_t diag_ms(void) { return esp_timer_get_time() / 1000; }
static TaskHandle_t s_worker_task = NULL;

/* RX frame counters and ring buffers served by GET /api/can_debug. */
#define CAN_DBG_SLOTS       24
#define CAN_DBG_RECENT      40
#define CAN_DBG_RAW_MAX     32
#define CAN_DBG_RECENT_RAW  24
#define RX_COPY_MAX         256

enum { CH_RESP = 0, CH_CAN = 1, CH_ERR = 2, CH_UNK = 3, CH_COUNT = 4 };

typedef struct {
    uint8_t ch;
    uint16_t can_id;
    uint32_t count;
    uint16_t last_len;
    int64_t last_ts_ms;
    uint8_t raw_len;
    uint8_t last_raw[CAN_DBG_RAW_MAX];
} can_dbg_slot_t;

typedef struct {
    int64_t ts_ms;
    uint8_t ch;
    uint16_t handle;
    uint16_t len;
    uint16_t can_id;
    uint8_t raw_len;
    uint8_t raw[CAN_DBG_RECENT_RAW];
} can_dbg_recent_t;

static struct {
    SemaphoreHandle_t mtx;
    uint32_t total[CH_COUNT];
    uint32_t slot_count;
    can_dbg_slot_t slots[CAN_DBG_SLOTS];
    uint32_t recent_head;
    uint32_t recent_count;
    can_dbg_recent_t recent[CAN_DBG_RECENT];
    uint32_t conn_rx;      /* notifications seen in the current connection */
    uint32_t dropped_slots;
} s_dbg;

static const char *ch_name(uint8_t ch)
{
    switch (ch) {
    case CH_RESP: return "resp";
    case CH_CAN: return "can";
    case CH_ERR: return "err";
    default: return "unk";
    }
}

static void hex_str(char *out, size_t outsz, const uint8_t *p, size_t n)
{
    size_t o = 0;
    if (outsz) out[0] = '\0';
    for (size_t i = 0; i < n && o + 3 < outsz; i++) {
        o += (size_t)snprintf(out + o, outsz - o, "%s%02x", i ? " " : "", p[i]);
    }
}

static void dbg_init(void)
{
    if (!s_dbg.mtx) s_dbg.mtx = xSemaphoreCreateMutex();
}

static void set_ble_status(ble_state_t st, const char *detail)
{
    bridge_state_lock();
    bridge_state_t *bs = bridge_state_ptr();
    bs->ble_state = st;
    if (detail) strlcpy(bs->ble_detail, detail, sizeof(bs->ble_detail));
    bridge_state_unlock();
}

static uint16_t voltage_from_setting(uint8_t s)
{
    switch (s) {
    case 1: return 100; case 2: return 110; case 3: return 115; case 4: return 120;
    case 5: return 220; case 6: return 230; case 7: return 240; default: return 0;
    }
}

static uint64_t parse_error_mask(const uint8_t *p, size_t len)
{
    uint64_t mask = 0;
    if (len > 8) len = 8;
    for (size_t i = 0; i < len; i++) mask |= ((uint64_t)p[i]) << (i * 8);
    return mask;
}

static void log_active_alerts(void);
static void parse_can_frame(const uint8_t *data, uint16_t len, uint16_t id_offset, const char *chn)
{
    if (len < id_offset + 2 || len < 8) return;
    uint16_t can_id = ((uint16_t)data[id_offset] << 8) | data[id_offset + 1];
    const uint8_t *p = data + (len - 8);

    uint32_t hours_to_cache = 0;
    uint8_t fuel_to_cache = 255;
    bool engine_changed = false;
    bool now_running = false;
    bool state_changed = false;
    bool alerts_changed = false;
    bool eco_changed = false;
    bool eco_now = false;
    char chg[96] = {0};
    int64_t now_ms = esp_timer_get_time() / 1000;

    bridge_state_lock();
    bridge_state_t *bs = bridge_state_ptr();
    bs->last_telemetry_ms = now_ms;
    bs->last_honda_seen_ms = now_ms;

    switch (can_id) {
    case CAN_ECU_STATUS: {
        bool prev = bs->engine_running;
        {
            bool new_eco = (p[2] == 0 || p[2] == 2);
            if (bs->engine_mode != p[0] || bs->eco_mode != new_eco) state_changed = true;
            if (bs->eco_mode != new_eco) { eco_changed = true; eco_now = new_eco; }
            snprintf(chg, sizeof(chg), "mode %u->%u eco_b2 %u eco %d->%d",
                     bs->engine_mode, p[0], p[2], bs->eco_mode, new_eco);
        }
        bs->engine_mode = p[0];
        bs->engine_running = (p[0] > 0);
        bs->eco_mode = (p[2] == 0 || p[2] == 2);
        if (prev != bs->engine_running) {
            engine_changed = true;
            now_running = bs->engine_running;
        }
        break;
    }
    case CAN_INV_INFO: {
        uint16_t np = ((uint16_t)p[0] << 8) | p[1];
        uint16_t nv = (uint16_t)p[2] | ((uint16_t)p[3] << 8); /* voltage is little-endian */
        uint16_t ni = ((uint16_t)p[4] << 8) | p[5];
        if (np != bs->power_watts || nv != bs->voltage_v ||
            (float)ni / 500.0f != bs->current_a) state_changed = true;
        snprintf(chg, sizeof(chg), "power %u->%u voltage %u->%u curr_raw %u",
                 bs->power_watts, np, bs->voltage_v, nv, ni);
        bs->power_watts = np;
        bs->voltage_v = nv;
        bs->current_a = (float)ni / 500.0f;
        break;
    }
    case CAN_INV_INFO2: {
        uint16_t nh = ((uint16_t)p[4] << 8) | p[5];
        if (nh != bs->runtime_hours) state_changed = true;
        snprintf(chg, sizeof(chg), "hours %u->%u", (unsigned)bs->runtime_hours, nh);
        bs->runtime_hours = nh;
        hours_to_cache = bs->runtime_hours;
        break;
    }
    case CAN_ECU_INFO_ETC:
        bs->fuel_ml = ((uint16_t)p[0] << 8) | p[1];
        bs->fuel_remaining_min = ((uint16_t)p[2] << 8) | p[3];
        bs->fuel_level_discrete = p[5];
        state_changed = true; /* fuel frames are rare; always log */
        snprintf(chg, sizeof(chg), "fuel_ml %u rem_min %u gauge %u",
                 bs->fuel_ml, bs->fuel_remaining_min, bs->fuel_level_discrete);
        {
            int pct = (int)lroundf(((float)bs->fuel_ml / EU3200I_TANK_ML) * 100.0f);
            if (pct < 0) pct = 0;
            if (pct > 100) pct = 100;
            bs->fuel_pct = (uint8_t)pct;
            bs->fuel_valid = true;
            fuel_to_cache = bs->fuel_pct;
        }
        break;
    case CAN_OUTPUT_SETTING:
        bs->voltage_setting_v = voltage_from_setting(p[0]);
        break;
    case CAN_ECU_ERROR: {
        uint64_t m = parse_error_mask(p, 8);
        if (m != bs->ecu_error_mask) { state_changed = true; alerts_changed = true; }
        snprintf(chg, sizeof(chg), "ecu alerts %08lx%08lx->%08lx%08lx",
                 (unsigned long)(bs->ecu_error_mask >> 32), (unsigned long)bs->ecu_error_mask,
                 (unsigned long)(m >> 32), (unsigned long)m);
        bs->ecu_error_mask = m;
        break;
    }
    case CAN_INV_ERROR: {
        uint64_t m = parse_error_mask(p, 8);
        if (m != bs->inv_error_mask) { state_changed = true; alerts_changed = true; }
        snprintf(chg, sizeof(chg), "inv alerts %08lx%08lx->%08lx%08lx",
                 (unsigned long)(bs->inv_error_mask >> 32), (unsigned long)bs->inv_error_mask,
                 (unsigned long)(m >> 32), (unsigned long)m);
        bs->inv_error_mask = m;
        break;
    }
    case CAN_BT_ERROR: {
        uint64_t m = parse_error_mask(p, 8);
        if (m != bs->bt_error_mask) { state_changed = true; alerts_changed = true; }
        snprintf(chg, sizeof(chg), "bt alerts %08lx%08lx->%08lx%08lx",
                 (unsigned long)(bs->bt_error_mask >> 32), (unsigned long)bs->bt_error_mask,
                 (unsigned long)(m >> 32), (unsigned long)m);
        bs->bt_error_mask = m;
        break;
    }
    default:
        break;
    }
    bridge_state_unlock();

    bridge_state_recompute_warnings();
    if (alerts_changed) log_active_alerts();
    if (engine_changed) {
        event_log_add("GEN", "Engine state -> %s", now_running ? "RUNNING" : "STOPPED");
    }
    if (eco_changed) {
        event_log_add("GEN", "Eco mode -> %s", eco_now ? "ECO" : "REGULAR");
    }
    /* Per-frame CAN change details stay in /api/can_debug, not the event log. */
    (void)chn; (void)state_changed; (void)chg;
    if (hours_to_cache > 0 || fuel_to_cache <= 100) {
        app_config_update_cached_metrics(hours_to_cache, fuel_to_cache);
    }
}

static int on_gatt_write(uint16_t ch, const struct ble_gatt_error *err, struct ble_gatt_attr *a, void *arg)
{
    (void)ch; (void)a; (void)arg;
    s_ble.op_status = err ? err->status : 0;
    xSemaphoreGive(s_ble.op_sem);
    return 0;
}

static int on_gatt_read(uint16_t ch, const struct ble_gatt_error *err, struct ble_gatt_attr *a, void *arg)
{
    (void)ch; (void)arg;
    s_ble.op_status = err ? err->status : 0;
    s_ble.read_len = 0;
    if (err && err->status == 0 && a && a->om) {
        uint16_t len = OS_MBUF_PKTLEN(a->om);
        if (len >= sizeof(s_ble.read_buf)) len = sizeof(s_ble.read_buf) - 1;
        os_mbuf_copydata(a->om, 0, len, s_ble.read_buf);
        s_ble.read_buf[len] = '\0';
        s_ble.read_len = len;
    }
    xSemaphoreGive(s_ble.op_sem);
    return 0;
}

static int on_disc_svc(uint16_t ch, const struct ble_gatt_error *err, const struct ble_gatt_svc *svc, void *arg)
{
    (void)ch; (void)arg;
    if (err->status == 0 && svc) {
        if (ble_uuid_cmp(&svc->uuid.u, &UUID_GEN_DATA_SVC.u) == 0) {
            s_ble.gen_svc_start = svc->start_handle;
            s_ble.gen_svc_end = svc->end_handle;
        } else if (ble_uuid_cmp(&svc->uuid.u, &UUID_BT_UNIT_SVC.u) == 0) {
            s_ble.bt_svc_start = svc->start_handle;
            s_ble.bt_svc_end = svc->end_handle;
        }
    } else if (err->status == BLE_HS_EDONE || err->status != 0) {
        s_ble.op_status = (err->status == BLE_HS_EDONE) ? 0 : err->status;
        xSemaphoreGive(s_ble.op_sem);
    }
    return 0;
}

static int on_disc_chr(uint16_t ch, const struct ble_gatt_error *err, const struct ble_gatt_chr *chr, void *arg)
{
    (void)ch; (void)arg;
    if (err->status == 0 && chr) {
        chr_info_t *dst = NULL;
        if (ble_uuid_cmp(&chr->uuid.u, &UUID_GEN_DATA_REQ.u) == 0) dst = &s_ble.chr_req;
        else if (ble_uuid_cmp(&chr->uuid.u, &UUID_GEN_DATA_RESP.u) == 0) dst = &s_ble.chr_resp;
        else if (ble_uuid_cmp(&chr->uuid.u, &UUID_GEN_CAN_DATA.u) == 0) dst = &s_ble.chr_can;
        else if (ble_uuid_cmp(&chr->uuid.u, &UUID_GEN_ERR_WARN.u) == 0) dst = &s_ble.chr_err;
        else if (ble_uuid_cmp(&chr->uuid.u, &UUID_BT_AUTH_CHR.u) == 0) dst = &s_ble.chr_auth;
        else if (ble_uuid_cmp(&chr->uuid.u, &UUID_BT_SERIAL_CHR.u) == 0) dst = &s_ble.chr_serial;
        if (dst) { dst->val_handle = chr->val_handle; dst->properties = chr->properties; }
    } else if (err->status == BLE_HS_EDONE || err->status != 0) {
        s_ble.op_status = (err->status == BLE_HS_EDONE) ? 0 : err->status;
        xSemaphoreGive(s_ble.op_sem);
    }
    return 0;
}

static int on_disc_dsc(uint16_t ch, const struct ble_gatt_error *err, uint16_t val_h,
                       const struct ble_gatt_dsc *dsc, void *arg)
{
    (void)ch; (void)val_h;
    chr_info_t *dst = (chr_info_t *)arg;
    if (err->status == 0 && dsc) {
        /* Discovery runs from the characteristic value handle to the service
           end, so later characteristics' CCCDs appear too. Keep ONLY the first
           0x2902 after this characteristic's value handle: that is its own CCCD. */
        if (dst->cccd_handle == 0 && dsc->handle > dst->val_handle &&
            ble_uuid_cmp(&dsc->uuid.u, &UUID_CCCD.u) == 0) {
            dst->cccd_handle = dsc->handle;
        }
    } else if (err->status == BLE_HS_EDONE || err->status != 0) {
        s_ble.op_status = (err->status == BLE_HS_EDONE) ? 0 : err->status;
        xSemaphoreGive(s_ble.op_sem);
    }
    return 0;
}

static int wait_op(uint32_t timeout_ms)
{
    if (xSemaphoreTake(s_ble.op_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) return BLE_HS_ETIMEOUT;
    return s_ble.op_status;
}

static int gatt_write_sync(uint16_t handle, const uint8_t *buf, uint16_t len)
{
    if (!handle || !s_ble.connected) return BLE_HS_ENOTCONN;
    xSemaphoreTake(s_ble.op_sem, 0);
    int rc = ble_gattc_write_flat(s_ble.conn_handle, handle, buf, len, on_gatt_write, NULL);
    return (rc == 0) ? wait_op(5000) : rc;
}

/* Write to BT_AUTH_CHAR: use write-without-response only if the characteristic
   supports that and not write-with-response. */
static int auth_write(const char *what, const uint8_t *buf, uint16_t len)
{
    uint8_t props = s_ble.chr_auth.properties;
    int rc;
    const char *mode;
    if ((props & BLE_GATT_CHR_PROP_WRITE_NO_RSP) && !(props & BLE_GATT_CHR_PROP_WRITE)) {
        mode = "no-rsp";
        rc = (!s_ble.chr_auth.val_handle || !s_ble.connected) ? BLE_HS_ENOTCONN
             : ble_gattc_write_no_rsp_flat(s_ble.conn_handle, s_ble.chr_auth.val_handle, buf, len);
    } else {
        mode = "rsp";
        rc = gatt_write_sync(s_ble.chr_auth.val_handle, buf, len);
    }
    if (rc != 0) {
        event_log_add("AUTH", "%s write (%s, len=%u, auth props=0x%02x) rc=%d", what, mode, len, props, rc);
    }
    return rc;
}

static int gatt_subscribe_sync(chr_info_t *c, uint16_t end_handle)
{
    if (!c->val_handle || !s_ble.connected) return BLE_HS_EINVAL;
    if (c->cccd_handle == 0) {
        xSemaphoreTake(s_ble.op_sem, 0);
        int rc = ble_gattc_disc_all_dscs(s_ble.conn_handle, c->val_handle, end_handle, on_disc_dsc, c);
        int wrc = (rc == 0) ? wait_op(5000) : rc;
        if (wrc != 0) {
            event_log_add("SUB", "desc discovery failed val=%u rc=%d", (unsigned)c->val_handle, wrc);
            return BLE_HS_ENOENT;
        }
    }
    if (c->cccd_handle == 0) {
        event_log_add("SUB", "no CCCD found val=%u props=0x%02x", (unsigned)c->val_handle, c->properties);
        return BLE_HS_ENOENT;
    }
    uint8_t val[2] = { (c->properties & BLE_GATT_CHR_PROP_INDICATE) ? 0x02 : 0x01, 0x00 };
    return gatt_write_sync(c->cccd_handle, val, 2);
}

static int subscribe_logged(const char *name, chr_info_t *c, uint16_t end_handle)
{
    int rc = gatt_subscribe_sync(c, end_handle);
    if (rc != 0) {
        event_log_add("SUB", "%s subscribe failed val=%u cccd=%u rc=%d",
                      name, (unsigned)c->val_handle, (unsigned)c->cccd_handle, rc);
    }
    return rc;
}

static void build_unlock_frame(uint8_t out[9], const char *pwd)
{
    memset(out, 0, 9);
    out[0] = 0x01;
    bool all_zero = true;
    if (pwd && pwd[0] != '\0') {
        for (const char *p = pwd; *p; p++) if (*p != '0') { all_zero = false; break; }
    }
    const char *src = all_zero ? "00000000" : pwd;
    size_t n = strlen(src);
    if (n > 8) n = 8;
    memcpy(out + 1, src, n);
}

static bool is_honda_adv_name(const char *name)
{
    return (strncmp(name, "EBKJ", 4) == 0 || strncmp(name, "EAMT", 4) == 0 ||
            strncmp(name, "EEJD", 4) == 0 || strncmp(name, "EBMC", 4) == 0 ||
            strncmp(name, "EBJC", 4) == 0);
}

static void record_scan_item(const ble_addr_t *addr, int8_t rssi, const char *name)
{
    bridge_state_lock();
    bridge_state_t *bs = bridge_state_ptr();
    for (int i = 0; i < bs->scan_count; i++) {
        if (memcmp(bs->scan_items[i].mac, addr->val, 6) == 0) {
            bs->scan_items[i].rssi = rssi;
            if (name[0] != '\0') strlcpy(bs->scan_items[i].name, name, sizeof(bs->scan_items[i].name));
            bridge_state_unlock();
            return;
        }
    }
    if (bs->scan_count < MAX_SCAN_RESULTS) {
        ble_scan_item_t *it = &bs->scan_items[bs->scan_count++];
        memcpy(it->mac, addr->val, 6);
        it->addr_type = addr->type;
        it->rssi = rssi;
        strlcpy(it->name, name, sizeof(it->name));
    }
    bridge_state_unlock();
}

static void dbg_record_rx(uint8_t ch, uint16_t h, uint16_t len, uint16_t can_id,
                         const uint8_t *buf, uint16_t clen)
{
    int64_t now_ms = esp_timer_get_time() / 1000;
    if (s_dbg.mtx) {
        xSemaphoreTake(s_dbg.mtx, portMAX_DELAY);
        s_dbg.total[ch]++;
        s_dbg.conn_rx++;

        can_dbg_slot_t *slot = NULL;
        for (uint32_t i = 0; i < s_dbg.slot_count; i++) {
            if (s_dbg.slots[i].ch == ch && s_dbg.slots[i].can_id == can_id) { slot = &s_dbg.slots[i]; break; }
        }
        if (!slot && s_dbg.slot_count < CAN_DBG_SLOTS) {
            slot = &s_dbg.slots[s_dbg.slot_count++];
            memset(slot, 0, sizeof(*slot));
            slot->ch = ch;
            slot->can_id = can_id;
        }
        if (slot) {
            slot->count++;
            slot->last_len = len;
            slot->last_ts_ms = now_ms;
            slot->raw_len = clen > CAN_DBG_RAW_MAX ? CAN_DBG_RAW_MAX : (uint8_t)clen;
            if (buf) memcpy(slot->last_raw, buf, slot->raw_len);
        } else {
            s_dbg.dropped_slots++;
        }

        can_dbg_recent_t *r = &s_dbg.recent[s_dbg.recent_head];
        r->ts_ms = now_ms;
        r->ch = ch;
        r->handle = h;
        r->len = len;
        r->can_id = can_id;
        r->raw_len = clen > CAN_DBG_RECENT_RAW ? CAN_DBG_RECENT_RAW : (uint8_t)clen;
        if (buf) memcpy(r->raw, buf, r->raw_len);
        s_dbg.recent_head = (s_dbg.recent_head + 1) % CAN_DBG_RECENT;
        if (s_dbg.recent_count < CAN_DBG_RECENT) s_dbg.recent_count++;
        xSemaphoreGive(s_dbg.mtx);
    }

    /* Normal RX frames are kept in the /api/can_debug ring only. Log only
       malformed frames, and at most once per 10 s per kind. */
    if (len > 64 || len < 12) {
        static int64_t last_odd_log_ms;
        if (now_ms - last_odd_log_ms > 10000) {
            last_odd_log_ms = now_ms;
            char hex[3 * CAN_DBG_RECENT_RAW + 1];
            size_t n = clen > CAN_DBG_RECENT_RAW ? CAN_DBG_RECENT_RAW : clen;
            hex_str(hex, sizeof(hex), buf, buf ? n : 0);
            event_log_add("RX", "odd frame %s h=%u len=%u id=0x%03X%s%s [%s]",
                          ch_name(ch), h, len, can_id,
                          len > 64 ? " LONG" : "", len < 12 ? " SHORT" : "", hex);
        }
    }
}

static int gap_event_cb(struct ble_gap_event *ev, void *arg)
{
    (void)arg;
    switch (ev->type) {
    case BLE_GAP_EVENT_DISC: {
        struct ble_hs_adv_fields fields;
        memset(&fields, 0, sizeof(fields));
        ble_hs_adv_parse_fields(&fields, ev->disc.data, ev->disc.length_data);
        char name[32] = {0};
        if (fields.name && fields.name_len > 0) {
            int l = fields.name_len < 31 ? fields.name_len : 31;
            memcpy(name, fields.name, l);
        }

        bool is_honda = is_honda_adv_name(name);
        if (!is_honda && fields.uuids128) {
            for (int i = 0; i < fields.num_uuids128; i++) {
                if (ble_uuid_cmp(&fields.uuids128[i].u, &UUID_GEN_DATA_SVC.u) == 0) {
                    is_honda = true; break;
                }
            }
        }

        app_config_t cfg;
        app_config_get(&cfg);
        if (s_ble.quick_probe_mode) {
            if (cfg.gen.configured && memcmp(ev->disc.addr.val, cfg.gen.mac, 6) == 0) {
                s_ble.target_addr = ev->disc.addr;
                s_ble.target_seen = true;
                ble_gap_disc_cancel();
                xSemaphoreGive(s_ble.op_sem);
            }
            return 0;
        }

        bridge_state_t snap;
        bridge_state_snapshot(&snap);
        if (snap.ui_scan_active && (is_honda || name[0] != '\0')) {
            if (is_honda || snap.scan_count < MAX_SCAN_RESULTS) {
                record_scan_item(&ev->disc.addr, ev->disc.rssi, name);
            }
        }

        if (cfg.gen.configured && !snap.ui_scan_active &&
            memcmp(ev->disc.addr.val, cfg.gen.mac, 6) == 0) {
            bridge_state_lock();
            bridge_state_ptr()->last_honda_seen_ms = esp_timer_get_time() / 1000;
            bridge_state_unlock();
            s_diag_adv_rssi = ev->disc.rssi;
            s_ble.target_addr = ev->disc.addr;
            s_ble.target_seen = true;
            ble_gap_disc_cancel();
            if (s_worker_task) xTaskNotifyGive(s_worker_task);
        }
        return 0;
    }

    case BLE_GAP_EVENT_DISC_COMPLETE:
        if (s_ble.quick_probe_mode) {
            xSemaphoreGive(s_ble.op_sem);
            return 0;
        }
        bridge_state_lock();
        bridge_state_ptr()->ui_scan_active = false;
        bridge_state_unlock();
        if (s_worker_task) xTaskNotifyGive(s_worker_task);
        return 0;

    case BLE_GAP_EVENT_CONNECT:
        s_ble.connected = (ev->connect.status == 0);
        if (s_ble.connected) {
            s_ble.conn_handle = ev->connect.conn_handle;
            s_diag_connect_ms = diag_ms();
        }
        s_ble.op_status = ev->connect.status;
        xSemaphoreGive(s_ble.op_sem);
        return 0;

    case BLE_GAP_EVENT_ENC_CHANGE:
        s_ble.op_status = ev->enc_change.status;
        xSemaphoreGive(s_ble.op_sem);
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        event_log_add("BLE", "Honda disconnected (reason 0x%02x) %d ms after connect, adv rssi=%d",
                      ev->disconnect.reason,
                      s_diag_connect_ms ? (int)(diag_ms() - s_diag_connect_ms) : -1,
                      s_diag_adv_rssi);
        s_ble.connected = false;
        s_ble.stream_active = false;
        board_hw_set_led(false);
        bridge_state_lock();
        bridge_state_t *bs = bridge_state_ptr();
        bs->honda_connected = false;
        bs->engine_running = false;
        bs->eco_mode = false;
        bs->power_watts = 0;
        bs->voltage_v = 0;
        bs->current_a = 0.0f;
        bridge_state_unlock();
        bridge_state_recompute_warnings();
        if (s_worker_task) xTaskNotifyGive(s_worker_task);
        return 0;

    case BLE_GAP_EVENT_NOTIFY_RX: {
        uint16_t h = ev->notify_rx.attr_handle;
        uint16_t len = OS_MBUF_PKTLEN(ev->notify_rx.om);
        uint8_t ch = CH_UNK;
        if (h == s_ble.chr_resp.val_handle && h != 0) ch = CH_RESP;
        else if (h == s_ble.chr_can.val_handle && h != 0) ch = CH_CAN;
        else if (h == s_ble.chr_err.val_handle && h != 0) ch = CH_ERR;
        uint16_t id_off = (ch == CH_RESP) ? 4 : 3;
        if (len > RX_COPY_MAX) {
            event_log_add("RX", "%s h=%u len=%u exceeds %u-byte buffer; truncated",
                          ch_name(ch), h, len, RX_COPY_MAX);
        }
        if (len > 0) {
            uint8_t buf[RX_COPY_MAX];
            uint16_t clen = len > RX_COPY_MAX ? RX_COPY_MAX : len;
            os_mbuf_copydata(ev->notify_rx.om, 0, clen, buf);
            uint16_t can_id = 0xFFFF;
            if (clen >= id_off + 2) can_id = ((uint16_t)buf[id_off] << 8) | buf[id_off + 1];
            dbg_record_rx(ch, h, len, can_id, buf, clen);
            if (ch == CH_RESP && can_id == CAN_FUNC_COMMAND_RES) {
                s_ble.cmd_res_status = buf[0];
                s_ble.cmd_res_len = clen > sizeof(s_ble.cmd_res_raw) ? sizeof(s_ble.cmd_res_raw) : (uint8_t)clen;
                memcpy(s_ble.cmd_res_raw, buf, s_ble.cmd_res_len);
                s_ble.cmd_res_seq++;
            }
            if (ch == CH_RESP) parse_can_frame(buf, clen, 4, "resp");
            else if (ch == CH_CAN || ch == CH_ERR) parse_can_frame(buf, clen, 3, ch_name(ch));
        } else {
            dbg_record_rx(ch, h, 0, 0xFFFF, NULL, 0);
        }
        return 0;
    }

    default:
        return 0;
    }
}

static bool s_fast_retry;
#define FAST_RETRY_SCAN_MS        12000
#define LOWPOWER_SCAN_REFRESH_MS  45000

static int req_write_paced(const uint8_t *pkt, uint16_t len, const char *what)
{
    int rc = BLE_HS_ENOTCONN;
    for (int attempt = 1; attempt <= REQ_WRITE_ATTEMPTS; attempt++) {
        if (s_ble.last_req_write_ms != 0) {
            int64_t elapsed = esp_timer_get_time() / 1000 - s_ble.last_req_write_ms;
            if (elapsed < REQ_WRITE_SPACING_MS) {
                vTaskDelay(pdMS_TO_TICKS(REQ_WRITE_SPACING_MS - elapsed) + 1);
            }
        }
        rc = gatt_write_sync(s_ble.chr_req.val_handle, pkt, len);
        s_ble.last_req_write_ms = esp_timer_get_time() / 1000;
        if (rc != REQ_RC_WRITE_NOT_PERMITTED || attempt == REQ_WRITE_ATTEMPTS) break;
        vTaskDelay(pdMS_TO_TICKS(REQ_WRITE_RETRY_MS));
        if (!s_ble.connected) break;
    }
    return rc;
}

static int send_stream_ctrl(bool start)
{
    uint8_t pkt[14] = {0};
    pkt[0] = start ? 0x03 : 0x04;
    pkt[1] = start ? 0x01 : 0x00;
    int rc = req_write_paced(pkt, sizeof(pkt), start ? "stream start" : "stream stop");
    if (rc == 0) s_ble.stream_active = start;
    if (rc != 0) {
        event_log_add("STREAM", "stream %s failed rc=%d", start ? "start" : "stop", rc);
    }
    return rc;
}

static void request_status_values(void)
{
    static const uint16_t ids[] = {
        0x102, CAN_ECU_STATUS, 0x322, CAN_INV_INFO,
        0x342, CAN_INV_INFO2, CAN_ECU_INFO_ETC, CAN_OUTPUT_SETTING
    };
    char line[112];
    size_t o = (size_t)snprintf(line, sizeof(line), "Req status rcs:");
    for (size_t i = 0; i < sizeof(ids) / sizeof(ids[0]); i++) {
        uint8_t pkt[14] = {0};
        pkt[0] = 0x02; pkt[1] = 0x08;
        pkt[4] = (ids[i] >> 8) & 0xFF;
        pkt[5] = ids[i] & 0xFF;
        int rc = req_write_paced(pkt, sizeof(pkt), "status request");
        if (o < sizeof(line)) o += (size_t)snprintf(line + o, sizeof(line) - o, " %03X=%d", ids[i], rc);
    }
    bool any_fail = false;
    for (size_t i = 0; i < sizeof(ids) / sizeof(ids[0]); i++) {
        char okpat[12];
        snprintf(okpat, sizeof(okpat), "%03X=0", ids[i]);
        const char *f = strstr(line, okpat);
        if (!f || (f[strlen(okpat)] != '\0' && f[strlen(okpat)] != ' ')) { any_fail = true; break; }
    }
    if (any_fail) event_log_add("REQ", "%s", line);
}

static const char *cmd_status_name(uint8_t st)
{
    switch (st) {
    case 0x00: return "NO_ERROR";
    case 0x01: return "UART_ERROR";
    case 0x02: return "ECU_RESPONSE_ERROR";
    default: return "UNKNOWN";
    }
}

static void log_active_alerts(void)
{
    bridge_state_t snap;
    bridge_state_snapshot(&snap);
    uint8_t act[HONDA_ALERT_MAX];
    size_t n = honda_alerts_active(&snap, act);
    if (n == 0) {
        event_log_add("ALERT", "No active Honda alerts");
        return;
    }
    char line[120];
    size_t o = 0;
    for (size_t i = 0; i < n; i++) {
        const honda_alert_def_t *d = honda_alerts_def(act[i]);
        int w = snprintf(line + o, sizeof(line) - o, "%s%s %s", i ? ", " : "", d->code, d->name);
        if (w < 0 || o + (size_t)w >= sizeof(line) - 4) { strlcpy(line + o, " ...", sizeof(line) - o); break; }
        o += (size_t)w;
    }
    event_log_add("ALERT", "%u active: %s", (unsigned)n, line);
}

/* Pause stream, send a FUNC_COMMAND frame (retry until 0x7B2 reply says
 * NO_ERROR or tries run out), then restart the stream. Runs on the BLE worker. */
static void execute_func_command(const char *tag, const char *name, uint16_t func,
                                 int max_tries, const char *src)
{
    if (!s_ble.connected || !s_ble.chr_req.val_handle) {
        event_log_add(tag, "Skipped %s (%s): Honda not connected", name, src);
        return;
    }
    bool was_active = s_ble.stream_active;
    int pause_rc = send_stream_ctrl(false);
    vTaskDelay(pdMS_TO_TICKS(100));

    uint8_t pkt[14] = {0};
    pkt[0] = 0x01;
    pkt[1] = 0x08;
    pkt[4] = (CAN_FUNC_COMMAND >> 8) & 0xFF;
    pkt[5] = CAN_FUNC_COMMAND & 0xFF;
    pkt[6] = 0x40;
    pkt[12] = (func >> 8) & 0xFF;
    pkt[13] = func & 0xFF;
    char hex[3 * 14 + 1];
    hex_str(hex, sizeof(hex), pkt, sizeof(pkt));

    bool ok = false;
    int tries = 0;
    for (tries = 1; tries <= max_tries && s_ble.connected; tries++) {
        uint32_t seq_before = s_ble.cmd_res_seq;
        int rc = req_write_paced(pkt, sizeof(pkt), name);
        event_log_add(tag, "%s 0x%04X try %d/%d (src=%s) [%s] rc=%d",
                      name, func, tries, max_tries, src, hex, rc);
        int64_t deadline = esp_timer_get_time() / 1000 + CMD_REPLY_WAIT_MS;
        while (s_ble.connected && s_ble.cmd_res_seq == seq_before &&
               esp_timer_get_time() / 1000 < deadline) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        if (s_ble.cmd_res_seq != seq_before) {
            char rhex[3 * 16 + 1];
            hex_str(rhex, sizeof(rhex), s_ble.cmd_res_raw, s_ble.cmd_res_len);
            event_log_add(tag, "%s reply 0x7B2: byte0=0x%02x %s [%s]", name,
                          s_ble.cmd_res_status, cmd_status_name(s_ble.cmd_res_status), rhex);
            if (s_ble.cmd_res_status == 0x00) { ok = true; break; }
        } else {
            event_log_add(tag, "%s: no 0x7B2 reply within %d ms", name, CMD_REPLY_WAIT_MS);
        }
    }
    if (tries > max_tries) tries = max_tries;

    vTaskDelay(pdMS_TO_TICKS(300));
    int resume_rc = -1;
    if (s_ble.connected) resume_rc = send_stream_ctrl(true);
    event_log_add(tag, "%s done: ok=%d tries=%d was_streaming=%d pause_rc=%d resume_rc=%d",
                  name, ok, tries, was_active, pause_rc, resume_rc);
}

static void execute_stop_command(const char *src)
{
    execute_func_command("STOP", "Engine stop", FUNC_ENGINE_STOP, STOP_CMD_TRIES, src);
}

static void execute_eco_command(bool on, const char *src)
{
    execute_func_command("ECO", on ? "Eco ON" : "Eco OFF (Regular)",
                         on ? FUNC_ECO_ON : FUNC_ECO_OFF, ECO_CMD_TRIES, src);
}

static bool connect_and_run_session(const gen_cfg_t *gcfg)
{
    memset(&s_ble.chr_req, 0, sizeof(s_ble.chr_req));
    memset(&s_ble.chr_resp, 0, sizeof(s_ble.chr_resp));
    memset(&s_ble.chr_can, 0, sizeof(s_ble.chr_can));
    memset(&s_ble.chr_err, 0, sizeof(s_ble.chr_err));
    memset(&s_ble.chr_auth, 0, sizeof(s_ble.chr_auth));
    memset(&s_ble.chr_serial, 0, sizeof(s_ble.chr_serial));
    s_ble.gen_svc_start = s_ble.gen_svc_end = 0;
    s_ble.bt_svc_start = s_ble.bt_svc_end = 0;
    s_dbg.conn_rx = 0;
    s_ble.last_req_write_ms = 0;
    /* Drop stop/Eco requests made before this connection attempt; requests that
     * arrive while connecting/pairing/subscribing are kept and run once streaming. */
    s_ble.stop_requested = false;
    s_ble.eco_requested = -1;

    set_ble_status(BLE_ST_CONNECTING, "Connecting to Honda BLE...");
    xSemaphoreTake(s_ble.op_sem, 0);
    s_diag_attempt_ms = diag_ms();
    s_diag_connect_ms = 0;
    event_log_add("BLE", "Connect attempt: adv rssi=%d dBm addr_type=%d", s_diag_adv_rssi, s_ble.target_addr.type);
    int rc = ble_gap_connect(s_own_addr_type, &s_ble.target_addr, 15000, NULL, gap_event_cb, NULL);
    int conn_rc = rc != 0 ? rc : wait_op(16000);
    if (conn_rc != 0 || !s_ble.connected) {
        event_log_add("BLE", "Connect failed rc=%d after %d ms, adv rssi=%d", conn_rc,
                      (int)(diag_ms() - s_diag_attempt_ms), s_diag_adv_rssi);
        set_ble_status(BLE_ST_IDLE, "Connect failed; waiting");
        return false;
    }

    set_ble_status(BLE_ST_PAIRING, "Pairing / securing link...");
    xSemaphoreTake(s_ble.op_sem, 0);
    int sec_rc = ble_gap_security_initiate(s_ble.conn_handle);
    if (sec_rc == 0) {
        int8_t crssi = 127;
        int rrc = ble_gap_conn_rssi(s_ble.conn_handle, &crssi);
        struct ble_gap_conn_desc cd;
        int drc = ble_gap_conn_find(s_ble.conn_handle, &cd);
        event_log_add("BLE", "Connected in %d ms; conn rssi=%d (rc=%d) itvl=%u timeout=%u",
                      s_diag_connect_ms ? (int)(s_diag_connect_ms - s_diag_attempt_ms) : -1,
                      rrc == 0 ? crssi : 127, rrc,
                      drc == 0 ? cd.conn_itvl : 0, drc == 0 ? cd.supervision_timeout : 0);
    }
    int enc_status = (sec_rc == 0) ? wait_op(8000) : sec_rc;
    {
        struct ble_gap_conn_desc desc;
        int find_rc = ble_gap_conn_find(s_ble.conn_handle, &desc);
        bool enc_ok = (find_rc == 0 && desc.sec_state.encrypted);
        if (sec_rc != 0 || enc_status != 0 || find_rc != 0 || !enc_ok || !s_ble.connected) {
            event_log_add("BLE", "Pairing failed: init_rc=%d enc_status=%d find_rc=%d encrypted=%d; dropping link",
                          sec_rc, enc_status, find_rc,
                          find_rc == 0 ? desc.sec_state.encrypted : -1);
            if (s_ble.connected) {
                ble_gap_terminate(s_ble.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            }
            set_ble_status(BLE_ST_IDLE, "Pairing failed; will retry");
            return false;
        }
        event_log_add("BLE", "Paired/encrypted (bonded=%d)", desc.sec_state.bonded);
    }

    xSemaphoreTake(s_ble.op_sem, 0);
    rc = ble_gattc_disc_all_svcs(s_ble.conn_handle, on_disc_svc, NULL);
    if (rc != 0 || wait_op(8000) != 0 || !s_ble.gen_svc_start || !s_ble.bt_svc_start) {
        ble_gap_terminate(s_ble.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        return false;
    }
    xSemaphoreTake(s_ble.op_sem, 0);
    ble_gattc_disc_all_chrs(s_ble.conn_handle, s_ble.gen_svc_start, s_ble.gen_svc_end, on_disc_chr, NULL);
    wait_op(8000);
    xSemaphoreTake(s_ble.op_sem, 0);
    ble_gattc_disc_all_chrs(s_ble.conn_handle, s_ble.bt_svc_start, s_ble.bt_svc_end, on_disc_chr, NULL);
    wait_op(8000);

    subscribe_logged("resp", &s_ble.chr_resp, s_ble.gen_svc_end);
    subscribe_logged("err", &s_ble.chr_err, s_ble.gen_svc_end);

    if (s_ble.chr_auth.val_handle == 0 || s_ble.chr_serial.val_handle == 0) {
        event_log_add("BLE", "Missing characteristic: auth_handle=%u serial_handle=%u",
                      (unsigned)s_ble.chr_auth.val_handle, (unsigned)s_ble.chr_serial.val_handle);
    }

    set_ble_status(BLE_ST_AUTHENTICATING, "Unlocking with Bluetooth code...");
    uint8_t zero_frame[9] = {0}, unlock_frame[9];
    build_unlock_frame(unlock_frame, gcfg->password);
    rc = auth_write("zero frame", zero_frame, 9);
    if (rc == 0) {
        vTaskDelay(pdMS_TO_TICKS(50));
        rc = auth_write("unlock frame", unlock_frame, 9);
    }
    /* Give the BT unit time to finish processing the unlock before chr_req writes. */
    vTaskDelay(pdMS_TO_TICKS(300));
    if (rc != 0) {
        ble_gap_terminate(s_ble.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        return false;
    }

    subscribe_logged("can", &s_ble.chr_can, s_ble.gen_svc_end);
    send_stream_ctrl(true);
    send_stream_ctrl(false);
    vTaskDelay(pdMS_TO_TICKS(100));

    xSemaphoreTake(s_ble.op_sem, 0);
    rc = ble_gattc_read(s_ble.conn_handle, s_ble.chr_serial.val_handle, on_gatt_read, NULL);
    int rstat = (rc == 0) ? wait_op(5000) : rc;
    /* The serial characteristic read is NOT used as an auth check: on the
       EU3200i (EBKJ) it returns READ_NOT_PERMITTED (0x102) even after bonding
       and successful BT_AUTH_CHAR writes, while live CAN data streams fine.
       Treat any read error as a non-fatal warning and keep the session. */
    if (rstat != 0) {
        event_log_add("BLE", "Serial read skipped (rstat=0x%x); continuing", rstat);
    }

    bridge_state_lock();
    bridge_state_t *bs = bridge_state_ptr();
    bs->honda_connected = true;
    bs->last_honda_seen_ms = esp_timer_get_time() / 1000;
    if (rstat == 0 && s_ble.read_len > 0) {
        strlcpy(bs->serial, (const char *)s_ble.read_buf, sizeof(bs->serial));
    }
    bridge_state_unlock();

    send_stream_ctrl(true);
    request_status_values();
    board_hw_set_led(true);
    set_ble_status(BLE_ST_STREAMING, "Streaming live CAN data");
    event_log_add("BLE", "Connected to Honda (%s)", bs->serial[0] ? bs->serial : gcfg->name);


    while (s_ble.connected && !s_ble.reconnect_requested && !s_ble.ui_scan_requested) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
        if (s_ble.stop_requested) {
            s_ble.stop_requested = false;
            execute_stop_command(s_ble.stop_source);
        }
        if (s_ble.eco_requested >= 0) {
            int e = s_ble.eco_requested;
            s_ble.eco_requested = -1;
            execute_eco_command(e == 1, s_ble.eco_source);
        }
    }
    if (s_ble.connected) ble_gap_terminate(s_ble.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    return true;
}

static void ble_worker_task(void *arg)
{
    (void)arg;
    while (!s_ble.synced) vTaskDelay(pdMS_TO_TICKS(100));

    while (1) {
        if (s_ble.ui_scan_requested) {
            s_ble.ui_scan_requested = false;
            ble_gap_disc_cancel();
            bridge_state_lock();
            bridge_state_t *bs = bridge_state_ptr();
            bs->scan_count = 0;
            bs->ui_scan_active = true;
            bridge_state_unlock();
            set_ble_status(BLE_ST_SCANNING, "Scanning for generators (10s)...");
            struct ble_gap_disc_params dp = { .itvl = 160, .window = 80, .passive = 0 };
            ble_gap_disc(s_own_addr_type, 10000, &dp, gap_event_cb, NULL);
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(11000));
            set_ble_status(BLE_ST_IDLE, "Scan complete");
            continue;
        }

        bool retry_active_scan = s_ble.reconnect_requested || s_fast_retry;
        s_ble.reconnect_requested = false;
        s_fast_retry = false;
        app_config_t cfg;
        app_config_get(&cfg);

        if (!cfg.gen.configured) {
            set_ble_status(BLE_ST_IDLE, "No generator paired yet");
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5000));
            continue;
        }

        s_ble.target_seen = false;

        if (retry_active_scan) {
            /* After Update Code & Retry / Save & Pair: brief active scan so the
               generator is found and connected right away. */
            set_ble_status(BLE_ST_SCANNING, "Retry: active scan for generator (12s)");
            struct ble_gap_disc_params adp = { .itvl = 160, .window = 80, .passive = 0 };
            if (ble_gap_disc(s_own_addr_type, FAST_RETRY_SCAN_MS, &adp, gap_event_cb, NULL) == 0) {
                int64_t deadline = esp_timer_get_time() + (int64_t)(FAST_RETRY_SCAN_MS + 500) * 1000;
                while (!s_ble.target_seen && !s_ble.ui_scan_requested &&
                       esp_timer_get_time() < deadline) {
                    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
                }
                ble_gap_disc_cancel();
            }
            if (s_ble.target_seen && !s_ble.ui_scan_requested) {
                event_log_add("BLE", "Retry scan found generator; connecting");
                bool ok = connect_and_run_session(&cfg.gen);
                /* Session ended (disconnect) or failed: one more fast retry window. */
                s_fast_retry = true;
                (void)ok;
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
            if (s_ble.ui_scan_requested) continue;
        }

        set_ble_status(BLE_ST_IDLE, "Low-power scan for generator");
        uint16_t itvl = (uint16_t)((CONFIG_BRIDGE_BLE_IDLE_SCAN_INTERVAL_MS * 1000) / 625);
        uint16_t win = (uint16_t)((CONFIG_BRIDGE_BLE_IDLE_SCAN_WINDOW_MS * 1000) / 625);
        if (itvl < 0x0010) itvl = 0x0010;
        if (win < 0x0010) win = 0x0010;
        if (win > itvl) win = itvl;

        struct ble_gap_disc_params dp = { .itvl = itvl, .window = win, .passive = 1 };
        /* Finite duration so a silently stalled scan is restarted periodically. */
        if (ble_gap_disc(s_own_addr_type, LOWPOWER_SCAN_REFRESH_MS, &dp, gap_event_cb, NULL) != 0) {
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }
        int64_t scan_deadline = esp_timer_get_time() + (int64_t)(LOWPOWER_SCAN_REFRESH_MS + 2000) * 1000;
        while (!s_ble.target_seen && !s_ble.ui_scan_requested && !s_ble.reconnect_requested &&
               ble_gap_disc_active() && esp_timer_get_time() < scan_deadline) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5000));
        }
        ble_gap_disc_cancel();

        if (s_ble.target_seen && !s_ble.ui_scan_requested) {
            connect_and_run_session(&cfg.gen);
            /* Disconnected or failed: look again quickly with an active scan. */
            s_fast_retry = true;
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
}

static void nimble_on_sync(void)
{
    ble_hs_util_ensure_addr(0);
    ble_hs_id_infer_auto(0, &s_own_addr_type);
    s_ble.synced = true;
}

static void nimble_on_reset(int reason)
{
    ESP_LOGW(TAG, "NimBLE reset reason=%d", reason);
    s_ble.synced = false;
}

static void nimble_host_task(void *arg)
{
    (void)arg;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static void ensure_nimble_init(void)
{
    if (s_ble.nimble_inited) return;
    s_ble.op_sem = xSemaphoreCreateBinary();
    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.reset_cb = nimble_on_reset;
    ble_hs_cfg.sync_cb = nimble_on_sync;
    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_NO_IO;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_store_config_init();
    nimble_port_freertos_init(nimble_host_task);
    s_ble.nimble_inited = true;
    for (int i = 0; i < 50 && !s_ble.synced; i++) vTaskDelay(pdMS_TO_TICKS(50));
}

/* Used on deep-sleep timer wake: BLE-only quick scan (WiFi still off!) */
bool honda_ble_quick_probe_for_configured(uint32_t timeout_ms)
{
    app_config_t cfg;
    app_config_get(&cfg);
    if (!cfg.gen.configured) return false;

    dbg_init();
    ensure_nimble_init();
    if (!s_ble.synced) return false;

    s_ble.quick_probe_mode = true;
    s_ble.target_seen = false;
    xSemaphoreTake(s_ble.op_sem, 0);
    struct ble_gap_disc_params dp = { .itvl = 160, .window = 80, .passive = 1 };
    if (ble_gap_disc(s_own_addr_type, (int32_t)timeout_ms, &dp, gap_event_cb, NULL) == 0) {
        xSemaphoreTake(s_ble.op_sem, pdMS_TO_TICKS(timeout_ms + 500));
    }
    ble_gap_disc_cancel();
    s_ble.quick_probe_mode = false;
    return s_ble.target_seen;
}

int honda_ble_bond_count(void)
{
    int n = -1;
    if (ble_store_util_count(BLE_STORE_OBJ_TYPE_PEER_SEC, &n) != 0) return -1;
    return n;
}

int honda_ble_gen_bond_present(const uint8_t mac[6], bool *ltk_present)
{
    if (ltk_present) *ltk_present = false;
    ble_addr_t peers[CONFIG_BT_NIMBLE_MAX_BONDS + 1];
    int n = 0;
    if (ble_store_util_bonded_peers(peers, &n, CONFIG_BT_NIMBLE_MAX_BONDS + 1) != 0) return -1;
    for (int i = 0; i < n; i++) {
        if (memcmp(peers[i].val, mac, 6) == 0) {
            struct ble_store_key_sec k;
            struct ble_store_value_sec v;
            memset(&k, 0, sizeof(k));
            k.peer_addr = peers[i];
            if (ble_store_read_peer_sec(&k, &v) == 0 && ltk_present) *ltk_present = v.ltk_present;
            return 1;
        }
    }
    return 0;
}

static void forget_restart_cb(void *arg)
{
    (void)arg;
    esp_restart();
}

int honda_ble_forget(void)
{
    /* Stop the worker from reconnecting, then drop any current BLE procedure. */
    esp_err_t err = app_config_clear_generator();
    if (err != ESP_OK) return err;
    s_ble.target_seen = false;
    s_ble.reconnect_requested = false;
    if (s_ble.synced) {
        ble_gap_disc_cancel();
        ble_gap_conn_cancel();
        if (s_ble.connected) ble_gap_terminate(s_ble.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    }
    int rc = ble_store_clear();
    if (rc != 0) return rc;

    /* Also erase any persisted bond-store entries not loaded by the host. */
    nvs_handle_t h;
    err = nvs_open("nimble_bond", NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_erase_all(h);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) return err;

    event_log_add("CFG", "Generator and BLE bonds forgotten; restarting bridge");
    static esp_timer_handle_t timer;
    const esp_timer_create_args_t args = { .callback = forget_restart_cb, .name = "forget" };
    if (!timer) {
        err = esp_timer_create(&args, &timer);
        if (err != ESP_OK) return err;
    }
    return esp_timer_start_once(timer, 1000000);
}

esp_err_t honda_ble_start(void)
{
    dbg_init();
    ensure_nimble_init();
    xTaskCreate(ble_worker_task, "honda_ble", 6144, NULL, 5, &s_worker_task);
    return ESP_OK;
}

void honda_ble_request_stop(const char *source)
{
    strlcpy(s_ble.stop_source, source ? source : "unknown", sizeof(s_ble.stop_source));
    s_ble.stop_requested = true;
    if (s_worker_task) xTaskNotifyGive(s_worker_task);
}

void honda_ble_set_eco(bool on, const char *source)
{
    strlcpy(s_ble.eco_source, source ? source : "unknown", sizeof(s_ble.eco_source));
    s_ble.eco_requested = on ? 1 : 0;
    if (s_worker_task) xTaskNotifyGive(s_worker_task);
}

void honda_ble_start_ui_scan(void)
{
    s_ble.ui_scan_requested = true;
    if (s_worker_task) xTaskNotifyGive(s_worker_task);
}

void honda_ble_trigger_reconnect(void)
{
    s_ble.reconnect_requested = true;
    if (s_worker_task) xTaskNotifyGive(s_worker_task);
}


void honda_ble_can_debug_snapshot(can_debug_snapshot_t *out)
{
    memset(out, 0, sizeof(*out));
    if (!s_dbg.mtx) return;
    xSemaphoreTake(s_dbg.mtx, portMAX_DELAY);
    memcpy(out->total, s_dbg.total, sizeof(out->total));
    out->slot_count = s_dbg.slot_count;
    out->dropped_slots = s_dbg.dropped_slots;
    for (uint32_t i = 0; i < s_dbg.slot_count; i++) {
        const can_dbg_slot_t *sl = &s_dbg.slots[i];
        out->slots[i].ch = sl->ch;
        out->slots[i].can_id = sl->can_id;
        out->slots[i].count = sl->count;
        out->slots[i].last_len = sl->last_len;
        out->slots[i].last_ts_ms = sl->last_ts_ms;
        out->slots[i].raw_len = sl->raw_len;
        memcpy(out->slots[i].raw, sl->last_raw, sl->raw_len);
    }
    out->recent_count = s_dbg.recent_count;
    /* oldest first */
    for (uint32_t i = 0; i < s_dbg.recent_count; i++) {
        uint32_t idx = (s_dbg.recent_head + CAN_DBG_RECENT - s_dbg.recent_count + i) % CAN_DBG_RECENT;
        const can_dbg_recent_t *r = &s_dbg.recent[idx];
        out->recent[i].ts_ms = r->ts_ms;
        out->recent[i].ch = r->ch;
        out->recent[i].handle = r->handle;
        out->recent[i].len = r->len;
        out->recent[i].can_id = r->can_id;
        out->recent[i].raw_len = r->raw_len;
        memcpy(out->recent[i].raw, r->raw, r->raw_len);
    }
    xSemaphoreGive(s_dbg.mtx);
}

const char *honda_ble_can_channel_name(uint8_t ch)
{
    return ch_name(ch);
}
