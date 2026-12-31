#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

esp_err_t honda_ble_start(void);
bool honda_ble_quick_probe_for_configured(uint32_t timeout_ms);
void honda_ble_request_stop(const char *source);
/* Queue Eco ON (true) / Eco OFF = Regular (false). */
void honda_ble_set_eco(bool on, const char *source);
void honda_ble_start_ui_scan(void);
void honda_ble_trigger_reconnect(void);
/* Diagnostic: number of NimBLE bonds in NVS, and whether one exists for the
 * configured generator (matched by MAC). Returns -1 if the store can't be read. */
int honda_ble_forget(void);
int honda_ble_bond_count(void);
int honda_ble_gen_bond_present(const uint8_t mac[6], bool *ltk_present);

/* CAN debug snapshot for GET /api/can_debug. Channel: 0=resp 1=can 2=err 3=unk */
#define CAN_DEBUG_SLOTS       24
#define CAN_DEBUG_RECENT      40

typedef struct {
    uint8_t ch;
    uint16_t can_id;
    uint32_t count;
    uint16_t last_len;
    int64_t last_ts_ms;
    uint8_t raw_len;
    uint8_t raw[32];
} can_debug_slot_t;

typedef struct {
    int64_t ts_ms;
    uint8_t ch;
    uint16_t handle;
    uint16_t len;
    uint16_t can_id;
    uint8_t raw_len;
    uint8_t raw[24];
} can_debug_frame_t;

typedef struct {
    uint32_t total[4];
    uint32_t slot_count;
    uint32_t dropped_slots;
    can_debug_slot_t slots[CAN_DEBUG_SLOTS];
    uint32_t recent_count;
    can_debug_frame_t recent[CAN_DEBUG_RECENT];
} can_debug_snapshot_t;

void honda_ble_can_debug_snapshot(can_debug_snapshot_t *out);
const char *honda_ble_can_channel_name(uint8_t ch);
