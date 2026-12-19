#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

/* Local EU3200i maintenance tracker. Stored in its own NVS key ("maint" blob in
 * the bridge_cfg namespace), separate from app_config_t, so the saved WiFi list
 * and generator pairing are never affected. */
#define MAINT_MAX_ITEMS 16

typedef struct {
    const char *id;
    const char *name;
    uint16_t interval_h;     /* 0 = calendar only */
    uint16_t interval_days;  /* 0 = hours only */
    bool one_time;           /* first oil change */
    bool dealer;             /* dealer-service item */
} maint_def_t;

typedef struct {
    const maint_def_t *def;
    uint32_t last_done_h;
    int64_t last_done_epoch;   /* 0 = never reset or clock not synced */
    bool done;                 /* one-time item completed */
    int32_t due_in_h;          /* hours until due (negative = overdue); 0 if hours N/A */
    int32_t due_in_days;       /* days until calendar due; 0 if calendar N/A */
    bool hours_tracked;
    bool calendar_tracked;
    bool overdue;
} maint_item_t;

esp_err_t maint_init(void);
size_t maint_count(void);
/* Fill items for current engine hours. */
size_t maint_get_all(uint32_t current_h, maint_item_t *out, size_t max);
bool maint_any_overdue(uint32_t current_h);
/* Mark item done at current_h (and now, if the clock is synced). */
esp_err_t maint_reset(const char *id, uint32_t current_h);
bool maint_clock_synced(void);
