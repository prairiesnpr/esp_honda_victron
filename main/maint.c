#include "maint.h"
#include <string.h>
#include <time.h>
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"

static const char *TAG = "maint";
static const char *NVS_NS = "bridge_cfg";
static const char *NVS_KEY = "maint";
#define MAINT_MAGIC 0x4D4E5431u /* "MNT1" */
#define EPOCH_SYNCED_MIN 1700000000LL
#define DAY_S 86400LL

static const maint_def_t s_defs[] = {
    { "oil_first",    "Engine oil - first change",        20,   30, true,  false },
    { "oil",          "Engine oil change",               100,  182, false, false },
    { "air_clean",    "Air filter clean",                 50,   90, false, false },
    { "air_replace",  "Air filter replace",              300,  365, false, false },
    { "plug_check",   "Spark plug check/adjust",         100,  182, false, false },
    { "plug_replace", "Spark plug replace",              300,  365, false, false },
    { "arrester",     "Spark arrester clean",            300,  365, false, false },
    { "valve",        "Valve clearance check/adjust",    300,  365, false, true  },
    { "belt",         "Timing belt check",               250,  365, false, true  },
    { "combustion",   "Combustion chamber clean",        500,    0, false, true  },
    { "fuel_tank",    "Fuel tank clean",                1000,  730, false, true  },
    { "fuel_filter",  "Fuel pump filter replace",       1000,  730, false, true  },
    { "fuel_system",  "Fuel tubes / canister check",       0,  730, false, true  },
};
#define N_ITEMS (sizeof(s_defs) / sizeof(s_defs[0]))

typedef struct {
    uint32_t last_done_h;
    int64_t last_done_epoch;
    uint8_t done;
    uint8_t pad[3];
} maint_rec_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t count;
    maint_rec_t rec[MAINT_MAX_ITEMS];
} maint_blob_t;

_Static_assert(N_ITEMS < MAINT_MAX_ITEMS, "last slot is reserved for the calendar baseline");

static maint_blob_t s_blob;
static SemaphoreHandle_t s_lock;

bool maint_clock_synced(void)
{
    return (int64_t)time(NULL) >= EPOCH_SYNCED_MIN;
}

static esp_err_t save_locked(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_blob(h, NVS_KEY, &s_blob, sizeof(s_blob));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

esp_err_t maint_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    memset(&s_blob, 0, sizeof(s_blob));
    s_blob.magic = MAINT_MAGIC;
    s_blob.version = 1;
    s_blob.count = N_ITEMS;

    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return ESP_OK;
    maint_blob_t loaded;
    size_t sz = sizeof(loaded);
    esp_err_t err = nvs_get_blob(h, NVS_KEY, &loaded, &sz);
    nvs_close(h);
    if (err == ESP_OK && sz == sizeof(loaded) && loaded.magic == MAINT_MAGIC) {
        s_blob = loaded;
        s_blob.count = N_ITEMS;
        ESP_LOGI(TAG, "Loaded maintenance tracker (%u items)", (unsigned)N_ITEMS);
    } else {
        ESP_LOGI(TAG, "Maintenance tracker empty; all items start from 0 h");
    }
    return ESP_OK;
}

size_t maint_count(void) { return N_ITEMS; }

/* Calendar baseline when an item was never reset: the epoch stored in a
 * dedicated slot at the end of the blob (first time the clock was synced). */
static int64_t calendar_baseline(size_t i)
{
    if (s_blob.rec[i].last_done_epoch > 0) return s_blob.rec[i].last_done_epoch;
    return s_blob.rec[MAINT_MAX_ITEMS - 1].last_done_epoch;
}

static void compute(size_t i, uint32_t cur_h, bool synced, maint_item_t *o)
{
    const maint_def_t *d = &s_defs[i];
    const maint_rec_t *r = &s_blob.rec[i];
    memset(o, 0, sizeof(*o));
    o->def = d;
    o->last_done_h = r->last_done_h;
    o->last_done_epoch = r->last_done_epoch;
    o->done = r->done != 0;
    if (d->one_time && o->done) return; /* completed break-in service */
    if (d->interval_h > 0) {
        o->hours_tracked = true;
        o->due_in_h = (int32_t)((int64_t)r->last_done_h + d->interval_h - (int64_t)cur_h);
        if (o->due_in_h <= 0) o->overdue = true;
    }
    if (d->interval_days > 0 && synced) {
        int64_t base = calendar_baseline(i);
        if (base > 0) {
            int64_t due = base + (int64_t)d->interval_days * DAY_S;
            int64_t left = due - (int64_t)time(NULL);
            o->calendar_tracked = true;
            o->due_in_days = (int32_t)(left >= 0 ? (left + DAY_S - 1) / DAY_S : -((-left) / DAY_S));
            if (left <= 0) o->overdue = true;
        }
    }
}

static void ensure_baseline_locked(void)
{
    if (!maint_clock_synced()) return;
    if (s_blob.rec[MAINT_MAX_ITEMS - 1].last_done_epoch > 0) return;
    s_blob.rec[MAINT_MAX_ITEMS - 1].last_done_epoch = (int64_t)time(NULL);
    save_locked();
    ESP_LOGI(TAG, "Clock synced; calendar baseline set");
}

size_t maint_get_all(uint32_t current_h, maint_item_t *out, size_t max)
{
    size_t n = N_ITEMS < max ? N_ITEMS : max;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    ensure_baseline_locked();
    bool synced = maint_clock_synced();
    for (size_t i = 0; i < n; i++) compute(i, current_h, synced, &out[i]);
    xSemaphoreGive(s_lock);
    return n;
}

bool maint_any_overdue(uint32_t current_h)
{
    maint_item_t it[MAINT_MAX_ITEMS];
    size_t n = maint_get_all(current_h, it, MAINT_MAX_ITEMS);
    for (size_t i = 0; i < n; i++) if (it[i].overdue) return true;
    return false;
}

static int find_id(const char *id)
{
    for (size_t i = 0; i < N_ITEMS; i++) if (strcmp(s_defs[i].id, id) == 0) return (int)i;
    return -1;
}

esp_err_t maint_reset(const char *id, uint32_t current_h)
{
    if (!id) return ESP_ERR_INVALID_ARG;
    int idx = find_id(id);
    if (idx < 0) return ESP_ERR_NOT_FOUND;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    ensure_baseline_locked();
    maint_rec_t *r = &s_blob.rec[idx];
    r->last_done_h = current_h;
    r->last_done_epoch = maint_clock_synced() ? (int64_t)time(NULL) : 0;
    r->done = 1;
    /* The first oil change also starts the regular oil interval. */
    if (strcmp(s_defs[idx].id, "oil_first") == 0) {
        int oi = find_id("oil");
        if (oi >= 0 && s_blob.rec[oi].done == 0 && s_blob.rec[oi].last_done_h == 0) {
            s_blob.rec[oi].last_done_h = current_h;
            s_blob.rec[oi].last_done_epoch = r->last_done_epoch;
        }
    }
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    return err;
}
