#include "event_log.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "evt";
static event_log_entry_t s_ring[EVENT_LOG_CAP];
static size_t s_head = 0;
static size_t s_count = 0;
static SemaphoreHandle_t s_mtx = NULL;

void event_log_init(void)
{
    s_mtx = xSemaphoreCreateMutex();
    s_head = 0;
    s_count = 0;
}

static void format_ts(char out[24])
{
    time_t now = time(NULL);
    if (now > 1700000000L) {
        struct tm tm_buf;
        localtime_r(&now, &tm_buf);
        strftime(out, 24, "%Y-%m-%d %H:%M:%S", &tm_buf);
    } else {
        int64_t secs = esp_timer_get_time() / 1000000LL;
        int h = (int)(secs / 3600);
        int m = (int)((secs % 3600) / 60);
        int s = (int)(secs % 60);
        snprintf(out, 24, "up +%02d:%02d:%02d", h, m, s);
    }
}

void event_log_add(const char *cat, const char *fmt, ...)
{
    if (!s_mtx) return;
    char msg[EVENT_LOG_MSG_LEN];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);

    ESP_LOGI(TAG, "[%s] %s", cat ? cat : "SYS", msg);

    xSemaphoreTake(s_mtx, portMAX_DELAY);
    event_log_entry_t *e = &s_ring[s_head];
    format_ts(e->ts);
    strlcpy(e->cat, cat ? cat : "SYS", sizeof(e->cat));
    strlcpy(e->msg, msg, sizeof(e->msg));
    s_head = (s_head + 1) % EVENT_LOG_CAP;
    if (s_count < EVENT_LOG_CAP) s_count++;
    xSemaphoreGive(s_mtx);
}

size_t event_log_copy(event_log_entry_t *out, size_t max_entries)
{
    if (!s_mtx || !out || max_entries == 0) return 0;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    size_t n = s_count < max_entries ? s_count : max_entries;
    /* Copy newest-first */
    for (size_t i = 0; i < n; i++) {
        size_t idx = (s_head + EVENT_LOG_CAP - 1 - i) % EVENT_LOG_CAP;
        out[i] = s_ring[idx];
    }
    xSemaphoreGive(s_mtx);
    return n;
}
