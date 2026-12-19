#pragma once
#include <stddef.h>
#include <stdint.h>

#define EVENT_LOG_CAP      200
#define EVENT_LOG_MSG_LEN  128

typedef struct {
    char ts[24];
    char cat[12];
    char msg[EVENT_LOG_MSG_LEN];
} event_log_entry_t;

void event_log_init(void);
void event_log_add(const char *cat, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
size_t event_log_copy(event_log_entry_t *out, size_t max_entries);
