#pragma once
#include "esp_err.h"

esp_err_t wifi_mgr_start(void);
void wifi_mgr_trigger_reconnect(void);
/* Reconnect after delay_ms so the HTTP response can be sent first. */
void wifi_mgr_schedule_reconnect(uint32_t delay_ms);
/* Force an immediate priority re-evaluation: rescan and switch to the
   highest-priority visible saved network (or reconnect if not on STA). */
void wifi_mgr_request_priority_check(void);
