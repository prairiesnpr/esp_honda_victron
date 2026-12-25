#pragma once
#include <stdbool.h>

/* Storage mode (deep sleep) check, shared by the WiFi and USB NIC transports.
 * Call periodically from the transport's manager task.
 * wifi_transport: when true, storage sleep is skipped while no WiFi network is
 * saved (the setup AP must stay reachable). USB NIC builds pass false. */
void storage_sleep_check(bool wifi_transport);
