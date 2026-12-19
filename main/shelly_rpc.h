#pragma once
#include "esp_err.h"
#include "esp_http_server.h"

/* Native Shelly Gen2+ RPC emulation so a stock Venus OS dbus-shelly can show
 * two named switches: switch:0 "Honda Eco" and switch:1 "Honda Stop".
 * Endpoints (/shelly, /rpc over HTTP and WebSocket) are NOT password protected,
 * because dbus-shelly does not support Shelly authentication. */

/* Create mutex/state and start mDNS (_shelly._tcp). Call after WiFi start. */
esp_err_t shelly_rpc_init(void);

/* Register /shelly and /rpc handlers on the running web portal server. */
esp_err_t shelly_rpc_register(httpd_handle_t server);
