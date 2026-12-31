set(bridge_srcs
        "main.c"
        "board_hw.c"
        "app_config.c"
        "bridge_state.c"
        "event_log.c"
        "storage_sleep.c"
        "honda_ble.c"
        "honda_alerts.c"
        "maint.c"
        "modbus_dse.c"
        "web_portal.c"
        "shelly_rpc.c"
)
set(bridge_reqs
        nvs_flash
        esp_wifi
        esp_netif
        esp_event
        esp_http_server
        esp_pm
        app_update
        esp_app_format
        driver
        bt
        lwip
        mbedtls
        json
        mdns
        esp_coex
        esp_driver_rmt
)

if(CONFIG_BRIDGE_NET_USB_NIC)
    list(APPEND bridge_srcs "usb_nic.c")
    list(APPEND bridge_reqs esp_tinyusb)
else()
    list(APPEND bridge_srcs "wifi_mgr.c")
endif()

idf_component_register(
    SRCS ${bridge_srcs}
    INCLUDE_DIRS "."
    REQUIRES ${bridge_reqs}
)
