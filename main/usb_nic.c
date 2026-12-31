/*
 * USB NIC transport (ESP32-S3 only): CDC-ECM USB Ethernet device for a stock
 * Victron Cerbo GX. Venus OS loads cdc_ether for CDC-ECM devices (CDC-NCM is
 * not built in the Cerbo GX G2 kernel) and ConnMan runs a DHCP client on it.
 *
 * The bridge is 172.25.25.1/24 and its DHCP server leases 172.25.25.2 to the
 * Cerbo. The interface gateway is 0.0.0.0, so lwIP omits the DHCP router
 * option, and the DNS option is disabled, so the USB link never becomes the
 * Cerbo's default route or DNS source (Starlink stays the uplink).
 */
#include "wifi_mgr.h"
#include "storage_sleep.h"
#include "bridge_state.h"
#include "event_log.h"

#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_netif_defaults.h"
#include "esp_mac.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include "tinyusb.h"
#include "class/net/net_device.h"

static const char *TAG = "usb_nic";

#define USB_NIC_IP_A 172
#define USB_NIC_IP_B 25
#define USB_NIC_IP_C 25
#define USB_NIC_IP   "172.25.25.1"

/* ---------------------------------------------------------------- USB */

enum {
    ITF_NUM_NET = 0,
    ITF_NUM_NET_DATA,
    ITF_NUM_TOTAL
};

enum {
    STRID_LANGID = 0,
    STRID_MANUFACTURER,
    STRID_PRODUCT,
    STRID_SERIAL,
    STRID_NET,
    STRID_MAC,
};

enum {
    EPNUM_NET_NOTIF = 1,
    EPNUM_NET_DATA = 2,
};

#define USB_CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + TUD_CDC_ECM_DESC_LEN)

static const tusb_desc_device_t s_device_desc = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = 0x303A, /* Espressif */
    .idProduct = 0x4002,
    .bcdDevice = 0x0100,
    .iManufacturer = STRID_MANUFACTURER,
    .iProduct = STRID_PRODUCT,
    .iSerialNumber = STRID_SERIAL,
    .bNumConfigurations = 1,
};

static const uint8_t s_config_desc[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, USB_CONFIG_TOTAL_LEN, 0, 100),
    TUD_CDC_ECM_DESCRIPTOR(ITF_NUM_NET, STRID_NET, STRID_MAC, 0x80 | EPNUM_NET_NOTIF, 64,
                           EPNUM_NET_DATA, 0x80 | EPNUM_NET_DATA, 64, CFG_TUD_NET_MTU),
};

/* STRID_MAC: MAC the USB host (Cerbo) uses for its usb0-style interface. */
static char s_host_mac_str[13] = "0202252502FE";

static const char *s_string_desc[] = {
    (const char[]){0x09, 0x04},
    "Miller Homelab",
    "Honda-Victron Bridge USB NIC",
    "HONDA-BRIDGE",
    "Honda Bridge ECM",
    s_host_mac_str,
};

/* Required by the TinyUSB ECM/RNDIS driver (RNDIS MAC query). */
uint8_t tud_network_mac_address[6];

static esp_netif_t *s_netif = NULL;
static uint8_t s_dev_mac[6];
static SemaphoreHandle_t s_tx_lock;
static volatile bool s_link_up = false;

void tud_network_init_cb(void)
{
    /* Called when the host selects the active ECM data interface. */
    s_link_up = true;
}

bool tud_network_recv_cb(const uint8_t *src, uint16_t size)
{
    if (s_netif && size > 0) {
        /* esp_netif_receive does not copy: lwIP keeps a reference to the buffer and
         * frees it later through driver_free_rx_buffer. TinyUSB reuses src as soon as
         * we renew, so hand the stack its own copy. */
        void *buf = malloc(size);
        if (buf) {
            memcpy(buf, src, size);
            if (esp_netif_receive(s_netif, buf, size, NULL) != ESP_OK) {
                free(buf);
            }
        }
    }
    tud_network_recv_renew();
    return true;
}

static void usb_free_rx_buffer(void *h, void *buffer)
{
    (void)h;
    free(buffer);
}

uint16_t tud_network_xmit_cb(uint8_t *dst, void *ref, uint16_t arg)
{
    memcpy(dst, ref, arg);
    return arg;
}

static esp_err_t usb_transmit(void *h, void *buffer, size_t len)
{
    (void)h;
    /* Gate only on the bus: this TinyUSB never calls tud_network_init_cb in ECM
     * mode, and its can_xmit flag already blocks until the host opens the data
     * interface. */
    if (!tud_ready()) return ESP_ERR_INVALID_STATE;
    if (len > CFG_TUD_NET_MTU) return ESP_ERR_INVALID_SIZE;
    if (xSemaphoreTake(s_tx_lock, pdMS_TO_TICKS(100)) != pdTRUE) return ESP_ERR_TIMEOUT;
    esp_err_t ret = ESP_FAIL;
    /* The previous frame (or its ZLP) may still be in flight; wait briefly
     * instead of dropping this one (DHCP offers, mDNS) right away. */
    TickType_t start = xTaskGetTickCount();
    for (;;) {
        if (!tud_ready()) {
            ret = ESP_ERR_INVALID_STATE;
            break;
        }
        if (tud_network_can_xmit(len)) {
            tud_network_xmit(buffer, (uint16_t)len);
            ret = ESP_OK;
            break;
        }
        if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(20)) break;
        vTaskDelay(1); /* one tick (10 ms at 100 Hz) */
    }
    xSemaphoreGive(s_tx_lock);
    return ret;
}

static esp_err_t usb_driver_post_attach(esp_netif_t *netif, esp_netif_iodriver_handle h)
{
    esp_netif_driver_ifconfig_t ifcfg = {
        .handle = h,
        .transmit = usb_transmit,
        .driver_free_rx_buffer = usb_free_rx_buffer,
    };
    return esp_netif_set_driver_config(netif, &ifcfg);
}

static void usb_nic_monitor_task(void *arg)
{
    (void)arg;
    bool was_ready = false;
    for (;;) {
        /* tud_ready() = configured by the host and not suspended. A replug or
         * host reboot shows up as a bus reset (not configured), so track its edges. */
        bool ready = tud_ready();
        s_link_up = ready;
        if (ready && !was_ready) {
            event_log_add("USB", "USB NIC link up (CDC-ECM), bridge at %s", USB_NIC_IP);
        } else if (!ready && was_ready) {
            event_log_add("USB", "USB NIC disconnected");
        }
        was_ready = ready;
        storage_sleep_check(false);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

static void mac_to_str(const uint8_t mac[6], char out[13])
{
    snprintf(out, 13, "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

esp_err_t wifi_mgr_start(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    s_tx_lock = xSemaphoreCreateMutex();
    if (!s_tx_lock) return ESP_ERR_NO_MEM;

    uint8_t base[6] = {0};
    esp_read_mac(base, ESP_MAC_WIFI_STA);
    /* Two distinct locally-administered MACs: one for the bridge netif, one
     * handed to the Cerbo for its host-side USB network interface. */
    memcpy(s_dev_mac, base, 6);
    s_dev_mac[0] = (uint8_t)((s_dev_mac[0] | 0x02) & ~0x01);
    memcpy(tud_network_mac_address, s_dev_mac, 6);
    uint8_t host_mac[6];
    memcpy(host_mac, base, 6);
    host_mac[0] = (uint8_t)((host_mac[0] | 0x02) & ~0x01);
    host_mac[5] ^= 0x80;
    mac_to_str(host_mac, s_host_mac_str);

    /* esp_netif: static 172.25.25.1/24, gateway 0.0.0.0, DHCP server. */
    esp_netif_ip_info_t ip = {0};
    ip.ip.addr = ESP_IP4TOADDR(USB_NIC_IP_A, USB_NIC_IP_B, USB_NIC_IP_C, 1);
    ip.netmask.addr = ESP_IP4TOADDR(255, 255, 255, 0);
    ip.gw.addr = 0;

    esp_netif_inherent_config_t base_cfg = {
        .flags = (esp_netif_flags_t)(ESP_NETIF_DHCP_SERVER | ESP_NETIF_FLAG_AUTOUP),
        .ip_info = &ip,
        .get_ip_event = 0,
        .lost_ip_event = 0,
        .if_key = "USB_NIC",
        .if_desc = "usbnic",
        .route_prio = 10,
    };
    memcpy(base_cfg.mac, s_dev_mac, 6);
    esp_netif_driver_base_t driver = {
        .post_attach = usb_driver_post_attach,
    };
    esp_netif_config_t cfg = {
        .base = &base_cfg,
        .driver = NULL,
        .stack = ESP_NETIF_NETSTACK_DEFAULT_ETH,
    };
    s_netif = esp_netif_new(&cfg);
    if (!s_netif) return ESP_FAIL;
    esp_netif_attach(s_netif, &driver);
    esp_netif_set_mac(s_netif, s_dev_mac);
    esp_err_t hn = esp_netif_set_hostname(s_netif, "honda-bridge");
    if (hn != ESP_OK) ESP_LOGW(TAG, "set hostname failed: %s", esp_err_to_name(hn));

    /* DHCP server options: no router (gw is 0.0.0.0 so it is omitted anyway)
     * and no DNS server. Options must be set while the DHCP server is stopped. */
    esp_netif_dhcps_stop(s_netif);
    uint8_t offer_router = 0;
    uint8_t offer_dns = 0;
    esp_err_t e1 = esp_netif_dhcps_option(s_netif, ESP_NETIF_OP_SET, ESP_NETIF_ROUTER_SOLICITATION_ADDRESS,
                                          &offer_router, sizeof(offer_router));
    esp_err_t e2 = esp_netif_dhcps_option(s_netif, ESP_NETIF_OP_SET, ESP_NETIF_DOMAIN_NAME_SERVER,
                                          &offer_dns, sizeof(offer_dns));
    if (e1 != ESP_OK || e2 != ESP_OK) {
        ESP_LOGW(TAG, "DHCP option setup: router %s dns %s", esp_err_to_name(e1), esp_err_to_name(e2));
    }
    esp_netif_dhcps_start(s_netif);
    esp_netif_action_start(s_netif, NULL, 0, NULL);
    esp_netif_action_connected(s_netif, NULL, 0, NULL);

    const tinyusb_config_t tusb_cfg = {
        .device_descriptor = &s_device_desc,
        .string_descriptor = s_string_desc,
        .string_descriptor_count = sizeof(s_string_desc) / sizeof(s_string_desc[0]),
        .external_phy = false,
        .configuration_descriptor = s_config_desc,
    };
    esp_err_t err = tinyusb_driver_install(&tusb_cfg);
    if (err != ESP_OK) {
        event_log_add("USB", "TinyUSB install failed: %s", esp_err_to_name(err));
        return err;
    }

    bridge_state_lock();
    bridge_state_t *bs = bridge_state_ptr();
    bs->wifi_connected = true;
    bs->ap_mode = false;
    strlcpy(bs->wifi_ssid, "USB NIC (CDC-ECM)", sizeof(bs->wifi_ssid));
    strlcpy(bs->ip_str, USB_NIC_IP, sizeof(bs->ip_str));
    bs->wifi_rssi = 0;
    bridge_state_unlock();

    event_log_add("USB", "USB NIC ready: CDC-ECM, %s/24, DHCP for Cerbo 172.25.25.2 (no gateway/DNS)", USB_NIC_IP);
    ESP_LOGI(TAG, "USB NIC netif MAC %02x:%02x:%02x:%02x:%02x:%02x, host MAC %s",
             s_dev_mac[0], s_dev_mac[1], s_dev_mac[2], s_dev_mac[3], s_dev_mac[4], s_dev_mac[5], s_host_mac_str);

    xTaskCreate(usb_nic_monitor_task, "usb_nic", 4096, NULL, 3, NULL);
    return ESP_OK;
}

esp_netif_t *usb_nic_get_netif(void)
{
    return s_netif;
}

/* WiFi-only actions are no-ops on the USB NIC transport. */
void wifi_mgr_trigger_reconnect(void) {}
void wifi_mgr_schedule_reconnect(uint32_t delay_ms) { (void)delay_ms; }
void wifi_mgr_request_priority_check(void) {}
