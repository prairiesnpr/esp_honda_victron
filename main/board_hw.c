#include "board_hw.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "sdkconfig.h"

static const char *TAG = "board_hw";

#if CONFIG_BRIDGE_BOARD_XIAO_C6
#define XIAO_RF_SW_EN_GPIO   GPIO_NUM_3
#define XIAO_RF_SW_SEL_GPIO  GPIO_NUM_14
#define BOARD_LED_GPIO       GPIO_NUM_15
#define BOARD_LED_ACTIVE_LOW 1
#elif CONFIG_BRIDGE_BOARD_SUPERMINI_C6
#define BOARD_LED_GPIO       GPIO_NUM_8
#define BOARD_LED_ACTIVE_LOW 0
#elif CONFIG_BRIDGE_BOARD_SUPERMINI_S3
/* ESP32-S3 SuperMini: plain GPIO LED on GPIO48 (active high). */
#define BOARD_LED_GPIO       GPIO_NUM_48
#define BOARD_LED_ACTIVE_LOW 0
#else
#define BOARD_LED_GPIO       GPIO_NUM_15
#define BOARD_LED_ACTIVE_LOW 1
#endif

void board_hw_init(void)
{
#if CONFIG_BRIDGE_BOARD_XIAO_C6
    /* Seeed XIAO ESP32-C6 RF switch:
     * GPIO3 = LOW activates RF switch power/enable
     * GPIO14 = LOW selects onboard ceramic antenna, HIGH selects external u.FL
     */
    gpio_config_t rf_cfg = {
        .pin_bit_mask = (1ULL << XIAO_RF_SW_EN_GPIO) | (1ULL << XIAO_RF_SW_SEL_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&rf_cfg);
    gpio_set_level(XIAO_RF_SW_EN_GPIO, 0);
#if CONFIG_BRIDGE_XIAO_EXTERNAL_ANTENNA
    gpio_set_level(XIAO_RF_SW_SEL_GPIO, 1);
    ESP_LOGI(TAG, "XIAO ESP32-C6 RF switch enabled: external u.FL antenna");
#else
    gpio_set_level(XIAO_RF_SW_SEL_GPIO, 0);
    ESP_LOGI(TAG, "XIAO ESP32-C6 RF switch enabled: onboard ceramic antenna");
#endif
#else
    #if CONFIG_BRIDGE_BOARD_SUPERMINI_S3
    ESP_LOGI(TAG, "Board: ESP32-S3 SuperMini");
#else
    ESP_LOGI(TAG, "Board: ESP32-C6 SuperMini (no external RF switch)");
#endif
#endif

    gpio_config_t led_cfg = {
        .pin_bit_mask = (1ULL << BOARD_LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&led_cfg);
    board_hw_set_led(false);
}

void board_hw_set_led(bool on)
{
#if BOARD_LED_ACTIVE_LOW
    gpio_set_level(BOARD_LED_GPIO, on ? 0 : 1);
#else
    gpio_set_level(BOARD_LED_GPIO, on ? 1 : 0);
#endif
}

const char *board_hw_name(void)
{
#if CONFIG_BRIDGE_BOARD_XIAO_C6
#if CONFIG_BRIDGE_XIAO_EXTERNAL_ANTENNA
    return "XIAO ESP32-C6 (u.FL)";
#else
    return "XIAO ESP32-C6 (onboard ant)";
#endif
#elif CONFIG_BRIDGE_BOARD_SUPERMINI_C6
    return "ESP32-C6 SuperMini";
#elif CONFIG_BRIDGE_BOARD_SUPERMINI_S3
    return "ESP32-S3 SuperMini";
#else
    return "ESP32-C6";
#endif
}
