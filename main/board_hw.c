#include "board_hw.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "sdkconfig.h"

#if CONFIG_BRIDGE_LED_WS2812
#include "driver/rmt_tx.h"
#endif

static const char *TAG = "board_hw";

#define BOARD_LED_GPIO CONFIG_BRIDGE_LED_GPIO

#if CONFIG_BRIDGE_BOARD_XIAO_C6
#define XIAO_RF_SW_EN_GPIO   GPIO_NUM_3
#define XIAO_RF_SW_SEL_GPIO  GPIO_NUM_14
#endif

#if CONFIG_BRIDGE_LED_WS2812
static void ws2812_init(void);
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
#elif CONFIG_BRIDGE_BOARD_SUPERMINI_S3
    ESP_LOGI(TAG, "Board: %s", board_hw_name());
#else
    ESP_LOGI(TAG, "Board: ESP32-C6 SuperMini (no external RF switch)");
#endif

#if CONFIG_BRIDGE_LED_WS2812
    ws2812_init();
#else
    gpio_config_t led_cfg = {
        .pin_bit_mask = (1ULL << BOARD_LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&led_cfg);
#endif
    board_hw_set_led(false);
#if CONFIG_BRIDGE_LED_WS2812
    ESP_LOGI(TAG, "Status LED: WS2812 on GPIO%d", BOARD_LED_GPIO);
#else
    ESP_LOGI(TAG, "Status LED: plain GPIO on GPIO%d", BOARD_LED_GPIO);
#endif
}

#if CONFIG_BRIDGE_LED_WS2812

/* Minimal WS2812 driver using the RMT TX bytes encoder (no managed component). */
#define WS2812_RMT_RES_HZ 10000000 /* 0.1 us per tick */

static rmt_channel_handle_t s_rmt_chan;
static rmt_encoder_handle_t s_rmt_enc;

static void ws2812_init(void)
{
    rmt_tx_channel_config_t tx_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = BOARD_LED_GPIO,
        .mem_block_symbols = 64,
        .resolution_hz = WS2812_RMT_RES_HZ,
        .trans_queue_depth = 2,
    };
    esp_err_t err = rmt_new_tx_channel(&tx_cfg, &s_rmt_chan);
    if (err == ESP_OK) {
        /* WS2812 timing: 0 = 0.3 us high + 0.9 us low, 1 = 0.9 us high + 0.3 us low. */
        rmt_bytes_encoder_config_t enc_cfg = {
            .bit0 = { .level0 = 1, .duration0 = 3, .level1 = 0, .duration1 = 9 },
            .bit1 = { .level0 = 1, .duration0 = 9, .level1 = 0, .duration1 = 3 },
            .flags.msb_first = 1,
        };
        err = rmt_new_bytes_encoder(&enc_cfg, &s_rmt_enc);
    }
    if (err == ESP_OK) err = rmt_enable(s_rmt_chan);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "WS2812 init failed: %s", esp_err_to_name(err));
        s_rmt_chan = NULL;
    }
}

static void ws2812_write(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_rmt_chan || !s_rmt_enc) return;
#if CONFIG_BRIDGE_LED_WS2812_ORDER_RGB
    uint8_t px[3] = { r, g, b };
#else
    uint8_t px[3] = { g, r, b }; /* standard WS2812 GRB order */
#endif
    rmt_transmit_config_t tx = { .loop_count = 0 };
    if (rmt_transmit(s_rmt_chan, s_rmt_enc, px, sizeof(px), &tx) == ESP_OK) {
        rmt_tx_wait_all_done(s_rmt_chan, pdMS_TO_TICKS(100));
    }
    /* Latch/reset: line stays low well over 50 us. */
    vTaskDelay(pdMS_TO_TICKS(1));
}

#endif /* CONFIG_BRIDGE_LED_WS2812 */

void board_hw_set_led(bool on)
{
#if CONFIG_BRIDGE_LED_WS2812
    /* Status on = dim green. */
    if (on) ws2812_write(0, 32, 0);
    else ws2812_write(0, 0, 0);
#elif CONFIG_BRIDGE_LED_ACTIVE_LOW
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
    return "Waveshare ESP32-S3 Mini";
#else
    return "ESP32-C6";
#endif
}
