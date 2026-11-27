#include "status_panel.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "kettle_ble.h"
#include "led_strip.h"
#include "zigbee_bridge.h"

#define RGB_GPIO GPIO_NUM_8
#define BOOT_GPIO GPIO_NUM_9
#define RGB_TIMEOUT_US (10LL * 60 * 1000000)
#ifdef CONFIG_BRIDGE_RGB_ENABLED
#define RGB_ENABLED true
#else
#define RGB_ENABLED false
#endif
static const char *TAG = "C6_PANEL";
static led_strip_handle_t s_strip;

static void color(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_strip) return;
    if (esp_timer_get_time() >= RGB_TIMEOUT_US) r = g = b = 0;
    led_strip_set_pixel(s_strip, 0, r, g, b);
    led_strip_refresh(s_strip);
}

static void panel_task(void *arg)
{
    bool pressed = false, phase = false;
    bool rgb_expired = false;
    TickType_t pressed_at = 0, color_at = 0;
    for (;;) {
        bool down = gpio_get_level(BOOT_GPIO) == 0;
        TickType_t now = xTaskGetTickCount();
        if (!rgb_expired && esp_timer_get_time() >= RGB_TIMEOUT_US) {
            rgb_expired = true;
            color(0, 0, 0);
            ESP_LOGI(TAG, "Board RGB off after 10 minutes uptime");
        }
        if (down && !pressed) {pressed = true; pressed_at = now;}
        else if (!down && pressed) {
            uint32_t held = pdTICKS_TO_MS(now - pressed_at);
            pressed = false;
            if (held >= 10000) {
                ESP_LOGW(TAG, "BOOT 10s: reset Zigbee only");
                color(24, 0, 0);
                zigbee_bridge_factory_reset();
            } else if (held >= 5000) {
                ESP_LOGW(TAG, "BOOT 5s: forget kettle and discover");
                kettle_ble_forget_and_reconnect();
            } else if (held >= 50) kettle_ble_reconnect();
        }
        if (RGB_ENABLED && !rgb_expired && !pressed &&
            now - color_at >= pdMS_TO_TICKS(500)) {
            color_at = now; phase = !phase;
            if (!zigbee_bridge_is_joined()) color(phase ? 14 : 0, 0, phase ? 20 : 0);
            else if (!kettle_ble_is_connected()) color(phase ? 20 : 0, phase ? 10 : 0, 0);
            else color(0, 20, 0);
        }
        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

esp_err_t status_panel_start(void)
{
    const led_strip_config_t led = {
        .strip_gpio_num=RGB_GPIO, .max_leds=1, .led_model=LED_MODEL_WS2812,
        .color_component_format=LED_STRIP_COLOR_COMPONENT_FMT_GRB,
    };
    const led_strip_rmt_config_t rmt = {
        .clk_src=RMT_CLK_SRC_DEFAULT, .resolution_hz=10000000,
    };
    esp_err_t err = led_strip_new_rmt_device(&led, &rmt, &s_strip);
    if (err != ESP_OK) return err;
    err = led_strip_clear(s_strip);
    if (!RGB_ENABLED) {
        led_strip_del(s_strip); s_strip = NULL;
        gpio_set_direction(RGB_GPIO, GPIO_MODE_OUTPUT);
        gpio_set_level(RGB_GPIO, 0);
    }
    if (err != ESP_OK) return err;
    const gpio_config_t boot = {
        .pin_bit_mask=1ULL << BOOT_GPIO, .mode=GPIO_MODE_INPUT,
        .pull_up_en=GPIO_PULLUP_ENABLE, .intr_type=GPIO_INTR_DISABLE,
    };
    err = gpio_config(&boot);
    if (err != ESP_OK) return err;
    ESP_LOGI(TAG, "RGB GPIO8 %s; BOOT GPIO9 separate",
             RGB_ENABLED ? "v1.0 status" : "OFF");
    return xTaskCreate(panel_task, "panel", 3072, NULL, 3, NULL) == pdPASS ?
        ESP_OK : ESP_ERR_NO_MEM;
}
