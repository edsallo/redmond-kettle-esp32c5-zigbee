#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_check.h"
#include "esp_log.h"
#include "driver/usb_serial_jtag.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "kettle_ble.h"
#include "zigbee_bridge.h"
#include "status_panel.h"
#include "wifi_ota.h"

static const char *TAG = "KETTLE_C6";

static void command(const char *line)
{
    esp_err_t err = ESP_OK;
    if (!strcmp(line, "zigbee-info")) zigbee_bridge_dump_network();
    else if (!strncmp(line, "children ", 9)) {
        char *end;
        long value = strtol(line + 9, &end, 10);
        err = end != line + 9 && !*end && value >= 0 && value <= 32 ?
            zigbee_bridge_set_max_children((uint8_t)value) : ESP_ERR_INVALID_ARG;
    } else if (!strncmp(line, "heat ", 5)) {
        char *end;
        long value = strtol(line + 5, &end, 10);
        err = end != line + 5 && !*end && value >= 40 && value <= 100 ?
            kettle_ble_heat_to((uint8_t)value) : ESP_ERR_INVALID_ARG;
    } else if (!strcmp(line, "boil")) err = kettle_ble_set_power(true);
    else if (!strcmp(line, "off")) err = kettle_ble_set_power(false);
    else if (!strcmp(line, "zigbee-reset")) zigbee_bridge_factory_reset();
    else if (!strcmp(line, "kettle-reconnect")) kettle_ble_reconnect();
    else {ESP_LOGW(TAG, "Unknown command"); return;}
    ESP_LOGI(TAG, "USB command result: %s", esp_err_to_name(err));
}

static void console_task(void *arg)
{
    char line[64]; size_t length = 0; bool overflow = false;
    for (;;) {
        char c;
        if (usb_serial_jtag_read_bytes(&c, 1, pdMS_TO_TICKS(100)) <= 0) continue;
        if (c == '\n' || c == '\r') {
            if (overflow) ESP_LOGW(TAG, "USB command too long");
            else if (length) {line[length] = 0; command(line);}
            length = 0; overflow = false;
        } else if (length < sizeof(line)-1) line[length++] = c;
        else overflow = true;
    }
}

static void status_changed(const r4s_status_t *status, bool available)
{
    zigbee_bridge_update(status, available);
}

void app_main(void)
{
    // Never silently erase all pairing data on an NVS error.
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(status_panel_start());
    usb_serial_jtag_driver_config_t usb = {.tx_buffer_size=4096, .rx_buffer_size=256};
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
    ESP_LOGI(TAG, "C6 router, SDK 2.0.5; Wi-Fi idle/off; board RGB configured by Kconfig");
    ESP_ERROR_CHECK(wifi_ota_init(zigbee_bridge_update_ota_status));
    ESP_ERROR_CHECK(zigbee_bridge_start());
    ESP_ERROR_CHECK(kettle_ble_start(status_changed));
    configASSERT(xTaskCreate(console_task, "console", 4096, NULL, 4, NULL) == pdPASS);
}
