#pragma once
void zigbee_bridge_dump_network(void);

#include "esp_err.h"
#include "redmond_protocol.h"
#include "wifi_ota.h"

esp_err_t zigbee_bridge_start(void);
esp_err_t zigbee_bridge_set_max_children(uint8_t value);
void zigbee_bridge_update(const r4s_status_t *status, bool available);
bool zigbee_bridge_is_joined(void);
void zigbee_bridge_factory_reset(void);
void zigbee_bridge_update_ota_status(wifi_ota_status_t status, uint8_t progress);
