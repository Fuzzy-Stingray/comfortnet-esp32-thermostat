#pragma once
#include <cstdint>
enum esp_mac_type_t{ESP_MAC_WIFI_STA=0};
int esp_read_mac(uint8_t*,esp_mac_type_t);
