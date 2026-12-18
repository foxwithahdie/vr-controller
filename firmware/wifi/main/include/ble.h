#pragma once

#include "esp_err.h"

// Bring up NVS, the NimBLE stack, the GAP and GATT services, and start
// advertising. Call once at boot.
esp_err_t ble_start(void);
