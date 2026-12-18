/*
 * BLE startup, moved out of main.c.
 * Based on the Espressif NimBLE GATT server example
 * (SPDX-FileCopyrightText: 2024-2025 Espressif Systems (Shanghai) CO LTD,
 *  SPDX-License-Identifier: Unlicense OR CC0-1.0).
 */
#include "ble.h"

#include "common.h"
#include "gap.h"
#include "gatt_svc.h"

/* Library function declarations */
void ble_store_config_init(void);

/* ---- NimBLE stack callbacks ---- */

// Called when the host resets the BLE stack because of an error
static void on_stack_reset(int reason) {
  ESP_LOGI(TAG, "nimble stack reset, reset reason: %d", reason);
}

// Called once the host has synced with the controller: start advertising
static void on_stack_sync(void) { adv_init(); }

static void nimble_host_config_init(void) {
  ble_hs_cfg.reset_cb = on_stack_reset;
  ble_hs_cfg.sync_cb = on_stack_sync;
  ble_hs_cfg.gatts_register_cb = gatt_svr_register_cb;
  ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

  ble_store_config_init();
}

static void nimble_host_task(void *param) {
  ESP_LOGI(TAG, "nimble host task has been started!");

  // Does not return until nimble_port_stop() is called
  nimble_port_run();

  vTaskDelete(NULL);
}

// The BLE stack stores pairing/config data in NVS flash
static esp_err_t nvs_init(void) {
  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
      ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    ret = nvs_flash_init();
  }
  return ret;
}

/* ---- Public functions ---- */

esp_err_t ble_start(void) {
  esp_err_t ret = nvs_init();
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "failed to initialize nvs flash, error code: %d", ret);
    return ret;
  }

  ret = nimble_port_init();
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "failed to initialize nimble stack, error code: %d", ret);
    return ret;
  }

#if CONFIG_BT_NIMBLE_GAP_SERVICE
  int rc = gap_init();
  if (rc != 0) {
    ESP_LOGE(TAG, "failed to initialize GAP service, error code: %d", rc);
    return ESP_FAIL;
  }
#endif

  if (gatt_svc_init() != 0) {
    ESP_LOGE(TAG, "failed to initialize GATT server");
    return ESP_FAIL;
  }

  nimble_host_config_init();

  if (xTaskCreate(nimble_host_task, "NimBLE Host", 4 * 1024, NULL, 5, NULL) !=
      pdPASS) {
    ESP_LOGE(TAG, "failed to create NimBLE host task");
    return ESP_FAIL;
  }

  return ESP_OK;
}
