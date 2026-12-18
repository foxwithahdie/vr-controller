/*
 * Wifi board firmware (VR controller).
 *
 *   controller board --SPI--> this board --BLE--> PC
 *
 * main.c only starts each part. The details live in:
 *   src/led.c                        user LED (also controllable over BLE)
 *   src/ble.c                        NVS + NimBLE stack startup
 *   src/gap.c, src/gatt_svc.c        advertising, connections, GATT services
 *   src/controller_spi_connection.c  SPI slave link to the controller board
 */
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ble.h"
#include "controller_spi_connection.h"
#include "gatt_svc.h"
#include "led.h"

static const char *TAG = "main";

#define LOG_EVERY_MS 1000 // how often to print a status line

static void log_packet(const ControllerInfo *info) {
  ESP_LOGI(TAG,
           "seq=%3u btn=0x%02x joy=(%4u,%4u) gyro=(%6d,%6d,%6d) "
           "accel=(%6d,%6d,%6d) dropped=%lu bad=%lu",
           info->seq, info->button_data, info->joystick[0],
           info->joystick[1], info->gyro[0], info->gyro[1], info->gyro[2],
           info->accel[0], info->accel[1], info->accel[2],
           (unsigned long)controller_spi_dropped_count(),
           (unsigned long)controller_spi_bad_count());
}

/*
 * Every packet that arrives over SPI goes straight out as a BLE notification.
 * If the controller board stops sending (no packet for
 * CONTROLLER_LINK_TIMEOUT_MS), send one all-zero packet so nothing on the PC
 * side stays pressed.
 */
static void forward_controller_to_ble(void) {
  ControllerInfo info;
  bool link_up = false;
  TickType_t last_log = 0;

  while (1) {
    if (controller_spi_wait_for_packet(&info, CONTROLLER_LINK_TIMEOUT_MS)) {
      if (!link_up) {
        ESP_LOGI(TAG, "controller connected");
        link_up = true;
      }
      gatt_svc_notify_controller(&info);

      if (xTaskGetTickCount() - last_log >= pdMS_TO_TICKS(LOG_EVERY_MS)) {
        log_packet(&info);
        last_log = xTaskGetTickCount();
      }
    } else if (link_up) {
      ESP_LOGW(TAG, "controller lost, releasing all inputs");
      ControllerInfo released = {0};
      gatt_svc_notify_controller(&released);
      link_up = false;
    }
  }
}

void app_main(void) {
  led_init();

  if (ble_start() != ESP_OK) {
    ESP_LOGE(TAG, "BLE failed to start");
    return;
  }

  if (controller_spi_start() != ESP_OK) {
    ESP_LOGE(TAG, "controller SPI link failed to start");
    return;
  }

  forward_controller_to_ble(); // never returns
}
