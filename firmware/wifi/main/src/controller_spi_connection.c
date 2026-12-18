#include "controller_spi_connection.h"

#include <string.h>

#include "driver/spi_slave.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "controller_spi";

#define SPI_HOST_ID SPI2_HOST
#define NUM_BUFFERS 4 // armed receive buffers

/* ---- Private state ---- */

static uint8_t *rx_bufs[NUM_BUFFERS];
static spi_slave_transaction_t transactions[NUM_BUFFERS];

static portMUX_TYPE latest_lock = portMUX_INITIALIZER_UNLOCKED;
static ControllerInfo latest;    // newest valid packet
static int64_t latest_time_us;   // when it arrived (0 = never)
static uint32_t dropped_packets; // gaps in seq
static uint32_t bad_packets;     // wrong size or sync
static SemaphoreHandle_t new_packet; // given each time a good packet arrives

/* ---- Private functions ---- */

// Put a transaction back in line so the DMA always has somewhere to write.
static void arm(spi_slave_transaction_t *t) {
  memset(t->rx_buffer, 0, sizeof(ControllerInfo));
  ESP_ERROR_CHECK(spi_slave_queue_trans(SPI_HOST_ID, t, portMAX_DELAY));
}

// Check a finished transaction and, if it's good, make it the newest packet.
static void handle_packet(const spi_slave_transaction_t *t) {
  ControllerInfo pkt;
  memcpy(&pkt, t->rx_buffer, sizeof(pkt));

  // trans_len is how many bits the master actually clocked in
  if (t->trans_len != sizeof(ControllerInfo) * 8 ||
      pkt.sync != CONTROLLER_SYNC) {
    bad_packets++;
    return;
  }

  taskENTER_CRITICAL(&latest_lock);
  if (latest_time_us != 0) {
    uint8_t expected = (uint8_t)(latest.seq + 1);
    dropped_packets += (uint8_t)(pkt.seq - expected); // 0 when nothing lost
  }
  latest = pkt;
  latest_time_us = esp_timer_get_time();
  taskEXIT_CRITICAL(&latest_lock);

  xSemaphoreGive(new_packet); // wake anyone in controller_spi_wait_for_packet
}

// Sleeps until the master sends a packet, handles it, re-arms, repeats.
static void spi_receive_task(void *arg) {
  spi_slave_transaction_t *done;
  while (1) {
    if (spi_slave_get_trans_result(SPI_HOST_ID, &done, portMAX_DELAY) ==
        ESP_OK) {
      handle_packet(done);
      arm(done);
    }
  }
}

/* ---- Public functions ---- */

esp_err_t controller_spi_start(void) {
  new_packet = xSemaphoreCreateBinary();
  if (new_packet == NULL) {
    return ESP_ERR_NO_MEM;
  }

  spi_bus_config_t buscfg = {
      .mosi_io_num = SPI_DATA_IN,
      .miso_io_num = SPI_DATA_OUT,
      .sclk_io_num = SPI_CLK,
      .quadwp_io_num = -1,
      .quadhd_io_num = -1,
  };

  spi_slave_interface_config_t slvcfg = {
      .mode = 0,
      .spics_io_num = SPI_CS,
      .queue_size = NUM_BUFFERS,
      .flags = 0,
      .post_setup_cb = NULL, // no handshake wire on this board revision
      .post_trans_cb = NULL,
  };

  // Keep inputs at a known level when the controller board is unplugged,
  // so floating pins don't look like clock edges or a selected CS.
  gpio_set_pull_mode(SPI_DATA_IN, GPIO_PULLUP_ONLY);
  gpio_set_pull_mode(SPI_CLK, GPIO_PULLUP_ONLY);
  gpio_set_pull_mode(SPI_CS, GPIO_PULLUP_ONLY);

  esp_err_t ret =
      spi_slave_initialize(SPI_HOST_ID, &buscfg, &slvcfg, SPI_DMA_CH_AUTO);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "spi_slave_initialize failed: %s", esp_err_to_name(ret));
    return ret;
  }

  // Arm every buffer before the master can send anything.
  for (int i = 0; i < NUM_BUFFERS; i++) {
    rx_bufs[i] = heap_caps_malloc(sizeof(ControllerInfo), MALLOC_CAP_DMA);
    if (rx_bufs[i] == NULL) {
      ESP_LOGE(TAG, "out of DMA memory");
      return ESP_ERR_NO_MEM;
    }
    transactions[i] = (spi_slave_transaction_t){
        .length = sizeof(ControllerInfo) * 8, // in bits
        .rx_buffer = rx_bufs[i],
        .tx_buffer = NULL, // nothing to send back to the controller yet
    };
    arm(&transactions[i]);
  }

  if (xTaskCreate(spi_receive_task, "controller_spi", 3 * 1024, NULL, 6,
                  NULL) != pdPASS) {
    ESP_LOGE(TAG, "failed to create receive task");
    return ESP_FAIL;
  }

  ESP_LOGI(TAG, "SPI slave ready, %d buffers armed", NUM_BUFFERS);
  return ESP_OK;
}

bool controller_spi_get_latest(ControllerInfo *out) {
  taskENTER_CRITICAL(&latest_lock);
  int64_t age_us = esp_timer_get_time() - latest_time_us;
  bool connected = latest_time_us != 0 &&
                   age_us < (int64_t)CONTROLLER_LINK_TIMEOUT_MS * 1000;
  if (connected) {
    *out = latest;
  }
  taskEXIT_CRITICAL(&latest_lock);

  if (!connected) {
    memset(out, 0, sizeof(*out)); // release everything if the link is down
  }
  return connected;
}

bool controller_spi_wait_for_packet(ControllerInfo *out, uint32_t timeout_ms) {
  if (xSemaphoreTake(new_packet, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
    return false;
  }
  taskENTER_CRITICAL(&latest_lock);
  *out = latest;
  taskEXIT_CRITICAL(&latest_lock);
  return true;
}

uint32_t controller_spi_dropped_count(void) { return dropped_packets; }

uint32_t controller_spi_bad_count(void) { return bad_packets; }
