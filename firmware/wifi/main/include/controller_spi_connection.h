#pragma once

/*
 * SPI link to the controller board.
 *
 * The controller board is the SPI master and this wifi board is the slave.
 * The master sends one ControllerInfo packet whenever an input changes
 * (at most every 5 ms) and at least every 100 ms as a heartbeat.
 *
 * This module keeps a few DMA buffers armed at all times, receives packets
 * in a background task, and keeps the newest valid packet for the rest of
 * the firmware to read with controller_spi_get_latest().
 */

#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "esp_err.h"

/* ---- Packet layout (must match the controller board exactly) ---- */

#define CONTROLLER_SYNC 0xA55A // first field of every valid packet

typedef struct controller_info_t {
  uint16_t sync;        // always CONTROLLER_SYNC
  uint16_t joystick[2]; // x, y raw ADC (0-4095)
  int16_t gyro[3];      // x, y, z raw IMU
  int16_t accel[3];     // x, y, z raw IMU
  // bit 0: button press 1
  // bit 1: button press 2
  // bit 2: button press 3
  // bit 3: trigger press 1
  // bit 4: trigger press 2
  // bit 5: joystick button
  uint8_t button_data;
  uint8_t seq; // number assigned to packet, +1 every packet, wraps at 255
} ControllerInfo;

_Static_assert(sizeof(ControllerInfo) == 20,
               "ControllerInfo size changed: update both boards");

#define BTN_1 (1u << 0)
#define BTN_2 (1u << 1)
#define BTN_3 (1u << 2)
#define TRIG_1 (1u << 3)
#define TRIG_2 (1u << 4)
#define JOY_CLICK (1u << 5)

/* ---- Pins (wifi board side, see wifi.kicad_sch) ---- */

#define SPI_DATA_OUT GPIO_NUM_0 // MISO, connector pin 1
#define SPI_CS GPIO_NUM_1       // connector pin 2
#define SPI_CLK GPIO_NUM_4      // connector pin 4
#define SPI_DATA_IN GPIO_NUM_5  // MOSI, connector pin 5

/* ---- Link timing ---- */

// No packet for this long = controller treated as disconnected.
// The master's heartbeat is 100 ms, so this allows ~3 missed packets.
#define CONTROLLER_LINK_TIMEOUT_MS 300

/* ---- Public functions ---- */

// Set up the SPI slave and start the receive task. Call once at boot.
esp_err_t controller_spi_start(void);

// Copy the newest valid packet into *out.
// Returns true if the controller is connected (a packet arrived within
// CONTROLLER_LINK_TIMEOUT_MS). If it returns false, *out is all zeros
// (every button released, sticks and IMU at 0).
bool controller_spi_get_latest(ControllerInfo *out);

// Sleep until a new valid packet arrives, then copy it into *out.
// Returns false if none arrived within timeout_ms.
bool controller_spi_wait_for_packet(ControllerInfo *out, uint32_t timeout_ms);

// How many packets were lost (gaps in seq) or rejected (bad sync / size)
// since boot. Useful while testing timing.
uint32_t controller_spi_dropped_count(void);
uint32_t controller_spi_bad_count(void);
