#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include <driver/gpio.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>

#define USR_LED GPIO_NUM_22 // active high

#define BUTTON_PRESS_1 GPIO_NUM_25   // active low
#define BUTTON_PRESS_2 GPIO_NUM_23   // active low
#define BUTTON_PRESS_3 GPIO_NUM_24   // active low
#define JOYSTICK_SWITCH GPIO_NUM_12  // active low
#define BUTTON_TRIGGER_1 GPIO_NUM_13 // active low
#define BUTTON_TRIGGER_2 GPIO_NUM_14 // active low

#define JOYSTICK_X GPIO_NUM_2 // adc ch1
#define JOYSTICK_Y GPIO_NUM_3 // adc ch2

#define WIFI_SCLK GPIO_NUM_4
#define WIFI_MOSI GPIO_NUM_5
#define WIFI_MISO GPIO_NUM_0
#define WIFI_CS GPIO_NUM_1

#define IMU_SDA GPIO_NUM_10
#define IMU_SCL GPIO_NUM_11

#define LOG_MSG_SIZE 128

typedef struct message_t {
  char text[LOG_MSG_SIZE];
  uint8_t len;
} Message;

static QueueHandle_t loggingQueueHandle;

void log_uart(const char *restrict format, ...);
void log_uart(const char *restrict format, ...) {
  Message new_msg;
  BaseType_t x_err;

  va_list args;
  va_start(args, format);

  int32_t len = vsnprintf(new_msg.text, LOG_MSG_SIZE - 2, format, args);

  if (len < 0) {
    // err
    va_end(args);
    return;
  }

  if (len >= (LOG_MSG_SIZE - 2)) {
    len = LOG_MSG_SIZE - 3;
  }

  new_msg.text[len] = '\r';
  new_msg.text[len + 1] = '\n';
  new_msg.text[len + 2] = '\0';
  new_msg.len = (uint8_t)(len + 2);

  va_end(args);

  if (loggingQueueHandle == NULL) {
    return;
  }

  x_err = xQueueSend(loggingQueueHandle, &new_msg, 0);

  if (x_err != pdPASS) {
    // err
  }
}

void StartLoggerTask(void *argument) {
  (void)argument;
  Message msg;
  BaseType_t x_err;

  for (;;) {
    x_err = xQueueReceive(loggingQueueHandle, &msg, portMAX_DELAY);
    if (x_err != pdPASS) {
      continue;
    }

    (void)fwrite(msg.text, sizeof(msg.text[0]), msg.len, stdout);
    (void)fflush(stdout);
  }
}

static void blink_task(void *arg) {
  (void)arg;
  gpio_config_t led_conf = {.pin_bit_mask = (1ULL << USR_LED),
                            .mode = GPIO_MODE_OUTPUT,
                            .pull_up_en = GPIO_PULLUP_DISABLE,
                            .pull_down_en = GPIO_PULLDOWN_DISABLE,
                            .intr_type = GPIO_INTR_DISABLE};

  ESP_ERROR_CHECK(gpio_config(&led_conf));
  int gpio_state = 0;

  for (;;) {
    gpio_state = !gpio_state;
    gpio_set_level(USR_LED, gpio_state);
    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

static void hello_task(void *arg) {
  (void)arg;
  uint32_t n = 0;

  for (;;) {
    log_uart("FreeRTOS alive, tick=%lu, n=%lu\n",
             (unsigned long)xTaskGetTickCount(), (unsigned long)n++);
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

void app_main(void) {

  loggingQueueHandle = xQueueCreate(8, sizeof(Message));
  if (loggingQueueHandle == NULL) {
    for (;;) {
      vTaskDelay(portMAX_DELAY);
    }
  }

  xTaskCreate(blink_task, "blink", configMINIMAL_STACK_SIZE, NULL,
              tskIDLE_PRIORITY + 1, NULL);
  xTaskCreate(StartLoggerTask, "logger", 1024, NULL, tskIDLE_PRIORITY + 1,
              NULL);
  xTaskCreate(hello_task, "hello", 1024, NULL, tskIDLE_PRIORITY + 1, NULL);

  vTaskStartScheduler();

  for (;;) {
  }
}

/* ---- FreeRTOS hooks ---- */

void vApplicationMallocFailedHook(void) {
  for (;;) {
    vTaskDelay(portMAX_DELAY);
  }
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name) {
  (void)task;
  (void)name;
  for (;;) {
    vTaskDelay(portMAX_DELAY);
  }
}
