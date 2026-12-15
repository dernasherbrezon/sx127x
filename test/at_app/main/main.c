#include <sx127x_at.h>
#include <sx127x.h>
#include <esp_log.h>
#include <driver/rtc_io.h>
#include <driver/spi_common.h>
#include <driver/spi_master.h>
#include <esp_err.h>
#include <esp_intr_alloc.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include "uart_at.h"
#include "at_util.h"
#include <stdlib.h>
#include <string.h>
#include <driver/gpio.h>
#include <driver/rtc_io.h>
#include <esp_log.h>
#include <esp_sleep.h>

#define MAX_INPUT_LEN 256
#define MAX_PARAM_COUNT 10

// TTGO lora32 v2.1 1.6.1
// #define SCK 5
// #define MISO 19
// #define MOSI 27
// #define SS 18
// #define DIO0 26
// #define RST 23
// // older versions of TTGO require manual wiring of pins below
// #define DIO1 33
// #define DIO2 32

// custom
#define SCK 18
#define MISO 19
#define MOSI 23
#define SS 5
#define DIO0 32
#define RST 22
#define DIO1 33
#define DIO2 21

#define ERROR_CHECK(x)           \
  do {                           \
    int code = (x);          \
    if (code != SX127X_OK) { \
      return code;           \
    }                            \
  } while (0)

sx127x *device = NULL;
uart_at_handler_t *handler = NULL;
at_util_vector_t *frames;
const char *TAG = "sx127x_at";
const UBaseType_t xArrayIndex = 0;
TaskHandle_t handle_interrupt;
SemaphoreHandle_t tx_done;
bool message_sent = false;
bool async_rx = false;
TickType_t TIMEOUT = pdMS_TO_TICKS(10000);

static bool parse_bool(const char *str) {
  return (strcmp(str, "1") == 0 || strcmp(str, "TRUE") == 0);
}

static bool parse_int(const char *str, long *result) {
  char *end = NULL;
  *result = strtol(str, &end, 10);
  return end != str && *end == '\0';
}

// pins required to talk to the chip and to the host
static bool is_reserved_pin(long pin) {
  switch (pin) {
    case SCK:
    case MISO:
    case MOSI:
    case SS:
    case RST:
    case DIO0:
    case DIO1:
    case DIO2:
    case 1:  // UART0 TX
    case 3:  // UART0 RX
      return true;
    default:
      return pin >= 6 && pin <= 11;  // SPI flash
  }
}

// e.g. to control external RX/TX antenna switches
static int set_gpio(const char *pin_str, const char *level_str) {
  long pin;
  long level;
  if (!parse_int(pin_str, &pin) || !parse_int(level_str, &level)) {
    return SX127X_ERR_INVALID_ARG;
  }
  if (pin < 0 || pin >= GPIO_NUM_MAX || !GPIO_IS_VALID_OUTPUT_GPIO(pin) || is_reserved_pin(pin) || (level != 0 && level != 1)) {
    return SX127X_ERR_INVALID_ARG;
  }
  // set level before enabling output to avoid glitches
  ERROR_CHECK(gpio_set_level((gpio_num_t) pin, level));
  gpio_config_t config = {
    .pin_bit_mask = 1ULL << pin,
    .mode = GPIO_MODE_OUTPUT,
    .pull_up_en = GPIO_PULLUP_DISABLE,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .intr_type = GPIO_INTR_DISABLE,
  };
  ERROR_CHECK(gpio_config(&config));
  return SX127X_OK;
}

static void uart_rx_task(void *arg) {
  uart_at_handler_process(handler);
}

void handle_interrupt_task(void *arg) {
  while (1) {
    if (ulTaskNotifyTakeIndexed(xArrayIndex, pdTRUE, portMAX_DELAY) > 0) {
      sx127x_handle_interrupt(device);
    }
  }
}

void IRAM_ATTR handle_interrupt_fromisr(void *arg) {
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  vTaskNotifyGiveIndexedFromISR(handle_interrupt, xArrayIndex, &xHigherPriorityTaskWoken);
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void setup_gpio_interrupts(gpio_num_t gpio, gpio_int_type_t type) {
  gpio_set_direction(gpio, GPIO_MODE_INPUT);
  gpio_pulldown_en(gpio);
  gpio_pullup_dis(gpio);
  gpio_set_intr_type(gpio, type);
  gpio_isr_handler_add(gpio, handle_interrupt_fromisr, NULL);
}

void cad_callback(void *ctx, int cad_detected) {
  sx127x *device = (sx127x *) ctx;
  if (cad_detected == 0) {
    ESP_ERROR_CHECK(sx127x_set_opmod(SX127X_MODE_CAD, SX127X_MODULATION_LORA, device));
    return;
  }
  // put into RX mode first to handle interrupt as soon as possible
  ESP_ERROR_CHECK(sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device));
}

// output async into uart
static void rx_callback_async(void *ctx, uint8_t *data, uint16_t data_length) {
  sx127x *device = (sx127x *) ctx;
  int32_t frequency_error;
  esp_err_t code = sx127x_rx_get_frequency_error(device, &frequency_error);
  if (code != ESP_OK) {
    ESP_LOGE(TAG, "unable to get frequency error: %s", esp_err_to_name(code));
    frequency_error = 0;
  }
  int16_t rssi;
  code = sx127x_rx_get_packet_rssi(device, &rssi);
  if (code != ESP_OK) {
    ESP_LOGE(TAG, "unable to get rssi: %s", esp_err_to_name(code));
    // No room for proper "NULL". -255 should look suspicious
    rssi = -255;
  }
  static char message[(MAX_PACKET_SIZE_FSK_FIXED + 1) * 2];
  at_util_hex2string(data, data_length, message);
  // not supported yet
  float snr = 0;
  // not supported yet
  uint64_t timestamp = 0;
  static char formatted[(MAX_PACKET_SIZE_FSK_FIXED + 512) * 2];
  size_t formatted_length = (MAX_PACKET_SIZE_FSK_FIXED + 512) * 2;
  snprintf(formatted, formatted_length, "+RX:%s,%d,%.2f,%" PRId32 ",%" PRIu64 "\r\n", message, rssi, snr, frequency_error, timestamp);
  uart_at_handler_send(formatted, strlen(formatted), handler);
}

// store frame in the internal list for sync-pull
static void rx_callback_sync(void *ctx, uint8_t *data, uint16_t data_length) {
  sx127x *device = (sx127x *) ctx;
  sx127x_frame_t *result = malloc(sizeof(sx127x_frame_t));
  if (result == NULL) {
    return;
  }
  result->data_length = data_length;
  result->data = malloc(sizeof(uint8_t) * result->data_length);
  if (result->data == NULL) {
    sx127x_util_frame_destroy(result);
    return;
  }
  // not supported yet
  result->snr = 0;
  memcpy(result->data, data, sizeof(uint8_t) * result->data_length);
  int32_t frequency_error;
  esp_err_t code = sx127x_rx_get_frequency_error(device, &frequency_error);
  if (code == ESP_OK) {
    result->frequency_error = frequency_error;
  } else {
    ESP_LOGE(TAG, "unable to get frequency error: %s", esp_err_to_name(code));
    result->frequency_error = 0;
  }
  int16_t rssi;
  code = sx127x_rx_get_packet_rssi(device, &rssi);
  if (code == ESP_OK) {
    result->rssi = rssi;
  } else {
    ESP_LOGE(TAG, "unable to get rssi: %s", esp_err_to_name(code));
    // No room for proper "NULL". -255 should look suspicious
    result->rssi = -255;
  }
  // do not supported yet
  result->timestamp = 0;
  at_util_vector_add(result, frames);
}

void rx_callback(void *ctx, uint8_t *data, uint16_t data_length) {
  if (async_rx) {
    rx_callback_async(ctx, data, data_length);
  } else {
    rx_callback_sync(ctx, data, data_length);
  }
}

void tx_callback(void *ctx) {
  message_sent = true;
  xSemaphoreGive(tx_done);
}

static void reset() {
  ESP_ERROR_CHECK(gpio_set_direction((gpio_num_t) RST, GPIO_MODE_INPUT_OUTPUT));
  ESP_ERROR_CHECK(gpio_set_level((gpio_num_t) RST, 0));
  vTaskDelay(pdMS_TO_TICKS(5));
  ESP_ERROR_CHECK(gpio_set_level((gpio_num_t) RST, 1));
  vTaskDelay(pdMS_TO_TICKS(10));
  ESP_ERROR_CHECK(gpio_reset_pin((gpio_num_t) RST));
}

static int split_params(char *input, char *params[]) {
  int count = 0;
  char *token = strtok(input, ",");
  while (token && count < MAX_PARAM_COUNT) {
    params[count++] = token;
    token = strtok(NULL, ",");
  }
  return count;
}

static sx127x_modulation_t parse_modulation(const char *str) {
  if (strcmp(str, "SX127X_MODULATION_LORA") == 0) return SX127X_MODULATION_LORA;
  if (strcmp(str, "SX127X_MODULATION_FSK") == 0) return SX127X_MODULATION_FSK;
  if (strcmp(str, "SX127X_MODULATION_OOK") == 0) return SX127X_MODULATION_OOK;
  return -1; // Invalid
}

static int extra_at_handler_impl(sx127x *device, const char *input, char *output, size_t output_len) {
  // Check for AT+ prefix
  if (strncmp(input, "AT+", 3) != 0) {
    return SX127X_ERR_INVALID_ARG;
  }

  if (strcmp(handler->temp_buffer, "AT+OPMOD=SX127X_MODE_RX_CONT,SX127X_MODULATION_FSK") == 0) {
    setup_gpio_interrupts((gpio_num_t) DIO1, GPIO_INTR_POSEDGE);
    return SX127X_OK;
  }

  // Copy input to avoid modifying the original
  char cmd[MAX_INPUT_LEN];
  strncpy(cmd, input + 3, sizeof(cmd) - 1);
  cmd[sizeof(cmd) - 1] = '\0';

  // Split command and parameters
  char *cmd_name = strtok(cmd, "=");
  char *param_str = strtok(NULL, "=");
  bool is_query = (cmd_name && cmd_name[strlen(cmd_name) - 1] == '?');
  if (is_query) {
    cmd_name[strlen(cmd_name) - 1] = '\0'; // Remove '?'
  }

  char *params[MAX_PARAM_COUNT];
  int param_count = 0;
  if (param_str) {
    param_count = split_params(param_str, params);
  }

  if (strcmp(cmd_name, "RESET") == 0) {
    if (is_query) {
      return SX127X_ERR_INVALID_ARG;
    }
    reset();
    sx127x_reset(device);
    // clear any received frames
    for (size_t i = 0; i < at_util_vector_size(frames); i++) {
      sx127x_frame_t *cur_frame = NULL;
      at_util_vector_get(i, (void *) &cur_frame, frames);
      sx127x_util_frame_destroy(cur_frame);
    }
    at_util_vector_clear(frames);
    async_rx = false;
    snprintf(output, output_len, "OK\r\n");
    return SX127X_OK;
  }

  if (strcmp(cmd_name, "GPIO") == 0) {
    if (is_query || param_count != 2) {
      return SX127X_ERR_INVALID_ARG;
    }
    ERROR_CHECK(set_gpio(params[0], params[1]));
    snprintf(output, output_len, "OK\r\n");
    return SX127X_OK;
  }

  if (strcmp(cmd_name, "ASYNC") == 0) {
    if (is_query) {
      snprintf(output, output_len, "%s\r\nOK\r\n", async_rx ? "TRUE" : "FALSE");
      return SX127X_OK;
    }
    async_rx = parse_bool(params[0]);
    snprintf(output, output_len, "OK\r\n");
    return SX127X_OK;
  }

  if (strcmp(cmd_name, "TX") == 0) {
    if (is_query || param_count != 1) {
      return SX127X_ERR_INVALID_ARG;
    }
    sx127x_modulation_t modulation = parse_modulation(params[0]);
    // change direction for Level interrupt
    if (modulation == SX127X_MODULATION_FSK) {
      setup_gpio_interrupts((gpio_num_t) DIO1, GPIO_INTR_NEGEDGE);
    }
    if (message_sent) {
      // make sure taken otherwise next take will immediately return
      xSemaphoreTake(tx_done, TIMEOUT);
      message_sent = false;
    }
    ERROR_CHECK(sx127x_set_opmod(SX127X_MODE_TX, modulation, device));
    xSemaphoreTake(tx_done, TIMEOUT);
    if (message_sent) {
      snprintf(output, output_len, "OK\r\n");
    } else {
      snprintf(output, output_len, "%d,timeout while sending message\r\nERROR\r\n", SX127X_ERR_TIMEOUT);
    }
    message_sent = false;
    return SX127X_OK;
  }

  if (strcmp(cmd_name, "PULL") == 0) {
    if (!is_query) {
      return SX127X_ERR_INVALID_ARG;
    }
    char message[(MAX_PACKET_SIZE_FSK_FIXED + 1) * 2];
    char formatted[(MAX_PACKET_SIZE_FSK_FIXED + 512) * 2];
    size_t formatted_length = (MAX_PACKET_SIZE_FSK_FIXED + 512) * 2;
    for (size_t i = 0; i < at_util_vector_size(frames); i++) {
      sx127x_frame_t *cur_frame = NULL;
      at_util_vector_get(i, (void *) &cur_frame, frames);
      int code = at_util_hex2string(cur_frame->data, cur_frame->data_length, message);
      if (code == 0) {
        snprintf(formatted, formatted_length, "%s,%d,%.2f,%" PRId32 ",%" PRIu64 "\r\n", message, cur_frame->rssi, cur_frame->snr, cur_frame->frequency_error, cur_frame->timestamp);
        uart_at_handler_send(formatted, strlen(formatted), handler);
      }
      sx127x_util_frame_destroy(cur_frame);
    }
    at_util_vector_clear(frames);
    snprintf(formatted, formatted_length, "OK\r\n");
    uart_at_handler_send(formatted, strlen(formatted), handler);
    return SX127X_OK;
  }

  if (strcmp(cmd_name, "DEEPSLEEP") == 0) {
    if (is_query || param_count > 1) {
      return SX127X_ERR_INVALID_ARG;
    }
    // optional. wake up by timer if nothing was received
    if (param_count == 1) {
      long timeout_millis;
      if (!parse_int(params[0], &timeout_millis) || timeout_millis <= 0) {
        return SX127X_ERR_INVALID_ARG;
      }
      ERROR_CHECK(esp_sleep_enable_timer_wakeup((uint64_t) timeout_millis * 1000));
    }
    ERROR_CHECK(rtc_gpio_set_direction((gpio_num_t) DIO0, RTC_GPIO_MODE_INPUT_ONLY));
    ERROR_CHECK(rtc_gpio_pulldown_en((gpio_num_t) DIO0));
    ERROR_CHECK(esp_sleep_enable_ext0_wakeup((gpio_num_t) DIO0, 1));
    snprintf(output, output_len, "OK\r\n");
    uart_at_handler_send(output, strlen(output), handler);
    esp_deep_sleep_start();
    return SX127X_OK;
  }

  return SX127X_CONTINUE;
}

static int extra_at_handler(sx127x *device, const char *input, char *output, size_t output_len) {
  int result = extra_at_handler_impl(device, input, output, output_len);
  if (result == SX127X_ERR_INVALID_ARG) {
    snprintf(output, output_len, "%d,invalid argument\r\nERROR\r\n", SX127X_ERR_INVALID_ARG);
  } else if (result == SX127X_CONTINUE || result == SX127X_OK) {
    // do nothing
  } else {
    snprintf(output, output_len, "%d,operation failed\r\nERROR\r\n", result);
  }
  return result;
}

void app_main(void) {
  ESP_ERROR_CHECK(at_util_vector_create(&frames));
  tx_done = xSemaphoreCreateBinary();
  spi_bus_config_t bus_config = {
    .mosi_io_num = MOSI,
    .miso_io_num = MISO,
    .sclk_io_num = SCK,
    .quadwp_io_num = -1,
    .quadhd_io_num = -1,
    .max_transfer_sz = 0,
  };
  ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus_config, 1));
  spi_device_interface_config_t dev_config = {
    .clock_speed_hz = 3000000,
    .spics_io_num = SS,
    .queue_size = 16,
    .command_bits = 0,
    .address_bits = 8,
    .dummy_bits = 0,
    .mode = 0
  };
  device = malloc(sizeof(struct sx127x_t));
  if (device == NULL) {
    return;
  }
  spi_device_handle_t spi_device;
  ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &dev_config, &spi_device));
  ESP_ERROR_CHECK(sx127x_create(spi_device, device));
  sx127x_rx_set_callback(rx_callback, device, device);
  sx127x_tx_set_callback(tx_callback, device, device);
  sx127x_lora_cad_set_callback(cad_callback, device, device);
  gpio_install_isr_service(0);
  setup_gpio_interrupts((gpio_num_t) DIO0, GPIO_INTR_POSEDGE);
  setup_gpio_interrupts((gpio_num_t) DIO1, GPIO_INTR_POSEDGE);
  setup_gpio_interrupts((gpio_num_t) DIO2, GPIO_INTR_POSEDGE);
  ESP_ERROR_CHECK(uart_at_handler_create(extra_at_handler, device, &handler));
  xTaskCreate(uart_rx_task, "uart_rx_task", (MAX_PACKET_SIZE_FSK_FIXED * 2 + 128) * 4, handler, configMAX_PRIORITIES - 1, NULL);
  xTaskCreatePinnedToCore(handle_interrupt_task, "handle interrupt", 8196, NULL, 2, &handle_interrupt, xPortGetCoreID());
}
