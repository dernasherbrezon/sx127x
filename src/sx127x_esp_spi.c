// Copyright 2022 Andrey Rodionov <dernasherbrezon@gmail.com>
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//         http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
#include <driver/spi_master.h>
#include <esp_err.h>
#include <sx127x.h>
#include <sx127x_spi.h>

static int sx127x_esp_convert_error(esp_err_t code) {
  switch (code) {
    case ESP_OK:
      return SX127X_OK;
    case ESP_ERR_INVALID_ARG:
      return SX127X_ERR_INVALID_ARG;
    case ESP_ERR_NO_MEM:
      return SX127X_ERR_NO_MEM;
    default:
      return SX127X_ERR_SPI;
  }
}

int sx127x_spi_read_registers(int reg, void *spi_device, size_t data_length, uint32_t *result) {
  if (data_length == 0 || data_length > 4) {
    return SX127X_ERR_INVALID_ARG;
  }
  *result = 0;
  spi_transaction_t t = {
      .addr = reg & 0x7F,
      .rx_buffer = NULL,
      .tx_buffer = NULL,
      .rxlength = data_length * 8,
      .length = data_length * 8,
      .flags = SPI_TRANS_USE_RXDATA};
  esp_err_t code = spi_device_polling_transmit(spi_device, &t);
  if (code != ESP_OK) {
    return sx127x_esp_convert_error(code);
  }
  for (int i = 0; i < data_length; i++) {
    *result = ((*result) << 8);
    *result = (*result) + t.rx_data[i];
  }
  return SX127X_OK;
}

int sx127x_spi_read_buffer(int reg, uint8_t *buffer, size_t buffer_length, void *spi_device) {
  spi_transaction_t t = {
      .addr = reg & 0x7F,
      .rx_buffer = buffer,
      .tx_buffer = NULL,
      .rxlength = buffer_length * 8,
      .length = buffer_length * 8};
  return sx127x_esp_convert_error(spi_device_polling_transmit(spi_device, &t));
}

int sx127x_spi_write_register(int reg, const uint8_t *data, size_t data_length, void *spi_device) {
  if (data_length == 0 || data_length > 4) {
    return SX127X_ERR_INVALID_ARG;
  }
  spi_transaction_t t = {
      .addr = reg | 0x80,
      .rx_buffer = NULL,
      .tx_buffer = NULL,
      .rxlength = data_length * 8,
      .length = data_length * 8,
      .flags = SPI_TRANS_USE_RXDATA | SPI_TRANS_USE_TXDATA};
  for (int i = 0; i < data_length; i++) {
    t.tx_data[i] = data[i];
  }
  return sx127x_esp_convert_error(spi_device_polling_transmit(spi_device, &t));
}

int sx127x_spi_write_buffer(int reg, const uint8_t *buffer, size_t buffer_length, void *spi_device) {
  spi_transaction_t t = {
      .addr = reg | 0x80,
      .rx_buffer = NULL,
      .tx_buffer = buffer,
      .rxlength = buffer_length * 8,
      .length = buffer_length * 8};
  return sx127x_esp_convert_error(spi_device_polling_transmit(spi_device, &t));
}
