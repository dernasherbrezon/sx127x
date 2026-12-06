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
#include <arpa/inet.h>
#include <linux/spi/spidev.h>
#include <string.h>
#include <sx127x.h>
#include <sx127x_spi.h>
#include <sys/ioctl.h>

#define SPI_MAX_TRANSFER_SIZE 2047

int sx127x_spi_read_registers(int reg, void *spi_device, size_t data_length, uint32_t *result) {
  if (data_length == 0 || data_length > 4) {
    return SX127X_ERR_INVALID_ARG;
  }
  struct spi_ioc_transfer tr;
  memset(&tr, 0, sizeof(tr));
  uint64_t tx_buf = ((uint8_t) reg & 0x7F);
  uint64_t rx_buf = 0;
  tr.tx_buf = (__u64) &tx_buf;
  tr.rx_buf = (__u64) &rx_buf;
  tr.len = data_length + 1;
  int code = ioctl(*(int *) spi_device, SPI_IOC_MESSAGE(1), &tr);
  if (code == -1) {
    *result = 0;
    return SX127X_ERR_SPI;
  }
  // first >> 8 shift is to remove garbage received during tx
  // second shift is to actually trim uint32 to the expected length
  *result = ntohl(rx_buf >> 8) >> (4 - data_length) * 8;
  return SX127X_OK;
}

int sx127x_spi_read_buffer(int reg, uint8_t *buffer, size_t buffer_length, void *spi_device) {
  if (buffer_length < 1) {
    return SX127X_OK;
  }
  if (buffer_length > SPI_MAX_TRANSFER_SIZE) {
    return SX127X_ERR_NO_MEM;
  }
  // intentionally not zero-initialized: only the first buffer_length + 1 bytes are used
  uint8_t rx_buf[SPI_MAX_TRANSFER_SIZE + 1];
  uint8_t tx_buf[SPI_MAX_TRANSFER_SIZE + 1];
  struct spi_ioc_transfer tr = {0};
  tx_buf[0] = ((uint8_t) reg & 0x7F);
  memset(tx_buf + 1, 0, buffer_length);
  tr.tx_buf = (__u64)tx_buf;
  tr.rx_buf = (__u64)rx_buf;
  tr.len = buffer_length + 1;
  int code = ioctl(*(int *) spi_device, SPI_IOC_MESSAGE(1), &tr);
  if (code == -1) {
    return SX127X_ERR_SPI;
  }
  // shift 1 byte to the right
  memcpy(buffer, rx_buf + 1, buffer_length);
  return SX127X_OK;
}

int sx127x_spi_write_register(int reg, const uint8_t *data, size_t data_length, void *spi_device) {
  if (data_length == 0 || data_length > 4) {
    return SX127X_ERR_INVALID_ARG;
  }
  struct spi_ioc_transfer tr;
  memset(&tr, 0, sizeof(tr));
  uint8_t tmp[5] = {0};
  tmp[0] = reg | 0x80;
  memcpy(tmp + 1, data, data_length);
  tr.tx_buf = (unsigned long) tmp;
  tr.len = data_length + 1;
  int code = ioctl(*(int *) spi_device, SPI_IOC_MESSAGE(1), &tr);
  if (code == -1) {
    return SX127X_ERR_SPI;
  }
  return SX127X_OK;
}

int sx127x_spi_write_buffer(int reg, const uint8_t *buffer, size_t buffer_length, void *spi_device) {
  if (buffer_length < 1) {
    return SX127X_OK;
  }
  if (buffer_length > SPI_MAX_TRANSFER_SIZE) {
    return SX127X_ERR_NO_MEM;
  }
  // intentionally not zero-initialized: only the first buffer_length + 1 bytes are used
  uint8_t tx_buf[SPI_MAX_TRANSFER_SIZE + 1];
  struct spi_ioc_transfer tr = {0};
  memcpy(tx_buf + 1, buffer, buffer_length);
  tx_buf[0] = reg | 0x80;
  tr.tx_buf = (__u64) tx_buf;
  tr.len = buffer_length + 1;
  int code = ioctl(*(int *) spi_device, SPI_IOC_MESSAGE(1), &tr);
  if (code == -1) {
    return SX127X_ERR_SPI;
  }
  return SX127X_OK;
}
