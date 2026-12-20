#include "unity.h"
#include <string.h>
#include <sx127x_spi.h>
#include "sx127x_mock_spi.h"

uint8_t sx127x_mock_expected_response[4096];
size_t sx127x_mock_expected_response_length = 0;
size_t sx127x_mock_expected_response_current = 0;
int sx127x_mock_expected_code = 0;
size_t sx127x_mock_fifo_register_reads = 0;
size_t sx127x_mock_fifo_buffer_reads = 0;

uint8_t actual_request[4096];
size_t sx127x_mock_actual_request_length = 0;
int sx127x_mock_expected_write_code = 0;

uint8_t *sx127x_mock_registers;
// registers 0x0d-0x3f of the modem which is not selected at the moment
uint8_t sx127x_mock_inactive_page[0x40];

// the same as the real chip: LongRangeMode can be changed only in sleep mode and
// sx127x_mock_registers always contains the page of the selected modem
static void sx127x_mock_write_opmode(uint8_t value) {
  uint8_t previous = sx127x_mock_registers[0x01];
  if ((previous & 0x07) != 0) {                  // 0b00000111
    value = (value & 0x7f) | (previous & 0x80);  // 0b01111111, 0b10000000
  }
  if ((previous & 0x80) != (value & 0x80)) {  // 0b10000000, 0b10000000
    for (int i = 0x0d; i <= 0x3f; i++) {
      uint8_t tmp = sx127x_mock_registers[i];
      sx127x_mock_registers[i] = sx127x_mock_inactive_page[i];
      sx127x_mock_inactive_page[i] = tmp;
    }
  }
  sx127x_mock_registers[0x01] = value;
}

int sx127x_spi_read_registers(int reg, void *spi_device, size_t data_length, uint32_t *result) {
  *result = 0;
  if (reg == 0) {
    sx127x_mock_fifo_register_reads++;
    for (int i = 0; i < data_length; i++) {
      *result = ((*result) << 8);
      *result = (*result) + sx127x_mock_expected_response[sx127x_mock_expected_response_current + i];
    }
    sx127x_mock_expected_response_current += data_length;
    if (sx127x_mock_expected_response_current == sx127x_mock_expected_response_length) {
      sx127x_mock_registers[0x3f] = 0x40;        // 0b01000000 - fifo empty
    }
  } else {
    for (int i = 0; i < data_length; i++) {
      *result = ((*result) << 8);
      *result = (*result) + sx127x_mock_registers[reg + i];
    }
  }
  return sx127x_mock_expected_code;
}

int sx127x_spi_read_buffer(int reg, uint8_t *buffer, size_t buffer_length, void *spi_device) {
  if (reg == 0) {
    sx127x_mock_fifo_buffer_reads++;
  }
  // FIFO buffer not initialized return from registers
  if (sx127x_mock_expected_response_length == 0) {
    memcpy(buffer, sx127x_mock_registers + reg, buffer_length);
    return sx127x_mock_expected_code;
  }
  TEST_ASSERT_EQUAL_INT(sx127x_mock_expected_response_current + buffer_length <= sx127x_mock_expected_response_length, 1);
  memcpy(buffer, sx127x_mock_expected_response + sx127x_mock_expected_response_current, buffer_length);
  sx127x_mock_expected_response_current += buffer_length;
  if (sx127x_mock_expected_response_current == sx127x_mock_expected_response_length) {
    sx127x_mock_registers[0x3f] = 0x40;        // 0b01000000 - fifo empty
  }
  return sx127x_mock_expected_code;
}

int sx127x_spi_write_register(int reg, const uint8_t *data, size_t data_length, void *spi_device) {
  if (reg == 0) {
    return sx127x_spi_write_buffer(reg, data, data_length, spi_device);
  }
  for (size_t i = 0; i < data_length; i++) {
    if (reg + i == 0x01) {
      sx127x_mock_write_opmode(data[i]);
    } else {
      sx127x_mock_registers[reg + i] = data[i];
    }
  }
  return sx127x_mock_expected_write_code;
}

int sx127x_spi_write_buffer(int reg, const uint8_t *buffer, size_t buffer_length, void *spi_device) {
  // not fifo
  if (reg != 0) {
    return sx127x_spi_write_register(reg, buffer, buffer_length, spi_device);
  }
  memcpy(actual_request + sx127x_mock_actual_request_length, buffer, buffer_length);
  sx127x_mock_actual_request_length += buffer_length;
  return sx127x_mock_expected_write_code;
}

void spi_mock_registers(uint8_t *expected, int code) {
  memset(sx127x_mock_inactive_page, 0, sizeof(sx127x_mock_inactive_page));
  sx127x_mock_registers = expected;
  sx127x_mock_expected_response_length = 0;
  sx127x_mock_expected_code = code;
}

void spi_mock_fifo(uint8_t *expected, size_t expected_length, int code) {
  memcpy(sx127x_mock_expected_response, expected, expected_length);
  sx127x_mock_expected_response_length = expected_length;
  sx127x_mock_expected_response_current = 0;
  sx127x_mock_expected_code = code;
}

void spi_assert_write(uint8_t *expected, size_t expected_length) {
  TEST_ASSERT_EQUAL_INT(expected_length, sx127x_mock_actual_request_length);
  for (size_t i = 0; i < expected_length; i++) {
    TEST_ASSERT_EQUAL_INT(expected[i], actual_request[i]);
  }
}

void spi_mock_write(int code) {
  sx127x_mock_expected_write_code = code;
  sx127x_mock_actual_request_length = 0;
}
