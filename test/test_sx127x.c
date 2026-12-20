#include <stdlib.h>
#include <sx127x.h>
#include <sx127x_registers.h>
#include <stdio.h>
#include <string.h>
#include "unity.h"
#include "test_registers.h"
#include "sx127x_mock_spi.h"

sx127x *device = NULL;
int transmitted = 0;
int cad_status = 0;
uint8_t *registers = NULL;
uint8_t registers_length = 255;

static uint8_t *rx_callback_data = NULL;
static uint16_t rx_callback_data_length = 0;

static void tx_callback(void *local_device) {
  transmitted = 1;
}

static void rx_callback(void *local_device, uint8_t *data, uint16_t data_length) {
  rx_callback_data = data;
  rx_callback_data_length = data_length;
}

static void cad_callback(void *local_device, int cad_detected) {
  cad_status = cad_detected;
}

static void test_fsk_ook_reserved_opmod(void) {
  sx127x_modulation_t modulations[] = {SX127X_MODULATION_FSK, SX127X_MODULATION_OOK};
  sx127x_mode_t reserved[] = {SX127X_MODE_RX_SINGLE, SX127X_MODE_CAD};
  for (size_t i = 0; i < sizeof(modulations) / sizeof(modulations[0]); i++) {
    TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, modulations[i], device));
    uint8_t opmod_register = registers[0x01];
    for (size_t j = 0; j < sizeof(reserved) / sizeof(reserved[0]); j++) {
      TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, sx127x_set_opmod(reserved[j], modulations[i], device));
      // register and cached state must stay untouched
      TEST_ASSERT_EQUAL_INT(opmod_register, registers[0x01]);
      TEST_ASSERT_EQUAL_INT(SX127X_MODE_STANDBY, device->opmod);
    }
  }
  // still valid for LoRa
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_SINGLE, SX127X_MODULATION_LORA, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_CAD, SX127X_MODULATION_LORA, device));
}

static void test_fsk_ook_rx(void) {
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_packet_format(SX127X_VARIABLE, 255, device));
  sx127x_rx_set_callback(rx_callback, device, device);

  uint8_t payload[2048];
  for (int i = 1; i < (sizeof(payload) - 1); i++) {
    payload[i] = i - 1;
  }

  // 1. Small payload which should fit into FIFO
  payload[0] = 63;
  spi_mock_fifo(payload, 64, SX127X_OK);
  registers[0x3f] = 0x06;        // 0b00000110 - payload_ready & crc_ok
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(payload[0], rx_callback_data_length);
  TEST_ASSERT_EQUAL_MEMORY(payload + 1, rx_callback_data, rx_callback_data_length);

  // 2. Max payload
  payload[0] = 255;
  spi_mock_fifo(payload, 256, SX127X_OK);
  registers[0x3f] = 0x20;        // 0b00100000 - fifolevel
  for (int i = 0; i < 8; i++) {
    sx127x_handle_interrupt(device);
  }
  registers[0x3f] = 0x06;        // 0b00000110 - payload_ready & crc_ok
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(payload[0], rx_callback_data_length);
  TEST_ASSERT_EQUAL_MEMORY(payload + 1, rx_callback_data, rx_callback_data_length);

  // 3. Small payload with address
  payload[0] = 63;
  spi_mock_fifo(payload, 64, SX127X_OK);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_address_filtering(SX127X_FILTER_NODE_AND_BROADCAST, 0x11, 0x12, device));
  registers[0x3f] = 0x06;        // 0b00000110 - payload_ready & crc_ok
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(payload[0] - 1, rx_callback_data_length);
  TEST_ASSERT_EQUAL_MEMORY(payload + 2, rx_callback_data, rx_callback_data_length);

  // 4. Max payload with address
  payload[0] = 255;
  spi_mock_fifo(payload, 256, SX127X_OK);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_address_filtering(SX127X_FILTER_NODE_AND_BROADCAST, 0x11, 0x12, device));
  registers[0x3f] = 0x20;        // 0b00100000 - fifolevel
  for (int i = 0; i < 8; i++) {
    sx127x_handle_interrupt(device);
  }
  registers[0x3f] = 0x06;        // 0b00000110 - payload_ready & crc_ok
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(payload[0] - 1, rx_callback_data_length);
  TEST_ASSERT_EQUAL_MEMORY(payload + 2, rx_callback_data, rx_callback_data_length);

  // 5. Fixed packet with small payload
  uint16_t packet_length = 64;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_packet_format(SX127X_FIXED, packet_length, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_address_filtering(SX127X_FILTER_NONE, 0x00, 0x00, device));
  spi_mock_fifo(payload, packet_length, SX127X_OK);
  registers[0x3f] = 0x06;        // 0b00000110 - payload_ready & crc_ok
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(packet_length, rx_callback_data_length);
  TEST_ASSERT_EQUAL_MEMORY(payload, rx_callback_data, rx_callback_data_length);

  // 6. Fixed packet with small payload and specific address
  packet_length = 63;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_packet_format(SX127X_FIXED, packet_length, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_address_filtering(SX127X_FILTER_NODE_AND_BROADCAST, 0x11, 0x12, device));
  spi_mock_fifo(payload, packet_length + 1, SX127X_OK);
  registers[0x3f] = 0x06;        // 0b00000110 - payload_ready & crc_ok
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(packet_length - 1, rx_callback_data_length);
  TEST_ASSERT_EQUAL_MEMORY(payload + 1, rx_callback_data, rx_callback_data_length);

  // 7. Fixed packet with max payload
  packet_length = 2047;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_packet_format(SX127X_FIXED, packet_length, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_address_filtering(SX127X_FILTER_NONE, 0x00, 0x00, device));
  spi_mock_fifo(payload, packet_length, SX127X_OK);
  registers[0x3f] = 0x20;        // 0b00100000 - fifolevel
  for (int i = 0; i < 80; i++) {
    sx127x_handle_interrupt(device);
  }
  registers[0x3f] = 0x06;        // 0b00000110 - payload_ready & crc_ok
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(packet_length, rx_callback_data_length);
  TEST_ASSERT_EQUAL_MEMORY(payload, rx_callback_data, rx_callback_data_length);

  // 8. Fixed packet with max payload and specific address
  packet_length = 2046;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_packet_format(SX127X_FIXED, packet_length, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_address_filtering(SX127X_FILTER_NODE_AND_BROADCAST, 0x11, 0x12, device));
  spi_mock_fifo(payload, packet_length, SX127X_OK);
  registers[0x3f] = 0x20;        // 0b00100000 - fifolevel
  for (int i = 0; i < 80; i++) {
    sx127x_handle_interrupt(device);
  }
  registers[0x3f] = 0x06;        // 0b00000110 - payload_ready & crc_ok
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(packet_length - 1, rx_callback_data_length);
  TEST_ASSERT_EQUAL_MEMORY(payload + 1, rx_callback_data, rx_callback_data_length);

  // 9. Small payload with failed CRC
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_packet_format(SX127X_VARIABLE, 255, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_address_filtering(SX127X_FILTER_NONE, 0x00, 0x00, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_crc(SX127X_CRC_CCITT, device));
  rx_callback_data_length = 0;
  payload[0] = 63;
  spi_mock_fifo(payload, 64, SX127X_OK);
  registers[0x3f] = 0x04;        // 0b00000100 - payload_ready
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(0x10, registers[0x3f]);        // 0b00010000 - fifo_overrun
  TEST_ASSERT_EQUAL_INT(0, rx_callback_data_length);

  // 10. Small payload with ignored CRC
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_crc(SX127X_CRC_NONE, device));
  payload[0] = 63;
  spi_mock_fifo(payload, 64, SX127X_OK);
  registers[0x3f] = 0x04;        // 0b00000100 - payload_ready
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(payload[0], rx_callback_data_length);
  TEST_ASSERT_EQUAL_MEMORY(payload + 1, rx_callback_data, rx_callback_data_length);
}

static void test_fsk_ook_rx_tail_burst(void) {
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_packet_format(SX127X_VARIABLE, 255, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_crc(SX127X_CRC_NONE, device));
  sx127x_rx_set_callback(rx_callback, device, device);

  uint8_t payload[256];
  for (int i = 1; i < sizeof(payload); i++) {
    payload[i] = i - 1;
  }
  payload[0] = 100;
  spi_mock_fifo(payload, 101, SX127X_OK);
  registers[0x3f] = 0x20;        // 0b00100000 - fifolevel
  sx127x_handle_interrupt(device);
  registers[0x3f] = 0x06;        // 0b00000110 - payload_ready & crc_ok
  sx127x_mock_fifo_register_reads = 0;
  sx127x_mock_fifo_buffer_reads = 0;
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(payload[0], rx_callback_data_length);
  TEST_ASSERT_EQUAL_MEMORY(payload + 1, rx_callback_data, rx_callback_data_length);
  // the tail is known: no FIFO_EMPTY polling, just one burst
  TEST_ASSERT_EQUAL_INT(0, sx127x_mock_fifo_register_reads);
  TEST_ASSERT_EQUAL_INT(1, sx127x_mock_fifo_buffer_reads);
}

static void test_fsk_ook_rx_overrun(void) {
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_packet_format(SX127X_VARIABLE, 255, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_crc(SX127X_CRC_NONE, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_address_filtering(SX127X_FILTER_NONE, 0x00, 0x00, device));
  sx127x_rx_set_callback(rx_callback, device, device);

  uint8_t payload[256];
  for (int i = 1; i < sizeof(payload); i++) {
    payload[i] = i - 1;
  }

  // 1. first batch of a long packet is read: length and offset are stored
  payload[0] = 200;
  spi_mock_fifo(payload, 201, SX127X_OK);
  registers[0x3f] = 0x20;        // 0b00100000 - fifolevel
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(200, device->expected_packet_length);
  TEST_ASSERT_TRUE(device->fsk_ook_packet_sent_received > 0);

  // 2. FIFO overrun: partial packet is dropped, FIFO cleared and the state reset
  rx_callback_data_length = 0;
  registers[0x3f] = 0xb0;        // 0b10110000 - fifofull & fifolevel & fifo_overrun
  registers[0x3d] = 0;
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(0, device->expected_packet_length);
  TEST_ASSERT_EQUAL_INT(0, device->fsk_ook_packet_sent_received);
  TEST_ASSERT_EQUAL_INT(0, rx_callback_data_length);
  TEST_ASSERT_EQUAL_INT(0, registers[0x0d] & 0x40);        // 0b01000000 - restart bit is not left set

  // 3. next packet is parsed from scratch
  payload[0] = 63;
  spi_mock_fifo(payload, 64, SX127X_OK);
  registers[0x3f] = 0x06;        // 0b00000110 - payload_ready & crc_ok
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(63, rx_callback_data_length);
  TEST_ASSERT_EQUAL_MEMORY(payload + 1, rx_callback_data, 63);

  // 4. FIFO full without overrun yet: FIFO is drained
  payload[0] = 200;
  spi_mock_fifo(payload, 201, SX127X_OK);
  registers[0x3f] = 0xa0;        // 0b10100000 - fifofull & fifolevel
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(200, device->expected_packet_length);
  TEST_ASSERT_TRUE(device->fsk_ook_packet_sent_received > 0);
  registers[0x3f] = 0x10;  // 0b00010000
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(0, device->expected_packet_length);
}

static void test_fsk_ook_beacon(void) {
  uint8_t data[] = {0xCA, 0xFE};
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_packet_format(SX127X_VARIABLE, sizeof(data), device));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_STATE, sx127x_fsk_ook_tx_start_beacon(data, sizeof(data), 1000, device));

  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_packet_format(SX127X_FIXED, sizeof(data), device));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, sx127x_fsk_ook_tx_start_beacon(data, sizeof(data), 0, device));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, sx127x_fsk_ook_tx_start_beacon(data, sizeof(data), 133621, device));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, sx127x_fsk_ook_tx_start_beacon(data, sizeof(data), UINT32_MAX, device));

  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_tx_start_beacon(data, sizeof(data), 1000, device));
  spi_assert_write(data, sizeof(data));
  TEST_ASSERT_EQUAL_INT(243, registers[0x39]);
  TEST_ASSERT_EQUAL_INT(57, registers[0x3a]);
  TEST_ASSERT_EQUAL_INT(0x09, registers[0x38]);  // 0b00001001

  TEST_ASSERT_EQUAL_INT(0x9f, registers[0x35]);  // 0b10011111
  TEST_ASSERT_EQUAL_INT(0x10, registers[0x3f]);  // 0b00010000
  TEST_ASSERT_EQUAL_INT(0x08, registers[0x31]);  // 0b00001000
  TEST_ASSERT_EQUAL_INT(0xa4, registers[0x36]);  // 0b10100100 - sequencer

  // test different timer settings
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_tx_start_beacon(data, sizeof(data), 15, device));
  TEST_ASSERT_EQUAL_INT(117, registers[0x39]);
  TEST_ASSERT_EQUAL_INT(117, registers[0x3a]);
  TEST_ASSERT_EQUAL_INT(0x05, registers[0x38]);  // 0b00000101
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_tx_start_beacon(data, sizeof(data), 20, device));
  TEST_ASSERT_EQUAL_INT(156, registers[0x39]);
  TEST_ASSERT_EQUAL_INT(156, registers[0x3a]);
  TEST_ASSERT_EQUAL_INT(0x05, registers[0x38]);  // 0b00000101

  const uint32_t resolution_us[] = {0, 64, 4100, 262000};
  for (uint32_t interval_ms = 1; interval_ms <= 133620; interval_ms++) {
    spi_mock_write(SX127X_OK);
    TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_tx_start_beacon(data, sizeof(data), interval_ms, device));
    uint32_t resolution1 = resolution_us[(registers[REGTIMERRESOL] >> 2) & 0x03];  // 0b11
    uint32_t resolution2 = resolution_us[registers[REGTIMERRESOL] & 0x03];         // 0b11
    char message[64];
    snprintf(message, sizeof(message), "interval %u ms", (unsigned int) interval_ms);
    TEST_ASSERT_TRUE_MESSAGE(registers[REGTIMER1COEF] > 0 && registers[REGTIMER2COEF] > 0, message);
    int64_t actual_us = (int64_t) resolution1 * registers[REGTIMER1COEF] + (int64_t) resolution2 * registers[REGTIMER2COEF];
    // precision is limited by the finest timer
    int64_t error_us = actual_us - (int64_t) interval_ms * 1000;
    TEST_ASSERT_TRUE_MESSAGE(error_us <= (int64_t) resolution2 && -error_us <= (int64_t) resolution2, message);
  }

  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_tx_stop_beacon(device));
  TEST_ASSERT_EQUAL_INT(0x40, registers[0x36]);  // 0b01000000 - stop sequencer
  TEST_ASSERT_EQUAL_INT(0x10, registers[0x3f]);  // 0b00010000
  TEST_ASSERT_EQUAL_INT(0x00, registers[0x31]);  // 0b00000000
}

static void test_fsk_ook_tx(void) {
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_packet_format(SX127X_VARIABLE, 255, device));
  sx127x_tx_set_callback(tx_callback, device, device);

  uint8_t payload[2048];
  for (int i = 1; i < (sizeof(payload) - 1); i++) {
    payload[i] = i - 1;
  }

  // 1. Small payload that should fit into FIFO
  payload[0] = 63;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_tx_set_for_transmission(payload + 1, payload[0], device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_TX, SX127X_MODULATION_FSK, device));
  registers[0x3f] = 0x08;        // 0b00001000 - packet_sent
  sx127x_handle_interrupt(device);
  spi_assert_write(payload, payload[0] + 1);
  TEST_ASSERT_EQUAL_INT(1, transmitted);

  // 2. Max payload
  transmitted = 0;
  spi_mock_write(SX127X_OK);  // reset mock buffers
  payload[0] = 255;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_tx_set_for_transmission(payload + 1, payload[0], device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_TX, SX127X_MODULATION_FSK, device));
  registers[0x3f] = 0x00;        // 0b00000000 - fifolevel goes down. request for refill
  // there is protection for refill more than in the actual packet, so it is safe to call the same interrupt multiple times
  for (int i = 0; i < 10; i++) {
    sx127x_handle_interrupt(device);
  }
  registers[0x3f] = 0x08;        // 0b00001000 - packet_sent
  sx127x_handle_interrupt(device);
  spi_assert_write(payload, payload[0] + 1);
  TEST_ASSERT_EQUAL_INT(1, transmitted);

  // 3. Small payload with address
  transmitted = 0;
  spi_mock_write(SX127X_OK);  // reset mock buffers
  payload[0] = 62;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_tx_set_for_transmission_with_address(payload + 2, payload[0], payload[1], device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_TX, SX127X_MODULATION_FSK, device));
  registers[0x3f] = 0x08;  // 0b00001000
  sx127x_handle_interrupt(device);
  payload[0] = 63;  // the actual sent payload length is 1 more
  spi_assert_write(payload, payload[0] + 1);
  TEST_ASSERT_EQUAL_INT(1, transmitted);

  // 4. Max payload with address
  transmitted = 0;
  spi_mock_write(SX127X_OK);
  payload[0] = 254;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_tx_set_for_transmission_with_address(payload + 2, payload[0], payload[1], device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_TX, SX127X_MODULATION_FSK, device));
  registers[0x3f] = 0x00;  // 0b00000000
  for (int i = 0; i < 10; i++) {
    sx127x_handle_interrupt(device);
  }
  registers[0x3f] = 0x08;  // 0b00001000
  sx127x_handle_interrupt(device);
  payload[0] = 255;
  spi_assert_write(payload, payload[0] + 1);
  TEST_ASSERT_EQUAL_INT(1, transmitted);

  // 5. Fixed packet with small payload
  uint16_t packet_length = 64;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_packet_format(SX127X_FIXED, packet_length, device));
  transmitted = 0;
  spi_mock_write(SX127X_OK);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_tx_set_for_transmission(payload, packet_length, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_TX, SX127X_MODULATION_FSK, device));
  registers[0x3f] = 0x08;        // 0b00001000 - packet_sent
  sx127x_handle_interrupt(device);
  spi_assert_write(payload, packet_length);
  TEST_ASSERT_EQUAL_INT(1, transmitted);

  // 6. Fixed packet with small payload and specific address
  transmitted = 0;
  packet_length = 63;
  spi_mock_write(SX127X_OK);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_tx_set_for_transmission_with_address(payload + 1, packet_length, payload[0], device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_TX, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_TX, SX127X_MODULATION_FSK, device));
  registers[0x3f] = 0x08;        // 0b00001000 - packet_sent
  sx127x_handle_interrupt(device);
  spi_assert_write(payload, packet_length + 1);
  TEST_ASSERT_EQUAL_INT(1, transmitted);

  // 7. Fixed packet with max payload
  packet_length = 2047;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_packet_format(SX127X_FIXED, packet_length, device));
  transmitted = 0;
  spi_mock_write(SX127X_OK);  // reset mock buffers
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_tx_set_for_transmission(payload, packet_length, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_TX, SX127X_MODULATION_FSK, device));
  registers[0x3f] = 0x00;        // 0b00000000 - fifolevel goes down. request for refill
  // there is protection for refill more than in the actual packet, so it is safe to call the same interrupt multiple times
  for (int i = 0; i < 80; i++) {
    sx127x_handle_interrupt(device);
  }
  registers[0x3f] = 0x08;        // 0b00001000 - packet_sent
  sx127x_handle_interrupt(device);
  spi_assert_write(payload, packet_length);
  TEST_ASSERT_EQUAL_INT(1, transmitted);

  // 8. Fixed packet with max payload and specific address
  packet_length = 2046;
  transmitted = 0;
  spi_mock_write(SX127X_OK);  // reset mock buffers
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_tx_set_for_transmission_with_address(payload + 1, packet_length, payload[0], device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_TX, SX127X_MODULATION_FSK, device));
  registers[0x3f] = 0x00;        // 0b00000000 - fifolevel goes down. request for refill
  // there is protection for refill more than in the actual packet, so it is safe to call the same interrupt multiple times
  for (int i = 0; i < 80; i++) {
    sx127x_handle_interrupt(device);
  }
  registers[0x3f] = 0x08;        // 0b00001000 - packet_sent
  sx127x_handle_interrupt(device);
  spi_assert_write(payload, packet_length + 1);
  TEST_ASSERT_EQUAL_INT(1, transmitted);
}

static void test_lora_tx(void) {
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device));
  sx127x_tx_set_callback(tx_callback, device, device);

  transmitted = 0;

  uint8_t payload[255];
  for (int i = 0; i < sizeof(payload); i++) {
    payload[i] = i;
  }
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_tx_set_for_transmission(payload, sizeof(payload), device));
  TEST_ASSERT_EQUAL_INT(0x00, registers[0x0d]);
  TEST_ASSERT_EQUAL_INT(sizeof(payload), registers[0x22]);
  spi_assert_write(payload, sizeof(payload));

  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_TX, SX127X_MODULATION_LORA, device));
  TEST_ASSERT_EQUAL_INT(0x50, registers[0x40]);  // 0b01010000

  // simulate interrupt
  registers[0x12] = 0x08;        // 0b00001000 - tx done
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(1, transmitted);
}

static void test_lora_tx_base_address(void) {
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_LORA, device));
  // chip power-on default
  registers[0x0e] = 0x80;
  uint8_t payload[255];
  for (int i = 0; i < sizeof(payload); i++) {
    payload[i] = i;
  }
  // fits into 0x80..0xFF: base address is left alone and used as is
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_tx_set_for_transmission(payload, 128, device));
  TEST_ASSERT_EQUAL_INT(0x80, registers[0x0e]);
  TEST_ASSERT_EQUAL_INT(0x80, registers[0x0d]);
  spi_assert_write(payload, 128);
  spi_mock_write(SX127X_OK);
  // doesn't fit: base address is lowered to 0
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_tx_set_for_transmission(payload, 129, device));
  TEST_ASSERT_EQUAL_INT(0x00, registers[0x0e]);
  TEST_ASSERT_EQUAL_INT(0x00, registers[0x0d]);
  spi_assert_write(payload, 129);
  spi_mock_write(SX127X_OK);
  // stays at 0 for the following small packets
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_tx_set_for_transmission(payload, 10, device));
  TEST_ASSERT_EQUAL_INT(0x00, registers[0x0e]);
  TEST_ASSERT_EQUAL_INT(0x00, registers[0x0d]);
  spi_assert_write(payload, 10);
}

static void test_lora_rx(void) {
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device));
  TEST_ASSERT_EQUAL_INT(0x00, registers[0x40]);  // 0b00000000
  uint8_t payload[255];
  for (int i = 0; i < sizeof(payload); i++) {
    payload[i] = i;
  }
  sx127x_rx_set_callback(rx_callback, device, device);
  spi_mock_fifo(payload, sizeof(payload), SX127X_OK);
  registers[0x12] = 0x40;        // 0b01000000 - rx done
  registers[0x13] = sizeof(payload);
  sx127x_handle_interrupt(device);

  TEST_ASSERT_EQUAL_INT(sizeof(payload), rx_callback_data_length);
  TEST_ASSERT_EQUAL_MEMORY(payload, rx_callback_data, rx_callback_data_length);

  sx127x_implicit_header_t header = {
      .coding_rate = SX127X_CR_4_5,
      .enable_crc = true,
      .length = 2};
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_implicit_header(&header, device));
  TEST_ASSERT_EQUAL_INT(0x03, registers[0x1d]);  // 0b00000011
  TEST_ASSERT_EQUAL_INT(header.length, registers[0x22]);
  TEST_ASSERT_EQUAL_INT(0x04, registers[0x1e]);  // 0b00000100
  spi_mock_fifo(payload, sizeof(payload), SX127X_OK);
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(header.length, rx_callback_data_length);
}

static void test_lora_implicit_header_multiple_packets(void) {
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device));
  sx127x_rx_set_callback(rx_callback, device, device);
  sx127x_implicit_header_t header = {
      .coding_rate = SX127X_CR_4_5,
      .enable_crc = true,
      .length = 2};
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_implicit_header(&header, device));
  uint8_t payload[255];
  for (int i = 0; i < sizeof(payload); i++) {
    payload[i] = i;
  }
  // RegRxNbBytes is not used in implicit header mode, so make it differ from the configured length
  registers[0x13] = 5;
  for (int i = 0; i < 3; i++) {
    rx_callback_data = NULL;
    rx_callback_data_length = 0;
    spi_mock_fifo(payload, sizeof(payload), SX127X_OK);
    registers[0x12] = 0x40;        // 0b01000000 - rx done
    sx127x_handle_interrupt(device);
    TEST_ASSERT_EQUAL_INT(header.length, rx_callback_data_length);
    TEST_ASSERT_EQUAL_MEMORY(payload, rx_callback_data, header.length);
  }
  // back to explicit header: length comes from RegRxNbBytes again
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_implicit_header(NULL, device));
  spi_mock_fifo(payload, sizeof(payload), SX127X_OK);
  registers[0x12] = 0x40;  // 0b01000000
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(5, rx_callback_data_length);
}

static void test_lora_packet_exceeds_buffer(void) {
#if CONFIG_SX127X_MAX_PACKET_SIZE < 255
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device));
  sx127x_rx_set_callback(rx_callback, device, device);
  uint8_t payload[255];
  memset(payload, 1, sizeof(payload));
  // explicit header: packet is dropped
  spi_mock_fifo(payload, sizeof(payload), SX127X_OK);
  registers[0x12] = 0x40;  // 0b01000000
  registers[0x13] = CONFIG_SX127X_MAX_PACKET_SIZE + 1;
  sx127x_handle_interrupt(device);
  TEST_ASSERT_NULL(rx_callback_data);
  // implicit header: rejected on configuration
  sx127x_implicit_header_t header = {
      .coding_rate = SX127X_CR_4_5,
      .enable_crc = true,
      .length = CONFIG_SX127X_MAX_PACKET_SIZE + 1};
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, sx127x_lora_set_implicit_header(&header, device));
#else
  TEST_IGNORE_MESSAGE("CONFIG_SX127X_MAX_PACKET_SIZE is not smaller than the max lora packet");
#endif
}

static void test_lora_cad(void) {
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_CAD, SX127X_MODULATION_LORA, device));
  TEST_ASSERT_EQUAL_INT(0x80, registers[0x40]);  // 0b10000000
  sx127x_lora_cad_set_callback(cad_callback, device, device);
  registers[0x12] = 0x05;        // 0b00000101 - cad detected
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(1, cad_status);

  registers[0x12] = 0x04;        // 0b00000100 - cad not detected
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(0, cad_status);
}

static void test_fsk_ook_rssi(void) {
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_FSK, device));

  int16_t rssi;
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_NOT_FOUND, sx127x_rx_get_packet_rssi(device, &rssi));

  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_INT(0xc1, registers[0x41]);  // 0b11000001

  // simulate interrupt
  registers[0x3e] = 0x02;  // 0b00000010
  registers[0x11] = 30;
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_rx_get_packet_rssi(device, &rssi));
  TEST_ASSERT_EQUAL_INT(-15, rssi);

  // test sync address won't override rssi from preamble
  registers[0x3e] = 0x02;  // 0b00000010
  registers[0x11] = 30;
  sx127x_handle_interrupt(device);
  registers[0x3e] = 0x01;  // 0b00000001
  registers[0x11] = 33;
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_rx_get_packet_rssi(device, &rssi));
  TEST_ASSERT_EQUAL_INT(-15, rssi);

  // test sync address can also be used to measure rssi
  registers[0x3e] = 0x01;  // 0b00000001
  registers[0x11] = 30;
  sx127x_handle_interrupt(device);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_rx_get_packet_rssi(device, &rssi));
  TEST_ASSERT_EQUAL_INT(-15, rssi);
}

static void test_fsk_ook(void) {
  test_registers_fsk_ook(device);

  registers[0x42] = SX1272_VERSION;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_create(NULL, device));
  test_registers_fsk_ook(device);

  // out of range bandwidth must be rejected and must not touch the registers
  uint8_t rxbw = registers[0x12];
  uint8_t afcbw = registers[0x13];
  float invalid_bandwidths[] = {0.0f, 1000.0f, 2599.0f, 250001.0f, -5000.0f, NAN};
  for (size_t i = 0; i < sizeof(invalid_bandwidths) / sizeof(float); i++) {
    TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, sx127x_fsk_ook_rx_set_bandwidth(invalid_bandwidths[i], device));
    TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, sx127x_fsk_ook_rx_set_afc_bandwidth(invalid_bandwidths[i], device));
    TEST_ASSERT_EQUAL_INT(rxbw, registers[0x12]);
    TEST_ASSERT_EQUAL_INT(afcbw, registers[0x13]);
  }
  // lower and upper bounds map to valid registers
  float bandwidth;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_rx_set_bandwidth(2600.0f, device));
  TEST_ASSERT_EQUAL_INT(0x17, registers[0x12]);  // 0b10111
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_rx_get_bandwidth(device, &bandwidth));
  TEST_ASSERT_EQUAL_FLOAT(2604.0f, (float) ((int) bandwidth));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_rx_set_bandwidth(250000.0f, device));
  TEST_ASSERT_EQUAL_INT(0x01, registers[0x12]);  // 0b00001

  // OOK bit rate up to 32768 b/s is supported, FSK up to 300000 b/s
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_SLEEP, SX127X_MODULATION_OOK, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_bitrate(32768.0f, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_bitrate(25001.0f, device));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, sx127x_fsk_ook_set_bitrate(32769.0f, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_SLEEP, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_bitrate(300000.0f, device));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, sx127x_fsk_ook_set_bitrate(300001.0f, device));

  registers[0x1b] = 0xFF;
  registers[0x1c] = 0xF0;
  int32_t frequency_error;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_rx_get_frequency_error(device, &frequency_error));
  TEST_ASSERT_EQUAL_INT(-976, frequency_error);

  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_SLEEP, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_STATE, sx127x_fsk_ook_rx_calibrate(device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_rx_calibrate(device));
  TEST_ASSERT_EQUAL_INT(0x40, registers[0x3b]);  // 0b01000000 - start calibration attempted
  registers[0x3b] = 0x20;                        // 0b00100000 - calibration never finishes
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_TIMEOUT, sx127x_fsk_ook_rx_calibrate(device));
  registers[0x3b] = 0x40;  // 0b01000000

  registers[0x3c] = 22;
  int8_t raw_temperature;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_get_raw_temperature(device, &raw_temperature));
  TEST_ASSERT_EQUAL_INT(-22, raw_temperature);
  registers[0x3c] = 244;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_get_raw_temperature(device, &raw_temperature));
  TEST_ASSERT_EQUAL_INT(11, raw_temperature);

  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_temp_monitor(false, device));
  TEST_ASSERT_EQUAL_INT(0x41, registers[0x3b]);       // 0b01000001 - + previous configuration
}

static void test_lora(void) {
  test_registers_lora(device);

  registers[0x42] = SX1272_VERSION;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_create(NULL, device));
  test_registers_lora(device);

  registers[0x19] = (uint8_t) (-21);
  float snr;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_rx_get_packet_snr(device, &snr));
  TEST_ASSERT_EQUAL_FLOAT(-5.25, snr);

  // SX1272/73 RSSI constant is -139: 134 - 139 - 5.25
  registers[0x1a] = 134;
  int16_t rssi;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_rx_get_packet_rssi(device, &rssi));
  TEST_ASSERT_EQUAL_INT(-10, rssi);

  registers[0x28] = 0x0F;
  registers[0x29] = 0xFF;
  registers[0x2a] = 0xF0;
  int32_t frequency_error;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_rx_get_frequency_error(device, &frequency_error));
  TEST_ASSERT_EQUAL_INT(-2, frequency_error);
}

static void test_init_restores_chip_state(void) {
  // chip keeps receiving while MCU is in deep sleep
  registers[0x01] = SX127X_MODULATION_LORA | SX127X_MODE_RX_CONT;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_create(NULL, device));
  TEST_ASSERT_EQUAL_INT(SX127X_MODULATION_LORA, device->active_modem);
  TEST_ASSERT_EQUAL_INT(SX127X_MODE_RX_CONT, device->opmod);
}

static void test_init_failure(void) {
  spi_mock_registers(registers, SX127X_ERR_INVALID_ARG);
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, sx127x_create(NULL, device));
  registers[0x42] = 0x13;
  spi_mock_registers(registers, SX127X_OK);
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_VERSION, sx127x_create(NULL, device));
}

static void test_lora_low_datarate_optimization(void) {
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_LORA, device));
  // symbol duration is mandatory to be optimized when above 16ms
  const struct {
    sx127x_bw_t bandwidth;
    sx127x_sf_t spreading_factor;
    bool expected;
  } cases[] = {
      {SX127X_BW_7800, SX127X_SF_7, true},      // 16.41ms
      {SX127X_BW_15600, SX127X_SF_8, true},     // 16.41ms
      {SX127X_BW_31250, SX127X_SF_9, true},     // 16.38ms
      {SX127X_BW_62500, SX127X_SF_10, true},    // 16.38ms
      {SX127X_BW_125000, SX127X_SF_11, true},   // 16.38ms
      {SX127X_BW_250000, SX127X_SF_12, true},   // 16.38ms
      {SX127X_BW_125000, SX127X_SF_12, true},   // 32.77ms
      {SX127X_BW_7800, SX127X_SF_12, true},     // 525ms
      {SX127X_BW_20800, SX127X_SF_8, false},    // 12.31ms
      {SX127X_BW_125000, SX127X_SF_10, false},  // 8.19ms
      {SX127X_BW_250000, SX127X_SF_11, false},  // 8.19ms
      {SX127X_BW_500000, SX127X_SF_12, false},  // 8.19ms
  };
  for (int i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
    char message[32];
    snprintf(message, sizeof(message), "case %d", i);
    TEST_ASSERT_EQUAL_INT_MESSAGE(SX127X_OK, sx127x_lora_set_bandwidth(cases[i].bandwidth, device), message);
    TEST_ASSERT_EQUAL_INT_MESSAGE(SX127X_OK, sx127x_lora_set_spreading_factor(cases[i].spreading_factor, device), message);
    bool enabled;
    TEST_ASSERT_EQUAL_INT_MESSAGE(SX127X_OK, sx127x_lora_get_low_datarate_optimization(device, &enabled), message);
    TEST_ASSERT_EQUAL_MESSAGE(cases[i].expected, enabled, message);
  }
}

// conversion into register value can be off by one frequency step (61 Hz)
#define TEST_ASSERT_FREQUENCY(expected, actual) TEST_ASSERT_INT_WITHIN(62, expected, actual)

#define SX127X_IRQ_FLAG_FHSSCHANGECHANNEL 0x02  // 0b00000010
#define SX127X_IRQ_FLAG_TXDONE 0x08             // 0b00001000
#define SX127X_IRQ_FLAG_PAYLOAD_CRC_ERROR 0x20  // 0b00100000
#define SX127X_IRQ_FLAG_RXDONE 0x40             // 0b01000000

static uint64_t chip_frequency() {
  uint64_t raw = ((uint64_t) registers[REGFRFMSB] << 16) | ((uint64_t) registers[REGFRFMID] << 8) | registers[REGFRFLSB];
  return (raw * 32000000) >> 19;
}

static void simulate_lora_interrupt(uint8_t irq_flags) {
  registers[REGIRQFLAGS] = irq_flags;
  sx127x_handle_interrupt(device);
}

static void test_lora_fhss_hopping(void) {
  uint64_t frequencies[] = {868000000, 868500000, 869000000};
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_LORA, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_frequency_hopping(5, frequencies, 3, device));
  TEST_ASSERT_EQUAL_INT(5, registers[REGHOPPERIOD]);
  // channel 0 is configured immediately
  TEST_ASSERT_FREQUENCY(868000000, chip_frequency());

  // the first interrupt is raised at the start of the packet
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  TEST_ASSERT_FREQUENCY(868000000, chip_frequency());
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  TEST_ASSERT_FREQUENCY(868500000, chip_frequency());
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  TEST_ASSERT_FREQUENCY(869000000, chip_frequency());
  // the list is repeated
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  TEST_ASSERT_FREQUENCY(868000000, chip_frequency());
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  TEST_ASSERT_FREQUENCY(868500000, chip_frequency());
}

static uint64_t frequency_in_callback = 0;
static int callback_invoked = 0;

static void fhss_tx_callback(void *ctx) {
  frequency_in_callback = chip_frequency();
  callback_invoked++;
}

static void fhss_rx_callback(void *ctx, uint8_t *data, uint16_t data_length) {
  frequency_in_callback = chip_frequency();
  callback_invoked++;
}

// move the chip away from channel 0 as if the packet was in progress
static void fhss_hop_to_channel2() {
  for (int i = 0; i < 3 && chip_frequency() < 868900000; i++) {
    simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  }
  TEST_ASSERT_FREQUENCY(869000000, chip_frequency());
  frequency_in_callback = 0;
  callback_invoked = 0;
}

static void test_lora_fhss_channel0(void) {
  uint64_t frequencies[] = {868000000, 868500000, 869000000};
  uint8_t payload[] = {0xCA, 0xFE};
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_LORA, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_frequency_hopping(5, frequencies, 3, device));
  sx127x_tx_set_callback(fhss_tx_callback, device, device);
  sx127x_rx_set_callback(fhss_rx_callback, device, device);

  // tx done. Channel 0 is configured before the callback, so the callback can start the next transmission
  fhss_hop_to_channel2();
  simulate_lora_interrupt(SX127X_IRQ_FLAG_TXDONE);
  TEST_ASSERT_EQUAL_INT(1, callback_invoked);
  TEST_ASSERT_FREQUENCY(868000000, frequency_in_callback);
  TEST_ASSERT_FREQUENCY(868000000, chip_frequency());
  // the next packet hops through the list from the beginning
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  TEST_ASSERT_FREQUENCY(868000000, chip_frequency());
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  TEST_ASSERT_FREQUENCY(868500000, chip_frequency());

  // rx done
  fhss_hop_to_channel2();
  registers[REGRXNBBYTES] = sizeof(payload);
  spi_mock_fifo(payload, sizeof(payload), SX127X_OK);
  simulate_lora_interrupt(SX127X_IRQ_FLAG_RXDONE);
  TEST_ASSERT_EQUAL_INT(1, callback_invoked);
  TEST_ASSERT_FREQUENCY(868000000, frequency_in_callback);
  TEST_ASSERT_FREQUENCY(868000000, chip_frequency());

  // rx done together with the last hop. Channel 0 wins
  fhss_hop_to_channel2();
  registers[REGRXNBBYTES] = sizeof(payload);
  spi_mock_fifo(payload, sizeof(payload), SX127X_OK);
  simulate_lora_interrupt(SX127X_IRQ_FLAG_RXDONE | SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  TEST_ASSERT_EQUAL_INT(1, callback_invoked);
  TEST_ASSERT_FREQUENCY(868000000, frequency_in_callback);
  TEST_ASSERT_FREQUENCY(868000000, chip_frequency());

  // crc error. No callback, but the chip still returns to channel 0
  fhss_hop_to_channel2();
  simulate_lora_interrupt(SX127X_IRQ_FLAG_RXDONE | SX127X_IRQ_FLAG_PAYLOAD_CRC_ERROR);
  TEST_ASSERT_EQUAL_INT(0, callback_invoked);
  TEST_ASSERT_FREQUENCY(868000000, chip_frequency());
  // the next packet hops through the list from the beginning
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  TEST_ASSERT_FREQUENCY(868500000, chip_frequency());
}

static void test_lora_fhss_disabled(void) {
  uint64_t frequencies[] = {868000000, 868500000, 869000000};
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_LORA, device));
  sx127x_tx_set_callback(fhss_tx_callback, device, device);
  sx127x_rx_set_callback(fhss_rx_callback, device, device);
  callback_invoked = 0;

  // never enabled: the frequency is not touched, but callbacks work
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_frequency(869500000, device));
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  simulate_lora_interrupt(SX127X_IRQ_FLAG_PAYLOAD_CRC_ERROR);
  simulate_lora_interrupt(SX127X_IRQ_FLAG_TXDONE);
  TEST_ASSERT_EQUAL_INT(1, callback_invoked);
  TEST_ASSERT_FREQUENCY(869500000, chip_frequency());

  // enabled and then disabled
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_frequency_hopping(5, frequencies, 3, device));
  TEST_ASSERT_FREQUENCY(868000000, chip_frequency());
  // NULL and zero length are ignored when disabling
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_frequency_hopping(0, NULL, 0, device));
  TEST_ASSERT_EQUAL_INT(0, registers[REGHOPPERIOD]);
  TEST_ASSERT_EQUAL_INT(0, device->frequencies_length);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_frequency(869500000, device));
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  simulate_lora_interrupt(SX127X_IRQ_FLAG_PAYLOAD_CRC_ERROR);
  TEST_ASSERT_FREQUENCY(869500000, chip_frequency());
  callback_invoked = 0;
  simulate_lora_interrupt(SX127X_IRQ_FLAG_TXDONE);
  TEST_ASSERT_EQUAL_INT(1, callback_invoked);
  TEST_ASSERT_FREQUENCY(869500000, frequency_in_callback);
  TEST_ASSERT_FREQUENCY(869500000, chip_frequency());

  // disabled while frequencies are still set by the user: previous list is not used anymore
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_frequency_hopping(5, frequencies, 3, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_frequency_hopping(0, frequencies, 3, device));
  TEST_ASSERT_EQUAL_INT(0, device->frequencies_length);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_frequency(869500000, device));
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  TEST_ASSERT_FREQUENCY(869500000, chip_frequency());
}

static void test_lora_fhss_invalid_channel0(void) {
  uint64_t frequencies[] = {868000000};
  uint64_t invalid[] = {1};
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_LORA, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_frequency_hopping(5, frequencies, 1, device));

  // channel 0 is out of the supported range
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, sx127x_lora_set_frequency_hopping(6, invalid, 1, device));
  // missing frequencies
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, sx127x_lora_set_frequency_hopping(6, NULL, 1, device));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, sx127x_lora_set_frequency_hopping(6, frequencies, 0, device));
  // wrong modulation
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_STATE, sx127x_lora_set_frequency_hopping(6, frequencies, 1, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_LORA, device));

  // previous configuration is not changed
  TEST_ASSERT_EQUAL_INT(5, registers[REGHOPPERIOD]);
  TEST_ASSERT_EQUAL_PTR(frequencies, device->frequencies);
  TEST_ASSERT_EQUAL_INT(1, device->frequencies_length);
  TEST_ASSERT_FREQUENCY(868000000, chip_frequency());
}

static void test_cache_multibyte_read(void) {
  // chip was configured before deep sleep, so nothing is cached yet
  registers[REGFRFMSB] = 0xD9;
  registers[REGFRFMID] = 0x40;
  registers[REGFRFLSB] = 0x00;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_create(NULL, device));
  for (int i = 0; i < 2; i++) {
    uint64_t frequency;
    TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_get_frequency(device, &frequency));
    TEST_ASSERT_EQUAL_INT(869000000, frequency);
  }

  registers[REGPACKETCONFIG1] = 0x90;  // 0b10010000
  registers[REGPACKETCONFIG2] = 0x47;  // 0b01000111
  registers[REGPAYLOADLENGTH_FSK] = 0xFF;
  sx127x_packet_format_t format;
  uint16_t max_payload_length;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_get_packet_format(device, &format, &max_payload_length));
  TEST_ASSERT_EQUAL_INT(SX127X_VARIABLE, format);
  TEST_ASSERT_EQUAL_INT(2047, max_payload_length);
  // cached values are used for read-modify-write
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_packet_encoding(SX127X_SCRAMBLED, device));
  TEST_ASSERT_EQUAL_INT(0xd0, registers[REGPACKETCONFIG1]);  // 0b11010000
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_ook_set_packet_format(SX127X_VARIABLE, 255, device));
  TEST_ASSERT_EQUAL_INT(0x40, registers[REGPACKETCONFIG2]);  // 0b01000000
}

static void test_cache_modem_switch(void) {
  // FSK preamble LSB and LoRa ModemConfig3 share the same address
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_preamble_length(8, device));

  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_LORA, device));
  registers[REGMODEMCONFIG3] = 0x04;  // 0b00000100
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_low_datarate_optimization(true, device));
  TEST_ASSERT_EQUAL_INT(0x0c, registers[REGMODEMCONFIG3]);  // 0b00001100

  // and back
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_FSK, device));
  uint16_t preamble_length;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_get_preamble_length(device, &preamble_length));
  TEST_ASSERT_EQUAL_INT(8, preamble_length);

  // modem switched using the low level API
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_write_register(REGOPMODE, SX127X_MODULATION_FSK | SX127X_MODE_SLEEP, &device->spi_device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_write_register(REGOPMODE, SX127X_MODULATION_LORA | SX127X_MODE_SLEEP, &device->spi_device));
  uint8_t value;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_read_register(REGMODEMCONFIG3, &device->spi_device, &value));
  TEST_ASSERT_EQUAL_INT(0x0c, value);  // 0b00001100
}

static void test_get_preamble_length_size(void) {
  struct {
    uint16_t value;
    uint16_t guard;
  } result = {.value = 0, .guard = 0xBEEF};
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_preamble_length(0x1234, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_get_preamble_length(device, &result.value));
  TEST_ASSERT_EQUAL_HEX16(0x1234, result.value);
  TEST_ASSERT_EQUAL_HEX16(0xBEEF, result.guard);
}

static void test_fsk_ook_tx_opmod(void) {
  // switch between FSK and OOK
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_TX, SX127X_MODULATION_OOK, device));
  TEST_ASSERT_EQUAL_HEX8(SX127X_MODULATION_OOK | SX127X_MODE_STANDBY, registers[REGOPMODE]);
  TEST_ASSERT_EQUAL_HEX8(0x90, registers[REGSEQCONFIG1]);  // 0b10010000

  // switch from LoRa
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_SLEEP, SX127X_MODULATION_LORA, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_TX, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_HEX8(SX127X_MODULATION_FSK | SX127X_MODE_SLEEP, registers[REGOPMODE]);
  TEST_ASSERT_EQUAL_HEX8(0x90, registers[REGSEQCONFIG1]);  // 0b10010000
  TEST_ASSERT_EQUAL_HEX8(0x9f, registers[REGFIFOTHRESH]);  // 0b10011111

  // sequencer cannot be started from RX
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_TX, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_HEX8(SX127X_MODULATION_FSK | SX127X_MODE_STANDBY, registers[REGOPMODE]);
}

static void test_modem_switch_before_configuration(void) {
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_SLEEP, SX127X_MODULATION_LORA, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_FSK, device));
  // FIFO threshold must be written into FSK registers
  TEST_ASSERT_EQUAL_HEX8(0x1f, registers[REGFIFOTHRESH]);  // 0b00011111
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_SLEEP, SX127X_MODULATION_LORA, device));
  TEST_ASSERT_EQUAL_HEX8(0, registers[REGFIFOTHRESH]);
}

void tearDown(void);
void tearDown(void) {
  if (device != NULL) {
    free(device);
    device = NULL;
  }
  if (registers != NULL) {
    free(registers);
    registers = NULL;
  }
  cad_status = 0;
  transmitted = 0;
  rx_callback_data = NULL;
  rx_callback_data_length = 0;
}

void setUp(void);
void setUp(void) {
  registers = (uint8_t *) malloc(registers_length * sizeof(uint8_t));
  memset(registers, 0, registers_length);
  spi_mock_registers(registers, SX127X_OK);
  device = malloc(sizeof(struct sx127x_t));
  registers[0x42] = SX1276_VERSION;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_create(NULL, device));
  spi_mock_write(SX127X_OK);
}

static void test_set_frequency_exact(void) {
  // with float arithmetic these were off by up to 2 steps
  uint64_t frequencies[] = {137000012, 433920000, 868100000, 868200012, 868300001, 869525000, 915000000, 923300000, 960000000};
  for (size_t i = 0; i < sizeof(frequencies) / sizeof(uint64_t); i++) {
    char message[32];
    snprintf(message, sizeof(message), "case %d", (int) i);
    uint64_t expected_raw = (frequencies[i] << 19) / 32000000ULL;
    TEST_ASSERT_EQUAL_INT_MESSAGE(SX127X_OK, sx127x_set_frequency(frequencies[i], device), message);
    uint64_t raw = ((uint64_t) registers[REGFRFMSB] << 16) | ((uint64_t) registers[REGFRFMID] << 8) | registers[REGFRFLSB];
    TEST_ASSERT_EQUAL_UINT64_MESSAGE(expected_raw, raw, message);
    uint64_t actual;
    TEST_ASSERT_EQUAL_INT_MESSAGE(SX127X_OK, sx127x_get_frequency(device, &actual), message);
    TEST_ASSERT_EQUAL_UINT64_MESSAGE((expected_raw * 32000000ULL) >> 19, actual, message);
  }
}

// errata 2.1 registers. In FSK mode the same addresses are RegSeqConfig1 and RegTimer2Coef
#define ERRATA_REG1 0x36
#define ERRATA_REG2 0x3a
// default values after reset
#define ERRATA_REG1_DEFAULT 0x03
#define ERRATA_REG2_DEFAULT 0x65

static void errata_reset_registers(void) {
  registers[ERRATA_REG1] = ERRATA_REG1_DEFAULT;
  registers[ERRATA_REG2] = ERRATA_REG2_DEFAULT;
}

// errata are applied by set_opmod after the configuration was changed
static void errata_enter_rx(void) {
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device));
}

static void test_lora_errata21_bandwidth_change(void) {
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device));
  errata_reset_registers();
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_frequency(868000000, device));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, sx127x_lora_set_bandwidth(sx127x_hz_to_bandwidth(12), device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_bandwidth(SX127X_BW_500000, device));
  errata_enter_rx();
  TEST_ASSERT_EQUAL_INT(0x02, registers[ERRATA_REG1]);
  TEST_ASSERT_EQUAL_INT(0x64, registers[ERRATA_REG2]);
  // back to the default
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_bandwidth(SX127X_BW_125000, device));
  errata_enter_rx();
  TEST_ASSERT_EQUAL_INT(0x03, registers[ERRATA_REG1]);

  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_frequency(433920000, device));
  errata_enter_rx();
  TEST_ASSERT_EQUAL_INT(0x03, registers[ERRATA_REG1]);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_bandwidth(SX127X_BW_500000, device));
  errata_enter_rx();
  TEST_ASSERT_EQUAL_INT(0x02, registers[ERRATA_REG1]);
  TEST_ASSERT_EQUAL_INT(0x7f, registers[ERRATA_REG2]);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_bandwidth(SX127X_BW_250000, device));
  errata_enter_rx();
  TEST_ASSERT_EQUAL_INT(0x03, registers[ERRATA_REG1]);
}

static void test_lora_errata21_frequency_change(void) {
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device));
  errata_reset_registers();
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_bandwidth(SX127X_BW_500000, device));
  const struct {
    uint64_t frequency;
    uint8_t reg1;
    uint8_t reg2;  // 0 - not checked, selected automatically by the chip
  } cases[] = {
      {868000000, 0x02, 0x64},
      {433920000, 0x02, 0x7f},
      {915000000, 0x02, 0x64},
      // 500kHz outside of the errata bands must restore the default
      {600000000, 0x03, 0},
      {862000000, 0x02, 0x64},
      {169000000, 0x03, 0},
      // band boundaries are inclusive
      {1020000000, 0x02, 0x64},
      {410000000, 0x02, 0x7f},
      {525000000, 0x02, 0x7f},
      {861900000, 0x03, 0},
      {409900000, 0x03, 0},
      {525100000, 0x03, 0},
  };
  for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
    char message[32];
    snprintf(message, sizeof(message), "case %d", (int) i);
    TEST_ASSERT_EQUAL_INT_MESSAGE(SX127X_OK, sx127x_set_frequency(cases[i].frequency, device), message);
    errata_enter_rx();
    TEST_ASSERT_EQUAL_INT_MESSAGE(cases[i].reg1, registers[ERRATA_REG1], message);
    if (cases[i].reg2 != 0) {
      TEST_ASSERT_EQUAL_INT_MESSAGE(cases[i].reg2, registers[ERRATA_REG2], message);
    }
  }
}

static void test_lora_errata21_fhss(void) {
  uint64_t frequencies[] = {868000000, 433920000, 869000000};
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device));
  errata_reset_registers();
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_bandwidth(SX127X_BW_500000, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_frequency_hopping(5, frequencies, 3, device));
  errata_enter_rx();
  TEST_ASSERT_EQUAL_INT(0x64, registers[ERRATA_REG2]);
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  TEST_ASSERT_FREQUENCY(433920000, chip_frequency());
  TEST_ASSERT_EQUAL_INT(0x02, registers[ERRATA_REG1]);
  TEST_ASSERT_EQUAL_INT(0x7f, registers[ERRATA_REG2]);
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  TEST_ASSERT_FREQUENCY(869000000, chip_frequency());
  TEST_ASSERT_EQUAL_INT(0x02, registers[ERRATA_REG1]);
  TEST_ASSERT_EQUAL_INT(0x64, registers[ERRATA_REG2]);
}

static void test_lora_errata21_not_applicable(void) {
  // FSK registers at the same addresses must not be touched
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_FSK, device));
  registers[ERRATA_REG1] = 0x40;
  registers[ERRATA_REG2] = 0xf5;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_frequency(868000000, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_frequency(433920000, device));
  TEST_ASSERT_EQUAL_INT(0x40, registers[ERRATA_REG1]);
  TEST_ASSERT_EQUAL_INT(0xf5, registers[ERRATA_REG2]);

  // errata is only for sx1276/77/78
  registers[0x42] = SX1272_VERSION;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_create(NULL, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device));
  errata_reset_registers();
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_frequency(868000000, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_bandwidth(SX127X_BW_500000, device));
  errata_enter_rx();
  TEST_ASSERT_EQUAL_INT(ERRATA_REG1_DEFAULT, registers[ERRATA_REG1]);
  TEST_ASSERT_EQUAL_INT(ERRATA_REG2_DEFAULT, registers[ERRATA_REG2]);
}

// errata 2.3 registers. In FSK mode the same addresses are RegSyncValue8, RegPacketConfig1 and RegPacketConfig2
#define ERRATA23_REG_IF1 0x2F
#define ERRATA23_REG_IF2 0x30
#define ERRATA23_REG_DETECT_OPTIMIZE 0x31
#define ERRATA23_AUTO_IF 0x80

// LoRa in standby with the chip defaults that matter for errata 2.3
static void errata23_lora_standby(sx127x_bw_t bandwidth, uint64_t frequency) {
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_LORA, device));
  registers[ERRATA23_REG_DETECT_OPTIMIZE] = 0xc3;
  registers[ERRATA23_REG_IF1] = 0x20;
  registers[ERRATA23_REG_IF2] = 0x00;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_bandwidth(bandwidth, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_frequency(frequency, device));
}

static uint64_t raw_frf(uint64_t frequency) {
  return (frequency << 19) / 32000000ULL;
}

static uint64_t chip_frf(void) {
  return ((uint64_t) registers[REGFRFMSB] << 16) | ((uint64_t) registers[REGFRFMID] << 8) | registers[REGFRFLSB];
}

static void assert_user_frequency(uint64_t expected) {
  uint64_t actual;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_get_frequency(device, &actual));
  TEST_ASSERT_FREQUENCY(expected, actual);
}

static void assert_errata23_disabled(uint64_t frequency) {
  TEST_ASSERT_EQUAL_INT(ERRATA23_AUTO_IF, registers[ERRATA23_REG_DETECT_OPTIMIZE] & ERRATA23_AUTO_IF);
  TEST_ASSERT_EQUAL_UINT64(raw_frf(frequency), chip_frf());
  assert_user_frequency(frequency);
}

static void test_lora_errata23_table(void) {
  const struct {
    sx127x_bw_t bandwidth;
    uint8_t if1;
    uint32_t offset;  // in Frf steps
  } cases[] = {
      {SX127X_BW_7800, 0x48, 64},
      {SX127X_BW_10400, 0x44, 85},
      {SX127X_BW_15600, 0x44, 128},
      {SX127X_BW_20800, 0x44, 171},
      {SX127X_BW_31250, 0x44, 256},
      {SX127X_BW_41700, 0x44, 341},
      {SX127X_BW_62500, 0x40, 0},
      {SX127X_BW_125000, 0x40, 0},
      {SX127X_BW_250000, 0x40, 0},
  };
  for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
    char message[32];
    snprintf(message, sizeof(message), "case %d", (int) i);
    errata23_lora_standby(cases[i].bandwidth, 868000000);
    registers[ERRATA23_REG_IF2] = 0x55;
    TEST_ASSERT_EQUAL_INT_MESSAGE(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device), message);
    TEST_ASSERT_EQUAL_INT_MESSAGE(0x43, registers[ERRATA23_REG_DETECT_OPTIMIZE], message);
    TEST_ASSERT_EQUAL_INT_MESSAGE(cases[i].if1, registers[ERRATA23_REG_IF1], message);
    TEST_ASSERT_EQUAL_INT_MESSAGE(0x00, registers[ERRATA23_REG_IF2], message);
    TEST_ASSERT_EQUAL_UINT64_MESSAGE(raw_frf(868000000) + cases[i].offset, chip_frf(), message);
    assert_user_frequency(868000000);
  }

  // 500kHz has no spurious response
  errata23_lora_standby(SX127X_BW_500000, 868000000);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device));
  TEST_ASSERT_EQUAL_INT(0xc3, registers[ERRATA23_REG_DETECT_OPTIMIZE]);
  TEST_ASSERT_EQUAL_INT(0x20, registers[ERRATA23_REG_IF1]);
  assert_errata23_disabled(868000000);
}

static void test_lora_errata23_rx_tx(void) {
  errata23_lora_standby(SX127X_BW_7800, 433920000);
  // configuration in standby doesn't change anything
  assert_errata23_disabled(433920000);

  sx127x_mode_t receive_modes[] = {SX127X_MODE_RX_CONT, SX127X_MODE_RX_SINGLE, SX127X_MODE_CAD, SX127X_MODE_FSRX};
  sx127x_mode_t transmit_modes[] = {SX127X_MODE_TX, SX127X_MODE_FSTX};
  for (size_t i = 0; i < sizeof(receive_modes) / sizeof(receive_modes[0]); i++) {
    TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(receive_modes[i], SX127X_MODULATION_LORA, device));
    TEST_ASSERT_EQUAL_INT(0x43, registers[ERRATA23_REG_DETECT_OPTIMIZE]);
    TEST_ASSERT_EQUAL_INT(0x48, registers[ERRATA23_REG_IF1]);
    TEST_ASSERT_EQUAL_UINT64(raw_frf(433920000) + 64, chip_frf());
    assert_user_frequency(433920000);

    TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(transmit_modes[i % 2], SX127X_MODULATION_LORA, device));
    assert_errata23_disabled(433920000);
    // simulate the chip: setting bit 7 resets the IF registers
    registers[ERRATA23_REG_IF1] = 0x20;
  }

  // sleep and standby revert it as well
  sx127x_mode_t idle_modes[] = {SX127X_MODE_STANDBY, SX127X_MODE_SLEEP};
  for (size_t i = 0; i < sizeof(idle_modes) / sizeof(idle_modes[0]); i++) {
    TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_SINGLE, SX127X_MODULATION_LORA, device));
    TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(idle_modes[i], SX127X_MODULATION_LORA, device));
    assert_errata23_disabled(433920000);
  }
}

static void test_lora_errata23_reconfigure_in_rx(void) {
  errata23_lora_standby(SX127X_BW_7800, 868000000);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device));

  // changes take effect on the next set_opmod
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_frequency(869000000, device));
  errata_enter_rx();
  TEST_ASSERT_EQUAL_UINT64(raw_frf(869000000) + 64, chip_frf());
  assert_user_frequency(869000000);

  // new bandwidth: new offset and IF
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_bandwidth(SX127X_BW_41700, device));
  errata_enter_rx();
  TEST_ASSERT_EQUAL_INT(0x44, registers[ERRATA23_REG_IF1]);
  TEST_ASSERT_EQUAL_UINT64(raw_frf(869000000) + 341, chip_frf());
  assert_user_frequency(869000000);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_bandwidth(SX127X_BW_125000, device));
  errata_enter_rx();
  TEST_ASSERT_EQUAL_INT(0x40, registers[ERRATA23_REG_IF1]);
  TEST_ASSERT_EQUAL_UINT64(raw_frf(869000000), chip_frf());
  assert_user_frequency(869000000);

  // spreading factor overrides 0x31, so errata are applied again
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_spreading_factor(SX127X_SF_9, device));
  errata_enter_rx();
  TEST_ASSERT_EQUAL_INT(0x43, registers[ERRATA23_REG_DETECT_OPTIMIZE]);
  TEST_ASSERT_EQUAL_INT(0x40, registers[ERRATA23_REG_IF1]);

  // 500kHz disables it
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_bandwidth(SX127X_BW_500000, device));
  errata_enter_rx();
  assert_errata23_disabled(869000000);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_spreading_factor(SX127X_SF_9, device));
  errata_enter_rx();
  TEST_ASSERT_EQUAL_INT(0xc3, registers[ERRATA23_REG_DETECT_OPTIMIZE]);

  // back from 500kHz. The chip reset IF registers, but they must be written again
  registers[ERRATA23_REG_IF1] = 0x20;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_bandwidth(SX127X_BW_250000, device));
  errata_enter_rx();
  TEST_ASSERT_EQUAL_INT(0x43, registers[ERRATA23_REG_DETECT_OPTIMIZE]);
  TEST_ASSERT_EQUAL_INT(0x40, registers[ERRATA23_REG_IF1]);

  // not applied in standby
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_LORA, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_frequency(868000000, device));
  assert_errata23_disabled(868000000);
}

static void test_lora_errata23_fhss(void) {
  uint64_t frequencies[] = {868000000, 868500000, 869000000};
  uint8_t payload[] = {0xCA, 0xFE};
  errata23_lora_standby(SX127X_BW_10400, 868000000);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_frequency_hopping(5, frequencies, 3, device));
  sx127x_rx_set_callback(rx_callback, device, device);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device));
  TEST_ASSERT_EQUAL_UINT64(raw_frf(868000000) + 85, chip_frf());
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  TEST_ASSERT_EQUAL_UINT64(raw_frf(868500000) + 85, chip_frf());
  assert_user_frequency(868500000);
  registers[REGRXNBBYTES] = sizeof(payload);
  spi_mock_fifo(payload, sizeof(payload), SX127X_OK);
  simulate_lora_interrupt(SX127X_IRQ_FLAG_RXDONE);
  TEST_ASSERT_EQUAL_INT(sizeof(payload), rx_callback_data_length);
  TEST_ASSERT_EQUAL_UINT64(raw_frf(868000000) + 85, chip_frf());

  // tx hops without the offset
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_TX, SX127X_MODULATION_LORA, device));
  assert_errata23_disabled(868000000);
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  simulate_lora_interrupt(SX127X_IRQ_FLAG_FHSSCHANGECHANNEL);
  assert_errata23_disabled(868500000);
}

static void test_lora_errata23_modem_switch(void) {
  errata23_lora_standby(SX127X_BW_7800, 868000000);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device));
  uint8_t fsk_page[] = {0x11, 0x22, 0x33};
  memcpy(sx127x_mock_inactive_page + ERRATA23_REG_IF1, fsk_page, sizeof(fsk_page));

  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_FSK, device));
  // FSK uses the user frequency and its own registers are not touched
  TEST_ASSERT_EQUAL_UINT64(raw_frf(868000000), chip_frf());
  assert_user_frequency(868000000);
  TEST_ASSERT_EQUAL_MEMORY(fsk_page, registers + ERRATA23_REG_IF1, sizeof(fsk_page));
  TEST_ASSERT_EQUAL_INT(0xc3, sx127x_mock_inactive_page[ERRATA23_REG_DETECT_OPTIMIZE]);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_frequency(869000000, device));
  TEST_ASSERT_EQUAL_UINT64(raw_frf(869000000), chip_frf());
  TEST_ASSERT_EQUAL_MEMORY(fsk_page, registers + ERRATA23_REG_IF1, sizeof(fsk_page));

  // back to LoRa
  sx127x_mock_inactive_page[ERRATA23_REG_IF1] = 0x20;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_SINGLE, SX127X_MODULATION_LORA, device));
  TEST_ASSERT_EQUAL_INT(0x43, registers[ERRATA23_REG_DETECT_OPTIMIZE]);
  TEST_ASSERT_EQUAL_INT(0x48, registers[ERRATA23_REG_IF1]);
  TEST_ASSERT_EQUAL_UINT64(raw_frf(869000000) + 64, chip_frf());
}

static void test_lora_errata23_deep_sleep(void) {
  errata23_lora_standby(SX127X_BW_15600, 868000000);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device));
  // wake up: RAM is lost, the chip keeps receiving
  memset(device, 0, sizeof(struct sx127x_t));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_create(NULL, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_sync_state(device));
  assert_user_frequency(868000000);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_TX, SX127X_MODULATION_LORA, device));
  assert_errata23_disabled(868000000);
}

// SX1272/73 keeps modulation shaping in RegOpMode bits 4-3, not in RegPaRamp
static void test_sx1272_data_shaping(void) {
  registers[0x42] = SX1272_VERSION;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_create(NULL, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_set_data_shaping(SX127X_BT_0_5, SX127X_PA_RAMP_10, device));
  TEST_ASSERT_EQUAL_HEX8(0x10, registers[0x01] & 0x18);  // 0b00010000, 0b00011000
  TEST_ASSERT_EQUAL_HEX8(SX127X_PA_RAMP_10, registers[0x0a]);
  // mode changes must keep the shaping
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_FSK, device));
  TEST_ASSERT_EQUAL_HEX8(0x10, registers[0x01] & 0x18);                 // 0b00010000, 0b00011000
  TEST_ASSERT_EQUAL_HEX8(SX127X_MODE_RX_CONT, registers[0x01] & 0x07);  // 0b111
  sx127x_fsk_data_shaping_t shaping;
  sx127x_pa_ramp_t ramp;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_fsk_get_data_shaping(device, &shaping, &ramp));
  TEST_ASSERT_EQUAL_INT(SX127X_BT_0_5, shaping);
  TEST_ASSERT_EQUAL_INT(SX127X_PA_RAMP_10, ramp);
}

// SX1272/73 RFO: Pout = -1 + OutputPower, range -1..14
static void test_sx1272_pa_config(void) {
  registers[0x42] = SX1272_VERSION;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_create(NULL, device));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, sx127x_tx_set_pa_config(SX127X_PA_PIN_RFO, -2, device));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, sx127x_tx_set_pa_config(SX127X_PA_PIN_RFO, 15, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_tx_set_pa_config(SX127X_PA_PIN_RFO, 13, device));
  TEST_ASSERT_EQUAL_HEX8(14, registers[0x09]);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_tx_set_pa_config(SX127X_PA_PIN_RFO, -1, device));
  TEST_ASSERT_EQUAL_HEX8(0, registers[0x09]);
}

// sx1272 errata 2.2: only bit 7 of RegDetectOptimize is cleared, the frequency and IF registers are untouched
static void test_lora_errata22_sx1272(void) {
  registers[0x42] = SX1272_VERSION;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_create(NULL, device));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_LORA, device));
  registers[ERRATA23_REG_DETECT_OPTIMIZE] = 0xc3;
  registers[ERRATA23_REG_IF1] = 0x20;
  const sx127x_bw_t bandwidths[] = {SX127X_BW_125000, SX127X_BW_250000, SX127X_BW_500000};
  for (size_t i = 0; i < sizeof(bandwidths) / sizeof(bandwidths[0]); i++) {
    TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_STANDBY, SX127X_MODULATION_LORA, device));
    TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_bandwidth(bandwidths[i], device));
    TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_frequency(868000000, device));
    // the chip sets the bit on reset
    registers[ERRATA23_REG_DETECT_OPTIMIZE] = 0xc3;
    TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device));
    TEST_ASSERT_EQUAL_INT(0x43, registers[ERRATA23_REG_DETECT_OPTIMIZE]);
    TEST_ASSERT_EQUAL_INT(0x20, registers[ERRATA23_REG_IF1]);
    TEST_ASSERT_EQUAL_UINT64(raw_frf(868000000), chip_frf());
  }

  // spreading factor writes the whole register, so the errata has to be applied again
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_lora_set_spreading_factor(SX127X_SF_9, device));
  TEST_ASSERT_EQUAL_INT(0xc3, registers[ERRATA23_REG_DETECT_OPTIMIZE]);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_LORA, device));
  TEST_ASSERT_EQUAL_INT(0x43, registers[ERRATA23_REG_DETECT_OPTIMIZE]);

  // TX doesn't need it and the frequency is untouched
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_TX, SX127X_MODULATION_LORA, device));
  TEST_ASSERT_EQUAL_UINT64(raw_frf(868000000), chip_frf());
  assert_user_frequency(868000000);

  // FSK registers at the same address must not be touched
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_opmod(SX127X_MODE_RX_CONT, SX127X_MODULATION_FSK, device));
  registers[ERRATA23_REG_DETECT_OPTIMIZE] = 0xff;
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_set_frequency(869000000, device));
  TEST_ASSERT_EQUAL_INT(0xff, registers[ERRATA23_REG_DETECT_OPTIMIZE]);
}

int main(void) {
  UNITY_BEGIN();
  RUN_TEST(test_lora);
  RUN_TEST(test_init_failure);
  RUN_TEST(test_init_restores_chip_state);
  RUN_TEST(test_fsk_ook);
  RUN_TEST(test_fsk_ook_rssi);
  RUN_TEST(test_lora_tx);
  RUN_TEST(test_lora_tx_base_address);
  RUN_TEST(test_lora_rx);
  RUN_TEST(test_lora_implicit_header_multiple_packets);
  RUN_TEST(test_lora_packet_exceeds_buffer);
  RUN_TEST(test_lora_cad);
  RUN_TEST(test_lora_fhss_hopping);
  RUN_TEST(test_lora_fhss_channel0);
  RUN_TEST(test_lora_fhss_disabled);
  RUN_TEST(test_lora_fhss_invalid_channel0);
  RUN_TEST(test_fsk_ook_tx);
  RUN_TEST(test_fsk_ook_beacon);
  RUN_TEST(test_fsk_ook_rx);
  RUN_TEST(test_fsk_ook_reserved_opmod);
  RUN_TEST(test_fsk_ook_rx_tail_burst);
  RUN_TEST(test_fsk_ook_rx_overrun);
  RUN_TEST(test_lora_low_datarate_optimization);
  RUN_TEST(test_cache_multibyte_read);
  RUN_TEST(test_cache_modem_switch);
  RUN_TEST(test_get_preamble_length_size);
  RUN_TEST(test_fsk_ook_tx_opmod);
  RUN_TEST(test_modem_switch_before_configuration);
  RUN_TEST(test_set_frequency_exact);
  RUN_TEST(test_lora_errata21_bandwidth_change);
  RUN_TEST(test_lora_errata21_frequency_change);
  RUN_TEST(test_lora_errata21_fhss);
  RUN_TEST(test_lora_errata21_not_applicable);
  RUN_TEST(test_lora_errata23_table);
  RUN_TEST(test_lora_errata23_rx_tx);
  RUN_TEST(test_lora_errata23_reconfigure_in_rx);
  RUN_TEST(test_lora_errata23_fhss);
  RUN_TEST(test_lora_errata23_modem_switch);
  RUN_TEST(test_lora_errata23_deep_sleep);
  RUN_TEST(test_lora_errata22_sx1272);
  RUN_TEST(test_sx1272_data_shaping);
  RUN_TEST(test_sx1272_pa_config);
  return UNITY_END();
}
