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
#ifndef sx127x_h
#define sx127x_h

#ifdef __cplusplus
extern "C" {
#endif

// optional standard esp-idf configuration
#ifdef IDF_VER
#include "sdkconfig.h"
#endif

#include <stdbool.h>
#include <stdint.h>

#define SX1276_MIN_FREQUENCY 137000000
#define SX1272_MIN_FREQUENCY 860000000
#define SX127X_MAX_FREQUENCY 1020000000

#define SX1276_VERSION 0x12
#define SX1272_VERSION 0x22

#define SX127X_LIB_VERSION "6.0.0"

#define MAX_PACKET_SIZE 255
#define MAX_PACKET_SIZE_FSK_FIXED 2047
#define MAX_NUMBER_OF_REGISTERS 0x71

#define SX127X_OK 0                      /*!< esp_err_t value indicating success (no error) */
#define SX127X_ERR_NO_MEM 0x101          /*!< Out of memory or requested buffer is too large */
#define SX127X_ERR_INVALID_ARG 0x102     /*!< Invalid argument */
#define SX127X_ERR_INVALID_STATE 0x103   /*!< Invalid state. Most likely function is not applicable for the selected modem */
#define SX127X_ERR_NOT_FOUND 0x105       /*!< Requested resource not found */
#define SX127X_ERR_TIMEOUT 0x107         /*!< Operation timed out */
#define SX127X_ERR_INVALID_VERSION 0x10A /*!< Version was invalid */
#define SX127X_ERR_SPI 0x10B             /*!< SPI communication with the chip failed */

#ifndef CONFIG_SX127X_MAX_PACKET_SIZE
#define CONFIG_SX127X_MAX_PACKET_SIZE MAX_PACKET_SIZE_FSK_FIXED
#endif

/*
 * This structure used to change mode
 */
typedef enum {
  SX127X_MODE_SLEEP = 0x00,      // 0b00000000 - SLEEP
  SX127X_MODE_STANDBY = 0x01,    // 0b00000001 - STDBY
  SX127X_MODE_FSTX = 0x02,       // 0b00000010 - Frequency synthesis TX
  SX127X_MODE_TX = 0x03,         // 0b00000011 - Transmit
  SX127X_MODE_FSRX = 0x04,       // 0b00000100 - Frequency synthesis RX
  SX127X_MODE_RX_CONT = 0x05,    // 0b00000101 - Receive continuous
  SX127X_MODE_RX_SINGLE = 0x06,  // 0b00000110 - Receive single
  SX127X_MODE_CAD = 0x07         // 0b00000111 - Channel activity detection
} sx127x_mode_t;

typedef enum {
  SX127X_MODULATION_LORA = 0x80,  // 0b10000000
  SX127X_MODULATION_FSK = 0x00,   // 0b00000000 - default
  SX127X_MODULATION_OOK = 0x20    // 0b00100000
} sx127x_modulation_t;

/**
 * @brief Size of each decrement of the RSSI threshold in the OOK demodulator
 *
 */
typedef enum {
  SX127X_0_5_DB = 0x00,  // 0b00000000 - 0.5db (default)
  SX127X_1_0_DB = 0x01,  // 0b00000001 - 1.0db
  SX127X_1_5_DB = 0x02,  // 0b00000010 - 1.5db
  SX127X_2_0_DB = 0x03,  // 0b00000011 - 2.0db
  SX127X_3_0_DB = 0x04,  // 0b00000100 - 3.0db
  SX127X_4_0_DB = 0x05,  // 0b00000101 - 4.0db
  SX127X_5_0_DB = 0x06,  // 0b00000110 - 5.0db
  SX127X_6_0_DB = 0x07   // 0b00000111 - 6.0db
} sx127x_ook_peak_thresh_step_t;

/**
 * @brief Static offset added to the threshold in average mode in order to reduce glitching activity (OOK only)
 *
 */
typedef enum {
  SX127X_0_DB = 0x00,  // 0b00000000
  SX127X_2_DB = 0x04,  // 0b00000100
  SX127X_4_DB = 0x08,  // 0b00001000
  SX127X_6_DB = 0x0c   // 0b00001100
} sx127x_ook_avg_offset_t;

typedef enum {
  SX127X_OOK_FIXED = 0x00,  // 0b00000000
  SX127X_OOK_PEAK = 0x08,   // 0b00001000
  SX127X_OOK_AVG = 0x10     // 0b00010000
} sx127x_ook_thresh_type_t;
/**
 * @brief Filter coefficients in average mode of the OOK demodulator
 *
 */
typedef enum {
  SX127X_32_PI = 0x00,  // 0b00000000 - chip rate / 32.π
  SX127X_8_PI = 0x01,   // 0b00000001 - chip rate / 8.π
  SX127X_4_PI = 0x02,   // 0b00000010 - chip rate / 4.π (default)
  SX127X_2_PI = 0x03    // 0b00000011 - chip rate / 2.π
} sx127x_ook_avg_thresh_t;

/**
 * @brief Period of decrement of the RSSI threshold in the OOK demodulator
 *
 */
typedef enum {
  SX127X_1_1_CHIP = 0x00,  // 0b00000000 - once per chip (default)
  SX127X_1_2_CHIP = 0x20,  // 0b00100000 - once every 2 chips
  SX127X_1_4_CHIP = 0x40,  // 0b01000000 - once every 4 chips
  SX127X_1_8_CHIP = 0x60,  // 0b01100000 - once every 8 chips
  SX127X_2_1_CHIP = 0x80,  // 0b10000000 - twice in each chip
  SX127X_4_1_CHIP = 0xa0,  // 0b10100000 - 4 times in each chip
  SX127X_8_1_CHIP = 0xc0,  // 0b11000000 - 8 times in each chip
  SX127X_16_1_CHIP = 0xe0  // 0b11100000 - 16 times in each chip
} sx127x_ook_peak_thresh_dec_t;

typedef enum {
  SX127X_RX_TRIGGER_NONE = 0x00,          // 0b00000000
  SX127X_RX_TRIGGER_RSSI = 0x01,          // 0b00000001
  SX127X_RX_TRIGGER_PREAMBLE = 0x06,      // 0b00000110 - default
  SX127X_RX_TRIGGER_RSSI_PREAMBLE = 0x07  // 0b00000111
} sx127x_rx_trigger_t;

typedef enum {
  SX127X_PREAMBLE_55 = 0x20,  // 0b00100000
  SX127X_PREAMBLE_AA = 0x00   // 0b00000000
} sx127x_preamble_type_t;

typedef enum {
  SX127X_2 = 0x00,    // 0b00000000
  SX127X_4 = 0x01,    // 0b00000001
  SX127X_8 = 0x02,    // 0b00000010
  SX127X_16 = 0x03,   // 0b00000011
  SX127X_32 = 0x04,   // 0b00000100
  SX127X_64 = 0x05,   // 0b00000101
  SX127X_128 = 0x06,  // 0b00000110
  SX127X_256 = 0x07   // 0b00000111
} sx127x_rssi_smoothing_t;

typedef enum {
  SX127X_NRZ = 0x00,         // 0b00000000
  SX127X_MANCHESTER = 0x20,  // 0b00100000
  SX127X_SCRAMBLED = 0x40    // 0b01000000 - LFSR Polynomial =X9 + X5 + 1
} sx127x_packet_encoding_t;

typedef enum {
  SX127X_CRC_NONE = 0x00,   // 0b00000000 - CrcOff
  SX127X_CRC_CCITT = 0x10,  // 0b00010000 - CrcOn + CrcWhiteningType. Polynomial X16 + X12 + X5 + 1 Seed Value 0x1D0F
  SX127X_CRC_IBM = 0x11     // 0b00010001 - CrcOn + CrcWhiteningType. Polynomial X16 + X15 + X2 + 1 Seed Value 0xFFFF
} sx127x_crc_type_t;

typedef enum {
  SX127X_FIXED = 0x00,    // 0b00000000
  SX127X_VARIABLE = 0x80  // 0b10000000
} sx127x_packet_format_t;

typedef enum {
  SX127X_FILTER_NONE = 0x00,               // 0b00000000
  SX127X_FILTER_NODE_ADDRESS = 0x02,       // 0b00000010
  SX127X_FILTER_NODE_AND_BROADCAST = 0x04  // 0b00000100
} sx127x_address_filtering_t;

typedef enum {
  SX127X_LNA_GAIN_G1 = 0x20,   // 0b00100000 - Maximum gain
  SX127X_LNA_GAIN_G2 = 0x40,   // 0b01000000
  SX127X_LNA_GAIN_G3 = 0x60,   // 0b01100000
  SX127X_LNA_GAIN_G4 = 0x80,   // 0b10000000
  SX127X_LNA_GAIN_G5 = 0xa0,   // 0b10100000
  SX127X_LNA_GAIN_G6 = 0xc0,   // 0b11000000 - Minimum gain
  SX127X_LNA_GAIN_AUTO = 0x00  // 0b00000000 - Automatic. See 5.5.3. for details
} sx127x_gain_t;

typedef enum {
  SX127X_FSK_SHAPING_NONE = 0x00,  // 0b00000000 - no shaping
  SX127X_BT_1_0 = 0x20,            // 0b00100000 - Gaussian filter BT = 1.0
  SX127X_BT_0_5 = 0x40,            // 0b01000000 - Gaussian filter BT = 0.5
  SX127X_BT_0_3 = 0x60             // 0b01100000 - Gaussian filter BT = 0.3
} sx127x_fsk_data_shaping_t;

typedef enum {
  SX127X_OOK_SHAPING_NONE = 0x00,  // 0b00000000 - no shaping (default)
  SX127X_1_BIT_RATE = 0x20,        // 0b00100000 - filtering with fcutoff = bit_rate
  SX127X_2_BIT_RATE = 0x40         // 0b01000000 - filtering with fcutoff = 2*bit_rate (for bit_rate < 125 kb/s)
} sx127x_ook_data_shaping_t;

typedef enum {
  SX127X_PA_RAMP_1 = 0x00,   // 0b00000000 - 3.4 ms
  SX127X_PA_RAMP_2 = 0x01,   // 0b00000001 - 2 ms
  SX127X_PA_RAMP_3 = 0x02,   // 0b00000010 - 1 ms
  SX127X_PA_RAMP_4 = 0x03,   // 0b00000011 - 500 us
  SX127X_PA_RAMP_5 = 0x04,   // 0b00000100 - 250 us
  SX127X_PA_RAMP_6 = 0x05,   // 0b00000101 - 125 us
  SX127X_PA_RAMP_7 = 0x06,   // 0b00000110 - 100 us
  SX127X_PA_RAMP_8 = 0x07,   // 0b00000111 - 62 us
  SX127X_PA_RAMP_9 = 0x08,   // 0b00001000 - 50 us
  SX127X_PA_RAMP_10 = 0x09,  // 0b00001001 - Default. 40 us
  SX127X_PA_RAMP_11 = 0x0a,  // 0b00001010 - 31 us
  SX127X_PA_RAMP_12 = 0x0b,  // 0b00001011 - 25 us
  SX127X_PA_RAMP_13 = 0x0c,  // 0b00001100 - 20 us
  SX127X_PA_RAMP_14 = 0x0d,  // 0b00001101 - 15 us
  SX127X_PA_RAMP_15 = 0x0e,  // 0b00001110 - 12 us
  SX127X_PA_RAMP_16 = 0x0f   // 0b00001111 - 10 us
} sx127x_pa_ramp_t;

/**
 * @brief Signal bandwidth.
 *
 * @note In the lower band (169MHz), signal bandwidths 8&9 (250k and 500k) are not supported
 * @note sx1272 supports only 125,250 and 500kHz
 *
 */
typedef enum {
  SX127X_BW_7800,
  SX127X_BW_10400,
  SX127X_BW_15600,
  SX127X_BW_20800,
  SX127X_BW_31250,
  SX127X_BW_41700,
  SX127X_BW_62500,
  SX127X_BW_125000,
  SX127X_BW_250000,
  SX127X_BW_500000
} sx127x_bw_t;

typedef enum {
  SX127X_CR_4_5,
  SX127X_CR_4_6,
  SX127X_CR_4_7,
  SX127X_CR_4_8
} sx127x_cr_t;

/**
 * @brief SF rate (expressed as a base-2 logarithm)
 *
 */
typedef enum {
  SX127X_SF_6 = 0x60,   // 0b01100000 - 64 chips / symbol
  SX127X_SF_7 = 0x70,   // 0b01110000 - 128 chips / symbol
  SX127X_SF_8 = 0x80,   // 0b10000000 - 256 chips / symbol
  SX127X_SF_9 = 0x90,   // 0b10010000 - 512 chips / symbol
  SX127X_SF_10 = 0xa0,  // 0b10100000 - 1024 chips / symbol
  SX127X_SF_11 = 0xb0,  // 0b10110000 - 2048 chips / symbol
  SX127X_SF_12 = 0xc0   // 0b11000000 - 4096 chips / symbol
} sx127x_sf_t;

/**
 * @brief Imlicit header for TX or RX.
 *
 */
typedef struct {
  uint8_t length;           // payload length. Cannot be more than 256 bytes.
  bool enable_crc;          // Enable or disable CRC.
  sx127x_cr_t coding_rate;  // Coding rate
} sx127x_implicit_header_t;

typedef struct {
  bool enable_crc;
  sx127x_cr_t coding_rate;
} sx127x_tx_header_t;

/**
 * @brief Type of interrupt. Same interrupts can happen on different digital pins.
 *
 */
typedef enum {
  SX127X_DIO0_RX_DONE = 0x00,              // 0b00000000 - Packet reception complete
  SX127X_DIO0_TX_DONE = 0x40,              // 0b01000000 - FIFO Payload transmission complete
  SX127X_DIO0_CAD_DONE = 0x80,             // 0b10000000 - CAD complete
  SX127X_DIO1_RXTIMEOUT = 0x00,            // 0b00000000 - RX timeout interrupt. Used in RX single mode
  SX127X_DIO1_FHSS_CHANGE_CHANNEL = 0x10,  // 0b00010000 - FHSS change channel
  SX127X_DIO1_CAD_DETECTED = 0x20,         // 0b00100000 - Valid Lora signal detected during CAD operation
  SX127X_DIO2_FHSS_CHANGE_CHANNEL = 0x00,  // 0b00000000 - FHSS change channel on digital pin 2
  SX127X_DIO3_CAD_DONE = 0x00,             // 0b00000000 - CAD complete on digital pin 3
  SX127X_DIO3_VALID_HEADER = 0x01,         // 0b00000001 - Valid header received in Rx
  SX127X_DIO3_PAYLOAD_CRC_ERROR = 0x02,    // 0b00000010 - Payload CRC error
} sx127x_dio_mapping1_t;

typedef enum {
  SX127X_FSK_DIO0_PAYLOAD_READY = 0x00,  // 0b00000000
  SX127X_FSK_DIO0_PACKET_SENT = 0x00,    // 0b00000000
  SX127X_FSK_DIO0_CRC_OK = 0x40,         // 0b01000000
  SX127X_FSK_DIO1_FIFO_LEVEL = 0x00,     // 0b00000000
  SX127X_FSK_DIO1_FIFO_EMPTY = 0x10,     // 0b00010000
  SX127X_FSK_DIO1_FIFO_FULL = 0x20,      // 0b00100000
  SX127X_FSK_DIO2_FIFO_FULL = 0x00,      // 0b00000000
  SX127X_FSK_DIO2_SYNCADDRESS = 0x0c,    // 0b00001100
  SX127X_FSK_DIO3_FIFO_EMPTY = 0x00      // 0b00000000
} sx127x_fsk_ook_dio_mapping1_t;

/**
 * @brief Type of interrupt. Same interrupts can happen on different digital pins.
 *
 */
typedef enum {
  SX127X_DIO4_CAD_DETECTED = 0x00,  // 0b00000000 - Valid Lora signal detected during CAD operation
  SX127X_DIO4_PLL_LOCK = 0x40,      // 0b01000000 - PLL lock
  SX127X_DIO5_MODE_READY = 0x00,    // 0b00000000 - Mode ready
  SX127X_DIO5_CLK_OUT = 0x40        // 0b01000000 - clock out
} sx127x_dio_mapping2_t;

typedef enum {
  SX127X_FSK_DIO4_TEMP_CHANGE = 0x00,      // 0b00000000
  SX127X_FSK_DIO4_PLL_LOCK = 0x40,         // 0b01000000
  SX127X_FSK_DIO4_TIMEOUT = 0x80,          // 0b10000000
  SX127X_FSK_DIO4_PREAMBLE_DETECT = 0xc0,  // 0b11000000
  SX127X_FSK_DIO5_CLK_OUT = 0x00,          // 0b00000000
  SX127X_FSK_DIO5_PLL_LOCK = 0x10,         // 0b00010000
  SX127X_FSK_DIO5_DATA = 0x20,             // 0b00100000
  SX127X_FSK_DIO5_MODE_READY = 0x30        // 0b00110000
} sx127x_fsk_ook_dio_mapping2_t;

/**
 * @brief sx127x chip has 2 pins for TX. Based on the pin below chip can produce different max power.
 *
 */
typedef enum {
  SX127X_PA_PIN_RFO = 0x00,   // 0b00000000 - RFO pin. Output power is limited to +14 dBm.
  SX127X_PA_PIN_BOOST = 0x80  // 0b10000000 - PA_BOOST pin. Output power is limited to +20 dBm
} sx127x_pa_pin_t;

/**
 * @brief Wrapper around abstract spi device.
 */
typedef struct {
  void *spi_device;
#ifndef CONFIG_SX127X_DISABLE_SPI_CACHE
  uint8_t shadow_registers[MAX_NUMBER_OF_REGISTERS];
  uint8_t shadow_registers_sync[MAX_NUMBER_OF_REGISTERS];
#endif
} shadow_spi_device_t;

typedef enum {
  SX127X_ERRATA_UNKNOWN = 0,  // configuration was changed, errata have to be applied or reverted again
  SX127X_ERRATA_APPLIED,
  SX127X_ERRATA_NOT_APPLIED
} sx127x_errata_state_t;

/**
 * @brief Device handle
 *
 */
typedef struct sx127x_t sx127x;

struct sx127x_t {
  shadow_spi_device_t spi_device;

  bool use_implicit_header;

  void (*rx_callback)(void *, uint8_t *, uint16_t);

  void *rx_callback_ctx;

  void (*tx_callback)(void *);

  void *tx_callback_ctx;

  void (*cad_callback)(void *, int);

  void *cad_callback_ctx;

  uint8_t packet[CONFIG_SX127X_MAX_PACKET_SIZE];
  uint16_t expected_packet_length;
  uint16_t fsk_ook_packet_sent_received;
  bool fsk_rssi_available;
  int16_t fsk_rssi;

  sx127x_modulation_t active_modem;
  sx127x_mode_t opmod;
  sx127x_packet_format_t fsk_ook_format;
  sx127x_crc_type_t fsk_crc_type;

  uint64_t *frequencies;
  uint8_t frequencies_length;
  uint8_t current_frequency;

  uint8_t chip_version;

  // LoRa FifoTxBaseAddr as known by the driver. Larger than 0xFF means "not read from the chip yet"
  uint16_t lora_tx_base_addr;

  // RegFrf of the frequency set by the user. The chip might have a different value because of errata 2.3
  uint32_t frf;
  // whether the chip is configured for RX according to errata 2.1 and 2.3
  sx127x_errata_state_t errata;
};

/**
 * @brief Create device handle and attach to SPI bus.
 *
 * @note When resuming from the deep sleep, call sx127x_sync_state() right after this function.
 *
 * @param spi_device spi device
 * @param result Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG      if parameter is invalid
 *         - SX127X_ERR_NOT_FOUND        if host doesn't have any free CS slots
 *         - SX127X_ERR_NO_MEM           if no not enough memory
 *         - SX127X_ERR_INVALID_VERSION  if device attached to SPI bus is invalid or chip is not sx127x.
 *         - SX127X_OK                   on success
 */
int sx127x_create(void *spi_device, sx127x *result);

/**
 * @brief Set operating mode.
 *
 * @param mode Sleep, standby, rx or tx
 * @param modulation LoRa, FSK, OOK
 * @param device Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_set_opmod(sx127x_mode_t mode, sx127x_modulation_t modulation, sx127x *device);

/**
 * @brief Get current operating mode
 * @param device Pointer to variable to hold the device handle
 * @param mode Sleep, standby, rx or tx
 * @param modulation LoRa, FSK, OOK
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_get_opmod(sx127x *device, sx127x_mode_t *mode, sx127x_modulation_t *modulation);

/**
 * @brief Set frequency for RX or TX.
 *
 * SX1276/77/78 in LoRa mode: errata 2.1 and 2.3 are applied by sx127x_set_opmod, so call it after changing frequency,
 * bandwidth or spreading factor. While receiving with bandwidth below 500kHz, RegFrf is shifted up by half of the bandwidth.
 * sx127x_get_frequency returns the frequency set here, but a register dump shows the shifted value.
 *
 * SX1272/73 in LoRa mode: errata 2.2 is applied by sx127x_set_opmod when entering RX. It doesn't shift the frequency.
 *
 * @param frequency Frequency in hz.
 * @param device Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_set_frequency(uint64_t frequency, sx127x *device);

/**
 * @brief Get frequency for RX or TX
 * @param device Pointer to variable to hold the device handle
 * @param frequency Result frequency in hz.
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_get_frequency(sx127x *device, uint64_t *frequency);

/**
 * @brief Set signal bandwidth
 *
 * Enable low datarate optimization if the symbol length exceeds 16ms.
 *
 * @note In the lower band (169MHz), signal bandwidths 8&9 (250k and 500k) are not supported.
 * @param bandwidth Selected bandwidth
 * @param device Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not LORA
 *         - SX127X_OK                on success
 */
int sx127x_lora_set_bandwidth(sx127x_bw_t bandwidth, sx127x *device);

/**
 * @brief Get signal bandwidth
 *
 * @param device Pointer to variable to hold the device handle
 * @param bandwidth Signal bandwidth
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not LORA
 *         - SX127X_OK                on success
 */
int sx127x_lora_get_bandwidth(sx127x *device, sx127x_bw_t *bandwidth);

/**
 * @brief Convert bandwidth enum to hz
 * @param bandwidth Bandwidth enum
 * @return Bandwidth in hz
 */
uint32_t sx127x_bandwidth_to_hz(sx127x_bw_t bandwidth);

/**
 * @brief Convert hz to bandwidth enum
 * @param bandwidth_hz Bandwidth in hz
 * @return Bandwidth enum or -1 if bandwidth is not supported
 */
sx127x_bw_t sx127x_hz_to_bandwidth(uint32_t bandwidth_hz);

/**
 * @brief Set speading factor (SF rate). See section 4.1.1.2. for more details.
 *
 * Enable low datarate optimization if the symbol length exceeds 16ms.
 *
 * @param spreading_factor SF rate
 * @param device Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not LORA
 *         - SX127X_OK                on success
 */
int sx127x_lora_set_spreading_factor(sx127x_sf_t spreading_factor, sx127x *device);

/**
 * @brief Get spreading factor (SF) configuration
 * @param device Pointer to variable to hold the device handle
 * @param spreading_factor SF rate
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not LORA
 *         - SX127X_OK                on success
 */
int sx127x_lora_get_spreading_factor(sx127x *device, sx127x_sf_t *spreading_factor);

/**
 * @brief Enable or disable low datarate optimization.
 *
 * It should have the same value on transmitter and receiver. If unsure, don't change.
 *
 * @param enable Enable or disable.
 * @param device Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not LORA
 *         - SX127X_OK                on success
 */
int sx127x_lora_set_low_datarate_optimization(bool enable, sx127x *device);

/**
 * @brief Get low datarate optimization status
 * @param device Pointer to variable to hold the device handle
 * @param enabled Enabled or Disabled
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not LORA
 *         - SX127X_OK                on success
 */
int sx127x_lora_get_low_datarate_optimization(sx127x *device, bool *enabled);

/**
 * @brief Set syncword.
 *
 * @note Value 0x34 is reserved for LoRaWAN networks.
 * @param value Syncword. Value 0x34 is reserved for LoRaWAN networks
 * @param device Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not LORA
 *         - SX127X_OK                on success
 */
int sx127x_lora_set_syncword(uint8_t value, sx127x *device);

/**
 * @brief Get syncword configuration
 * @param device Pointer to variable to hold the device handle
 * @param value Result syncword
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not LORA
 *         - SX127X_OK                on success
 */
int sx127x_lora_get_syncword(sx127x *device, uint8_t *value);

/**
 * @brief Set preamble length. See 4.1.1 for more details.
 *
 * @param value Preamble length in symbols for LoRa and bytes for FSK/OOK. If configured on the receiver side, then considered maximum preamble length.
 * @param device Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_set_preamble_length(uint16_t value, sx127x *device);

/**
 * @brief Get preamble length
 * @param device Pointer to variable to hold the device handle
 * @param value Result preamble length
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_get_preamble_length(sx127x *device, uint16_t *value);

/**
 * @brief Set implicit header.
 *
 * sx127x can send packets for explicit header or without it (implicit). In implicit mode receiver should be configured with pre-defined values using this function.
 * In explicit mode, all information is sent in the header. Thus no configuration needed.
 *
 * @param header Pre-defined packet information. If NULL, then assume explicit header in RX mode. For TX explicit mode please use sx127x_set_tx_explcit_header function.
 * @param device Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not LORA
 *         - SX127X_OK                on success
 */
int sx127x_lora_set_implicit_header(sx127x_implicit_header_t *header, sx127x *device);

/**
 * @brief Return implicit header configuration
 * @param device Pointer to variable to hold the device handle
 * @param header If enabled header structure will be populated with the configured values
 * @param enabled Return true if implicit header is configured, false - otherwise
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not LORA
 *         - SX127X_OK                on success
 */
int sx127x_lora_get_implicit_header(sx127x *device, sx127x_implicit_header_t *header, bool *enabled);

/**
 * @brief Configure frequency hopping for TX and RX. Frequency hopping spread spectrum (FHSS) is typically employed when the duration of a single packet could exceed
regulatory requirements relating to the maximum permissible channel dwell time.
 * Every packet starts on channel 0, which is frequencies[0]. The driver configures it immediately and returns to it after the packet is sent or received, including packets with an invalid CRC.
 * @note There is no need to call sx127x_set_frequency. Frequency configured using it will be overwritten while frequency hopping is enabled.
 *
 * @param period Symbol periods between frequency hops. 0 disables frequency hopping
 * @param frequencies Frequencies of channel 0, 1, 2 and so on. The list is repeated if the packet requires more channels. Should be the same on RX and TX. The array is not copied, so it must stay valid while frequency hopping is enabled
 * @param frequencies_length Size of predefined frequencies
 * @param device Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not LORA
 *         - SX127X_OK                on success
 */
int sx127x_lora_set_frequency_hopping(uint8_t period, uint64_t *frequencies, uint8_t frequencies_length, sx127x *device);

/**
 * @brief Get frequency hopping configuration. Frequencies array is configured in sx172x structure
 * @param device Pointer to variable to hold the device handle
 * @param period Symbol periods between frequency hops. 0 if not configured
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not LORA
 *         - SX127X_OK                on success
 */
int sx127x_lora_get_frequency_hopping(sx127x *device, uint8_t *period);

/**
 * @brief Output internal registers
 *
 * Output all internal registers in the current mode. Can be useful for debugging and troubleshooting.
 *
 * @param output Pre-allocated array where the values will be written. Should be at least MAX_NUMBER_OF_REGISTERS length.
 * @param device Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_dump_registers(uint8_t *output, sx127x *device);

/**
 * @brief Restore driver state from the chip registers after resuming from the deep sleep.
 *
 * The chip keeps its configuration while the host is in the deep sleep, but sx127x_create() initializes
 * the driver state with defaults: variable packet format, CCITT CRC, explicit header. If the chip was
 * configured differently, then received packets will be parsed incorrectly or dropped.
 *
 * @warning When resuming from the deep sleep, this function MUST be called right after sx127x_create() and
 *          before any other function. Do not call sx127x_reset() afterwards: it will overwrite the restored state.
 *          Not required for the cold start, where the chip is configured from scratch.
 *
 * Restored: active modem and operating mode (by sx127x_create), packet format and CRC type for FSK/OOK,
 * implicit header and expected packet length for LoRa.
 * Not restored: callbacks, frequency hopping table (sx127x_lora_set_frequency_hopping must be called again).
 *
 * @param device Device handle created by sx127x_create()
 * @return
 *         - SX127X_OK on success
 *         - other SX127X_ERR_* code if registers cannot be read
 */
int sx127x_sync_state(sx127x *device);

/**
 * @brief Reset internal state: shadow registers, internal state
 * @note This won't reset chip state! Use RST pin for that
 * @param device
 */
void sx127x_reset(sx127x *device);

/**
 * @brief Handle interrupt from DIOx pins.
 *
 * @note This function SHOULD NOT be called from ISR. Use separate ISR-safe function
 *
 * @param device Pointer to variable to hold the device handle
 */
void sx127x_handle_interrupt(sx127x *device);

/**
 * @brief Set RX gain. Can be manual or automatic.
 *
 * @param gain G1 is maximum, G6 is minimum.
 * @param device Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_rx_set_lna_gain(sx127x_gain_t gain, sx127x *device);

/**
 * @brief Get RX gain setting
 * @param device Pointer to variable to hold the device handle
 * @param gain Result gain. G1 is maximum, G6 is minimum.
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_rx_get_lna_gain(sx127x *device, sx127x_gain_t *gain);

/**
 * @brief Boost LNA current in high frequency mode (over 525Mhz).
 *
 * @param value Enable or disable
 * @param device Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_rx_set_lna_boost_hf(bool value, sx127x *device);

/**
 * @brief Get LNA HF boost configuration
 * @param device Pointer to variable to hold the device handle
 * @param value Return true if boosted, false - otherwise
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_rx_get_lna_boost_hf(sx127x *device, bool *value);

/**
 * @brief Set callback function for rxdone interrupt.
 *
 * @param rx_callback Callback function. Should accept pointer to variable to hold the device handle.
 * @param device Pointer to variable to hold the device handle
 */
void sx127x_rx_set_callback(void (*rx_callback)(void *, uint8_t *, uint16_t), void *arg, sx127x *device);

/**
 * @brief RSSI of the latest packet received (dBm)
 *
 * @param device Pointer to variable to hold the device handle
 * @param rssi RSSI
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_NOT_FOUND     In FSK/OOK mode RSSI is calculated during PreambleDetect interrupt. If this interrupt was not configured or received anyhow, then RSSI is empty.
 *         - SX127X_OK                on success
 */
int sx127x_rx_get_packet_rssi(sx127x *device, int16_t *rssi);

/**
 * @brief Estimation of SNR on last packet received
 *
 * @param device Pointer to variable to hold the device handle
 * @param snr SNR
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not LORA
 *         - SX127X_OK                on success
 */
int sx127x_lora_rx_get_packet_snr(sx127x *device, float *snr);

/**
 * @brief Compensate reference oscillator drift. The frequency error should be calculated as follows: send the LoRa message at the known stable frequency, get the frequency error on receiver. Please note the frequency should be manually adjusted and configured using sx127x_set_frequency function
 * @param frequency_error The frequency error as measured at the receiver. Just make sure transmitter has stable oscillator before the measurement. The correction register is signed 8 bit, so the supported range is approximately -134..+133 ppm of the configured frequency.
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not LORA
 *         - SX127X_OK                on success
 */
int sx127x_lora_set_ppm_offset(int32_t frequency_error, sx127x *device);

/**
 * @brief Get current frequency error configuration
 * @param device Pointer to variable to hold the device handle
 * @param frequency_error Return pre-configured frequency error
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not LORA
 *         - SX127X_OK                on success
 */
int sx127x_lora_get_ppm_offset(sx127x *device, int32_t *frequency_error);

/**
 * @brief Read estimated frequency error from modem.
 *
 * @param device Pointer to variable to hold the device handle
 * @param frequency_error Output frequency error
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_rx_get_frequency_error(sx127x *device, int32_t *frequency_error);

// TX-related functions
/**
 * @brief Set output power for transmittion.
 *
 * Set reasonable overload current protection (OCP) based on table 6 from section 2.5.1:
 * Typical consumption is taken from table 6 from section 2.5.1 and OCP is set above it:
 * PA_BOOST 20dbm (typical 120mA) -> 140mA.
 * PA_BOOST 2 ~ 17dbm (typical 87mA) -> 100mA.
 * RFO -4 ~ 15dbm -> 45mA (minimum OCP supported by the chip).
 *
 * @param pin Which pin to use. sx127x supports: RFO and PA_BOOST.
 * @param power Output power in dbm. When using RFO pin supported range is from -4 to 15dbm. When using PA_BOOST range is from 2 to 17dbm. And also 20dbm for high power output. See section 5.4.3.
 * @param device Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_tx_set_pa_config(sx127x_pa_pin_t pin, int power, sx127x *device);

/**
 * @brief Get power amplifier (PA) configuration
 * @param device Pointer to variable to hold the device handle
 * @param pin Which pin to use
 * @param power Output power in dbm
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_tx_get_pa_config(sx127x *device, sx127x_pa_pin_t *pin, int *power);

/**
 * @brief Configure overload current protection (OCP) for PA.
 *
 * @param onoff Enable or disable OCP
 * @param milliamps Maximum current in milliamps. Value is rounded up to the nearest supported step (5mA up to 120mA, 10mA above).
 * @param device Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_tx_set_ocp(bool enable, uint8_t milliamps, sx127x *device);

/**
 * @brief Get OCP configuration
 * @param device Pointer to variable to hold the device handle
 * @param enable Return true if enabled, false - otherwise
 * @param milliamps Maximum current in milliamps
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_tx_get_ocp(sx127x *device, bool *enable, uint8_t *milliamps);

/**
 * @brief Set explicit header during TX.
 *
 * @param header Transmitter will populate packet's header with this configuration
 * @param device Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not LORA
 *         - SX127X_OK                on success
 */
int sx127x_lora_tx_set_explicit_header(sx127x_tx_header_t *header, sx127x *device);

/**
 * @brief Get explicit header configuration for TX mode
 * @param device Pointer to variable to hold the device handle
 * @param enabled True if explicit header will be sent during TX, false - otherwise
 * @param header Transmitter will populate packet's header with this configuration
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_lora_tx_get_explicit_header(sx127x *device, bool *enabled, sx127x_tx_header_t *header);

/**
 * @brief Set callback function for txdone interrupt.
 *
 * @param tx_callback Callback function. Should accept pointer to variable to hold the device handle.
 * @param device Pointer to variable to hold the device handle
 */
void sx127x_tx_set_callback(void (*tx_callback)(void *), void *ctx, sx127x *device);

/**
 * @brief Write packet into sx127x's FIFO for transmittion. Once packet is written, set opmod to TX.
 *
 * @param data Packet
 * @param data_length Packet length. Cannot be more than 256 bytes or 0.
 * @param device Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not LORA
 *         - SX127X_OK                on success
 */
int sx127x_lora_tx_set_for_transmission(const uint8_t *data, uint8_t data_length, sx127x *device);

/**
 * @brief Write packet into sx127x's FIFO for transmittion. Once packet is written, set opmod to TX.
 *
 * @param data Packet
 * @param data_length Packet length. Maximum length depend on packet format (sx127x_packet_format_t). VARIABLE format is limited by 255 bytes. FIXED format - 2047 bytes
 * @param device Pointer to variable to hold the device handle
 * @return
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_tx_set_for_transmission(const uint8_t *data, uint16_t data_length, sx127x *device);

/**
 * @brief Write packet into sx127x's FIFO for transmittion. Once packet is written, set opmod to TX.
 *
 * @param data Packet
 * @param data_length Packet length. Maximum length depend on packet format (sx127x_packet_format_t). VARIABLE format is limited by 254 bytes. FIXED format - 2046 bytes
 * @param address_to Address to send to. Can be Node address or broadcast address
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_tx_set_for_transmission_with_address(const uint8_t *data, uint16_t data_length, uint8_t address_to, sx127x *device);

/**
 * @brief Start transmitting periodic beacon using FSK/OOK modulation. Packet format must be configured as SX127X_FIXED.
 *
 * @param data Data to be transmitted periodically. Can only be changed after beacon stopped.
 * @param data_length Length of data to be transmitted. Cannot exceed 64 bytes.
 * @param interval_ms Period for beacon transmittion in milliseconds. Must be from 1 ms to 255 * 2 * 262 ms = 133620 ms = ~ 2.2 min.
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if configured packet format is not SX127X_FIXED or selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_tx_start_beacon(const uint8_t *data, uint8_t data_length, uint32_t interval_ms, sx127x *device);

/**
 * @brief Stop transmitting periodic beacon.
 *
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_tx_stop_beacon(sx127x *device);

/**
 * @brief Set callback function for caddone interrupt. int argument is 0 when no CAD detected.
 *
 * @param cad_callback Callback function. Should accept pointer to variable to hold the device handle.
 * @param device Pointer to variable to hold the device handle
 */
void sx127x_lora_cad_set_callback(void (*cad_callback)(void *, int), void *ctx, sx127x *device);

/**
 * @brief Set the bit rate for the modulation. Bit rate is the FXOSC / bitrate. FSK modulation utilize fractional bits to make this ratio more precise.
 *
 * @param bitrate Default: 4.8 kb/s. FSK: 1200..300000 b/s. OOK: 1200..32768 b/s
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid or outside of the range supported by the active modulation
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_set_bitrate(float bitrate, sx127x *device);

/**
 * @brief Get bit rate. Only works when modem in FSK or OOK modes.
 * @param device Pointer to variable to hold the device handle
 * @param bitrate Result bit rate. Can differ to the previously set, because of imprecise storage using fractional bits
 * @return int
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_get_bitrate(sx127x *device, float *bitrate);

/**
 * @brief Set frequency deviation for FSK modulation. It is most efficient when the modulation index of the signal is greater than 0.5 and below 10.
 *
 * @param frequency_deviation Minimum 600 hz, maximum - 200 khz. Default: 5 kHz
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_set_fdev(float frequency_deviation, sx127x *device);

/**
 * Get frequency deviation for FSK modulation.
 * @param device Pointer to variable to hold the device handle
 * @param frequency_deviation Result
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_get_fdev(sx127x *device, float *frequency_deviation);

/**
 * @brief Configure sync word. Sync word can be used to separate several different networks.
 *
 * @param syncword Array of sync word bytes. Any sync word byte cannot be zero (0x00).
 * @param syncword_length Length of array of sync word bytes. Maximum is 8. Minimum - 1. Default: 3
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_set_syncword(const uint8_t *syncword, uint8_t syncword_length, sx127x *device);

/**
 * @brief Get configured syncword for FSK and OOK modems.
 *
 * @param device Pointer to variable to hold the device handle
 * @param syncword Pre-allocated buffer to store the result. Must be size of at least 8 bytes
 * @param syncword_length The actual size of the syncword stored in the syncword buffer
 * @return
 */
int sx127x_fsk_ook_get_syncword(sx127x *device, uint8_t *syncword, uint8_t *syncword_length);

/**
 * @brief Set data whitening or scrambling is widely used for randomizing the user data before radio transmission. Scrambling can improve bit synchronizer accuracy.
 *
 * @param encoding Can be NRZ (none) (default), MANCHESTER or SCRAMBLED. Scrambled data is passed through proper LFSR polynomial
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_set_packet_encoding(sx127x_packet_encoding_t encoding, sx127x *device);

/**
 * @brief Get packet encoding.
 * @param encoding Result
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_get_packet_encoding(sx127x *device, sx127x_packet_encoding_t *encoding);

/**
 * @brief Set checksum generation for TX or validation for RX.
 *
 * @param crc_type Can be one of: NONE, CCITT (default), IBM.
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_set_crc(sx127x_crc_type_t crc_type, sx127x *device);

/**
 * @brief Get checksum generation
 * @param device Pointer to variable to hold the device handle
 * @param crc_type Result
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_get_crc(sx127x *device, sx127x_crc_type_t *crc_type);

/**
 * @brief Set the packet format.
 *
 * @param format Packet format can be FIXED or VARIABLE (default) (Unlimit is not supported). FIXED should have fixed length known to RX.
 * @param max_payload_length Maximum 2047 for FIXED type. Maximum 255 for VARIABLE. If specified 2047 for VARIABLE type, then payload length check is disabled.
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_set_packet_format(sx127x_packet_format_t format, uint16_t max_payload_length, sx127x *device);

/**
 * @brief Get packet format
 * @param device Pointer to variable to hold the device handle
 * @param format Result format
 * @param max_payload_length Result maximum payload length
 * @return int
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_get_packet_format(sx127x *device, sx127x_packet_format_t *format, uint16_t *max_payload_length);

/**
 * @brief Configure address filtering. It adds another level of filtering. Each packet's first byte must be an address. If address do not match, then rx_callback won't be called. Can be useful for hardware-based filtering, which is fast and consume less power.
 *
 * @param type Type of filtering. Can be NONE (default) - when no filtering applied, NODE_ADDRESS - when expecting point-to-point message or NODE_AND_BROADCAST - when expecting point-to-point and broadcast messages
 * @param node_address Address of this node. Ignored when no filtering is requested.
 * @param broadcast_address Broadcast address of this node. Ignored when no filtering is requested.
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_set_address_filtering(sx127x_address_filtering_t type, uint8_t node_address, uint8_t broadcast_address, sx127x *device);

/**
 * @brief Get address filtering configuration.
 * @param device Pointer to variable to hold the device handle
 * @param type Type of filtering.
 * @param node_address Address of this node.
 * @param broadcast_address Broadcast address of this node.
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_get_address_filtering(sx127x *device, sx127x_address_filtering_t *type, uint8_t *node_address, uint8_t *broadcast_address);

/**
 * @brief Set FSK modulation shaping. Used to improve the narrow band response of the transmitter.
 *
 * @param data_shaping Modulation shaping. Can be NONE (default) or Gaussian filtered with BT 0.3, 0.5 or 1.0
 * @param pa_ramp Rise/Fall time of ramp up/down in FSK. Default: 40 us
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_set_data_shaping(sx127x_fsk_data_shaping_t data_shaping, sx127x_pa_ramp_t pa_ramp, sx127x *device);

/**
 * @brief Get FSK data shaping settings
 * @param device Pointer to variable to hold the device handle
 * @param data_shaping Result data shaping
 * @param pa_ramp Result PA ramp
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_get_data_shaping(sx127x *device, sx127x_fsk_data_shaping_t *data_shaping, sx127x_pa_ramp_t *pa_ramp);

/**
 * @brief Set OOK modulation shaping. Used to improve the narrow band response of the transmitter.
 *
 * @param data_shaping Modulation shaping. Can be NONE (default) or filtered with fcutoff = bit_rate or fcutoff = 2*bit_rate
 * @param pa_ramp Rise/Fall time of ramp up/down in FSK. Default: 40 us
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not OOK
 *         - SX127X_OK                on success
 */
int sx127x_ook_set_data_shaping(sx127x_ook_data_shaping_t data_shaping, sx127x_pa_ramp_t pa_ramp, sx127x *device);

/**
 * @brief Get OOK modulation shaping configuration
 * @param device Pointer to variable to hold the device handle
 * @param data_shaping Modulation shaping. Can be NONE (default) or filtered with fcutoff = bit_rate or fcutoff = 2*bit_rate
 * @param pa_ramp Rise/Fall time of ramp up/down in FSK
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not OOK
 *         - SX127X_OK                on success
 */
int sx127x_ook_get_data_shaping(sx127x *device, sx127x_ook_data_shaping_t *data_shaping, sx127x_pa_ramp_t *pa_ramp);

/**
 * @brief Sets the polarity of the Preamble to be 0xAA (default) or 0x55
 *
 * @param type Preamble Polarity 0xAA (default) or 0x55
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_set_preamble_type(sx127x_preamble_type_t type, sx127x *device);

/**
 * @brief Get preamble type
 * @param device Pointer to variable to hold the device handle
 * @param type Result type
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_get_preamble_type(sx127x *device, sx127x_preamble_type_t *type);

/**
 * @brief Get OOK RX threshold type configured. Use sx127x_ook_rx_get_peak_mode, sx127x_ook_rx_get_fixed_mode or sx127x_ook_rx_get_avg_mode functions to get more details
 * @param device Pointer to variable to hold the device handle
 * @param type OOK threshold type
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_ook_get_ook_thresh_type(sx127x *device, sx127x_ook_thresh_type_t *type);

/**
 * @brief The OOK demodulator performs a comparison of the RSSI output and a threshold value. This functions selects PEAK mode and configure its parameters.
 *
 * @param step Size of each decrement of the RSSI threshold in the OOK demodulator. Default: 0.5 dB
 * @param floor_threshold Floor threshold for the Data Slicer. Default: 0x0C
 * @param decrement Period of decrement of the RSSI threshold. Default: once per chip (SX127X_1_1_CHIP)
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not OOK
 *         - SX127X_OK                on success
 */
int sx127x_ook_rx_set_peak_mode(sx127x_ook_peak_thresh_step_t step, uint8_t floor_threshold, sx127x_ook_peak_thresh_dec_t decrement, sx127x *device);

/**
 * @brief Get OOK peak mode configuration
 * @param device Pointer to variable to hold the device handle
 * @param step Size of each decrement of the RSSI threshold in the OOK demodulator
 * @param floor_threshold Floor threshold for the Data Slicer
 * @param decrement Period of decrement of the RSSI threshold
 * @return int
 *         - SX127X_ERR_INVALID_STATE if selected modem is not OOK
 *         - SX127X_OK                on success
 */
int sx127x_ook_rx_get_peak_mode(sx127x *device, sx127x_ook_peak_thresh_step_t *step, uint8_t *floor_threshold, sx127x_ook_peak_thresh_dec_t *decrement);

/**
 * @brief The OOK demodulator performs a comparison of the RSSI output and a threshold value. This function set FIXED mode and configure its parameters.
 *
 * @param fixed_threshold Fixed threshold for the Data Slicer in OOK mode. Default: 0x0C
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not OOK
 *         - SX127X_OK                on success
 */
int sx127x_ook_rx_set_fixed_mode(uint8_t fixed_threshold, sx127x *device);

/**
 * @brief Get OOK fixed mode threshold
 * @param device Pointer to variable to hold the device handle
 * @param fixed_threshold Fixed threshold for the Data Slicer in OOK mode.
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not OOK
 *         - SX127X_OK                on success
 */
int sx127x_ook_rx_get_fixed_mode(sx127x *device, uint8_t *fixed_threshold);

/**
 * @brief The OOK demodulator performs a comparison of the RSSI output and a threshold value. This functions selects AVERAGE mode and configure its parameters.
 *
 * @param avg_offset Static offset added to the threshold in average mode in order to reduce glitching activity. Default: 0 dB
 * @param avg_thresh Filter coefficients in average mode of the OOK demodulator. Default: fC ≈ chip rate / 4.π
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not OOK
 *         - SX127X_OK                on success
 */
int sx127x_ook_rx_set_avg_mode(sx127x_ook_avg_offset_t avg_offset, sx127x_ook_avg_thresh_t avg_thresh, sx127x *device);

/**
 * @brief Get settings for AVERAGE mode OOK demodulator
 * @param device Pointer to variable to hold the device handle
 * @param avg_offset Static offset added to the threshold in average mode in order to reduce glitching activity
 * @param avg_thresh Filter coefficients in average mode of the OOK demodulator
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_OK                on success
 */
int sx127x_ook_rx_get_avg_mode(sx127x *device, sx127x_ook_avg_offset_t *avg_offset, sx127x_ook_avg_thresh_t *avg_thresh);

/**
 * @brief Enable AFC on each receiver startup
 *
 * @param afc_auto ON - AFC is performed at each receiver startup. OFF (default) No AFC performed at receiver startup
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_rx_set_afc_auto(bool afc_auto, sx127x *device);

/**
 * @brief Check if AFC will be enabled on each received startup
 * @param device Pointer to variable to hold the device handle
 * @param afc_auto Result. ON - AFC is performed at each receiver startup. OFF (default) No AFC performed at receiver startup
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_rx_get_afc_auto(sx127x *device, bool *afc_auto);

/**
 * @brief Configure alternate receiver bandwidth during the AFC phase. This allow the accommodation of larger frequency errors. In a typical receiver application the, once the AFC is performed, the radio will revert to the receiver communication or channel bandwidth (RegRxBw) for the ensuing communication phase.
 *
 * @param bandwidth The single-side channel filter bandwidth. Defined by 2 numbers: mantissa and exponent. Thus approximate requested bandwidth. Minimum is 2600 hz, maximum - 250000 hz. Default: 50000 hz.
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid or bandwidth is outside of the 2600..250000 hz range
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_rx_set_afc_bandwidth(float bandwidth, sx127x *device);

/**
 * @brief Get receiver bandwidth during AFC phase
 * @param device Pointer to variable to hold the device handle
 * @param bandwidth Result
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_rx_get_afc_bandwidth(sx127x *device, float *bandwidth);

/**
 * @brief Configure bandwidth of channel filter. The role of the channel filter is to reject noise and interference outside of the wanted channel. Channel filtering is implemented with a 16-tap finite impulse response (FIR) filter. To respect sampling criterion in the decimation chain of the receiver, the communication bit rate cannot be set at a higher than twice the single side receiver bandwidth (BitRate < 2 x RxBw)
 *
 * @param bandwidth The single-side channel filter bandwidth. Defined by 2 numbers: mantissa and exponent. Thus approximate requested bandwidth. Minimum is 2600 hz, maximum - 250000 hz. Default: 10400 hz.
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid or bandwidth is outside of the 2600..250000 hz range
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_rx_set_bandwidth(float bandwidth, sx127x *device);

/**
 * @brief Get channel filter bandwidth
 * @param device Pointer to variable to hold the device handle
 * @param bandwidth Result bandwidth
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_rx_get_bandwidth(sx127x *device, float *bandwidth);

/**
 * @brief Configure RSSI calculation
 *
 * @param smoothing The number of samples taken to average the RSSI result
 * @param offset Signed RSSI offset, to compensate for the possible losses/gains in the front-end (LNA, SAW filter...). 1dB / LSB, 2’s complement format
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_rx_set_rssi_config(sx127x_rssi_smoothing_t smoothing, int8_t offset, sx127x *device);

/**
 * @brief Get RSSI calculation config
 * @param device Pointer to variable to hold the device handle
 * @param smoothing Result the number of samples taken to average the RSSI result
 * @param offset Result Signed RSSI offset, to compensate for the possible losses/gains in the front-end (LNA, SAW filter...). 1dB / LSB, 2’s complement format
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_rx_get_rssi_config(sx127x *device, sx127x_rssi_smoothing_t *smoothing, int8_t *offset);

/**
 * @brief Turns on the mechanism restarting the receiver automatically if it gets saturated or a packet collision is detected. Collisions are detected by a sudden rise in received signal strength, detected by the RSSI. This functionality can be useful in network configurations where many asynchronous slaves attempt periodic communication with a single a master node.
 *
 * @param enable Enable or disable. Default: disabled
 * @param threshold Sensitivity of the system in 1 dB steps that detect sudden change in RSSI. Default: 10dB
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_rx_set_collision_restart(bool enable, uint8_t threshold, sx127x *device);

/**
 * @brief Get collision restart settings
 * @param device Pointer to variable to hold the device handle
 * @param enable True if collision is enabled
 * @param threshold Sensitivity of the system in 1 dB steps that detect sudden change in RSSI. Default: 10dB
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_rx_get_collision_restart(sx127x *device, bool *enable, uint8_t *threshold);

/**
 * @brief Configure trigger that will start receiver.
 *
 * @param trigger Interrupt that will start receiver. Can be either NONE, Rssi, PreambleDetect (default) or BOTH
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_rx_set_trigger(sx127x_rx_trigger_t trigger, sx127x *device);

/**
 * @brief Get trigger configuration for FSK receiver
 * @param device Pointer to variable to hold the device handle
 * @param trigger Interrupt that will start receiver. Can be either NONE, Rssi, PreambleDetect (default) or BOTH
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_rx_get_trigger(sx127x *device, sx127x_rx_trigger_t *trigger);

/**
 * @brief Enables Preamble detector when set to 1. The AGC settings supersede this bit during the startup / AGC phase. Used in the receiver only.
 *
 * @param enabled Enable or disable. Default: disabled
 * @param detector_size Number of Preamble bytes to detect to trigger an interrupt. Maximum 3 bytes. Default: 2 bytes
 * @param detector_tolerance Number or chip errors tolerated over detector_size. Default: 0x0A
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_rx_set_preamble_detector(bool enable, uint8_t detector_size, uint8_t detector_tolerance, sx127x *device);

/**
 * @brief Get preamble detector settings
 * @param device Pointer to variable to hold the device handle
 * @param enable Enable or disable
 * @param detector_size Number of Preamble bytes to detect to trigger an interrupt. Maximum 3 bytes
 * @param detector_tolerance Number or chip errors tolerated over detector_size
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if parameter is invalid
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_rx_get_preamble_detector(sx127x *device, bool *enable, uint8_t *detector_size, uint8_t *detector_tolerance);

/**
 * @brief Perform manual image and RSSI calibration. Can be performed only in the standby mode.
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_STATE if current state is not STANDBY or selected modem is not FSK/OOK
 *         - SX127X_ERR_TIMEOUT       if calibration didn't finish
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_rx_calibrate(sx127x *device);

/**
 * @brief Control temperature monitoring. By default enabled. Should be used to measure the temperature in any mode except Sleep and Standby
 * @param enable - Default: enabled
 * @param device Pointer to variable to hold the device handle
 * @return int
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_set_temp_monitor(bool enable, sx127x *device);

/**
 * @brief Higher precision requires a calibration procedure at a known temperature.
 * @param device Pointer to variable to hold the device handle
 * @param raw_temperature raw sensor temperature. Due to process variations, the absolute accuracy of the result is +/- 10 °C.
 * @return int
 *         - SX127X_ERR_INVALID_STATE if selected modem is not FSK/OOK
 *         - SX127X_OK                on success
 */
int sx127x_fsk_ook_get_raw_temperature(sx127x *device, int8_t *raw_temperature);

/**
 * Low-level API to read single register. Only register range is validated
 * @param reg - the register id defined in sx127x_registers.h
 * @param spi_device - wrapper around spi_device. Use device->spi_device.
 * @param result - the result
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if register is out of range or on any SPI transfer errors
 *         - SX127X_OK                on success
 */
int sx127x_read_register(int reg, shadow_spi_device_t *spi_device, uint8_t *result);

/**
 * Low-level API to write single register. Only register range is validated
 * @param reg - the register id defined in sx127x_registers.h
 * @param value - value to write
 * @param spi_device - wrapper around spi_device. Use device->spi_device.
 * @return int
 *         - SX127X_ERR_INVALID_ARG   if register is out of range or on any SPI transfer errors
 *         - SX127X_OK                on success
 */
int sx127x_write_register(int reg, uint8_t value, shadow_spi_device_t *spi_device);

#ifdef __cplusplus
}
#endif
#endif