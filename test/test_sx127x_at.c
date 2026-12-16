#include <stdlib.h>
#include <string.h>
#include <sx127x.h>
#include <sx127x_at.h>

#include "sx127x_mock_spi.h"
#include "unity.h"

sx127x *device = NULL;
uint8_t *registers = NULL;
uint8_t registers_length = 255;

static int at_command(const char *command) {
  static char input[8192];
  static char output[1024];
  snprintf(input, sizeof(input), "%s", command);
  output[0] = '\0';
  return sx127x_at_handler(device, input, output, sizeof(output));
}

static int at_command_with_hex(const char *prefix, size_t bytes) {
  static char command[8192];
  size_t offset = snprintf(command, sizeof(command), "%s", prefix);
  memset(command + offset, 'A', bytes * 2);
  command[offset + bytes * 2] = '\0';
  spi_mock_write(SX127X_OK);
  return at_command(command);
}

static void test_at_version(void) {
  char input[] = "AT+VER?";
  char output[64] = {0};
  TEST_ASSERT_EQUAL_INT(SX127X_OK, sx127x_at_handler(device, input, output, sizeof(output)));
  TEST_ASSERT_EQUAL_STRING(SX127X_LIB_VERSION "\r\nOK\r\n", output);
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, at_command("AT+VER"));
}

static void test_at_invalid_input(void) {
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, at_command("AT+"));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, at_command("AT+="));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, at_command("AT+REG?=200"));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, at_command("AT+REG?=-1"));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, at_command("AT+REG=113,1"));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, at_command("AT+REG?=112"));

  TEST_ASSERT_EQUAL_INT(SX127X_OK, at_command("AT+OPMOD=SX127X_MODE_STANDBY,SX127X_MODULATION_LORA"));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, at_command_with_hex("AT+LORATX=", 255));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, at_command_with_hex("AT+LORATX=", 256));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, at_command_with_hex("AT+LORATX=", 2000));

  TEST_ASSERT_EQUAL_INT(SX127X_OK, at_command("AT+OPMOD=SX127X_MODE_STANDBY,SX127X_MODULATION_FSK"));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, at_command("AT+FSKPKT=SX127X_FIXED,2047"));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, at_command_with_hex("AT+FSKTX=", 2047));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, at_command_with_hex("AT+FSKTX=", 2048));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, at_command_with_hex("AT+FSKSW=", 8));
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, at_command_with_hex("AT+FSKSW=", 300));
  static char beacon[700] = "AT+FSKBCN=";
  memset(beacon + 10, 'A', 600);
  strcpy(beacon + 610, ",1000");
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, at_command(beacon));
}

static void test_at_frequency_hopping(void) {
  TEST_ASSERT_EQUAL_INT(SX127X_OK, at_command("AT+OPMOD=SX127X_MODE_STANDBY,SX127X_MODULATION_LORA"));
  TEST_ASSERT_EQUAL_INT(SX127X_OK, at_command("AT+FREQHOP=5,868000000,868500000"));
  TEST_ASSERT_EQUAL_INT(2, device->frequencies_length);
  TEST_ASSERT_EQUAL_INT(868500000, device->frequencies[1]);
  // rejected configuration keeps the previous list
  uint64_t *previous = device->frequencies;
  TEST_ASSERT_EQUAL_INT(SX127X_ERR_INVALID_ARG, at_command("AT+FREQHOP=5,1"));
  TEST_ASSERT_EQUAL_PTR(previous, device->frequencies);
  TEST_ASSERT_EQUAL_INT(868500000, device->frequencies[1]);
  TEST_ASSERT_EQUAL_INT(SX127X_OK, at_command("AT+FREQHOP=0"));
  TEST_ASSERT_EQUAL_INT(0, device->frequencies_length);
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

int main(void) {
  UNITY_BEGIN();
  RUN_TEST(test_at_version);
  RUN_TEST(test_at_invalid_input);
  RUN_TEST(test_at_frequency_hopping);
  return UNITY_END();
}
