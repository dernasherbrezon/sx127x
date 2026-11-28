[![PlatformIO Registry](https://badges.registry.platformio.org/packages/dernasherbrezon/library/sx127x.svg)](https://registry.platformio.org/libraries/dernasherbrezon/sx127x) [![Component Registry](https://components.espressif.com/components/dernasherbrezon/sx127x/badge.svg)](https://components.espressif.com/components/dernasherbrezon/sx127x) [![main](https://github.com/dernasherbrezon/sx127x/actions/workflows/main.yml/badge.svg)](https://github.com/dernasherbrezon/sx127x/actions/workflows/main.yml)

# About

Library to work with semtech sx127x chips.

# Features

There are several similar libraries exist, but this one is much better:

* LoRa, FSK and OOK modulations
* Support for resume from deep sleep. Most of the libraries re-init the chip upon the startup and erase everything that was received previously. This library provides granular initialization functions. See ```examples/receive_lora_deepsleep/main/main.c``` for more info.
* Written in C. It is so much easier to integrate with another C project. But also possible to use from C++ project.
* Doesn't have external dependencies. This library is based on C99 standard.
* Can work with 2 or more modules connected to the same SPI bus.
* No busy loops for handling RX and TX events. See examples on how to configure and handle interrupts.
* Good documentation.
* Can be used on ESP32 or RaspberryPI or any other linux with GPIO pins.
* Cache for SPI registers. Improve power consumption and performance while communicating via SPI bus
* [debug registers](debug_registers/README.md)

This library supports all standard LoRa features:

* RX/TX
* CAD (Channel activity detection). Can be used to reduce power consumption in RX mode.
* TX with +20dbm power
* Explicit and implicit headers
* Granular sx127x register configuration
* Frequency hopping spread spectrum (FHSS)

And FSK/OOK features:

* RX/TX
* Short messages and extra long messages (up to 2047 bytes). For messages more than 62 bytes digital pins DIO1 and DIO2 must be wired up and configured properly.
* CRC, Encoding, RSSI, address filtering, AFC and syncword configurations
* Fixed and variable packet formats
* Periodic beacons

# How to use

## esp-idf

Clone this repository somewhere, e.g.:

```
cd ~/myprojects/esp
git clone https://github.com/dernasherbrezon/sx127x.git
```

Add path to components:

```cmake
set(EXTRA_COMPONENT_DIRS /home/user/myprojects/esp/sx127x)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(my-esp-project)
```

## platformio

Add the following dependency to platformio.ini:

```
lib_deps = dernasherbrezon/sx127x
```

## Linux

Linux version depends on kernel SPI driver only. Make sure it is enabled. Clone this repository somewhere, e.g.:

```
cd ~/myprojects/esp
git clone https://github.com/dernasherbrezon/sx127x.git
```

Add subdirectory:

```cmake
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/sx127x)
target_link_libraries(my_application sx127x)
```

## Custom architecture

It is possible to use this library in any other microcontroller architecture. To do this several steps are required. 

 1. Implement functions to work via SPI. Interface is defined in ```include/sx127x_spi.h``` and put implementation somewhere inside your project.
 2. Clone this library into your project
 3. Connect all things together in your application's cmake file:

```cmake
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/sx127x/include)
add_library(sx127x STATIC
        "${CMAKE_CURRENT_SOURCE_DIR}/sx127x/src/sx127x.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/sx127x_custom_spi_implementation.c")
target_link_libraries(my_application sx127x)
```

## Functions

All functions follow the same format:

```
sx127x_(modulation)_(rx or tx or empty)_(set or get)_(parameter)
```

Where:

  * modulation - can be "lora", "fsk" or "ook" or "fsk_ook" or empty. If empty, then applicable for all modulation types
  * rx or tx - some functions specific for rx or tx. If empty, then applicable for both
  * set or get - normally functions operate over sx127x registers - either set or get them

# Examples

```examples``` folder contains the following examples:

* ```receive_lora``` - RX in LoRa mode and explicit header. Uses CAD to quickly detect presence of the message and switch into RX mode.
* ```receive_lora_deepsleep``` - RX in LoRa mode while in the deep sleep
* ```receive_lora_fhss``` - RX in LoRa mode with FHSS enabled 
* ```receive_lora_implicit_header``` - RX in LoRa mode and implicit header (without header)
* ```receive_lora_raspberrypi``` - RX in LoRa mode on RaspberryPI via GPIO pins and onboard SPI. Tested on module RA-02
* ```receive_fsk``` - RX in FSK mode. Variable packet length, NRZ encoding, CRC, AFC on.
* ```receive_fsk_filtered``` - RX in FSK mode where only messages with NODE address 0x11 and Broadcast NODE address 0x00 are accepted. Variable packet length, NRZ encoding, CRC, AFC on.
* ```receive_fsk_fixed``` - RX in FSK mode. Accepted packets with fixed packet length - 2047 bytes (max possible), NRZ encoding, CRC, AFC on.
* ```receive_fsk_raspberry``` - RX in FSK mode on RaspberryPI via GPIO pins and onboard SPI. Variable packet length, NRZ encoding, CRC, AFC on.
* ```receive_ook``` - RX in OOK mode. Variable packet length, NRZ encoding, CRC, AFC on.
* ```transmit_lora``` - TX in LoRa mode and explicit header. Several messages of different sizes and at all supported power levels
* ```transmit_lora_fhss``` - TX in LoRa mode with FHSS enabled
* ```transmit_lora_implicit_header``` - TX in LoRa mode and implicit header (without header)
* ```transmit_lora_raspberrypi``` - TX messages using LoRa mode from RaspberryPI. Tested on module RA-02
* ```transmit_fsk``` - TX in FSK mode. Variable packet length, NRZ encoding, CRC, AFC on. Sending several messages: small 2 byte, messages that can fit into FIFO fully, max messages for variable packet type - 255 bytes and same messages, but for node address 0x11 and 0x00.
* ```transmit_fsk_fixed``` - TX in FSK mode. Fixed packet length - 2047 bytes, NRZ encoding, CRC, AFC on.
* ```transmit_ook``` - TX in OOK mode. Variable packet length, NRZ encoding, CRC, AFC on. Sending several messages: small 2 byte, messages that can fit into FIFO fully, max messages for variable packet type - 255 bytes and same messages, but for node address 0x11 and 0x00.
* ```temperature``` - Constantly read raw temperature value from the internal sensor. Must be calibrated first using well-known temperature. Available in FSK mode.
* ```low_level``` - Example for direct register manipulation.
* ```receive_lora_cubeide_stm32``` - Example [STM32CubeIDE](https://www.st.com/en/development-tools/stm32cubeide.html) project for STM32 MCU

# Tests

There are several unit tests in the ```test``` folder. They can be executed on any host machine using the commands below:

```
cd test
mkdir build
cd build
cmake ..
make test
```

## Integration tests

Integration tests can verify communication between real devices in different modes. Tests require two LoRa boards connected to the same host via serial interface.

### Step 1. Install at_app

This app will provide AT command interface to control chips from the test_app. By default, tests assume transmitter and receiver is TTGO lora32.

```bash
cd test/at_app
idf.py build
idf.py -p /dev/tty.usbserial-56581004481 flash
idf.py -p /dev/tty.usbserial-56B60126151 flash
```

### Step 2. Run tests

Tests written in Java and require Maven.

```bash
cd test/test_app
mvn -Drx=/dev/tty.usbserial-56B60126151 -Dtx=/dev/tty.usbserial-56581004481 -Dfreq=868200000 test
```

# Java client

The chip can be controlled from any Java application over a serial interface. The client sends AT commands to the board running [at_app](test/at_app) (see [Step 1](#step-1-install-at_app) above) and its methods mirror the C functions, for example ```sx127x_set_frequency```. The sources are located in [test/test_app](test/test_app).

The client requires Java 17 or later. It is not published to any public Maven repository, so install it into the local one first:

```bash
cd test/test_app
mvn install -DskipTests
```

Then add it to your project:

```xml
<dependency>
    <groupId>com.leosatdata</groupId>
    <artifactId>sx127x-client</artifactId>
    <version>0.0.1-SNAPSHOT</version>
</dependency>
```

There are two implementations. They differ in how received messages are delivered:

| Class | Mode | Received messages |
|---|---|---|
| ```Sx127x``` | sync | Stored on the board until the application calls ```pull()``` |
| ```Sx127xAsync``` | async | Sent by the board as soon as they arrive and passed to ```Sx127xCallback``` |

In both modes commands are blocking: each method sends a request and waits for the response. The constructors take a serial port name, a response timeout in milliseconds and an identifier used in logs. The serial port is configured as 115200 8N1.

## Sync mode

Receive messages in LoRa mode by polling the board:

```java
Sx127x rx = new Sx127x("/dev/tty.usbserial-56B60126151", 10000, "rx");
rx.start();
try {
    // reset the chip and switch the board into the sync mode
    rx.reset();
    rx.sx127x_set_opmod(new OpMode(sx127x_mode_t.SX127X_MODE_SLEEP, sx127x_modulation_t.SX127X_MODULATION_LORA));
    rx.sx127x_set_frequency(868200000);
    rx.sx127x_lora_reset_fifo();
    rx.sx127x_set_opmod(new OpMode(sx127x_mode_t.SX127X_MODE_RX_CONT, sx127x_modulation_t.SX127X_MODULATION_LORA));

    // give the transmitter some time to send a message
    Thread.sleep(10000);
    for (sx127x_frame_t frame : rx.pull()) {
        System.out.println(frame.getMessage() + " rssi: " + frame.getRssi());
    }
} finally {
    rx.stop();
}
```

## Async mode

```Sx127xAsync``` reads the serial port in a background thread. ```start()``` switches the board into the async mode, and ```reset()``` restores it after resetting the chip:

```java
BlockingQueue<sx127x_frame_t> frames = new LinkedBlockingQueue<>();

Sx127xAsync rx = new Sx127xAsync("/dev/tty.usbserial-56B60126151", 10000, "rx", frames::add);
rx.start();
try {
    rx.reset();
    rx.sx127x_set_opmod(new OpMode(sx127x_mode_t.SX127X_MODE_SLEEP, sx127x_modulation_t.SX127X_MODULATION_LORA));
    rx.sx127x_set_frequency(868200000);
    rx.sx127x_lora_reset_fifo();
    rx.sx127x_set_opmod(new OpMode(sx127x_mode_t.SX127X_MODE_RX_CONT, sx127x_modulation_t.SX127X_MODULATION_LORA));

    sx127x_frame_t frame = frames.poll(10, TimeUnit.SECONDS);
    if (frame != null) {
        System.out.println(frame.getMessage() + " rssi: " + frame.getRssi());
    }
} finally {
    rx.stop();
}
```

The callback is executed in the thread which reads the serial port. Do not call client methods or perform long operations inside it, otherwise responses cannot be read and requests fail with a timeout. Pass the frame to another thread instead, as in the example above.

## Transmit

Messages are passed as HEX strings. Transmission works the same way in both modes. Here ```tx``` is an already started ```Sx127x``` or ```Sx127xAsync```:

```java
tx.reset();
tx.sx127x_set_opmod(new OpMode(sx127x_mode_t.SX127X_MODE_SLEEP, sx127x_modulation_t.SX127X_MODULATION_LORA));
tx.sx127x_set_frequency(868200000);
tx.sx127x_set_opmod(new OpMode(sx127x_mode_t.SX127X_MODE_STANDBY, sx127x_modulation_t.SX127X_MODULATION_LORA));
tx.sx127x_lora_tx_set_explicit_header(new sx127x_tx_header_t(true, sx127x_cr_t.SX127X_CR_4_5));
tx.sx127x_lora_reset_fifo();
tx.sx127x_tx_set_pa_config(new PaConfig(sx127x_pa_pin_t.SX127X_PA_PIN_BOOST, 4));
tx.sx127x_lora_tx_set_for_transmission("CAFE");
tx.tx(sx127x_modulation_t.SX127X_MODULATION_LORA);
```

## Errors and limitations

* Methods which change the state return a status code. ```Sx127xResponse.OK``` (0) means success. ```Sx127xResponse.ERR_COMMUNICATION``` and ```Sx127xResponse.ERR_TIMEOUT``` report problems with the serial communication or a timeout. Other values are error codes returned by the board.
* Methods which read values, including ```pull()```, throw ```RuntimeException``` if the request fails.
* ```snr``` and ```timestamp``` of the received frame are not supported by at_app yet and always equal to 0.
