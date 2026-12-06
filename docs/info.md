<!---
This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.
-->

## How it works

**EMU416S (Extended Microcontroller Unit)** is a deterministic real-time robotics and automation coprocessor designed for the SkyWater 130nm process. It offloads time-critical hardware tasks from a host MCU or SBC (such as ESP32, STM32, Arduino Nano, or Raspberry Pi) over a single 16-bit full-duplex SPI bus:

1. **4-Channel Hardware Servo PWM (`uo_out[3:0]`):** Generates 50 Hz (20 ms period) zero-jitter PWM signals with 8-bit position resolution (`1.0 ms` to `2.0 ms`). Includes a **0.5-second Hardware Watchdog Fail-Safe** that automatically centers all servos (`1.5 ms`) and asserts `uo_out[6]` if SPI communication is lost.
2. **16-Channel 4x4 Matrix Optical/IR Sensor Scanner (`uio[7:0]`):** Automatically scans a 4x4 sensor array by driving row lines (`uio[3:0]`) sequentially with a 5 µs settling delay per row and sampling column inputs (`uio[7:4]`) through 2-stage synchronizers, achieving a 50 kHz full-array refresh rate.
3. **2-Channel Hardware Quadrature Encoder (`ui_in[6:3]`):** Tracks position and direction using 16-bit signed hardware counters with 3-stage input synchronization and rising-edge detection.
4. **16-Bit SPI Slave Interface (`ui_in[2:0]`, `uo_out[4]`):** Operates in SPI Mode 0 (`CPOL=0, CPHA=0`) using 16-bit command/data frames (`[15:8] CMD`, `[7:0] DATA`).

## How to test

1. Connect the host controller's SPI lines (`CS`, `SCK`, `MOSI`, `MISO`) to `ui_in[0]`, `ui_in[1]`, `ui_in[2]`, and `uo_out[4]`.
2. Send 16-bit SPI Mode 0 frames to control peripherals and read sensor telemetry:
   - `0x01XX` – `0x04XX`: Set Servo Channels 0–3 position (`XX` = `0x00` to `0xFF`).
   - `0x1000` / `0x1100`: Read 16-channel sensor matrix low byte (`[7:0]`) and high byte (`[15:8]`).
   - `0x2000` – `0x2300`: Read 16-bit signed counts for Quadrature Encoders 0 and 1.
   - `0xFF00`: Reset both encoder counters to zero (returns `0xAA` acknowledge).
3. Verify PWM waveforms on `uo_out[3:0]` and confirm that stopping SPI traffic for >0.5 seconds triggers the Fail-Safe indicator on `uo_out[6]`.

## External hardware

- Up to 4 standard hobby servo motors (powered by an external 5V–6V supply with common ground).
- 4x4 IR/optical sensor matrix (or external analog multiplexer) connected to `uio[3:0]` (rows) and `uio[7:4]` (columns).
- Up to 2 quadrature rotary encoders connected to `ui_in[6:3]`.
