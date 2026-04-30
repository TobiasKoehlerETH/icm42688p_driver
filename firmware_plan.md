# Minimal Embassy Firmware Plan

## Summary

Create a new minimal Rust Embassy firmware crate in `C:\Code\icm42688p_driver`.

The firmware targets `STM32G031F8`, uses the same pins and 921600 baud UART as the template, runs the ICM-42688-P accelerometer at 32 kHz ODR, and outputs exactly 10,000 accel XYZ samples per second by polling the live accel registers every 100 us and dropping the unseen 32 kHz updates.

Use direct accel register reads, not FIFO: at 1 MHz I2C, reading and discarding 32 kHz FIFO packets would waste too much bus bandwidth.

## Public Interface

- UART: `USART1`, `PB6 TX`, `PB7 RX`, `921600` baud, 8N1.
- I2C: `I2C2`, `PA11 SCL`, `PA12 SDA`, `1_000_000` Hz.
- IMU clock: `PA7`, `TIM3_CH2`, 32 kHz, 50% duty cycle to ICM-42688-P CLKIN.
- UART data format: binary only, no CSV/text in the hot path.
- Frame format: `0xAA 0x55`, `u16 block_seq_le`, then exactly `50` samples.
- Sample format: `ax:i16_le, ay:i16_le, az:i16_le`, 6 bytes/sample.
- Output rate: 200 frames/s * 50 samples/frame = exactly 10,000 samples/s.
- UART bandwidth: `(4 + 50 * 6) * 200 = 60,800 bytes/s`, comfortably below 921600 baud.

## Implementation Checklist

- [ ] Scaffold a Rust `no_std` Embassy crate at repo root.
- [ ] Add `.cargo/config.toml` with target `thumbv6m-none-eabi` and runner `probe-rs run --chip STM32G031F8`.
- [ ] Use current checked crate versions: `embassy-stm32 0.6.0`, `embassy-executor 0.10.0`, `embassy-time 0.5.1`, `embassy-sync 0.8.0`, `defmt 1.0.1`, `defmt-rtt 1.1.0`, `panic-probe 1.0.0`.
- [ ] Enable Embassy features: `stm32g031f8`, `memory-x`, `time-driver-any`, and `defmt`.
- [ ] Keep firmware source minimal: one `src/main.rs`, register constants, tiny read/write helpers, no reusable IMU driver abstraction.

- [ ] Configure MCU clock high enough for 1 MHz I2C and 921600 UART, preferably 64 MHz from HSI/PLL.
- [ ] Configure `PA7` as 32 kHz PWM before enabling IMU external clock mode.
- [ ] Configure `I2C2` on `PA11/PA12` at 1 MHz.
- [ ] Configure `USART1` on `PB6/PB7` at 921600 baud with DMA for TX.
- [ ] Use a 10 kHz `embassy_time::Ticker` for sample acquisition.

- [ ] Initialize ICM-42688-P at address `0x68`.
- [ ] Reset device: write `DEVICE_CONFIG 0x11 = 0x01`, wait for reset completion.
- [ ] Read `WHO_AM_I 0x75` and require `0x47`.
- [ ] Apply I2C-friendly drive settings from the datasheet: set `DRIVE_CONFIG 0x13` I2C slew-rate bits for Fast-mode Plus.
- [ ] Select bank 1 with `REG_BANK_SEL 0x76 = 0x01`.
- [ ] Set `INTF_CONFIG5 0x7B` bits `2:1` to `10` for CLKIN on pin 9.
- [ ] Return to bank 0 with `REG_BANK_SEL 0x76 = 0x00`.
- [ ] Set `INTF_CONFIG1 0x4D` bit `2` to enable `RTC_MODE`.
- [ ] Set accel ODR/full-scale: `ACCEL_CONFIG0 0x50 = 0x01` for 32 kHz LN mode, +/-16 g.
- [ ] Set accel low-noise mode and disable temp/gyro: `PWR_MGMT0 0x4E = 0x23`, then wait at least 200 us.
- [ ] Configure accel UI bandwidth for low latency, using `GYRO_ACCEL_CONFIG0 0x52` accel field `ODR/2`.
- [ ] Do not enable FIFO, gyro, temp reads, calibration, CSV printing, compression, or timing-analysis UART output.

- [ ] In the sampler task, tick every 100 us.
- [ ] On each tick, burst-read 6 bytes from `ACCEL_DATA_X1 0x1F`.
- [ ] Convert register big-endian bytes to little-endian signed `i16` sample bytes.
- [ ] Push samples into an Embassy channel/ring sized for at least 2 frames.
- [ ] Count read errors and missed sample deadlines, but never log inside the 100 us hot path.
- [ ] In the UART task, collect exactly 50 samples, prepend sync plus block sequence, and DMA-write one frame.
- [ ] If the UART queue ever back-pressures, increment a counter and preserve the 10 kHz sampler cadence.

## Test Plan

- [ ] Run `cargo fmt --check`.
- [ ] Run `cargo build --release --target thumbv6m-none-eabi`.
- [ ] Flash with `cargo run --release`; this uses the probe-rs runner.
- [ ] Optionally use `C:\Users\KOETOB\.codex\skills\defmt-reader\scripts\capture-defmt.ps1` for a 5-second flash/log capture.
- [ ] Confirm `WHO_AM_I = 0x47` in defmt during bring-up.
- [ ] Confirm PA7 is 32 kHz, 50% duty cycle with a scope or logic analyzer.
- [ ] Confirm I2C SCL is 1 MHz and each accel burst read completes below 100 us.
- [ ] Confirm UART emits 200 frames/s, 50 samples/frame, 10,000 samples/s, and 60,800 bytes/s.
- [ ] Confirm no missed-deadline counter increments during a 5-second run.
- [ ] Confirm host parser can resync on `0xAA 0x55` and detect skipped `block_seq`.

## Assumptions

- The selected MCU is `STM32G031F8` with 64 KB flash and 8 KB SRAM.
- The IMU I2C address remains `0x68`.
- "Exactly 10 kHz UART output" means exactly 10,000 timestamp-equivalent samples per second in the UART stream, sent in fixed binary DMA frames.
- No IMU data-ready pin is available in the stated pin set, so dropping is implemented by 10 kHz polling of the latest 32 kHz accel registers. Exact hardware-synchronous 5-of-16 DRDY decimation would require an IMU interrupt pin.
- The implementation step should create this file with this checklist first, then build the firmware from it.
