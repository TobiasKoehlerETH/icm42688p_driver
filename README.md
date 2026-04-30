# ICM-42688-P FIFO UART Streamer

Minimal Rust firmware for streaming high-rate ICM-42688-P accelerometer samples
from an STM32G031F8 over UART.

The firmware drives the IMU external clock, configures the accelerometer in
low-noise mode, reads accel samples from the IMU FIFO in I2C bursts, and emits a
compact binary UART stream for host-side rate checks and capture.

## Hardware

- MCU: STM32G031F8
- IMU: ICM-42688-P at I2C address `0x68`
- I2C: `I2C2`, `PA11` SCL, `PA12` SDA, `1 MHz`
- UART: `USART1`, `PB6` TX, `PB7` RX, `921600` baud, 8N1
- IMU CLKIN: `PA7` / `TIM3_CH2`, `32 kHz`, 50% duty cycle

## Firmware Behavior

- Accel output data rate: `8 kHz` using `AccelOdr::Odr8k`
- FIFO packet source: accel-only FIFO packets, 8 bytes each
- UART frame rate: `160 frames/s`
- UART payload rate: `48,640 bytes/s`

UART frame format:

```text
0xAA 0x55
u16 block_seq_le
50 * (ax:i16_le, ay:i16_le, az:i16_le)
```

Each frame is `304` bytes and contains exactly `50` XYZ samples.

## Build

```powershell
cargo build --release
```

## Measure UART Output

Install/run the Python host helper with `uv`:

```powershell
uv run host/sample_rate.py --port COM4 --fs gpm2 --seconds 10
```

Expected output is close to:

```text
8000 samples/s
160 frames/s
0 sequence gaps
```

Use `--list-ports` to find available serial ports:

```powershell
uv run host/sample_rate.py --list-ports
```

## Notes

- The current implementation prioritizes a reliable `8 kHz` FIFO burst stream
  over exact `10 kHz` output.
- The UART frame format is intentionally simple so the host script can resync on
  `0xAA 0x55` and unpack samples with a fixed struct layout.
- Going beyond roughly `10 kHz` on this hardware path likely requires SPI, a
  faster UART link, or a more compact output format.
