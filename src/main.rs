#![no_std]
#![no_main]

mod driver;

use embassy_executor::Spawner;
use embassy_stm32::gpio::{OutputType, Speed};
use embassy_stm32::i2c::{self, I2c};
use embassy_stm32::mode::Async;
use embassy_stm32::rcc::{Pll, PllMul, PllPreDiv, PllRDiv, PllSource, Sysclk};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::low_level::CountingMode;
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
use embassy_stm32::usart::{self, Uart, UartTx};
use embassy_stm32::{bind_interrupts, dma, peripherals};
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::Timer;
use panic_halt as _;

use crate::driver::{AccelFs, AccelOdr, Icm42688p, I2C_ADDR_DEFAULT};

bind_interrupts!(struct Irqs {
    USART1 => usart::InterruptHandler<peripherals::USART1>;
    DMA1_CHANNEL1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
    DMA1_CHANNEL2_3 => dma::InterruptHandler<peripherals::DMA1_CH2>;
});

type UartTxDma = UartTx<'static, Async>;

// === Tunables =============================================================
/// Accelerometer full-scale range. Change to AccelFs::Gpm{2,4,8,16}.
const ACCEL_FS: AccelFs = AccelFs::Gpm2;
/// Accelerometer ODR. FIFO trial targets 8 kHz with 32 kHz CLKIN.
const ACCEL_ODR: AccelOdr = AccelOdr::Odr8k;
// =========================================================================

const FRAME_SAMPLES: usize = 50;
const SAMPLE_BYTES: usize = 6;
const FRAME_HEADER_BYTES: usize = 4;
const FRAME_BYTES: usize = FRAME_HEADER_BYTES + FRAME_SAMPLES * SAMPLE_BYTES;
const FIFO_PACKET_BYTES: usize = 8;
const FIFO_FRAME_BYTES: usize = FRAME_SAMPLES * FIFO_PACKET_BYTES;
const FIFO_HEADER_MSG: u8 = 0x80;
const FIFO_HEADER_ACCEL: u8 = 0x40;

#[derive(Clone, Copy)]
struct Frame {
    bytes: [u8; FRAME_BYTES],
}

static FRAMES: Channel<ThreadModeRawMutex, Frame, 2> = Channel::new();

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let mut config = embassy_stm32::Config::default();
    config.rcc.sys = Sysclk::PLL1_R;
    config.rcc.pll = Some(Pll {
        source: PllSource::HSI,
        prediv: PllPreDiv::DIV1,
        mul: PllMul::MUL8,
        divp: None,
        divq: None,
        divr: Some(PllRDiv::DIV2),
    });

    let p = embassy_stm32::init(config);

    let clkin_pin = PwmPin::new(p.PA7, OutputType::PushPull);
    let mut clkin_pwm = SimplePwm::new(
        p.TIM3,
        None,
        Some(clkin_pin),
        None,
        None,
        Hertz::hz(32_000),
        CountingMode::EdgeAlignedUp,
    );
    let mut clkin = clkin_pwm.ch2();
    clkin.set_duty_cycle_fraction(1, 2);
    clkin.enable();

    let mut i2c_config = i2c::Config::default();
    i2c_config.frequency = Hertz::mhz(1);
    i2c_config.gpio_speed = Speed::VeryHigh;
    let i2c = I2c::new_blocking(p.I2C2, p.PA11, p.PA12, i2c_config);

    let mut uart_config = usart::Config::default();
    uart_config.baudrate = 921_600;
    uart_config.assume_noise_free = true;
    let uart = Uart::new(
        p.USART1,
        p.PB7,
        p.PB6,
        p.DMA1_CH1,
        p.DMA1_CH2,
        Irqs,
        uart_config,
    )
    .unwrap();
    let (tx, _rx) = uart.split();

    let mut imu = Icm42688p::new(i2c, I2C_ADDR_DEFAULT);
    imu.init(ACCEL_FS, ACCEL_ODR)
        .await
        .expect("ICM42688P init failed");

    spawner.spawn(sampler_task(imu).unwrap());
    spawner.spawn(uart_task(tx).unwrap());

    loop {
        Timer::after_secs(1).await;
    }
}

#[embassy_executor::task]
async fn sampler_task(mut imu: Icm42688p) {
    let mut frame_seq = 0u16;
    let mut frame = Frame {
        bytes: [0; FRAME_BYTES],
    };
    let mut fifo = [0u8; FIFO_FRAME_BYTES];

    loop {
        frame.bytes[0] = 0xaa;
        frame.bytes[1] = 0x55;
        frame.bytes[2..4].copy_from_slice(&frame_seq.to_le_bytes());

        let mut frame_samples = 0usize;
        while frame_samples < FRAME_SAMPLES {
            match imu.read_fifo_count() {
                Ok(count) if count as usize >= FIFO_FRAME_BYTES => {}
                Ok(_) => {
                    Timer::after_micros(250).await;
                    continue;
                }
                Err(_) => {
                    Timer::after_micros(250).await;
                    continue;
                }
            }

            if imu.read_fifo_bytes(&mut fifo).is_err() {
                Timer::after_micros(250).await;
                continue;
            }

            for packet in fifo.chunks_exact(FIFO_PACKET_BYTES) {
                if frame_samples >= FRAME_SAMPLES {
                    break;
                }

                let header = packet[0];
                if header & FIFO_HEADER_MSG != 0 || header & FIFO_HEADER_ACCEL == 0 {
                    continue;
                }

                let offset = FRAME_HEADER_BYTES + frame_samples * SAMPLE_BYTES;
                frame.bytes[offset..offset + SAMPLE_BYTES].copy_from_slice(&[
                    packet[2], packet[1], packet[4], packet[3], packet[6], packet[5],
                ]);
                frame_samples += 1;
            }
        }

        if FRAMES.try_send(frame).is_err() {
            let _ = FRAMES.try_receive();
            let _ = FRAMES.try_send(frame);
        }
        frame_seq = frame_seq.wrapping_add(1);
    }
}

#[embassy_executor::task]
async fn uart_task(mut tx: UartTxDma) {
    loop {
        let frame = FRAMES.receive().await;
        let _ = tx.write(&frame.bytes).await;
    }
}
