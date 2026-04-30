#![no_std]
#![no_main]

mod driver;

use core::fmt::{self, Write};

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
const ACCEL_FS: AccelFs = AccelFs::Gpm16;
/// Accelerometer ODR. Hot path expects 32 kHz.
const ACCEL_ODR: AccelOdr = AccelOdr::Odr32k;
// =========================================================================

struct LineBuf {
    bytes: [u8; 128],
    len: usize,
}

impl LineBuf {
    fn new() -> Self {
        Self {
            bytes: [0; 128],
            len: 0,
        }
    }

    fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.len]
    }

    fn clear(&mut self) {
        self.len = 0;
    }
}

impl Write for LineBuf {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let remaining = self.bytes.len().saturating_sub(self.len);
        if s.len() > remaining {
            return Err(fmt::Error);
        }

        self.bytes[self.len..self.len + s.len()].copy_from_slice(s.as_bytes());
        self.len += s.len();
        Ok(())
    }
}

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
    uart_config.baudrate = 115_200;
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
    let (mut tx, _rx) = uart.split();

    let mut imu = Icm42688p::new(i2c, I2C_ADDR_DEFAULT);
    imu.init(ACCEL_FS, ACCEL_ODR)
        .await
        .expect("ICM42688P init failed");

    let _ = spawner;
    write_line(&mut tx, b"ICM42688P accel output @ 1 Hz\r\n").await;

    let mut line = LineBuf::new();
    loop {
        line.clear();
        match imu.read_accel_le() {
            Ok(bytes) => {
                let ax = i16::from_le_bytes([bytes[0], bytes[1]]);
                let ay = i16::from_le_bytes([bytes[2], bytes[3]]);
                let az = i16::from_le_bytes([bytes[4], bytes[5]]);
                let lsb_per_g = ACCEL_FS.lsb_per_g() as i32;
                let ax_mg = ax as i32 * 1000 / lsb_per_g;
                let ay_mg = ay as i32 * 1000 / lsb_per_g;
                let az_mg = az as i32 * 1000 / lsb_per_g;

                let _ = writeln!(
                    line,
                    "ax={} ay={} az={} ax_mg={} ay_mg={} az_mg={}\r",
                    ax, ay, az, ax_mg, ay_mg, az_mg
                );
            }
            Err(_) => {
                let _ = writeln!(line, "imu_read_error\r");
            }
        }

        write_line(&mut tx, line.as_bytes()).await;
        Timer::after_secs(1).await;
    }
}

async fn write_line(tx: &mut UartTxDma, bytes: &[u8]) {
    let _ = tx.write(bytes).await;
}
