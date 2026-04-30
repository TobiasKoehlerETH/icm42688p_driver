//! Minimal blocking-I2C driver for the ICM-42688-P.
//!
//! Scope is intentionally narrow: configure the device for accel-only
//! operation against an external 32 kHz CLKIN, expose the full-scale
//! range as a typed enum, and provide FIFO burst helpers for accel
//! streaming. Mirrors the slice of the C++ template that this firmware
//! actually uses.

#![allow(dead_code)]

use embassy_stm32::i2c::{self, I2c, Master};
use embassy_stm32::mode::Blocking;
use embassy_time::{Duration, Timer};

pub mod regs;
use regs::*;

pub const I2C_ADDR_DEFAULT: u8 = 0x68;
pub const WHO_AM_I_VALUE: u8 = 0x47;

pub type Error = i2c::Error;
pub type ImuI2c = I2c<'static, Blocking, Master>;

/// Accel full-scale range. Encodes the ACCEL_FS_SEL field (ACCEL_CONFIG0[7:5]).
#[derive(Copy, Clone, Debug)]
#[repr(u8)]
pub enum AccelFs {
    Gpm16 = 0b000,
    Gpm8 = 0b001,
    Gpm4 = 0b010,
    Gpm2 = 0b011,
}

impl AccelFs {
    /// LSB/g for the selected range (datasheet §3.2).
    pub fn lsb_per_g(self) -> f32 {
        match self {
            AccelFs::Gpm16 => 2048.0,
            AccelFs::Gpm8 => 4096.0,
            AccelFs::Gpm4 => 8192.0,
            AccelFs::Gpm2 => 16384.0,
        }
    }
}

/// Accel ODR. Encodes ACCEL_CONFIG0[3:0]. Only LN-mode rates listed.
#[derive(Copy, Clone, Debug)]
#[repr(u8)]
pub enum AccelOdr {
    Odr32k = 0x01,
    Odr16k = 0x02,
    Odr8k = 0x03,
    Odr4k = 0x04,
    Odr2k = 0x05,
    Odr1k = 0x06,
    Odr500 = 0x0F,
    Odr200 = 0x07,
    Odr100 = 0x08,
}

pub struct Icm42688p {
    i2c: ImuI2c,
    addr: u8,
    accel_fs: AccelFs,
}

impl Icm42688p {
    pub fn new(i2c: ImuI2c, addr: u8) -> Self {
        Self {
            i2c,
            addr,
            accel_fs: AccelFs::Gpm16,
        }
    }

    pub fn release(self) -> ImuI2c {
        self.i2c
    }

    pub fn accel_fs(&self) -> AccelFs {
        self.accel_fs
    }

    /// Soft reset, verify WHO_AM_I, configure CLKIN-on-pin-9 + RTC mode,
    /// program accel range/ODR, enable accel low-noise. Gyro and temp
    /// stay disabled. Caller must already be driving 32 kHz on CLKIN.
    pub async fn init(&mut self, fs: AccelFs, odr: AccelOdr) -> Result<(), Error> {
        self.write_reg(DEVICE_CONFIG, 0x01)?;
        Timer::after_millis(2).await;

        let who = self.read_reg(WHO_AM_I)?;
        if who != WHO_AM_I_VALUE {
            return Err(i2c::Error::Crc);
        }

        self.update_reg(DRIVE_CONFIG, 0x3f, 0x09)?;

        self.write_reg(REG_BANK_SEL, 0x01)?;
        self.update_reg(INTF_CONFIG6, 0x03, 0x00)?;
        self.update_reg(INTF_CONFIG5, 0x06, 0x04)?;
        self.write_reg(REG_BANK_SEL, 0x00)?;

        self.update_reg(INTF_CONFIG1, 0x04, 0x04)?;

        self.set_accel_fs_odr(fs, odr)?;

        self.write_reg(GYRO_ACCEL_CONFIG0, 0x00)?;
        self.write_reg(FIFO_CONFIG1, 0x01)?;
        self.update_reg(FIFO_CONFIG, 0xC0, 0x40)?;

        self.write_reg(PWR_MGMT0, 0x23)?;
        Timer::after(Duration::from_micros(250)).await;

        Ok(())
    }

    /// Set accel full-scale range. Preserves the ODR field.
    pub fn set_accel_fs(&mut self, fs: AccelFs) -> Result<(), Error> {
        let cur = self.read_reg(ACCEL_CONFIG0)?;
        let new = (cur & 0x0F) | ((fs as u8) << 5);
        self.write_reg(ACCEL_CONFIG0, new)?;
        self.accel_fs = fs;
        Ok(())
    }

    /// Set accel ODR. Preserves the FS field.
    pub fn set_accel_odr(&mut self, odr: AccelOdr) -> Result<(), Error> {
        let cur = self.read_reg(ACCEL_CONFIG0)?;
        let new = (cur & 0xF0) | (odr as u8 & 0x0F);
        self.write_reg(ACCEL_CONFIG0, new)
    }

    /// Set FS and ODR atomically. Cheaper than two RMWs during init.
    pub fn set_accel_fs_odr(&mut self, fs: AccelFs, odr: AccelOdr) -> Result<(), Error> {
        let value = ((fs as u8) << 5) | (odr as u8 & 0x0F);
        self.write_reg(ACCEL_CONFIG0, value)?;
        self.accel_fs = fs;
        Ok(())
    }

    /// Burst-read the six accel registers and convert each axis from
    /// the IMU's big-endian layout into a little-endian `i16` byte pair.
    /// Output is `[ax_lo, ax_hi, ay_lo, ay_hi, az_lo, az_hi]`.
    pub fn read_accel_le(&mut self) -> Result<[u8; 6], Error> {
        let mut raw = [0u8; 6];
        self.i2c
            .blocking_write_read(self.addr, &[ACCEL_DATA_X1], &mut raw)?;
        Ok([raw[1], raw[0], raw[3], raw[2], raw[5], raw[4]])
    }

    pub fn read_fifo_count(&mut self) -> Result<u16, Error> {
        let high = self.read_reg(FIFO_COUNTH)?;
        let low = self.read_reg(FIFO_COUNTL)?;
        Ok(u16::from_be_bytes([high, low]))
    }

    pub fn read_fifo_bytes(&mut self, buf: &mut [u8]) -> Result<(), Error> {
        self.i2c.blocking_write_read(self.addr, &[FIFO_DATA], buf)
    }

    fn read_reg(&mut self, reg: u8) -> Result<u8, Error> {
        let mut buf = [0u8; 1];
        self.i2c.blocking_write_read(self.addr, &[reg], &mut buf)?;
        Ok(buf[0])
    }

    fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), Error> {
        self.i2c.blocking_write(self.addr, &[reg, value])
    }

    fn update_reg(&mut self, reg: u8, clear: u8, set: u8) -> Result<(), Error> {
        let value = self.read_reg(reg)?;
        self.write_reg(reg, (value & !clear) | set)
    }
}
