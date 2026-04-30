//! ICM-42688-P register addresses used by this driver.

pub const DEVICE_CONFIG: u8 = 0x11;
pub const DRIVE_CONFIG: u8 = 0x13;
pub const ACCEL_DATA_X1: u8 = 0x1F;
pub const INTF_CONFIG1: u8 = 0x4D;
pub const PWR_MGMT0: u8 = 0x4E;
pub const ACCEL_CONFIG0: u8 = 0x50;
pub const GYRO_ACCEL_CONFIG0: u8 = 0x52;
pub const WHO_AM_I: u8 = 0x75;
pub const REG_BANK_SEL: u8 = 0x76;

// Bank 1
pub const INTF_CONFIG5: u8 = 0x7B;
pub const INTF_CONFIG6: u8 = 0x7C;
