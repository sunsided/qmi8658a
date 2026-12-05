//! The user interface registers (datasheet table 19).

use crate::types::{
    AccelFullScale, AccelOdr, Ctrl9Command, FifoMode, FifoSize, GyroFullScale, GyroOdr, LowPassMode,
};
use bitfield_struct::bitfield;

/// Brings the byte registers into scope for the links in the docs.
#[cfg(doc)]
use crate::bytes::*;

/// Register addresses (datasheet table 19).
///
/// The reserved addresses `0x05` and `0x07` are not listed.
#[expect(
    non_camel_case_types,
    reason = "variants carry the register names of the datasheet"
)]
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum RegisterAddress {
    /// See [`WhoAmI`]. Read-only.
    WHO_AM_I = 0x00,
    /// See [`RevisionId`]. Read-only.
    REVISION_ID = 0x01,
    /// See [`Ctrl1`]. Read-write.
    CTRL1 = 0x02,
    /// See [`Ctrl2`]. Read-write.
    CTRL2 = 0x03,
    /// See [`Ctrl3`]. Read-write.
    CTRL3 = 0x04,
    /// See [`Ctrl5`]. Read-write.
    CTRL5 = 0x06,
    /// See [`Ctrl7`]. Read-write.
    CTRL7 = 0x08,
    /// See [`Ctrl8`]. Read-write.
    CTRL8 = 0x09,
    /// See [`Ctrl9`]. Read-write.
    CTRL9 = 0x0A,
    /// See [`Cal1L`]. Read-write.
    CAL1_L = 0x0B,
    /// See [`Cal1H`]. Read-write.
    CAL1_H = 0x0C,
    /// See [`Cal2L`]. Read-write.
    CAL2_L = 0x0D,
    /// See [`Cal2H`]. Read-write.
    CAL2_H = 0x0E,
    /// See [`Cal3L`]. Read-write.
    CAL3_L = 0x0F,
    /// See [`Cal3H`]. Read-write.
    CAL3_H = 0x10,
    /// See [`Cal4L`]. Read-write.
    CAL4_L = 0x11,
    /// See [`Cal4H`]. Read-write.
    CAL4_H = 0x12,
    /// See [`FifoWtmTh`]. Read-write.
    FIFO_WTM_TH = 0x13,
    /// See [`FifoCtrl`]. Read-write.
    FIFO_CTRL = 0x14,
    /// See [`FifoSmplCnt`]. Read-only.
    FIFO_SMPL_CNT = 0x15,
    /// See [`FifoStatus`]. Read-only.
    FIFO_STATUS = 0x16,
    /// See [`FifoData`]. Read-only.
    FIFO_DATA = 0x17,
    /// See [`StatusInt`]. Read-only.
    STATUSINT = 0x2D,
    /// See [`Status0`]. Read-only.
    STATUS0 = 0x2E,
    /// See [`Status1`]. Read-only.
    STATUS1 = 0x2F,
    /// See [`TimestampLow`]. Read-only.
    TIMESTAMP_LOW = 0x30,
    /// See [`TimestampMid`]. Read-only.
    TIMESTAMP_MID = 0x31,
    /// See [`TimestampHigh`]. Read-only.
    TIMESTAMP_HIGH = 0x32,
    /// See [`TempL`]. Read-only.
    TEMP_L = 0x33,
    /// See [`TempH`]. Read-only.
    TEMP_H = 0x34,
    /// See [`AxL`]. Read-only.
    AX_L = 0x35,
    /// See [`AxH`]. Read-only.
    AX_H = 0x36,
    /// See [`AyL`]. Read-only.
    AY_L = 0x37,
    /// See [`AyH`]. Read-only.
    AY_H = 0x38,
    /// See [`AzL`]. Read-only.
    AZ_L = 0x39,
    /// See [`AzH`]. Read-only.
    AZ_H = 0x3A,
    /// See [`GxL`]. Read-only.
    GX_L = 0x3B,
    /// See [`GxH`]. Read-only.
    GX_H = 0x3C,
    /// See [`GyL`]. Read-only.
    GY_L = 0x3D,
    /// See [`GyH`]. Read-only.
    GY_H = 0x3E,
    /// See [`GzL`]. Read-only.
    GZ_L = 0x3F,
    /// See [`GzH`]. Read-only.
    GZ_H = 0x40,
    /// See [`CodStatus`]. Read-only.
    COD_STATUS = 0x46,
    /// See [`DqwL`]. Read-only.
    DQW_L = 0x49,
    /// See [`DqwH`]. Read-only.
    DQW_H = 0x4A,
    /// See [`DqxL`]. Read-only.
    DQX_L = 0x4B,
    /// See [`DqxH`]. Read-only.
    DQX_H = 0x4C,
    /// See [`DqyL`]. Read-only.
    DQY_L = 0x4D,
    /// See [`DqyH`]. Read-only.
    DQY_H = 0x4E,
    /// See [`DqzL`]. Read-only.
    DQZ_L = 0x4F,
    /// See [`DqzH`]. Read-only.
    DQZ_H = 0x50,
    /// See [`DvxL`]. Read-only.
    DVX_L = 0x51,
    /// See [`DvxH`]. Read-only.
    DVX_H = 0x52,
    /// See [`DvyL`]. Read-only.
    DVY_L = 0x53,
    /// See [`DvyH`]. Read-only.
    DVY_H = 0x54,
    /// See [`DvzL`]. Read-only.
    DVZ_L = 0x55,
    /// See [`DvzH`]. Read-only.
    DVZ_H = 0x56,
    /// See [`TapStatus`]. Read-only.
    TAP_STATUS = 0x59,
    /// See [`StepCntLow`]. Read-only.
    STEP_CNT_LOW = 0x5A,
    /// See [`StepCntMid`]. Read-only.
    STEP_CNT_MID = 0x5B,
    /// See [`StepCntHigh`]. Read-only.
    STEP_CNT_HIGH = 0x5C,
    /// See [`Reset`]. Write-only.
    RESET = 0x60,
}

impl RegisterAddress {
    /// Returns the address of a register.
    #[must_use]
    #[expect(
        clippy::as_conversions,
        reason = "fieldless `repr(u8)` enum: the cast is exact"
    )]
    pub const fn addr(&self) -> u8 {
        *self as u8
    }
}

impl From<RegisterAddress> for u8 {
    fn from(value: RegisterAddress) -> Self {
        value.addr()
    }
}

/// [`WHO_AM_I`](RegisterAddress::WHO_AM_I) (00h): device identifier (datasheet table 21).
#[bitfield(u8)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct WhoAmI {
    /// The identification value. Always [`QMI8658A_WHO_AM_I`](crate::QMI8658A_WHO_AM_I).
    #[bits(8, access = RO, default = crate::QMI8658A_WHO_AM_I)]
    pub ident: u8,
}

readable_register!(WhoAmI, RegisterAddress::WHO_AM_I);

/// [`CTRL1`](RegisterAddress::CTRL1) (02h): serial interface and sensor enable
/// (datasheet table 22). Defaults to `0x20`.
#[bitfield(u8)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Ctrl1 {
    /// Disables the internal high-speed oscillator (power-down mode, datasheet 7.1).
    #[bits(1, access = RW)]
    pub sensor_disable: bool,

    #[bits(1)]
    __: u8,

    /// Routes the FIFO interrupt to INT1 (`true`) or INT2 (`false`).
    #[bits(1, access = RW)]
    pub fifo_int_sel: bool,

    /// Enables the INT1 output (push-pull). If `false`, INT1 is high-Z.
    #[bits(1, access = RW)]
    pub int1_en: bool,

    /// Enables the INT2 output (push-pull). If `false`, INT2 is high-Z.
    #[bits(1, access = RW)]
    pub int2_en: bool,

    /// Read data big-endian (`true`, the default) or little-endian (`false`).
    #[bits(1, access = RW, default = true)]
    pub be: bool,

    /// Address auto-increment on burst reads and writes. If `false` (the default), a burst
    /// accesses the same register over and over (datasheet 16.1).
    #[bits(1, access = RW)]
    pub addr_ai: bool,

    /// Selects 3-wire (`true`) or 4-wire (`false`, the default) SPI.
    #[bits(1, access = RW)]
    pub sim: bool,
}

writable_register!(Ctrl1, RegisterAddress::CTRL1);

/// [`CTRL2`](RegisterAddress::CTRL2) (03h): accelerometer output data rate, full scale and
/// self-test (datasheet table 22).
#[bitfield(u8)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Ctrl2 {
    /// Output data rate.
    #[bits(4, access = RW, default = AccelOdr::Hz7174)]
    pub a_odr: AccelOdr,

    /// Full scale.
    #[bits(3, access = RW, default = AccelFullScale::G2)]
    pub a_fs: AccelFullScale,

    /// Enables the accelerometer self-test.
    #[bits(1, access = RW)]
    pub a_st: bool,
}

writable_register!(Ctrl2, RegisterAddress::CTRL2);

/// [`CTRL3`](RegisterAddress::CTRL3) (04h): gyroscope output data rate, full scale and
/// self-test (datasheet table 22).
#[bitfield(u8)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Ctrl3 {
    /// Output data rate.
    #[bits(4, access = RW, default = GyroOdr::Hz7174)]
    pub g_odr: GyroOdr,

    /// Full scale.
    #[bits(3, access = RW, default = GyroFullScale::Dps16)]
    pub g_fs: GyroFullScale,

    /// Enables the gyroscope self-test.
    #[bits(1, access = RW)]
    pub g_st: bool,
}

writable_register!(Ctrl3, RegisterAddress::CTRL3);

/// [`CTRL5`](RegisterAddress::CTRL5) (06h): low-pass filters (datasheet table 22).
#[bitfield(u8)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Ctrl5 {
    /// Enables the accelerometer low-pass filter with [`Ctrl5::a_lpf_mode`].
    #[bits(1, access = RW)]
    pub a_lpf_en: bool,

    /// Accelerometer low-pass filter bandwidth.
    #[bits(2, access = RW, default = LowPassMode::Percent2_66)]
    pub a_lpf_mode: LowPassMode,

    #[bits(1)]
    __: u8,

    /// Enables the gyroscope low-pass filter with [`Ctrl5::g_lpf_mode`].
    #[bits(1, access = RW)]
    pub g_lpf_en: bool,

    /// Gyroscope low-pass filter bandwidth.
    #[bits(2, access = RW, default = LowPassMode::Percent2_66)]
    pub g_lpf_mode: LowPassMode,

    #[bits(1)]
    __: u8,
}

writable_register!(Ctrl5, RegisterAddress::CTRL5);

/// [`CTRL7`](RegisterAddress::CTRL7) (08h): sensor enable and data reads (datasheet table 22).
#[bitfield(u8)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Ctrl7 {
    /// Enables the accelerometer.
    #[bits(1, access = RW)]
    pub a_en: bool,

    /// Enables the gyroscope.
    #[bits(1, access = RW)]
    pub g_en: bool,

    #[bits(2)]
    __: u8,

    /// Gyroscope snooze mode: drive only, no data. Effective only with [`Ctrl7::g_en`].
    #[bits(1, access = RW)]
    pub g_sn: bool,

    /// Blocks the data-ready signal (DRDY) from the INT2 pin.
    #[bits(1, access = RW)]
    pub drdy_dis: bool,

    #[bits(1)]
    __: u8,

    /// `SyncSample` mode: locks the data registers while they are read (datasheet 6.1, 13).
    #[bits(1, access = RW)]
    pub sync_sample: bool,
}

writable_register!(Ctrl7, RegisterAddress::CTRL7);

/// [`CTRL8`](RegisterAddress::CTRL8) (09h): motion detection control (datasheet table 22).
#[bitfield(u8)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Ctrl8 {
    /// Enables the tap engine.
    #[bits(1, access = RW)]
    pub tap_en: bool,

    /// Enables the any-motion engine.
    #[bits(1, access = RW)]
    pub any_motion_en: bool,

    /// Enables the no-motion engine.
    #[bits(1, access = RW)]
    pub no_motion_en: bool,

    /// Enables the significant-motion engine.
    #[bits(1, access = RW)]
    pub sig_motion_en: bool,

    /// Enables the pedometer engine.
    #[bits(1, access = RW)]
    pub pedo_en: bool,

    #[bits(1)]
    __: u8,

    /// Routes the activity detection interrupts (any-, no-, significant-motion, pedometer,
    /// tap) to INT1 (`true`) or INT2 (`false`).
    #[bits(1, access = RW)]
    pub activity_int_sel: bool,

    /// Signals CTRL9 completion on [`StatusInt::cmd_done`] only (`true`), or also on INT1
    /// (`false`).
    #[bits(1, access = RW)]
    pub ctrl9_handshake_type: bool,
}

writable_register!(Ctrl8, RegisterAddress::CTRL8);

/// [`CTRL9`](RegisterAddress::CTRL9) (0Ah): host commands (datasheet 5.10).
///
/// After writing a command, wait for [`StatusInt::cmd_done`], then write
/// [`Ctrl9Command::Ack`].
#[bitfield(u8)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Ctrl9 {
    /// The command.
    #[bits(8, access = RW, default = Ctrl9Command::Ack)]
    pub cmd: Ctrl9Command,
}

writable_register!(Ctrl9, RegisterAddress::CTRL9);

/// [`FIFO_CTRL`](RegisterAddress::FIFO_CTRL) (14h): FIFO setup (datasheet table 23).
#[bitfield(u8)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FifoCtrl {
    /// FIFO mode.
    #[bits(2, access = RW, default = FifoMode::Bypass)]
    pub fifo_mode: FifoMode,

    /// FIFO size.
    #[bits(2, access = RW, default = FifoSize::Samples16)]
    pub fifo_size: FifoSize,

    #[bits(3)]
    __: u8,

    /// FIFO read mode. Set by [`Ctrl9Command::RequestFifo`]; the host clears it after
    /// reading so that the FIFO fills again.
    #[bits(1, access = RW)]
    pub fifo_rd_mode: bool,
}

writable_register!(FifoCtrl, RegisterAddress::FIFO_CTRL);

/// [`FIFO_STATUS`](RegisterAddress::FIFO_STATUS) (16h): FIFO status (datasheet table 23).
#[bitfield(u8)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FifoStatus {
    /// FIFO sample count, bits 9:8, in words of two bytes.
    #[bits(2, access = RO)]
    pub fifo_smpl_cnt_msb: u8,

    #[bits(2)]
    __: u8,

    /// The FIFO is not empty.
    #[bits(1, access = RO)]
    pub fifo_not_empty: bool,

    /// Data was dropped because the FIFO overflowed.
    #[bits(1, access = RO)]
    pub fifo_ovflow: bool,

    /// The FIFO level reached the watermark.
    #[bits(1, access = RO)]
    pub fifo_wtm: bool,

    /// The FIFO is full.
    #[bits(1, access = RO)]
    pub fifo_full: bool,
}

readable_register!(FifoStatus, RegisterAddress::FIFO_STATUS);

/// [`STATUSINT`](RegisterAddress::STATUSINT) (2Dh): sensor data available and lock, CTRL9
/// completion (datasheet table 24).
#[bitfield(u8)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct StatusInt {
    /// With [`Ctrl7::sync_sample`]: sensor data is available. Otherwise: the level of INT2
    /// (datasheet 6.2).
    #[bits(1, access = RO)]
    pub avail: bool,

    /// With [`Ctrl7::sync_sample`]: sensor data is locked. Otherwise: the level of INT1
    /// (datasheet 6.2).
    #[bits(1, access = RO)]
    pub locked: bool,

    #[bits(5)]
    __: u8,

    /// The CTRL9 command is done.
    #[bits(1, access = RO)]
    pub cmd_done: bool,
}

readable_register!(StatusInt, RegisterAddress::STATUSINT);

/// [`STATUS0`](RegisterAddress::STATUS0) (2Eh): output data available (datasheet table 24).
#[bitfield(u8)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Status0 {
    /// New accelerometer data is available.
    #[bits(1, access = RO)]
    pub a_da: bool,

    /// New gyroscope data is available.
    #[bits(1, access = RO)]
    pub g_da: bool,

    #[bits(6)]
    __: u8,
}

readable_register!(Status0, RegisterAddress::STATUS0);

/// [`STATUS1`](RegisterAddress::STATUS1) (2Fh): motion events (datasheet table 24).
#[bitfield(u8)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Status1 {
    #[bits(1)]
    __: u8,

    /// A tap was detected.
    #[bits(1, access = RO)]
    pub tap: bool,

    /// Wake on Motion was detected.
    #[bits(1, access = RO)]
    pub wom: bool,

    #[bits(1)]
    __: u8,

    /// A step was detected.
    #[bits(1, access = RO)]
    pub pedometer: bool,

    /// Any-motion was detected.
    #[bits(1, access = RO)]
    pub any_motion: bool,

    /// No-motion was detected.
    #[bits(1, access = RO)]
    pub no_motion: bool,

    /// Significant motion was detected.
    #[bits(1, access = RO)]
    pub significant_motion: bool,
}

readable_register!(Status1, RegisterAddress::STATUS1);

/// [`COD_STATUS`](RegisterAddress::COD_STATUS) (46h): calibration-on-demand status
/// (datasheet 5.7). Valid only after [`Ctrl9Command::OnDemandCalibration`].
#[bitfield(u8)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CodStatus {
    /// COD failed; no correction applied.
    #[bits(1, access = RO)]
    pub cod_failed: bool,

    /// COD was called while the gyroscope was enabled, and failed.
    #[bits(1, access = RO)]
    pub gyro_enabled: bool,

    /// The gyroscope failed to start up during COD.
    #[bits(1, access = RO)]
    pub startup_failed: bool,

    /// Significant vibration happened during COD.
    #[bits(1, access = RO)]
    pub accel_check: bool,

    /// The Y axis failed the high sensitivity limit.
    #[bits(1, access = RO)]
    pub y_limit_h_fail: bool,

    /// The Y axis failed the low sensitivity limit.
    #[bits(1, access = RO)]
    pub y_limit_l_fail: bool,

    /// The X axis failed the high sensitivity limit.
    #[bits(1, access = RO)]
    pub x_limit_h_fail: bool,

    /// The X axis failed the low sensitivity limit.
    #[bits(1, access = RO)]
    pub x_limit_l_fail: bool,
}

readable_register!(CodStatus, RegisterAddress::COD_STATUS);

/// [`TAP_STATUS`](RegisterAddress::TAP_STATUS) (59h): axis, direction and number of the
/// detected tap (datasheet table 26).
#[bitfield(u8)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TapStatus {
    /// `0`: no tap, `1`: single tap, `2`: double tap, `3`: N/A.
    #[bits(2, access = RO)]
    pub tap_num: u8,

    #[bits(2)]
    __: u8,

    /// `0`: no tap, `1`: X axis, `2`: Y axis, `3`: Z axis.
    #[bits(2, access = RO)]
    pub tap_axis: u8,

    #[bits(1)]
    __: u8,

    /// The tap was in the negative (`true`) or positive (`false`) direction of the axis.
    #[bits(1, access = RO)]
    pub tap_polarity: bool,
}

readable_register!(TapStatus, RegisterAddress::TAP_STATUS);

/// [`RESET`](RegisterAddress::RESET) (60h): soft reset (datasheet 5.9). Write-only.
///
/// Writing [`SOFT_RESET_COMMAND`](crate::SOFT_RESET_COMMAND) resets the device. Afterwards,
/// [`DqyL`] reads [`RESET_DONE`](crate::RESET_DONE).
#[bitfield(u8)]
#[derive(PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Reset {
    /// The reset command.
    #[bits(8, access = WO)]
    pub value: u8,
}

write_only_register!(Reset, RegisterAddress::RESET);
