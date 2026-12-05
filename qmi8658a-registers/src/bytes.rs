//! Registers that hold one plain byte, such as calibration values and thresholds.
//!
//! The bit-field macro generates the setters of a field that spans the whole byte. They trip
//! the arithmetic lints, so these registers live in one module that expects them.

#![expect(
    clippy::arithmetic_side_effects,
    clippy::missing_errors_doc,
    clippy::return_self_not_must_use,
    clippy::result_unit_err,
    reason = "bitfield-struct generates the setters of a full-byte field; the shift amount is 0 and the value always fits"
)]

use crate::RegisterAddress;
use bitfield_struct::bitfield;

/// Brings the other registers into scope for the links in the docs.
#[cfg(doc)]
use crate::*;

/// Declares a register that holds one byte of a multi-byte value, or a plain byte.
macro_rules! byte_register {
    ($(#[$meta:meta])* $type:ident, $addr:expr, $access:ident, $macro:ident) => {
        $(#[$meta])*
        #[bitfield(u8)]
        #[derive(PartialEq, Eq)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        pub struct $type {
            /// The register value.
            #[bits(8, access = $access)]
            pub value: u8,
        }

        $macro!($type, $addr);
    };
}

byte_register!(
    /// [`REVISION_ID`](RegisterAddress::REVISION_ID) (01h): device revision ID.
    ///
    /// The datasheet gives two different values: `0x68` in the register overview (table 19)
    /// and `0x7C` in the register description (table 21).
    RevisionId,
    RegisterAddress::REVISION_ID,
    RO,
    readable_register
);

byte_register!(
    /// [`FIFO_WTM_TH`](RegisterAddress::FIFO_WTM_TH) (13h): FIFO watermark, in samples.
    ///
    /// A non-zero value enables the watermark interrupt (datasheet 8.5).
    FifoWtmTh,
    RegisterAddress::FIFO_WTM_TH,
    RW,
    writable_register
);

byte_register!(
    /// [`FIFO_SMPL_CNT`](RegisterAddress::FIFO_SMPL_CNT) (15h): FIFO sample count, bits 7:0.
    ///
    /// The count is in words of two bytes; bits 9:8 are in [`FifoStatus::fifo_smpl_cnt_msb`].
    FifoSmplCnt,
    RegisterAddress::FIFO_SMPL_CNT,
    RO,
    readable_register
);

byte_register!(
    /// [`FIFO_DATA`](RegisterAddress::FIFO_DATA) (17h): FIFO data output.
    ///
    /// Every read removes a byte from the FIFO (datasheet 8.8). To drain several bytes in
    /// one burst, the register address must not advance: see [`Ctrl1::addr_ai`].
    FifoData,
    RegisterAddress::FIFO_DATA,
    RO,
    readable_register
);

byte_register!(
    /// [`CAL1_L`](RegisterAddress::CAL1_L) (0Bh): calibration register 1, low byte.
    ///
    /// The CAL registers carry the parameters of CTRL9 commands (datasheet 5.10.3).
    Cal1L,
    RegisterAddress::CAL1_L,
    RW,
    writable_register
);

byte_register!(
    /// [`CAL1_H`](RegisterAddress::CAL1_H) (0Ch): calibration register 1, high byte.
    Cal1H,
    RegisterAddress::CAL1_H,
    RW,
    writable_register
);

byte_register!(
    /// [`CAL2_L`](RegisterAddress::CAL2_L) (0Dh): calibration register 2, low byte.
    Cal2L,
    RegisterAddress::CAL2_L,
    RW,
    writable_register
);

byte_register!(
    /// [`CAL2_H`](RegisterAddress::CAL2_H) (0Eh): calibration register 2, high byte.
    Cal2H,
    RegisterAddress::CAL2_H,
    RW,
    writable_register
);

byte_register!(
    /// [`CAL3_L`](RegisterAddress::CAL3_L) (0Fh): calibration register 3, low byte.
    Cal3L,
    RegisterAddress::CAL3_L,
    RW,
    writable_register
);

byte_register!(
    /// [`CAL3_H`](RegisterAddress::CAL3_H) (10h): calibration register 3, high byte.
    Cal3H,
    RegisterAddress::CAL3_H,
    RW,
    writable_register
);

byte_register!(
    /// [`CAL4_L`](RegisterAddress::CAL4_L) (11h): calibration register 4, low byte.
    Cal4L,
    RegisterAddress::CAL4_L,
    RW,
    writable_register
);

byte_register!(
    /// [`CAL4_H`](RegisterAddress::CAL4_H) (12h): calibration register 4, high byte.
    Cal4H,
    RegisterAddress::CAL4_H,
    RW,
    writable_register
);

byte_register!(
    /// [`TIMESTAMP_LOW`](RegisterAddress::TIMESTAMP_LOW) (30h): sample time stamp, bits 7:0.
    ///
    /// The 24-bit counter increments by one per sample of the sensor with the highest ODR
    /// and wraps at `0xFFFFFF` (datasheet table 24).
    TimestampLow,
    RegisterAddress::TIMESTAMP_LOW,
    RO,
    readable_register
);

byte_register!(
    /// [`TIMESTAMP_MID`](RegisterAddress::TIMESTAMP_MID) (31h): sample time stamp, bits 15:8.
    TimestampMid,
    RegisterAddress::TIMESTAMP_MID,
    RO,
    readable_register
);

byte_register!(
    /// [`TIMESTAMP_HIGH`](RegisterAddress::TIMESTAMP_HIGH) (32h): sample time stamp, bits 23:16.
    TimestampHigh,
    RegisterAddress::TIMESTAMP_HIGH,
    RO,
    readable_register
);

byte_register!(
    /// [`TEMP_L`](RegisterAddress::TEMP_L) (33h): temperature, low byte.
    ///
    /// The temperature is a 16-bit two's complement value at 256 LSB/°C:
    /// `T = TEMP_H + TEMP_L / 256` (datasheet table 25).
    TempL,
    RegisterAddress::TEMP_L,
    RO,
    readable_register
);

byte_register!(
    /// [`TEMP_H`](RegisterAddress::TEMP_H) (34h): temperature, high byte.
    TempH,
    RegisterAddress::TEMP_H,
    RO,
    readable_register
);

byte_register!(
    /// [`AX_L`](RegisterAddress::AX_L) (35h): X-axis acceleration, low byte.
    ///
    /// The outputs are 16-bit two's complement values; see
    /// [`AccelFullScale::lsb_per_g`].
    AxL,
    RegisterAddress::AX_L,
    RO,
    readable_register
);

byte_register!(
    /// [`AX_H`](RegisterAddress::AX_H) (36h): X-axis acceleration, high byte.
    AxH,
    RegisterAddress::AX_H,
    RO,
    readable_register
);

byte_register!(
    /// [`AY_L`](RegisterAddress::AY_L) (37h): Y-axis acceleration, low byte.
    AyL,
    RegisterAddress::AY_L,
    RO,
    readable_register
);

byte_register!(
    /// [`AY_H`](RegisterAddress::AY_H) (38h): Y-axis acceleration, high byte.
    AyH,
    RegisterAddress::AY_H,
    RO,
    readable_register
);

byte_register!(
    /// [`AZ_L`](RegisterAddress::AZ_L) (39h): Z-axis acceleration, low byte.
    AzL,
    RegisterAddress::AZ_L,
    RO,
    readable_register
);

byte_register!(
    /// [`AZ_H`](RegisterAddress::AZ_H) (3Ah): Z-axis acceleration, high byte.
    AzH,
    RegisterAddress::AZ_H,
    RO,
    readable_register
);

byte_register!(
    /// [`GX_L`](RegisterAddress::GX_L) (3Bh): X-axis angular rate, low byte.
    ///
    /// The outputs are 16-bit two's complement values; see
    /// [`GyroFullScale::lsb_per_dps`].
    GxL,
    RegisterAddress::GX_L,
    RO,
    readable_register
);

byte_register!(
    /// [`GX_H`](RegisterAddress::GX_H) (3Ch): X-axis angular rate, high byte.
    GxH,
    RegisterAddress::GX_H,
    RO,
    readable_register
);

byte_register!(
    /// [`GY_L`](RegisterAddress::GY_L) (3Dh): Y-axis angular rate, low byte.
    GyL,
    RegisterAddress::GY_L,
    RO,
    readable_register
);

byte_register!(
    /// [`GY_H`](RegisterAddress::GY_H) (3Eh): Y-axis angular rate, high byte.
    GyH,
    RegisterAddress::GY_H,
    RO,
    readable_register
);

byte_register!(
    /// [`GZ_L`](RegisterAddress::GZ_L) (3Fh): Z-axis angular rate, low byte.
    GzL,
    RegisterAddress::GZ_L,
    RO,
    readable_register
);

byte_register!(
    /// [`GZ_H`](RegisterAddress::GZ_H) (40h): Z-axis angular rate, high byte.
    GzH,
    RegisterAddress::GZ_H,
    RO,
    readable_register
);

byte_register!(
    /// [`DQW_L`](RegisterAddress::DQW_L) (49h): general purpose register (firmware version byte 0).
    ///
    /// After a reset, and after [`Ctrl9Command::CopyUsid`],
    /// `dQW_L` to `dQX_L` hold the firmware version and `dVX_L` to `dVZ_H` the unique
    /// device ID (USID, datasheet 5.10.6.11).
    DqwL,
    RegisterAddress::DQW_L,
    RO,
    readable_register
);

byte_register!(
    /// [`DQW_H`](RegisterAddress::DQW_H) (4Ah): general purpose register (firmware version byte 1).
    DqwH,
    RegisterAddress::DQW_H,
    RO,
    readable_register
);

byte_register!(
    /// [`DQX_L`](RegisterAddress::DQX_L) (4Bh): general purpose register (firmware version byte 2).
    DqxL,
    RegisterAddress::DQX_L,
    RO,
    readable_register
);

byte_register!(
    /// [`DQX_H`](RegisterAddress::DQX_H) (4Ch): reserved.
    DqxH,
    RegisterAddress::DQX_H,
    RO,
    readable_register
);

byte_register!(
    /// [`DQY_L`](RegisterAddress::DQY_L) (4Dh): general purpose register (reset status, see [`RESET_DONE`]).
    DqyL,
    RegisterAddress::DQY_L,
    RO,
    readable_register
);

byte_register!(
    /// [`DQY_H`](RegisterAddress::DQY_H) (4Eh): reserved.
    DqyH,
    RegisterAddress::DQY_H,
    RO,
    readable_register
);

byte_register!(
    /// [`DQZ_L`](RegisterAddress::DQZ_L) (4Fh): reserved.
    DqzL,
    RegisterAddress::DQZ_L,
    RO,
    readable_register
);

byte_register!(
    /// [`DQZ_H`](RegisterAddress::DQZ_H) (50h): reserved.
    DqzH,
    RegisterAddress::DQZ_H,
    RO,
    readable_register
);

byte_register!(
    /// [`DVX_L`](RegisterAddress::DVX_L) (51h): general purpose register (USID byte 0).
    DvxL,
    RegisterAddress::DVX_L,
    RO,
    readable_register
);

byte_register!(
    /// [`DVX_H`](RegisterAddress::DVX_H) (52h): general purpose register (USID byte 1).
    DvxH,
    RegisterAddress::DVX_H,
    RO,
    readable_register
);

byte_register!(
    /// [`DVY_L`](RegisterAddress::DVY_L) (53h): general purpose register (USID byte 2).
    DvyL,
    RegisterAddress::DVY_L,
    RO,
    readable_register
);

byte_register!(
    /// [`DVY_H`](RegisterAddress::DVY_H) (54h): general purpose register (USID byte 3).
    DvyH,
    RegisterAddress::DVY_H,
    RO,
    readable_register
);

byte_register!(
    /// [`DVZ_L`](RegisterAddress::DVZ_L) (55h): general purpose register (USID byte 4).
    DvzL,
    RegisterAddress::DVZ_L,
    RO,
    readable_register
);

byte_register!(
    /// [`DVZ_H`](RegisterAddress::DVZ_H) (56h): general purpose register (USID byte 5).
    DvzH,
    RegisterAddress::DVZ_H,
    RO,
    readable_register
);

byte_register!(
    /// [`STEP_CNT_LOW`](RegisterAddress::STEP_CNT_LOW) (5Ah): pedometer step count, bits 7:0.
    StepCntLow,
    RegisterAddress::STEP_CNT_LOW,
    RO,
    readable_register
);

byte_register!(
    /// [`STEP_CNT_MID`](RegisterAddress::STEP_CNT_MID) (5Bh): pedometer step count, bits 15:8.
    StepCntMid,
    RegisterAddress::STEP_CNT_MID,
    RO,
    readable_register
);

byte_register!(
    /// [`STEP_CNT_HIGH`](RegisterAddress::STEP_CNT_HIGH) (5Ch): pedometer step count, bits 23:16.
    StepCntHigh,
    RegisterAddress::STEP_CNT_HIGH,
    RO,
    readable_register
);
