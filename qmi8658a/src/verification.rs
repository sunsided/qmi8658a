//! Kani proof harnesses. Built only under `cargo kani`.
//!
//! The bus harnesses run the driver against [`ModelI2c`], a bus whose answers are free
//! (`kani::any()`): every register value, and a bus error on any transfer. A proof therefore
//! covers every device behavior, not one scripted run.

use crate::{
    AccelFullScale, Acceleration, AngularRate, FifoFrames, FifoState, GyroFullScale, Qmi8658a,
    Temperature,
};
use core::hint::black_box;
use embedded_hal::i2c::{ErrorKind, ErrorType, I2c, Operation};

/// A bus that answers every read with free bytes and may fail any transfer.
struct ModelI2c;

impl ErrorType for ModelI2c {
    type Error = ErrorKind;
}

impl I2c for ModelI2c {
    fn transaction(
        &mut self,
        _address: u8,
        operations: &mut [Operation<'_>],
    ) -> Result<(), ErrorKind> {
        if kani::any() {
            return Err(ErrorKind::Other);
        }

        for operation in operations {
            if let Operation::Read(buffer) = operation {
                for byte in buffer.iter_mut() {
                    *byte = kani::any();
                }
            }
        }

        Ok(())
    }
}

/// Every burst decodes into the little-endian words, in register order, for both sensors.
#[kani::proof]
fn decode_matches_little_endian_words() {
    let bytes: [u8; 6] = kani::any();
    let words = [
        i16::from_le_bytes([bytes[0], bytes[1]]),
        i16::from_le_bytes([bytes[2], bytes[3]]),
        i16::from_le_bytes([bytes[4], bytes[5]]),
    ];

    assert_eq!(
        Acceleration::from_bytes(&bytes, AccelFullScale::G8).raw,
        words
    );
    assert_eq!(
        AngularRate::from_bytes(&bytes, GyroFullScale::Dps512).raw,
        words
    );
}

/// The temperature decodes from its two bytes, little-endian.
#[kani::proof]
fn temperature_decodes_little_endian() {
    let bytes: [u8; 2] = kani::any();

    assert_eq!(
        Temperature::from_bytes(bytes).raw,
        i16::from_le_bytes(bytes)
    );
}

/// The FIFO level is twice the 10-bit sample count, and never exceeds the 10-bit range.
#[kani::proof]
fn fifo_level_is_twice_the_sample_count() {
    let bytes: [u8; 2] = kani::any();
    let state = FifoState::from_bytes(bytes);

    let count = u16::from(bytes[0]) | (u16::from(bytes[1] & 0b11) << 8);
    assert_eq!(state.bytes, 2 * count);
    assert!(state.bytes <= 2 * 1023);
}

/// A FIFO of any content yields only whole frames, and no more than the data holds.
#[kani::proof]
#[kani::unwind(6)]
fn fifo_frames_are_whole() {
    let data: [u8; 24] = kani::any();
    let accel = kani::any::<bool>().then_some(AccelFullScale::G8);
    let gyro = kani::any::<bool>().then_some(GyroFullScale::Dps512);

    let frames = FifoFrames::new(&data, accel, gyro).count();

    let frame_len = FifoFrames::frame_len(accel.is_some(), gyro.is_some());
    assert!(frame_len <= 12);
    assert!(frames * frame_len <= data.len());
}

/// Reads of the identity, the outputs and the FIFO state never panic, for any device behavior.
#[kani::proof]
fn reads_never_panic() {
    let mut imu = Qmi8658a::new(ModelI2c);

    black_box(imu.who_am_i());
    black_box(imu.read_acceleration());
    black_box(imu.read_angular_rate());
    black_box(imu.read_motion());
    black_box(imu.read_temperature());
    black_box(imu.fifo_state());
    black_box(imu.status());
}
