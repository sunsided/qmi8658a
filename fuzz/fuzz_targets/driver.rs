//! Fuzzes the driver with arbitrary accelerations, angular rates and time steps.
//!
//! Each input picks the motion that the model senses, a full scale for each sensor and a few
//! time steps. The driver must never panic, must identify the model, and must return finite
//! values. The same input also goes through the FIFO decoder as raw data: it must yield only
//! whole frames.

#![no_main]

use core::cell::RefCell;
use libfuzzer_sys::arbitrary::Unstructured;
use libfuzzer_sys::fuzz_target;
use qmi8658a::{AccelFullScale, AccelOdr, FifoFrames, GyroFullScale, GyroOdr, Qmi8658a};
use qmi8658a_sim::{FakeDelay, FakeI2c, Qmi8658aModel};

/// The largest time step of one tick, in microseconds.
const MAX_STEP_US: u32 = 1_000_000;

/// Picks an accelerometer full scale by the two lowest bits of a byte.
fn accel_scale(byte: u8) -> AccelFullScale {
    [
        AccelFullScale::G2,
        AccelFullScale::G4,
        AccelFullScale::G8,
        AccelFullScale::G16,
    ][usize::from(byte & 0b11)]
}

/// Picks a gyroscope full scale by the three lowest bits of a byte.
fn gyro_scale(byte: u8) -> GyroFullScale {
    GyroFullScale::from_bits(byte & 0b111)
}

fuzz_target!(|data: &[u8]| {
    let mut input = Unstructured::new(data);
    let Ok(acceleration) = input.arbitrary::<[i32; 3]>() else {
        return;
    };
    let Ok(rate) = input.arbitrary::<[i32; 3]>() else {
        return;
    };
    let Ok(scales) = input.arbitrary::<[u8; 2]>() else {
        return;
    };
    let Ok(steps) = input.arbitrary::<[u32; 4]>() else {
        return;
    };

    let model = RefCell::new(Qmi8658aModel::new());
    model.borrow_mut().set_acceleration_mg(acceleration);
    model.borrow_mut().set_angular_rate_mdps(rate);
    let mut imu = Qmi8658a::new(FakeI2c::new(&model));
    imu.init(&mut FakeDelay::new(&model)).unwrap();
    assert!(imu.identify().unwrap());

    let (accel_scale, gyro_scale) = (accel_scale(scales[0]), gyro_scale(scales[1]));
    imu.set_accel(accel_scale, AccelOdr::Hz56).unwrap();
    imu.set_gyro(gyro_scale, GyroOdr::Hz56).unwrap();
    imu.set_sensors(true, true).unwrap();

    for step in steps {
        model.borrow_mut().tick(step % MAX_STEP_US);
        let (accel, gyro) = imu.read_motion().unwrap();
        assert!(accel.g().iter().all(|value| value.is_finite()));
        assert!(
            gyro.degrees_per_second()
                .iter()
                .all(|value| value.is_finite())
        );
        assert!(imu.read_temperature().unwrap().celsius().is_finite());
    }

    let frame_len = FifoFrames::frame_len(true, true);
    let frames = FifoFrames::new(input.take_rest(), Some(accel_scale), Some(gyro_scale));
    assert!(frames.count() <= data.len() / frame_len);
});
