//! Property tests of the sample path: the burst decode against `i16::from_le_bytes`, the FIFO
//! frame decode for every sensor combination, and the model round trip for a range.

use core::cell::RefCell;
use proptest::prelude::*;
use qmi8658a::{
    AccelFullScale, AccelOdr, Acceleration, AngularRate, FifoFrames, FifoState, GyroFullScale,
    Qmi8658a,
};
use qmi8658a_sim::{FakeDelay, FakeI2c, Qmi8658aModel};

/// The largest acceleration of the ±8 g range that the test asks for, in mg.
const LIMIT_MG: i32 = 7_000;

proptest! {
    /// Every burst decodes into the little-endian words in register order.
    #[test]
    fn burst_decodes_little_endian_words(bytes in any::<[u8; 6]>()) {
        let words = [
            i16::from_le_bytes([bytes[0], bytes[1]]),
            i16::from_le_bytes([bytes[2], bytes[3]]),
            i16::from_le_bytes([bytes[4], bytes[5]]),
        ];

        prop_assert_eq!(Acceleration::from_bytes(&bytes, AccelFullScale::G8).raw, words);
        prop_assert_eq!(AngularRate::from_bytes(&bytes, GyroFullScale::Dps512).raw, words);
    }

    /// The FIFO level is twice the 10-bit sample count.
    #[test]
    fn fifo_level_is_twice_the_sample_count(count in any::<u8>(), status in any::<u8>()) {
        let state = FifoState::from_bytes([count, status]);
        let words = u16::from(count) | (u16::from(status & 0b11) << 8_i32);

        prop_assert_eq!(state.bytes, words.saturating_mul(2));
    }

    /// The decoder yields one frame for each whole frame in the data and ignores the rest.
    #[test]
    fn fifo_yields_whole_frames(data in prop::collection::vec(any::<u8>(), 0..64), accel in any::<bool>(), gyro in any::<bool>()) {
        let accel_scale = accel.then_some(AccelFullScale::G8);
        let gyro_scale = gyro.then_some(GyroFullScale::Dps512);
        let frames = FifoFrames::new(&data, accel_scale, gyro_scale);
        let frame_len = FifoFrames::frame_len(accel, gyro);
        let expected = data.len().checked_div(frame_len).unwrap_or_default();

        prop_assert_eq!(frames.count(), expected);
    }

    /// A frame holds the words of its sensors, accelerometer first.
    #[test]
    fn fifo_frame_decodes_both_sensors(bytes in any::<[u8; 12]>()) {
        let mut frames = FifoFrames::new(&bytes, Some(AccelFullScale::G8), Some(GyroFullScale::Dps512));
        let frame = frames.next().unwrap();

        prop_assert_eq!(frame.acceleration.unwrap().raw[0], i16::from_le_bytes([bytes[0], bytes[1]]));
        prop_assert_eq!(frame.angular_rate.unwrap().raw[2], i16::from_le_bytes([bytes[10], bytes[11]]));
        prop_assert!(frames.next().is_none());
    }

    /// An acceleration inside the range reads back within one LSB.
    #[test]
    fn acceleration_reads_back_within_one_lsb(x in -LIMIT_MG..=LIMIT_MG, y in -LIMIT_MG..=LIMIT_MG, z in -LIMIT_MG..=LIMIT_MG) {
        let model = RefCell::new(Qmi8658aModel::new());
        let mut imu = Qmi8658a::new(FakeI2c::new(&model));
        imu.init(&mut FakeDelay::new(&model)).unwrap();
        imu.set_accel(AccelFullScale::G8, AccelOdr::Hz897).unwrap();
        imu.set_sensors(true, false).unwrap();
        model.borrow_mut().set_acceleration_mg([x, y, z]);
        model.borrow_mut().tick(2_000);

        let g = imu.read_acceleration().unwrap().g();
        for (read, set) in g.into_iter().zip([x, y, z]) {
            let expected = f32::from(i16::try_from(set).unwrap()) / 1000.0;
            prop_assert!((read - expected).abs() <= 1.0 / 4096.0 + f32::EPSILON);
        }
    }
}
