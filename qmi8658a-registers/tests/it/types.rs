//! Checks the field types against the datasheet.

use qmi8658a_registers::*;

/// Test: roundtrips.
#[test]
fn roundtrips() {
    for bits in 0..=u8::MAX {
        assert_eq!(AccelFullScale::from_bits(bits).into_bits(), bits & 0x7);
        assert_eq!(GyroFullScale::from_bits(bits).into_bits(), bits & 0x7);
        assert_eq!(AccelOdr::from_bits(bits).into_bits(), bits & 0xF);
        assert_eq!(GyroOdr::from_bits(bits).into_bits(), bits & 0xF);
        assert_eq!(LowPassMode::from_bits(bits).into_bits(), bits & 0x3);
        assert_eq!(FifoSize::from_bits(bits).into_bits(), bits & 0x3);
        assert_eq!(FifoMode::from_bits(bits).into_bits(), bits & 0x3);
        assert_eq!(Ctrl9Command::from_bits(bits).into_bits(), bits);
    }
}

/// Test: sensitivities.
#[test]
fn sensitivities() {
    assert_eq!(AccelFullScale::G8.lsb_per_g(), 4096.0);
    assert_eq!(AccelFullScale::Reserved(4).lsb_per_g(), 16384.0);
    assert_eq!(GyroFullScale::Dps16.lsb_per_dps(), 2048.0);
    assert_eq!(GyroFullScale::Dps512.lsb_per_dps(), 64.0);
    assert_eq!(GyroFullScale::Dps2048.lsb_per_dps(), 16.0);
}

/// Test: rates.
#[test]
fn rates() {
    assert_eq!(AccelOdr::Hz56.hz(true), Some(56.05));
    assert_eq!(AccelOdr::Hz56.hz(false), Some(62.5));
    assert_eq!(AccelOdr::Hz7174.hz(false), None);
    assert_eq!(AccelOdr::LowPowerHz3.hz(true), None);
    assert_eq!(AccelOdr::Reserved(9).hz(true), None);
    assert!(AccelOdr::LowPowerHz21.is_low_power() && !AccelOdr::Hz28.is_low_power());
    assert_eq!(GyroOdr::Hz28.hz(), Some(28.025));
    assert_eq!(GyroOdr::Reserved(12).hz(), None);
}
