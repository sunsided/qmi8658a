//! Checks register fields and addresses against the datasheet (table 19 and 20).

use qmi8658a_registers::prelude::*;
use qmi8658a_registers::*;

/// Test: power on defaults.
#[test]
fn power_on_defaults() {
    assert_eq!(u8::from(WhoAmI::new()), 0x05);
    assert_eq!(u8::from(Ctrl1::new()), 0x20);
    assert_eq!(u8::from(Ctrl2::new()), 0x00);
    assert_eq!(u8::from(Ctrl3::new()), 0x00);
    assert_eq!(u8::from(Ctrl5::new()), 0x00);
    assert_eq!(u8::from(Ctrl7::new()), 0x00);
    assert_eq!(u8::from(Ctrl8::new()), 0x00);
    assert_eq!(u8::from(Ctrl9::new()), 0x00);
    assert_eq!(u8::from(FifoCtrl::new()), 0x00);
}

/// Test: ctrl1 layout.
#[test]
fn ctrl1_layout() {
    let reg = Ctrl1::new()
        .with_be(false)
        .with_addr_ai(true)
        .with_int2_en(true);
    assert_eq!(u8::from(reg), 0b0101_0000);
    let reg = Ctrl1::from(0b1000_1101);
    assert!(reg.sim() && reg.int1_en() && reg.fifo_int_sel() && reg.sensor_disable());
}

/// Test: sensor configuration layout.
#[test]
fn sensor_configuration_layout() {
    let reg = Ctrl2::new()
        .with_a_fs(AccelFullScale::G8)
        .with_a_odr(AccelOdr::Hz56);
    assert_eq!(u8::from(reg), 0x27);
    let reg = Ctrl3::new()
        .with_g_fs(GyroFullScale::Dps512)
        .with_g_odr(GyroOdr::Hz56)
        .with_g_st(true);
    assert_eq!(u8::from(reg), 0xD7);
    let reg = Ctrl5::new()
        .with_g_lpf_en(true)
        .with_g_lpf_mode(LowPassMode::Percent13_37)
        .with_a_lpf_mode(LowPassMode::Percent3_63);
    assert_eq!(u8::from(reg), 0b0111_0010);
    let reg = Ctrl7::new()
        .with_a_en(true)
        .with_g_en(true)
        .with_drdy_dis(true);
    assert_eq!(u8::from(reg), 0b0010_0011);
    assert!(Ctrl8::from(0x80).ctrl9_handshake_type());
    assert_eq!(
        Ctrl9::new().with_cmd(Ctrl9Command::RequestFifo).into_bits(),
        0x05
    );
}

/// Test: status layout.
#[test]
fn status_layout() {
    let s = StatusInt::from(0x81);
    assert!(s.cmd_done() && s.avail() && !s.locked());
    let s = Status0::from(0x02);
    assert!(s.g_da() && !s.a_da());
    let s = Status1::from(0x22);
    assert!(s.any_motion() && s.tap() && !s.wom());
    let s = FifoStatus::from(0b1001_0011);
    assert!(s.fifo_full() && s.fifo_not_empty() && !s.fifo_wtm());
    assert_eq!(s.fifo_smpl_cnt_msb(), 3);
    let s = TapStatus::from(0b1010_0010);
    assert!(s.tap_polarity());
    assert_eq!((s.tap_axis(), s.tap_num()), (2, 2));
    assert!(CodStatus::from(0x81).x_limit_l_fail());
}

/// Test: addresses.
#[test]
fn addresses() {
    assert_eq!(
        <WhoAmI as hardware_registers::Register<_, _>>::REGISTER_ADDRESS,
        RegisterAddress8::new(0x00)
    );
    assert_eq!(
        *<AxL as hardware_registers::Register<_, _>>::REGISTER_ADDRESS,
        0x35
    );
    assert_eq!(
        *<GzH as hardware_registers::Register<_, _>>::REGISTER_ADDRESS,
        0x40
    );
    assert_eq!(
        *<DqyL as hardware_registers::Register<_, _>>::REGISTER_ADDRESS,
        0x4D
    );
    assert_eq!(
        *<Reset as hardware_registers::Register<_, _>>::REGISTER_ADDRESS,
        0x60
    );
    assert_eq!(Reset::new().with_value(SOFT_RESET_COMMAND).to_bits(), 0xB0);
}
