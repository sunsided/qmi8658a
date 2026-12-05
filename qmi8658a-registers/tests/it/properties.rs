//! Property tests: the register types convert from any bit pattern, and the field types
//! keep the bits of their field.

use proptest::prelude::*;
use qmi8658a_registers::*;

proptest! {
    /// Every `CTRL1` value round-trips: the register has no reserved bits.
    #[test]
    fn ctrl1_round_trips(bits in any::<u8>()) {
        prop_assert_eq!(u8::from(Ctrl1::from(bits)), bits);
    }

    /// Every full-byte register value round-trips.
    #[test]
    fn byte_registers_round_trip(bits in any::<u8>()) {
        prop_assert_eq!(u8::from(Cal1L::from(bits)), bits);
        prop_assert_eq!(u8::from(FifoWtmTh::from(bits)), bits);
    }

    /// A field type with reserved codes keeps the field bits of any byte.
    #[test]
    fn field_types_keep_their_bits(bits in any::<u8>()) {
        prop_assert_eq!(AccelFullScale::from_bits(bits).into_bits(), bits & 0x7);
        prop_assert_eq!(GyroFullScale::from_bits(bits).into_bits(), bits & 0x7);
        prop_assert_eq!(AccelOdr::from_bits(bits).into_bits(), bits & 0xF);
        prop_assert_eq!(GyroOdr::from_bits(bits).into_bits(), bits & 0xF);
    }
}
