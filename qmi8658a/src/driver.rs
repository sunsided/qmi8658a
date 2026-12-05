//! The driver body, shared by the blocking and the async driver.
//!
//! [`define_driver!`] expands once with plain functions on [`Interface`](crate::Interface)
//! and once with `async` functions on [`AsyncInterface`](crate::AsyncInterface), inserting
//! `.await` after every bus access. All decoding lives in plain functions outside the macro.

use qmi8658a_registers::{
    AccelFullScale, Ctrl2, Ctrl3, GyroFullScale, RegisterAddress, SOFT_RESET_COMMAND,
};

/// The number of 1 ms polls [`reset`](crate::Qmi8658a::reset) waits for the reset status
/// after the turn-on time.
pub const RESET_POLLS: u32 = 10;

/// The time [`ctrl9_command`](crate::Qmi8658a::ctrl9_command) waits for each half of the
/// handshake in the typed command methods, in milliseconds.
///
/// The datasheet gives no command duration except about 1.5 s for calibration-on-demand
/// (14.2), which uses [`COD_TIMEOUT_MS`] instead.
pub const CTRL9_TIMEOUT_MS: u32 = 100;

/// The time [`calibrate_gyro`](crate::Qmi8658a::calibrate_gyro) waits for
/// calibration-on-demand, in milliseconds (datasheet 14.2: about 1.5 s).
pub const COD_TIMEOUT_MS: u32 = 3_000;

/// The CAL registers of a host delta offset command: X, Y, Z in `CAL1` to `CAL3`.
pub(crate) fn delta_cal(delta: [i16; 3]) -> [u8; 8] {
    let [x, y, z] = delta.map(i16::to_le_bytes);
    [x[0], x[1], y[0], y[1], z[0], z[1], 0, 0]
}

/// An error of an operation that waits for or checks the device.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E> {
    /// A bus error.
    Bus(E),
    /// The device did not finish in time.
    Timeout,
    /// `WHO_AM_I` read this value instead of
    /// [`QMI8658A_WHO_AM_I`](crate::QMI8658A_WHO_AM_I).
    WrongIdentity(u8),
}

impl<E> From<E> for Error<E> {
    fn from(error: E) -> Self {
        Self::Bus(error)
    }
}

/// The full scales the driver uses to convert samples, if known.
#[derive(Debug, Copy, Clone, Default, PartialEq, Eq)]
pub(crate) struct Scales {
    /// The full scale of the accelerometer.
    pub accel: Option<AccelFullScale>,
    /// The full scale of the gyroscope.
    pub gyro: Option<GyroFullScale>,
}

impl Scales {
    /// The full scales after a reset.
    pub const RESET: Self = Self {
        accel: Some(AccelFullScale::G2),
        gyro: Some(GyroFullScale::Dps16),
    };

    /// Updates the tracked full scales after writing `value` to `address`.
    pub fn track(&mut self, address: u8, value: u8) {
        if address == RegisterAddress::CTRL2.addr() {
            self.accel = Some(Ctrl2::from(value).a_fs());
        } else if address == RegisterAddress::CTRL3.addr() {
            self.gyro = Some(Ctrl3::from(value).g_fs());
        } else if address == RegisterAddress::RESET.addr() && value == SOFT_RESET_COMMAND {
            *self = Self::RESET;
        }
    }
}

/// Defines the driver struct and its methods.
///
/// `$iface` is the interface trait, `$delay` the delay trait, `$($async)?` is empty or
/// `async`, and `$($await)*` is empty or `.await`.
macro_rules! define_driver {
    ($iface:path, $delay:path, [$($async:tt)?], [$($await:tt)*]) => {
        use $crate::driver::{Error, Scales, COD_TIMEOUT_MS, CTRL9_TIMEOUT_MS, RESET_POLLS};
        use $crate::interface::{I2cInterface, SpiInterface};
        use $crate::{Acceleration, AngularRate, FifoFrames, FifoState, Temperature};
        use qmi8658a_registers::prelude::*;
        use qmi8658a_registers::*;

        /// QMI8658A driver.
        ///
        /// Call [`init`](Self::init) first: burst reads of the output registers need the
        /// interface configuration it writes.
        #[derive(Debug)]
        pub struct Qmi8658a<IFACE> {
            iface: IFACE,
            scales: Scales,
        }

        impl<I2C> Qmi8658a<I2cInterface<I2C>> {
            /// Creates a driver for a device on I²C at [`DEFAULT_DEVICE_ADDRESS`] (`SA0` high
            /// or unconnected). Performs no bus access.
            pub fn new(i2c: I2C) -> Self {
                Self::from_interface(I2cInterface::new(i2c))
            }

            /// Creates a driver for a device on I²C at the specified 7-bit address, such as
            /// [`ALTERNATIVE_DEVICE_ADDRESS`] (`SA0` low). Performs no bus access.
            pub fn with_address(i2c: I2C, address: u8) -> Self {
                Self::from_interface(I2cInterface::with_address(i2c, address))
            }

            /// Consumes the driver and returns the I²C bus.
            pub fn release(self) -> I2C {
                self.iface.release()
            }
        }

        impl<SPI> Qmi8658a<SpiInterface<SPI>> {
            /// Creates a driver for a device on SPI. Performs no bus access.
            pub fn new_spi(spi: SPI) -> Self {
                Self::from_interface(SpiInterface::new(spi))
            }

            /// Consumes the driver and returns the SPI device.
            pub fn release(self) -> SPI {
                self.iface.release()
            }
        }

        impl<IFACE> Qmi8658a<IFACE> {
            /// Creates a driver on the specified interface. Performs no bus access.
            pub fn from_interface(iface: IFACE) -> Self {
                Self {
                    iface,
                    scales: Scales::default(),
                }
            }

            /// Consumes the driver and returns the interface.
            pub fn into_interface(self) -> IFACE {
                self.iface
            }
        }

        impl<IFACE> Qmi8658a<IFACE>
        where
            IFACE: $iface,
        {
            // --- identification and reset ----------------------------------------------------

            /// Reads the `WHO_AM_I` register.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn who_am_i(&mut self) -> Result<u8, IFACE::Error> {
                Ok(self.read_register::<WhoAmI>() $($await)* ?.ident())
            }

            /// Checks whether `WHO_AM_I` matches [`QMI8658A_WHO_AM_I`].
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn identify(&mut self) -> Result<bool, IFACE::Error> {
                Ok(self.who_am_i() $($await)* ? == QMI8658A_WHO_AM_I)
            }

            /// Reads the `REVISION_ID` register.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn revision_id(&mut self) -> Result<u8, IFACE::Error> {
                Ok(self.read_register::<RevisionId>() $($await)* ?.value())
            }

            /// Checks the identity, resets the device and configures the interface.
            ///
            /// Afterwards both sensors are off; enable them with [`Self::set_sensors`].
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn init<D: $delay>(&mut self, delay: &mut D) -> Result<(), Error<IFACE::Error>> {
                let id = self.who_am_i() $($await)* ?;
                if id != QMI8658A_WHO_AM_I {
                    return Err(Error::WrongIdentity(id));
                }

                self.reset(delay) $($await)* ?;
                self.configure_interface() $($await)* ?;
                Ok(())
            }

            /// Soft-resets the device and waits until the reset status reads
            /// [`RESET_DONE`].
            ///
            /// Waits [`TURN_ON_TIME_MS`] first, then polls up to [`RESET_POLLS`] times.
            /// The reset restores the interface defaults (no auto-increment, big-endian), so
            /// call [`Self::configure_interface`] afterwards, or use [`Self::init`].
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn reset<D: $delay>(&mut self, delay: &mut D) -> Result<(), Error<IFACE::Error>> {
                self.write_register(Reset::new().with_value(SOFT_RESET_COMMAND)) $($await)* ?;
                delay.delay_ms(TURN_ON_TIME_MS) $($await)*;
                for _ in 0..RESET_POLLS {
                    if self.read_register::<DqyL>() $($await)* ?.value() == RESET_DONE {
                        return Ok(());
                    }

                    delay.delay_ms(1) $($await)*;
                }

                Err(Error::Timeout)
            }

            /// Enables register address auto-increment and little-endian output, which the
            /// burst reads of this driver need, and signals CTRL9 completion on
            /// `STATUSINT.CmdDone` only (`CTRL8.bit7`), so that INT1 stays free.
            /// Keeps the other `CTRL1` and `CTRL8` bits.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn configure_interface(&mut self) -> Result<(), IFACE::Error> {
                self.modify_register(|r: Ctrl1| r.with_addr_ai(true).with_be(false)) $($await)* ?;
                self.modify_register(|r: Ctrl8| r.with_ctrl9_handshake_type(true)) $($await)*
            }

            // --- CTRL9 host commands ---------------------------------------------------------

            /// Runs a CTRL9 host command (datasheet 5.10): writes `CTRL9`, waits for
            /// `STATUSINT.CmdDone`, acknowledges with [`Ctrl9Command::Ack`] and waits for
            /// `CmdDone` to clear. Polls every millisecond, for at most `timeout_ms` per wait.
            ///
            /// Commands that take parameters read them from the CAL registers; write those
            /// first. Needs [`Self::configure_interface`] (done by [`Self::init`]).
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn ctrl9_command<D: $delay>(&mut self, command: Ctrl9Command, delay: &mut D, timeout_ms: u32) -> Result<(), Error<IFACE::Error>> {
                self.write_register(Ctrl9::new().with_cmd(command)) $($await)* ?;
                self.wait_cmd_done(true, delay, timeout_ms) $($await)* ?;
                self.write_register(Ctrl9::new().with_cmd(Ctrl9Command::Ack)) $($await)* ?;
                self.wait_cmd_done(false, delay, timeout_ms) $($await)*
            }

            $($async)? fn wait_cmd_done<D: $delay>(&mut self, done: bool, delay: &mut D, timeout_ms: u32) -> Result<(), Error<IFACE::Error>> {
                for _ in 0..=timeout_ms {
                    if self.status_int() $($await)* ?.cmd_done() == done {
                        return Ok(());
                    }

                    delay.delay_ms(1) $($await)*;
                }

                Err(Error::Timeout)
            }

            /// Writes the eight CAL registers, `CAL1_L` to `CAL4_H`, in one burst.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn write_cal(&mut self, cal: [u8; 8]) -> Result<(), IFACE::Error> {
                self.iface.write(qmi8658a_registers::RegisterAddress::CAL1_L.addr(), &cal) $($await)*
            }

            /// Writes the CAL registers and runs a CTRL9 command with [`CTRL9_TIMEOUT_MS`].
            $($async)? fn cal_command<D: $delay>(&mut self, cal: [u8; 8], command: Ctrl9Command, delay: &mut D) -> Result<(), Error<IFACE::Error>> {
                self.write_cal(cal) $($await)* ?;
                self.ctrl9_command(command, delay, CTRL9_TIMEOUT_MS) $($await)*
            }

            // --- FIFO ------------------------------------------------------------------------

            /// Configures the FIFO: mode, size and watermark (in samples; `0` disables the
            /// watermark, and it should not exceed the size). Leaves read mode.
            ///
            /// With both sensors enabled, the datasheet requires the same ODR for both (8.2).
            /// Outside bypass mode, the data-ready pulse is off (6.2).
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn set_fifo(&mut self, mode: FifoMode, size: FifoSize, watermark: u8) -> Result<(), IFACE::Error> {
                self.write_register(FifoWtmTh::new().with_value(watermark)) $($await)* ?;
                self.write_register(FifoCtrl::new().with_fifo_mode(mode).with_fifo_size(size)) $($await)*
            }

            /// Routes the FIFO watermark interrupt to INT1 (`true`) or INT2 (`false`, the default).
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn set_fifo_interrupt_pin(&mut self, int1: bool) -> Result<(), IFACE::Error> {
                self.modify_register(|r: Ctrl1| r.with_fifo_int_sel(int1)) $($await)*
            }

            /// Reads the FIFO status and fill level.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn fifo_state(&mut self) -> Result<FifoState, IFACE::Error> {
                let mut bytes = [0; 2];
                self.iface.read(qmi8658a_registers::RegisterAddress::FIFO_SMPL_CNT.addr(), &mut bytes) $($await)* ?;
                Ok(FifoState::from_bytes(bytes))
            }

            /// Empties the FIFO and clears its flags (`CTRL_CMD_RST_FIFO`).
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn reset_fifo<D: $delay>(&mut self, delay: &mut D) -> Result<(), Error<IFACE::Error>> {
                self.ctrl9_command(Ctrl9Command::ResetFifo, delay, CTRL9_TIMEOUT_MS) $($await)*
            }

            /// Enters FIFO read mode (`CTRL_CMD_REQ_FIFO`). New samples are dropped until
            /// read mode ends; [`Self::read_fifo`] does both.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn request_fifo<D: $delay>(&mut self, delay: &mut D) -> Result<(), Error<IFACE::Error>> {
                self.ctrl9_command(Ctrl9Command::RequestFifo, delay, CTRL9_TIMEOUT_MS) $($await)*
            }

            /// Drains whole samples from the FIFO into `buffer` and returns the number of bytes
            /// read. Decode them with [`Self::fifo_frames`]. With both sensors disabled, the
            /// frame size is unknown, so nothing is drained and the result is 0.
            ///
            /// Follows datasheet 8.8: reads the fill level, enters read mode, reads
            /// `FIFO_DATA` in one burst, and leaves read mode. Address auto-increment is off
            /// during the burst, so that it stays on `FIFO_DATA` (16.1), and is restored
            /// afterwards, also on error.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn read_fifo<D: $delay>(&mut self, buffer: &mut [u8], delay: &mut D) -> Result<usize, Error<IFACE::Error>> {
                let ctrl7 = self.read_register::<Ctrl7>() $($await)* ?;
                let frame = FifoFrames::frame_len(ctrl7.a_en(), ctrl7.g_en());
                let level = usize::from(self.fifo_state() $($await)* ?.bytes);
                let len = level.min(buffer.len()).checked_div(frame).unwrap_or(0).saturating_mul(frame);
                let Some(window) = buffer.get_mut(..len).filter(|window| !window.is_empty()) else {
                    return Ok(0);
                };

                self.request_fifo(delay) $($await)* ?;
                let ctrl1 = match self.read_register::<Ctrl1>() $($await)* {
                    Ok(ctrl1) => ctrl1,
                    Err(e) => {
                        // Leave read mode even though the drain never started. The read error is
                        // the one to report, so a failure to leave read mode is dropped.
                        drop(self.modify_register(|r: FifoCtrl| r.with_fifo_rd_mode(false)) $($await)*);
                        return Err(e.into());
                    }
                };
                let result = match self.write_register(ctrl1.with_addr_ai(false)) $($await)* {
                    Ok(()) => self.iface.read(qmi8658a_registers::RegisterAddress::FIFO_DATA.addr(), window) $($await)*,
                    Err(e) => Err(e),
                };

                let restore = self.write_register(ctrl1) $($await)*;
                let leave = self.modify_register(|r: FifoCtrl| r.with_fifo_rd_mode(false)) $($await)*;
                result?;
                restore?;
                leave?;
                Ok(len)
            }

            /// Decodes FIFO data read by [`Self::read_fifo`], with the enabled sensors and
            /// full scales. Reads `CTRL7`.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn fifo_frames<'a>(&mut self, data: &'a [u8]) -> Result<FifoFrames<'a>, IFACE::Error> {
                let ctrl7 = self.read_register::<Ctrl7>() $($await)* ?;
                let accel = if ctrl7.a_en() { Some(self.accel_full_scale() $($await)* ?) } else { None };
                let gyro = if ctrl7.g_en() { Some(self.gyro_full_scale() $($await)* ?) } else { None };
                Ok(FifoFrames::new(data, accel, gyro))
            }

            // --- accelerometer and gyroscope configuration -----------------------------------

            /// Sets the accelerometer full scale and output data rate.
            ///
            /// Low-power rates ([`AccelOdr::is_low_power`]) need the gyroscope disabled.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn set_accel(&mut self, scale: AccelFullScale, odr: AccelOdr) -> Result<(), IFACE::Error> {
                self.modify_register(|r: Ctrl2| r.with_a_fs(scale).with_a_odr(odr)) $($await)*
            }

            /// Sets the gyroscope full scale and output data rate.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn set_gyro(&mut self, scale: GyroFullScale, odr: GyroOdr) -> Result<(), IFACE::Error> {
                self.modify_register(|r: Ctrl3| r.with_g_fs(scale).with_g_odr(odr)) $($await)*
            }

            /// Enables or disables the accelerometer and the gyroscope.
            ///
            /// The first data arrives after the turn-on time: 3 ms plus 3/ODR for the
            /// accelerometer, 150 ms plus 3/ODR for the gyroscope (datasheet tables 7 and 8).
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn set_sensors(&mut self, accel: bool, gyro: bool) -> Result<(), IFACE::Error> {
                self.modify_register(|r: Ctrl7| r.with_a_en(accel).with_g_en(gyro)) $($await)*
            }

            /// Returns the accelerometer full scale. Reads `CTRL2` only if the driver does not know it.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn accel_full_scale(&mut self) -> Result<AccelFullScale, IFACE::Error> {
                match self.scales.accel {
                    Some(scale) => Ok(scale),
                    None => {
                        let scale = self.read_register::<Ctrl2>() $($await)* ?.a_fs();
                        self.scales.accel = Some(scale);
                        Ok(scale)
                    }
                }
            }

            /// Returns the gyroscope full scale. Reads `CTRL3` only if the driver does not know it.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn gyro_full_scale(&mut self) -> Result<GyroFullScale, IFACE::Error> {
                match self.scales.gyro {
                    Some(scale) => Ok(scale),
                    None => {
                        let scale = self.read_register::<Ctrl3>() $($await)* ?.g_fs();
                        self.scales.gyro = Some(scale);
                        Ok(scale)
                    }
                }
            }

            // --- interrupts ------------------------------------------------------------------

            /// Enables the INT1 and INT2 outputs (push-pull). Disabled outputs are high-Z.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn set_interrupt_outputs(&mut self, int1: bool, int2: bool) -> Result<(), IFACE::Error> {
                self.modify_register(|r: Ctrl1| r.with_int1_en(int1).with_int2_en(int2)) $($await)*
            }

            /// Drives the data-ready pulse (DRDY) on INT2 (the power-on default), or blocks it.
            ///
            /// DRDY needs the FIFO in bypass mode (the default) and the INT2 output enabled
            /// with [`Self::set_interrupt_outputs`]. Its rising edge marks new data.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn set_data_ready_interrupt(&mut self, enabled: bool) -> Result<(), IFACE::Error> {
                self.modify_register(|r: Ctrl7| r.with_drdy_dis(!enabled)) $($await)*
            }

            // --- output data -----------------------------------------------------------------

            /// Reads `STATUS0`: new accelerometer and gyroscope data.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn status(&mut self) -> Result<Status0, IFACE::Error> {
                self.read_register() $($await)*
            }

            /// Reads `STATUSINT`. Outside `SyncSample` mode, bits 0 and 1 mirror INT2 and INT1.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn status_int(&mut self) -> Result<StatusInt, IFACE::Error> {
                self.read_register() $($await)*
            }

            /// Reads the accelerometer outputs in one burst.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn read_acceleration(&mut self) -> Result<Acceleration, IFACE::Error> {
                let scale = self.accel_full_scale() $($await)* ?;
                let mut bytes = [0; 6];
                self.iface.read(qmi8658a_registers::RegisterAddress::AX_L.addr(), &mut bytes) $($await)* ?;
                Ok(Acceleration::from_bytes(&bytes, scale))
            }

            /// Reads the gyroscope outputs in one burst.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn read_angular_rate(&mut self) -> Result<AngularRate, IFACE::Error> {
                let scale = self.gyro_full_scale() $($await)* ?;
                let mut bytes = [0; 6];
                self.iface.read(qmi8658a_registers::RegisterAddress::GX_L.addr(), &mut bytes) $($await)* ?;
                Ok(AngularRate::from_bytes(&bytes, scale))
            }

            /// Reads the accelerometer and gyroscope outputs in one burst, so that both come
            /// from the same sample.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn read_motion(&mut self) -> Result<(Acceleration, AngularRate), IFACE::Error> {
                let accel = self.accel_full_scale() $($await)* ?;
                let gyro = self.gyro_full_scale() $($await)* ?;
                let mut bytes = [0_u8; 12];
                self.iface.read(qmi8658a_registers::RegisterAddress::AX_L.addr(), &mut bytes) $($await)* ?;
                let [a0, a1, a2, a3, a4, a5, g0, g1, g2, g3, g4, g5] = bytes;
                Ok((
                    Acceleration::from_bytes(&[a0, a1, a2, a3, a4, a5], accel),
                    AngularRate::from_bytes(&[g0, g1, g2, g3, g4, g5], gyro),
                ))
            }

            /// Reads the temperature.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn read_temperature(&mut self) -> Result<Temperature, IFACE::Error> {
                let mut bytes = [0; 2];
                self.iface.read(qmi8658a_registers::RegisterAddress::TEMP_L.addr(), &mut bytes) $($await)* ?;
                Ok(Temperature::from_bytes(bytes))
            }

            // --- motion engines --------------------------------------------------------------

            /// Disables both sensors, sends parameter sets with a CTRL9 command, and restores
            /// `CTRL7`, also on error. The datasheet asks for disabled sensors (9.4, 10.3, 11.2).
            $($async)? fn configure_engine<D: $delay>(&mut self, command: Ctrl9Command, sets: [[u8; 8]; 2], delay: &mut D) -> Result<(), Error<IFACE::Error>> {
                let ctrl7 = self.read_register::<Ctrl7>() $($await)* ?;
                self.write_register(ctrl7.with_a_en(false).with_g_en(false)) $($await)* ?;
                let mut result = Ok(());
                for cal in sets {
                    result = self.cal_command(cal, command, delay) $($await)*;
                    if result.is_err() {
                        break;
                    }
                }

                let restore = self.write_register(ctrl7) $($await)*;
                result?;
                Ok(restore?)
            }

            /// Configures any-, no- and significant-motion detection (datasheet 9.4).
            /// Disables the sensors meanwhile and restores them afterwards.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn configure_motion<D: $delay>(&mut self, config: &$crate::MotionConfig, delay: &mut D) -> Result<(), Error<IFACE::Error>> {
                self.configure_engine(Ctrl9Command::ConfigureMotion, config.cal(), delay) $($await)*
            }

            /// Configures tap detection (datasheet 10.3). Disables the sensors meanwhile and
            /// restores them afterwards.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn configure_tap<D: $delay>(&mut self, config: &$crate::TapConfig, delay: &mut D) -> Result<(), Error<IFACE::Error>> {
                self.configure_engine(Ctrl9Command::ConfigureTap, config.cal(), delay) $($await)*
            }

            /// Configures the pedometer (datasheet 11.2). Disables the sensors meanwhile and
            /// restores them afterwards.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn configure_pedometer<D: $delay>(&mut self, config: &$crate::PedometerConfig, delay: &mut D) -> Result<(), Error<IFACE::Error>> {
                self.configure_engine(Ctrl9Command::ConfigurePedometer, config.cal(), delay) $($await)*
            }

            /// Enables or disables the any-, no- and significant-motion engines (`CTRL8`).
            /// They run while the accelerometer is enabled, at its ODR.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn set_motion_detection(&mut self, any: bool, no: bool, significant: bool) -> Result<(), IFACE::Error> {
                self.modify_register(|r: Ctrl8| r.with_any_motion_en(any).with_no_motion_en(no).with_sig_motion_en(significant)) $($await)*
            }

            /// Enables or disables the tap engine (`CTRL8`).
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn set_tap_detection(&mut self, enabled: bool) -> Result<(), IFACE::Error> {
                self.modify_register(|r: Ctrl8| r.with_tap_en(enabled)) $($await)*
            }

            /// Enables or disables the pedometer (`CTRL8`). Enabling it resets the step count
            /// (datasheet 11.6).
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn set_pedometer(&mut self, enabled: bool) -> Result<(), IFACE::Error> {
                self.modify_register(|r: Ctrl8| r.with_pedo_en(enabled)) $($await)*
            }

            /// Routes the activity interrupts (any-, no-, significant-motion, tap, pedometer)
            /// to INT1 (`true`) or INT2 (`false`, the default). Enable the pin with
            /// [`Self::set_interrupt_outputs`].
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn set_activity_interrupt_pin(&mut self, int1: bool) -> Result<(), IFACE::Error> {
                self.modify_register(|r: Ctrl8| r.with_activity_int_sel(int1)) $($await)*
            }

            /// Reads `STATUS1`: the motion, tap, pedometer and Wake on Motion events.
            ///
            /// Reading clears the `WoM` event and resets the `WoM` interrupt line (datasheet 12.4).
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn motion_status(&mut self) -> Result<Status1, IFACE::Error> {
                self.read_register() $($await)*
            }

            /// Reads the axis, direction and number of the last tap.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn tap_status(&mut self) -> Result<TapStatus, IFACE::Error> {
                self.read_register() $($await)*
            }

            /// Reads the 24-bit step count. It advances every `sig_count` steps.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn step_count(&mut self) -> Result<u32, IFACE::Error> {
                let mut bytes = [0; 4];
                self.iface.read(qmi8658a_registers::RegisterAddress::STEP_CNT_LOW.addr(), &mut bytes[..3]) $($await)* ?;
                Ok(u32::from_le_bytes(bytes))
            }

            /// Resets the step count (`CTRL_CMD_RESET_PEDOMETER`).
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn reset_step_count<D: $delay>(&mut self, delay: &mut D) -> Result<(), Error<IFACE::Error>> {
                self.ctrl9_command(Ctrl9Command::ResetPedometer, delay, CTRL9_TIMEOUT_MS) $($await)*
            }

            /// Enters Wake on Motion mode (datasheet 12.5): disables the sensors, sets the
            /// accelerometer range and ODR, sends the `WoM` settings and enables the
            /// accelerometer. The gyroscope stays off.
            ///
            /// Enable the selected interrupt pin with [`Self::set_interrupt_outputs`]. The
            /// sensor outputs no data in `WoM` mode (12.1); low-power ODRs suit it.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn enable_wake_on_motion<D: $delay>(&mut self, scale: AccelFullScale, odr: AccelOdr, config: &$crate::WomConfig, delay: &mut D) -> Result<(), Error<IFACE::Error>> {
                self.set_sensors(false, false) $($await)* ?;
                self.set_accel(scale, odr) $($await)* ?;
                self.cal_command(config.cal(), Ctrl9Command::WriteWomSetting, delay) $($await)* ?;
                Ok(self.set_sensors(true, false) $($await)* ?)
            }

            /// Leaves Wake on Motion mode (datasheet 12.6): disables the sensors and sends a
            /// zero threshold. The interrupt pins return to their normal function.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn disable_wake_on_motion<D: $delay>(&mut self, delay: &mut D) -> Result<(), Error<IFACE::Error>> {
                self.set_sensors(false, false) $($await)* ?;
                self.cal_command([0; 8], Ctrl9Command::WriteWomSetting, delay) $($await)*
            }

            // --- self-test -------------------------------------------------------------------

            /// Runs the accelerometer self-test (datasheet 15.1) and restores `CTRL1` and
            /// `CTRL7` afterwards, also on error. Uses the configured accelerometer ODR; the
            /// test takes about 25 ODRs.
            ///
            /// The sensors are off during the test. The INT2 output is enabled while the test
            /// runs, because the device signals completion on INT2 and `STATUSINT.bit0`.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn self_test_accel<D: $delay>(&mut self, delay: &mut D) -> Result<$crate::AccelSelfTest, Error<IFACE::Error>> {
                let raw = self.self_test(false, delay) $($await)* ?;
                Ok($crate::AccelSelfTest { raw })
            }

            /// Runs the gyroscope self-test (datasheet 15.2) and restores `CTRL1` and `CTRL7`
            /// afterwards, also on error. Takes about 400 ms.
            ///
            /// The sensors are off during the test. The INT2 output is enabled while the test
            /// runs, because the device signals completion on INT2 and `STATUSINT.bit0`.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn self_test_gyro<D: $delay>(&mut self, delay: &mut D) -> Result<$crate::GyroSelfTest, Error<IFACE::Error>> {
                let raw = self.self_test(true, delay) $($await)* ?;
                Ok($crate::GyroSelfTest { raw })
            }

            $($async)? fn self_test<D: $delay>(&mut self, gyro: bool, delay: &mut D) -> Result<[i16; 3], Error<IFACE::Error>> {
                let ctrl1 = self.read_register::<Ctrl1>() $($await)* ?;
                let ctrl7 = self.read_register::<Ctrl7>() $($await)* ?;
                self.write_register(Ctrl7::new()) $($await)* ?;
                self.write_register(ctrl1.with_int2_en(true)) $($await)* ?;
                let result = self.run_self_test(gyro, delay) $($await)*;

                // Restore, even if the test failed.
                let stop = self.set_self_test_bit(gyro, false) $($await)*;
                let restore1 = self.write_register(ctrl1) $($await)*;
                let restore7 = self.write_register(ctrl7) $($await)*;
                let raw = result?;
                stop?;
                restore1?;
                restore7?;
                Ok(raw)
            }

            $($async)? fn run_self_test<D: $delay>(&mut self, gyro: bool, delay: &mut D) -> Result<[i16; 3], Error<IFACE::Error>> {
                self.set_self_test_bit(gyro, true) $($await)* ?;
                self.wait_self_test(true, delay) $($await)* ?;
                self.set_self_test_bit(gyro, false) $($await)* ?;
                self.wait_self_test(false, delay) $($await)* ?;
                let mut bytes = [0; 6];
                self.iface.read(qmi8658a_registers::RegisterAddress::DVX_L.addr(), &mut bytes) $($await)* ?;
                Ok($crate::data::i16x3(bytes))
            }

            $($async)? fn set_self_test_bit(&mut self, gyro: bool, enabled: bool) -> Result<(), IFACE::Error> {
                if gyro {
                    self.modify_register(|r: Ctrl3| r.with_g_st(enabled)) $($await)*
                } else {
                    self.modify_register(|r: Ctrl2| r.with_a_st(enabled)) $($await)*
                }
            }

            /// Waits until `STATUSINT.bit0` (the INT2 level) reads `level`.
            $($async)? fn wait_self_test<D: $delay>(&mut self, level: bool, delay: &mut D) -> Result<(), Error<IFACE::Error>> {
                for _ in 0..=$crate::SELF_TEST_TIMEOUT_MS {
                    if self.status_int() $($await)* ?.avail() == level {
                        return Ok(());
                    }

                    delay.delay_ms(1) $($await)*;
                }

                Err(Error::Timeout)
            }

            // --- calibration -----------------------------------------------------------------

            /// Runs gyroscope calibration-on-demand (datasheet 14.2) and returns `COD_STATUS`:
            /// `0` on success. Disables the sensors meanwhile and restores `CTRL7` afterwards.
            /// Takes about 1.5 s; keep the device still.
            ///
            /// The new X and Y gains apply until the next reset; read them with
            /// [`Self::gyro_gains`] to restore them later with [`Self::apply_gyro_gains`].
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn calibrate_gyro<D: $delay>(&mut self, delay: &mut D) -> Result<CodStatus, Error<IFACE::Error>> {
                let ctrl7 = self.read_register::<Ctrl7>() $($await)* ?;
                self.write_register(ctrl7.with_a_en(false).with_g_en(false)) $($await)* ?;
                let result = self.ctrl9_command(Ctrl9Command::OnDemandCalibration, delay, COD_TIMEOUT_MS) $($await)*;
                let restore = self.write_register(ctrl7) $($await)*;
                result?;
                restore?;
                Ok(self.read_register::<CodStatus>() $($await)* ?)
            }

            /// Reads the gyroscope X, Y and Z gains from `dVX_L` to `dVZ_H`. Valid right after
            /// a successful [`Self::calibrate_gyro`] (datasheet 14.4).
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn gyro_gains(&mut self) -> Result<[u16; 3], IFACE::Error> {
                let mut bytes = [0; 6];
                self.iface.read(qmi8658a_registers::RegisterAddress::DVX_L.addr(), &mut bytes) $($await)* ?;
                Ok($crate::data::i16x3(bytes).map(|v| u16::from_ne_bytes(v.to_ne_bytes())))
            }

            /// Restores gyroscope gains saved after calibration-on-demand
            /// (`CTRL_CMD_APPLY_GYRO_GAINS`, datasheet 14.4). Disables the sensors meanwhile
            /// and restores `CTRL7` afterwards.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn apply_gyro_gains<D: $delay>(&mut self, gains: [u16; 3], delay: &mut D) -> Result<(), Error<IFACE::Error>> {
                let [x, y, z] = gains.map(u16::to_le_bytes);
                let cal = [x[0], x[1], y[0], y[1], z[0], z[1], 0, 0];
                let ctrl7 = self.read_register::<Ctrl7>() $($await)* ?;
                self.write_register(ctrl7.with_a_en(false).with_g_en(false)) $($await)* ?;
                let result = self.cal_command(cal, Ctrl9Command::ApplyGyroGains, delay) $($await)*;
                let restore = self.write_register(ctrl7) $($await)*;
                result?;
                Ok(restore?)
            }

            /// Changes the accelerometer offset by `delta` for X, Y and Z
            /// (`CTRL_CMD_ACCEL_HOST_DELTA_OFFSET`, datasheet 5.10.6.5).
            ///
            /// The values are signed 4.12 fixed point (1/4096 per LSB). The change is lost on
            /// power cycle or reset.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn apply_accel_delta_offset<D: $delay>(&mut self, delta: [i16; 3], delay: &mut D) -> Result<(), Error<IFACE::Error>> {
                self.cal_command($crate::driver::delta_cal(delta), Ctrl9Command::AccelHostDeltaOffset, delay) $($await)*
            }

            /// Changes the gyroscope offset by `delta` for X, Y and Z
            /// (`CTRL_CMD_GYRO_HOST_DELTA_OFFSET`, datasheet 5.10.6.6).
            ///
            /// The values are signed 11.5 fixed point (1/32 per LSB). The change is lost on
            /// power cycle or reset.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn apply_gyro_delta_offset<D: $delay>(&mut self, delta: [i16; 3], delay: &mut D) -> Result<(), Error<IFACE::Error>> {
                self.cal_command($crate::driver::delta_cal(delta), Ctrl9Command::GyroHostDeltaOffset, delay) $($await)*
            }

            // --- register access -------------------------------------------------------------

            /// Reads a single register.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn read_register<R: Register>(&mut self) -> Result<R, IFACE::Error> {
                let mut buffer = [0];
                self.iface.read(*R::REGISTER_ADDRESS, &mut buffer) $($await)* ?;
                Ok(R::from_bits(buffer[0]))
            }

            /// Writes a single register.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn write_register<R: WritableRegister>(&mut self, register: R) -> Result<(), IFACE::Error> {
                let address = *R::REGISTER_ADDRESS;
                let bits = register.to_bits();
                self.iface.write(address, &[bits]) $($await)* ?;
                self.scales.track(address, bits);
                Ok(())
            }

            /// Reads, modifies and writes back a single register.
            ///
            /// # Errors
            ///
            /// Returns an error if the bus transfer fails.
            pub $($async)? fn modify_register<R, F>(&mut self, f: F) -> Result<(), IFACE::Error>
            where
                R: Register + WritableRegister,
                F: FnOnce(R) -> R,
            {
                let register = self.read_register::<R>() $($await)* ?;
                self.write_register(f(register)) $($await)*
            }
        }
    };
}

pub(crate) use define_driver;

#[cfg(test)]
mod tests {
    use super::*;

    /// Test: scale tracking.
    #[test]
    fn scale_tracking() {
        let mut scales = Scales::default();
        scales.track(RegisterAddress::CTRL2.addr(), 0x27);
        scales.track(RegisterAddress::CTRL3.addr(), 0x57);
        assert_eq!(scales.accel, Some(AccelFullScale::G8));
        assert_eq!(scales.gyro, Some(GyroFullScale::Dps512));
        scales.track(RegisterAddress::RESET.addr(), 0x0B);
        assert_eq!(scales.accel, Some(AccelFullScale::G8));
        scales.track(RegisterAddress::RESET.addr(), SOFT_RESET_COMMAND);
        assert_eq!(scales, Scales::RESET);
    }
}
