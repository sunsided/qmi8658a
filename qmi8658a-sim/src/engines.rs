//! Motion engines: any-, no- and significant-motion (datasheet 9), tap (10), pedometer
//! (11) and Wake on Motion (12).

use crate::Qmi8658aModel;
use qmi8658a_registers::{Ctrl8, RegisterAddress as Reg};

/// `STATUS1.Tap`: a tap event.
const TAP: u8 = 1 << 1;

/// `STATUS1.WoM`: a Wake on Motion event.
const WOM: u8 = 1 << 2;

/// `STATUS1.Pedometer`: a step count update.
const PEDOMETER: u8 = 1 << 4;

/// `STATUS1.AnyMotion`: an any-motion event.
const ANY_MOTION: u8 = 1 << 5;

/// `STATUS1.NoMotion`: a no-motion event.
const NO_MOTION: u8 = 1 << 6;

/// `STATUS1.SigMotion`: a significant-motion event.
const SIGNIFICANT_MOTION: u8 = 1 << 7;

/// The bits that `STATUS1` reads clear.
const LATCHED: u8 = TAP | WOM | PEDOMETER;

/// Wake on Motion settings and state (datasheet table 39).
#[derive(Debug, Copy, Clone)]
struct Wom {
    /// The slope threshold, in mg.
    threshold_mg: u8,
    /// The interrupt line: INT2 (`true`) or INT1.
    int2: bool,
    /// The initial level of the interrupt line.
    initial: bool,
    /// Accelerometer samples still to ignore.
    blanking: u8,
    /// The current level of the interrupt line.
    line: bool,
}

/// Engine parameters and state.
#[derive(Debug, Clone)]
pub(crate) struct Engines {
    /// The two CAL parameter sets of `CTRL_CMD_CONFIGURE_MOTION`.
    motion: [[u8; 8]; 2],
    /// The two CAL parameter sets of `CTRL_CMD_CONFIGURE_TAP`.
    tap: [[u8; 8]; 2],
    /// The two CAL parameter sets of `CTRL_CMD_CONFIGURE_PEDOMETER`.
    pedometer: [[u8; 8]; 2],
    /// The previous acceleration, in mg, for the slope.
    previous: Option<[i32; 3]>,
    /// The number of accelerometer samples so far.
    sample: u32,
    /// The number of consecutive samples with an any-motion hit.
    any_count: u32,
    /// The number of consecutive samples with a no-motion hit.
    no_count: u32,
    /// The sample of the first any-motion event of a significant-motion detection.
    first_any: Option<u32>,
    /// Whether significant motion is detected.
    significant: bool,
    /// The Wake on Motion settings, if that mode is on.
    wom: Option<Wom>,
    /// Steps since the last step count update.
    pending_steps: u32,
}

impl Engines {
    /// Creates the engines in their reset state.
    pub fn new() -> Self {
        Self {
            motion: [[0; 8]; 2],
            tap: [[0; 8]; 2],
            pedometer: [[0; 8]; 2],
            previous: None,
            sample: 0,
            any_count: 0,
            no_count: 0,
            first_any: None,
            significant: false,
            wom: None,
            pending_steps: 0,
        }
    }

    /// Returns the engines to their reset state.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Stores one of two parameter sets, selected by `CAL4_H` (`0x01` or `0x02`).
    fn store(sets: &mut [[u8; 8]; 2], cal: [u8; 8]) {
        if let Some(set) = usize::from(cal[7])
            .checked_sub(1)
            .and_then(|i| sets.get_mut(i))
        {
            *set = cal;
        }
    }

    /// Stores the parameters of `CTRL_CMD_CONFIGURE_MOTION`.
    pub fn configure_motion(&mut self, cal: [u8; 8]) {
        Self::store(&mut self.motion, cal);
    }

    /// Stores the parameters of `CTRL_CMD_CONFIGURE_TAP`.
    pub fn configure_tap(&mut self, cal: [u8; 8]) {
        Self::store(&mut self.tap, cal);
    }

    /// Stores the parameters of `CTRL_CMD_CONFIGURE_PEDOMETER`.
    pub fn configure_pedometer(&mut self, cal: [u8; 8]) {
        Self::store(&mut self.pedometer, cal);
    }

    /// The level Wake on Motion drives on INT2 (`true`) or INT1, if `WoM` uses that line.
    pub fn wom_line(&self, int2: bool) -> Option<bool> {
        self.wom.filter(|wom| wom.int2 == int2).map(|wom| wom.line)
    }
}

/// Combines the per-axis results of the enabled axes with logic AND (`all`) or OR.
///
/// `axes` holds one enable bit per axis, X in bit 0. With no axis enabled, the result is
/// false.
fn combine(axes: u8, all: bool, hits: [bool; 3]) -> bool {
    let [x, y, z] = hits;
    let mut enabled = [(0, x), (1, y), (2, z)]
        .into_iter()
        .filter(|&(bit, _)| axes.wrapping_shr(bit) & 1 != 0)
        .map(|(_, hit)| hit)
        .peekable();
    if enabled.peek().is_none() {
        return false;
    }

    if all {
        enabled.all(|hit| hit)
    } else {
        enabled.any(|hit| hit)
    }
}

/// Whether a slope exceeds a threshold in 1/32 g (datasheet table 32).
fn exceeds(slope_mg: i32, threshold: u8) -> bool {
    slope_mg.saturating_mul(32_i32) > i32::from(threshold).saturating_mul(1_000_i32)
}

/// Whether a slope stays below a threshold in 1/32 g (datasheet table 32).
fn stays_below(slope_mg: i32, threshold: u8) -> bool {
    slope_mg.saturating_mul(32_i32) < i32::from(threshold).saturating_mul(1_000_i32)
}

impl Qmi8658aModel {
    /// The two parameter sets the model received with `CTRL_CMD_CONFIGURE_MOTION`.
    #[must_use]
    pub fn motion_parameters(&self) -> [[u8; 8]; 2] {
        self.engines.motion
    }

    /// The two parameter sets the model received with `CTRL_CMD_CONFIGURE_TAP`.
    #[must_use]
    pub fn tap_parameters(&self) -> [[u8; 8]; 2] {
        self.engines.tap
    }

    /// The two parameter sets the model received with `CTRL_CMD_CONFIGURE_PEDOMETER`.
    #[must_use]
    pub fn pedometer_parameters(&self) -> [[u8; 8]; 2] {
        self.engines.pedometer
    }

    /// Reports a tap, as the tap engine would: on `axis` 1 (X), 2 (Y) or 3 (Z), in the
    /// negative direction, single or double. Ignored unless the tap engine and the
    /// accelerometer are enabled.
    pub fn tap(&mut self, axis: u8, negative: bool, double: bool) {
        let ctrl8 = Ctrl8::from(self.register(Reg::CTRL8));
        if !ctrl8.tap_en() || !self.ctrl7().a_en() {
            return;
        }

        let status = (u8::from(negative) << 7_i32)
            | ((axis & 0b11) << 4_i32)
            | 1_u8.saturating_add(u8::from(double));
        self.set(Reg::TAP_STATUS, status);
        self.set(Reg::STATUS1, self.register(Reg::STATUS1) | TAP);
    }

    /// Reports `steps` steps, as the pedometer would. The step count advances in batches of
    /// `ped_sig_count` steps, each raising the pedometer event (datasheet 11.4, 11.5).
    /// Ignored unless the pedometer and the accelerometer are enabled.
    pub fn step(&mut self, steps: u32) {
        let ctrl8 = Ctrl8::from(self.register(Reg::CTRL8));
        if !ctrl8.pedo_en() || !self.ctrl7().a_en() {
            return;
        }

        let batch = u32::from(self.engines.pedometer[1][5]).max(1);
        self.engines.pending_steps = self.engines.pending_steps.saturating_add(steps);
        while self.engines.pending_steps >= batch {
            self.engines.pending_steps = self.engines.pending_steps.saturating_sub(batch);
            let count = self.step_count().wrapping_add(batch);
            self.write_step_count(count);
            self.set(Reg::STATUS1, self.register(Reg::STATUS1) | PEDOMETER);
        }
    }

    /// The 24-bit step count.
    fn step_count(&self) -> u32 {
        let [low, mid, high] = self.peek_bytes(Reg::STEP_CNT_LOW);
        u32::from_le_bytes([low, mid, high, 0])
    }

    /// Sets the step count and drops steps not yet counted.
    pub(crate) fn set_step_count(&mut self, count: u32) {
        self.write_step_count(count);
        self.engines.pending_steps = 0;
    }

    /// Writes the 24-bit step count, wrapping after `0xFFFFFF` (datasheet 11.5).
    fn write_step_count(&mut self, count: u32) {
        let [low, mid, high, _] = count.to_le_bytes();
        self.poke_bytes(Reg::STEP_CNT_LOW, &[low, mid, high]);
    }

    /// Whether an activity event drives the activity interrupt (datasheet 9.6, 10.5, 11.4).
    pub(crate) fn activity(&self) -> bool {
        self.register(Reg::STATUS1) & !WOM != 0
    }

    /// Reads `STATUS1`: clears the latched flags and resets the `WoM` line (datasheet 12.4).
    pub(crate) fn read_status1(&mut self) -> u8 {
        let value = self.register(Reg::STATUS1);
        self.set(Reg::STATUS1, value & !LATCHED);
        if let Some(wom) = &mut self.engines.wom {
            wom.line = wom.initial;
        }

        value
    }

    /// `CTRL_CMD_WRITE_WOM_SETTING`: a threshold of `0` leaves `WoM` mode (datasheet 12.2).
    pub(crate) fn configure_wom(&mut self, cal: [u8; 8]) {
        self.engines.wom = (cal[0] != 0).then(|| Wom {
            threshold_mg: cal[0],
            int2: cal[1] & 0x40 != 0,
            initial: cal[1] & 0x80 != 0,
            blanking: cal[1] & 0x3F,
            line: cal[1] & 0x80 != 0,
        });
        self.set(Reg::STATUS1, self.register(Reg::STATUS1) & !WOM);
    }

    /// Runs the engines on an accelerometer sample, in mg.
    pub(crate) fn engines_sample(&mut self, mg: [i32; 3]) {
        let ctrl8 = Ctrl8::from(self.register(Reg::CTRL8));
        let mut status = self.peek(Reg::STATUS1.addr()) & LATCHED;
        let engines = &mut self.engines;
        engines.sample = engines.sample.wrapping_add(1);
        let Some(previous) = engines.previous.replace(mg) else {
            return;
        };

        let slope = slope_mg(mg, previous);

        if let Some(wom) = &mut engines.wom {
            if wom.blanking > 0 {
                wom.blanking = wom.blanking.saturating_sub(1);
            } else if slope.iter().any(|&s| s > i32::from(wom.threshold_mg)) {
                wom.line = !wom.line;
                status |= WOM;
            }
        }

        let (any, no) = engines.detect_motion(ctrl8, slope);
        engines.track_significant(ctrl8.sig_motion_en(), any, no);

        if any {
            status |= ANY_MOTION;
        }

        if no {
            status |= NO_MOTION;
        }

        if engines.significant {
            status |= SIGNIFICANT_MOTION;
        }

        self.set(Reg::STATUS1, status);
    }
}

impl Engines {
    /// Counts the any-motion and no-motion hits of a slope against the motion parameters.
    /// Returns whether each event is due (datasheet 9).
    fn detect_motion(&mut self, ctrl8: Ctrl8, slope: [i32; 3]) -> (bool, bool) {
        // Thresholds in 1/32 g (table 32): slope_mg > threshold * 1000 / 32.
        let [first, second] = self.motion;
        let mode = first[6];
        let [slope_x, slope_y, slope_z] = slope;
        let above = [
            exceeds(slope_x, first[0]),
            exceeds(slope_y, first[1]),
            exceeds(slope_z, first[2]),
        ];
        let below = [
            stays_below(slope_x, first[3]),
            stays_below(slope_y, first[4]),
            stays_below(slope_z, first[5]),
        ];
        let any_hit = combine(mode & 0b111, mode & 0x08 != 0, above);
        let no_hit = combine((mode >> 4) & 0b111, mode & 0x80 != 0, below);

        self.any_count = if ctrl8.any_motion_en() && any_hit {
            self.any_count.saturating_add(1)
        } else {
            0
        };
        self.no_count = if ctrl8.no_motion_en() && no_hit {
            self.no_count.saturating_add(1)
        } else {
            0
        };
        let any = self.any_count > 0 && self.any_count >= u32::from(second[0]);
        let no = self.no_count > 0 && self.no_count >= u32::from(second[1]);

        (any, no)
    }

    /// Tracks significant motion: an any-motion event inside the wait and confirm window of
    /// a first one (datasheet 9.4). A no-motion event or a disabled engine clears it.
    fn track_significant(&mut self, sig_motion_en: bool, any: bool, no: bool) {
        if !sig_motion_en || no {
            self.significant = false;
            self.first_any = None;
        } else if any {
            let [_, second] = self.motion;
            let wait = u32::from(u16::from_le_bytes([second[2], second[3]]));
            let confirm = u32::from(u16::from_le_bytes([second[4], second[5]]));
            match self.first_any {
                Some(first) if (wait..=confirm).contains(&self.sample.wrapping_sub(first)) => {
                    self.significant = true;
                }
                Some(first) if self.sample.wrapping_sub(first) > confirm => {
                    self.first_any = Some(self.sample);
                }
                Some(_) => {}
                None => self.first_any = Some(self.sample),
            }
        }
    }
}

/// The absolute change per axis between two accelerations, in mg.
fn slope_mg(current: [i32; 3], previous: [i32; 3]) -> [i32; 3] {
    let [x, y, z] = current;
    let [previous_x, previous_y, previous_z] = previous;
    [
        x.saturating_sub(previous_x).saturating_abs(),
        y.saturating_sub(previous_y).saturating_abs(),
        z.saturating_sub(previous_z).saturating_abs(),
    ]
}
