//! The FIFO (datasheet section 8).

use crate::Qmi8658aModel;
use qmi8658a_registers::{FifoCtrl, FifoMode, RegisterAddress as Reg};

/// The FIFO memory, 1536 bytes (datasheet 8.1).
const FIFO_BYTES: usize = 1536;

/// The FIFO contents: a ring buffer of bytes.
#[derive(Debug, Clone)]
pub(crate) struct Fifo {
    /// The ring buffer.
    data: [u8; FIFO_BYTES],
    /// The index of the oldest byte.
    start: usize,
    /// The number of bytes in the FIFO.
    len: usize,
    /// Whether a sample was dropped since the last reset.
    overflow: bool,
}

impl Fifo {
    /// Creates an empty FIFO.
    pub fn new() -> Self {
        Self {
            data: [0; FIFO_BYTES],
            start: 0,
            len: 0,
            overflow: false,
        }
    }

    /// Appends a byte. The caller makes sure that the FIFO has room.
    fn push_byte(&mut self, byte: u8) {
        let end = self.start.saturating_add(self.len) % FIFO_BYTES;
        if let Some(slot) = self.data.get_mut(end) {
            *slot = byte;
        }

        self.len = self.len.saturating_add(1);
    }

    /// Removes and returns the oldest byte.
    fn pop(&mut self) -> Option<u8> {
        if self.len == 0 {
            return None;
        }

        let byte = self.data.get(self.start).copied();
        self.start = self.start.saturating_add(1) % FIFO_BYTES;
        self.len = self.len.saturating_sub(1);
        byte
    }
}

impl Qmi8658aModel {
    /// The bytes per FIFO sample: 12 with both sensors enabled, otherwise 6 (datasheet 8.2).
    fn fifo_sample_bytes(&self) -> usize {
        let ctrl7 = self.ctrl7();
        if ctrl7.a_en() && ctrl7.g_en() { 12 } else { 6 }
    }

    /// The FIFO size in bytes, from `FIFO_CTRL.FIFO_SIZE`.
    fn fifo_capacity(&self) -> usize {
        let size = FifoCtrl::from(self.register(Reg::FIFO_CTRL)).fifo_size();
        16_usize
            .wrapping_shl(u32::from(size.into_bits()))
            .saturating_mul(self.fifo_sample_bytes())
    }

    /// Whether the FIFO level reached the non-zero watermark (datasheet 8.5).
    pub(crate) fn fifo_watermark_hit(&self) -> bool {
        let watermark = usize::from(self.register(Reg::FIFO_WTM_TH));
        self.fifo_enabled()
            && watermark != 0
            && self
                .fifo
                .len
                .checked_div(self.fifo_sample_bytes())
                .unwrap_or_default()
                >= watermark
    }

    /// Appends a sample: accelerometer or gyroscope values, or both. Outside FIFO and
    /// stream mode, and in read mode (datasheet 8.7), the sample is dropped.
    pub(crate) fn fifo_push(&mut self, first: [i16; 3], second: Option<[i16; 3]>) {
        let ctrl = FifoCtrl::from(self.register(Reg::FIFO_CTRL));
        if !self.fifo_enabled() || ctrl.fifo_rd_mode() {
            return;
        }

        let bytes = if second.is_some() { 12 } else { 6 };
        let capacity = self.fifo_capacity();
        if self.fifo.len.saturating_add(bytes) > capacity {
            self.fifo.overflow = true;
            if ctrl.fifo_mode() != FifoMode::Stream {
                self.fifo_update_registers();
                return;
            }

            while self.fifo.len.saturating_add(bytes) > capacity {
                self.fifo.pop();
            }
        }

        for value in first.iter().chain(second.iter().flatten()) {
            for byte in value.to_le_bytes() {
                self.fifo.push_byte(byte);
            }
        }

        self.fifo_update_registers();
    }

    /// Reads `FIFO_DATA`: removes a byte in read mode, otherwise reads `0`.
    pub(crate) fn fifo_read(&mut self) -> u8 {
        if !FifoCtrl::from(self.register(Reg::FIFO_CTRL)).fifo_rd_mode() {
            return 0;
        }

        let byte = self.fifo.pop().unwrap_or(0);
        self.fifo_update_registers();
        byte
    }

    /// Empties the FIFO and clears its flags (`CTRL_CMD_RST_FIFO`).
    pub(crate) fn fifo_reset(&mut self) {
        self.fifo = Fifo::new();
        self.fifo_update_registers();
    }

    /// Updates `FIFO_SMPL_CNT` and `FIFO_STATUS` from the FIFO contents.
    pub(crate) fn fifo_update_registers(&mut self) {
        let words = self.fifo.len / 2;
        // FIFO_FULL (7), FIFO_WTM (6), FIFO_OVFLOW (5), FIFO_NOT_EMPTY (4), count MSBs (1:0).
        let status = flag(self.fifo.len >= self.fifo_capacity(), 7)
            | flag(self.fifo_watermark_hit(), 6)
            | flag(self.fifo.overflow, 5)
            | flag(self.fifo.len > 0, 4)
            | u8::try_from((words >> 8_i32) & 0b11).unwrap_or_default();
        self.set(
            Reg::FIFO_SMPL_CNT,
            u8::try_from(words & 0xFF).unwrap_or_default(),
        );
        self.set(Reg::FIFO_STATUS, status);
    }
}

/// Returns a byte with the bit at `bit` set if `set` is true.
fn flag(set: bool, bit: u32) -> u8 {
    u8::from(set).wrapping_shl(bit)
}
