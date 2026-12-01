//! Fault latch + detectors (spec "Fault raise points"). Any set bit forces
//! MotorCmd::Disabled regardless of torque_enable; the torque_enable 0->1
//! edge is the only ack - it clears the mask and the detector state, and a
//! still-present condition re-latches through the normal detectors.

use crate::kernel::DECIM_MED;

/// The faults (`fault_flags`, `fault_code`) are the table's
/// [`FaultFlags`] and [`FaultCode`]. The belt (`kernel::config::belt`)
/// raises [`FaultCode::Config`] on every tick a mode runs on the constants
/// it refuses (a zero Ke under Velocity or Position, an unset limit under
/// any closed mode): raised on use, never on state alone, and
/// `refused_modes` shows the refusal before any enable. The dead-man
/// ([`FaultCode::Deadman`]) is the host-loss guard (kernel sec 2.7).
pub use crate::regions::telemetry::{FaultCode, FaultFlags};

/// Latched mask + the LATEST newly-latched kind (`fault_code`). Re-raising
/// an already-set bit does not touch the code, so a persisting first fault
/// cannot mask a later second one.
pub struct FaultLatch {
    mask: FaultFlags,
    last_code: FaultCode,
}

impl FaultLatch {
    pub const fn new() -> Self {
        Self {
            mask: FaultFlags::empty(),
            last_code: FaultCode::None,
        }
    }

    /// Latches `bit`; `code` (the bit's `FaultCode::flag`) moves only when
    /// the bit was clear.
    pub fn raise(&mut self, bit: FaultFlags, code: FaultCode) {
        debug_assert!(code.flag() == bit);
        if !self.mask.intersects(bit) {
            self.mask |= bit;
            self.last_code = code;
        }
    }

    /// Ack (torque_enable 0->1): mask and code both clear.
    pub fn clear(&mut self) {
        self.mask = FaultFlags::empty();
        self.last_code = FaultCode::None;
    }

    pub fn mask(&self) -> FaultFlags {
        self.mask
    }

    pub fn code(&self) -> FaultCode {
        self.last_code
    }
}

impl Default for FaultLatch {
    fn default() -> Self {
        Self::new()
    }
}

/// The overcurrent consecutive-sample count (FAST).
pub struct OcDetector {
    ticks: u8,
}

impl OcDetector {
    pub const fn new() -> Self {
        Self { ticks: 0 }
    }

    /// Ack: the window re-arms.
    pub fn reset(&mut self) {
        self.ticks = 0;
    }

    /// `over` = Some(|i_meas| > oc_trip_counts) for a VALID window, None
    /// when the window is invalid. Invalid samples hold the count - a masked
    /// window must not launder a live overcurrent - and a valid below-trip
    /// sample re-arms. Returns true when the window fills.
    pub fn sample(&mut self, over: Option<bool>, trip_ticks: u8) -> bool {
        match over {
            Some(true) => {
                self.ticks = self.ticks.saturating_add(1);
                self.ticks >= trip_ticks
            }
            Some(false) => {
                self.ticks = 0;
                false
            }
            None => false,
        }
    }
}

impl Default for OcDetector {
    fn default() -> Self {
        Self::new()
    }
}

/// MEDIUM detector counters: position-error persistence timer,
/// sensor-delta screen with its last raw sample.
pub struct Detectors {
    pos_err_ticks: u32,
    sensor_bad: u8,
    sensor_last_pos: u16,
    sensor_seen: bool,
}

impl Detectors {
    pub const fn new() -> Self {
        Self {
            pos_err_ticks: 0,
            sensor_bad: 0,
            sensor_last_pos: 0,
            sensor_seen: false,
        }
    }

    /// Ack: every counter re-arms; the sensor screen re-primes off the next
    /// sample instead of comparing across the disabled gap.
    pub fn reset(&mut self) {
        self.pos_err_ticks = 0;
        self.sensor_bad = 0;
        self.sensor_seen = false;
    }

    /// MEDIUM: raw pot delta screen; `bad_count` consecutive jumps trip.
    pub fn sensor_sample(&mut self, pos: u16, delta_max: u16, bad_count: u8) -> bool {
        let delta = (pos as i32 - self.sensor_last_pos as i32).unsigned_abs();
        let jump = self.sensor_seen && delta > delta_max as u32;
        self.sensor_last_pos = pos;
        self.sensor_seen = true;
        if jump {
            self.sensor_bad = self.sensor_bad.saturating_add(1);
            self.sensor_bad >= bad_count
        } else {
            self.sensor_bad = 0;
            false
        }
    }

    /// MEDIUM: tracking-error persistence; trips once `trip_ticks` kernel
    /// ticks pass over the threshold without a break.
    pub fn pos_err_sample(&mut self, over: bool, trip_ticks: u32) -> bool {
        if over {
            self.pos_err_ticks = self.pos_err_ticks.saturating_add(DECIM_MED as u32);
            self.pos_err_ticks >= trip_ticks
        } else {
            self.pos_err_ticks = 0;
            false
        }
    }
}

impl Default for Detectors {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn latch_latest_code_first_bit_wins_nothing() {
        use FaultCode as C;
        use FaultFlags as F;
        let mut l = FaultLatch::new();
        assert_eq!((l.mask(), l.code()), (F::empty(), C::None));
        l.raise(F::OVER_CURRENT, C::OverCurrent);
        assert_eq!((l.mask(), l.code()), (F::OVER_CURRENT, C::OverCurrent));
        // re-raise of a set bit: code untouched
        l.raise(F::OVER_CURRENT, C::OverCurrent);
        l.raise(F::STALL, C::Stall);
        assert_eq!(l.mask(), F::OVER_CURRENT | F::STALL);
        assert_eq!(l.code(), C::Stall);
        // persisting first fault does not clobber the latest latch
        l.raise(F::OVER_CURRENT, C::OverCurrent);
        assert_eq!(l.code(), C::Stall);
        l.clear();
        assert_eq!((l.mask(), l.code()), (F::empty(), C::None));
    }

    #[test]
    fn oc_consecutive_valid_only() {
        let mut d = OcDetector::new();
        for _ in 0..3 {
            assert!(!d.sample(Some(true), 4));
        }
        // invalid holds the count, does not reset
        assert!(!d.sample(None, 4));
        assert!(d.sample(Some(true), 4));
        // valid below-trip re-arms
        let mut d = OcDetector::new();
        for _ in 0..3 {
            d.sample(Some(true), 4);
        }
        assert!(!d.sample(Some(false), 4));
        for _ in 0..3 {
            assert!(!d.sample(Some(true), 4));
        }
        assert!(d.sample(Some(true), 4));
    }

    #[test]
    fn sensor_screen_primes_and_counts() {
        let mut d = Detectors::new();
        // first sample only primes, no matter how large
        assert!(!d.sensor_sample(4000, 10, 2));
        assert!(!d.sensor_sample(4020, 10, 2));
        assert!(d.sensor_sample(4000, 10, 2));
        // clean delta re-arms
        let mut d = Detectors::new();
        d.sensor_sample(100, 10, 2);
        assert!(!d.sensor_sample(200, 10, 2));
        assert!(!d.sensor_sample(205, 10, 2));
        assert!(!d.sensor_sample(300, 10, 2));
        assert!(d.sensor_sample(400, 10, 2));
        // reset re-primes
        d.reset();
        assert!(!d.sensor_sample(0, 10, 2));
    }

    #[test]
    fn pos_err_timer() {
        let mut d = Detectors::new();
        let trip = 10 * DECIM_MED as u32;
        for _ in 0..9 {
            assert!(!d.pos_err_sample(true, trip));
        }
        assert!(!d.pos_err_sample(false, trip));
        for _ in 0..9 {
            assert!(!d.pos_err_sample(true, trip));
        }
        assert!(d.pos_err_sample(true, trip));
    }
}
