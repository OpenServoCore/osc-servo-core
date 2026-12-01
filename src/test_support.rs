//! Test access to the whole control table.

use crate::{ControlTable, ControlTableCell, ProtectionDefaults};

/// The whole table, borrowed through `as_ptr` for the length of `f`. Sound
/// in a test: the run is single-threaded and nothing else touches the table
/// while `f` runs.
pub(crate) trait WholeTable {
    fn with_table<R>(&self, f: impl FnOnce(&ControlTable) -> R) -> R;
    fn with_table_mut<R>(&self, f: impl FnOnce(&mut ControlTable) -> R) -> R;
}

impl WholeTable for ControlTableCell {
    fn with_table<R>(&self, f: impl FnOnce(&ControlTable) -> R) -> R {
        // SAFETY: see the trait doc.
        f(unsafe { &*self.as_ptr() })
    }

    fn with_table_mut<R>(&self, f: impl FnOnce(&mut ControlTable) -> R) -> R {
        // SAFETY: see the trait doc.
        f(unsafe { &mut *self.as_ptr() })
    }
}

/// The osc-dev-v006 board's values, for the core's own tests.
pub(crate) const TEST_PROTECTION: ProtectionDefaults = ProtectionDefaults {
    yield_current_ma: 250,
    stall_release_ma: 90,
    oc_trip_ma: 2200,
    oc_trip_us: 400,
    thermal_tau_s: 4,
    cutoff_cc: 9000,
    rail_source_mohm: 800,
    drive_polarity: true,
};
