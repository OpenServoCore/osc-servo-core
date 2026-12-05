use crate::{ControlTableCell, Shared};

use super::dispatch::{Dispatcher, PendingWrite};

/// Payload bytes the staging buffer holds across a HOLD sequence.
pub const STAGE_BYTES: usize = 128;
/// Writes the staging buffer holds across a HOLD sequence.
pub const STAGE_WRITES: usize = 16;

/// The control table's staging buffer at the firmware's caps.
pub type StagedWrites = control_table::StagedWrites<ControlTableCell, STAGE_BYTES, STAGE_WRITES>;

/// Per-servo dispatch session: owns the HOLD-write staging buffer that spans
/// a WRITE+HOLD ... COMMIT sequence, plus the pending-write slot (the one write
/// checked ahead of its CRC verdict - the dispatch spine). Both outlive the
/// [`Dispatcher`], which the bus rebuilds each wake. The bus driver holds one
/// and asks it for a [`Dispatcher`] each time it has a decoded request to run.
pub struct Session {
    staged: StagedWrites,
    pending: PendingWrite,
}

impl Session {
    pub const fn new() -> Self {
        Self {
            staged: StagedWrites::new(),
            pending: PendingWrite::Idle,
        }
    }

    pub fn dispatcher<'a>(&'a mut self, shared: &'a Shared) -> Dispatcher<'a> {
        Dispatcher::new(shared, &mut self.staged, &mut self.pending)
    }
}

impl Default for Session {
    fn default() -> Self {
        Self::new()
    }
}
