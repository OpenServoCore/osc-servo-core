use crate::regions::{ControlTableCell, field};
use osc_servo_abi::table;

/// Stamp the RO identity block (protocol sec 5.4). `firmware_version` and
/// the TEL row facts are not caller arguments: they are compiled-in facts
/// of this build, so a board cannot claim what it is not running.
pub trait SeedIdentity {
    /// Caller must be sole writer (install-time, pre-IRQ).
    fn seed_identity(&self, model: u16, hw_rev: u8);
}

impl SeedIdentity for ControlTableCell {
    fn seed_identity(&self, model: u16, hw_rev: u8) {
        use field::identity::common as f;
        self.set(f::MODEL_NUMBER, model);
        self.set(f::HARDWARE_REVISION, hw_rev);
        self.set(f::FIRMWARE_VERSION, crate::FIRMWARE_VERSION);
        let caps = table::identity::CAP_TEL_ROWS;
        #[cfg(feature = "experiment")]
        let caps = caps | table::identity::CAP_EXPERIMENT;
        self.set(f::CAPABILITY_FLAGS, caps);
        self.set(f::TEL_ROW_BYTES_MAX, crate::tel::ROW_BYTES_MAX as u8);
        self.set(f::TEL_CHUNKS_MAX, crate::tel::CHUNKS_MAX as u8);
    }
}

#[cfg(test)]
mod tests {
    use super::SeedIdentity;
    use crate::test_support::WholeTable;
    use osc_servo_abi::table;

    #[test]
    fn seed_identity_stamps_the_block() {
        let table = crate::ControlTableCell::new();
        table.seed_identity(0x0101, 3);
        table.with_table(|t| {
            assert_eq!(t.identity.common.model_number, 0x0101);
            assert_eq!(t.identity.common.hardware_revision, 3);
            assert_eq!(t.identity.common.firmware_version, crate::FIRMWARE_VERSION);
            assert_ne!(
                t.identity.common.capability_flags & table::identity::CAP_TEL_ROWS,
                0
            );
            assert_eq!(
                t.identity.common.capability_flags & table::identity::CAP_EXPERIMENT != 0,
                cfg!(feature = "experiment")
            );
            assert_eq!(t.identity.common.tel_row_bytes_max, 12);
            assert_eq!(t.identity.common.tel_chunks_max, 2);
        });
    }
}
