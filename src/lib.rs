#![no_std]
#![feature(sync_unsafe_cell)]
#![feature(fn_align)]
// Ord::clamp asserts min <= max, a panic path wherever the bounds are not
// provably ordered; firmware clamps are max().min() (check-no-panic.sh).
#![allow(clippy::manual_clamp)]

pub mod adc;
pub mod board;
pub mod budget;
pub mod data_state;
pub mod debug;
pub mod estimator;
pub mod kernel;

/// Firmware version stamped into the identity block: this
/// crate's Cargo version packed 5.5.6, the number the bootloader reports too.
pub const FIRMWARE_VERSION: u16 = osc_servo_abi::version::pack_version(
    parse_decimal(env!("CARGO_PKG_VERSION_MAJOR")),
    parse_decimal(env!("CARGO_PKG_VERSION_MINOR")),
    parse_decimal(env!("CARGO_PKG_VERSION_PATCH")),
);

const _: () = assert!(
    parse_decimal(env!("CARGO_PKG_VERSION_MAJOR")) < 32
        && parse_decimal(env!("CARGO_PKG_VERSION_MINOR")) < 32
        && parse_decimal(env!("CARGO_PKG_VERSION_PATCH")) < 64,
    "Cargo version exceeds the 5.5.6 packing"
);

// The abi's block constants name this layout.
const _: () = assert!(
    parse_decimal(env!("CARGO_PKG_VERSION_MAJOR")) == osc_servo_abi::table::LAYOUT_MAJOR
        && parse_decimal(env!("CARGO_PKG_VERSION_MINOR")) == osc_servo_abi::table::LAYOUT_MINOR,
    "the firmware's major.minor is not the layout osc_servo_abi::table names"
);

const fn parse_decimal(s: &str) -> u8 {
    let b = s.as_bytes();
    let mut i = 0;
    let mut v: u8 = 0;
    while i < b.len() {
        v = v * 10 + (b[i] - b'0');
        i += 1;
    }
    v
}

pub mod identity;
pub mod log;
pub mod math;
pub mod persist;
pub mod pos_lut;
use osc_servo_abi::table as regions;
pub mod sensor_frame;
pub mod services;
pub mod shared;
pub mod tel;
#[cfg(test)]
mod test_support;
pub mod traits;

pub use board::{Characterization, ProtectionDefaults};
pub use control_table::{Error, ValidationKind};
pub use data_state::ImageState;
pub use identity::SeedIdentity;
pub use kernel::{Kernel, KernelTiming};
pub use osc_servo_abi::baud::BaudRate;
pub use osc_servo_abi::table::seed::{
    CalibBoard, CalibSense, CalibSenseExt, ConfigDefaults, ProtectionSeed,
};
pub use persist::{ConfigStore, StoreError};
pub use regions::calib::{
    CalibCharacterization, CalibKinematics, CalibMotor, CalibPot, CalibRegs, CalibThermal,
};
pub use regions::config::{
    ConfigCommon, ConfigFaultCfg, ConfigFusion, ConfigLimits, ConfigLoopCurrent,
    ConfigLoopPosition, ConfigLoopVelocity, ConfigPosPhys, ConfigPosSoft, ConfigRegs,
    ConfigThermal,
};
pub use regions::control::{ControlLifecycle, ControlRegs};
pub use regions::identity::{IdentityCommon, IdentityRegs};
pub use regions::telemetry::{
    TelemetryCommon, TelemetryEstimates, TelemetryHealth, TelemetryRefs, TelemetryRegs,
    TelemetryState, TelemetryTick,
};
pub use regions::{ControlTable, ControlTableCell, Mode, NtcSite, StallResponse};
pub use sensor_frame::{Frame, SensorFrame};
pub use services::bus::{Dispatcher, STAGE_BYTES, STAGE_WRITES, Session, StagedWrites};
pub use shared::Shared;
pub use traits::{
    ControlIo, Dispatch, Dispatched, Motor, MotorCmd, Payload, Reboot, Reply, Request, RequestCtx,
    SendError, Sensors, Status, TelStream,
};
