use super::Medium;
use super::fast::Fast;
use super::loops::faults::FaultLatch;
use crate::Shared;
use crate::estimator::bemf;

impl Medium {
    /// PUBLISH: the estimates, mode and limits; the raw frame and the
    /// tick's conclusions are in the table every tick (`TelemetryTick`).
    pub(in crate::kernel) fn publish(&self, shared: &Shared, faults: &FaultLatch, fast: &Fast) {
        use crate::regions::field::telemetry as f;
        let t = &shared.table;
        t.set(f::refs::CURRENT_BIAS_COUNTS, fast.bias_counts());
        t.set(f::estimates::THETA_HAT_Q16, self.fusion.theta_q16());
        t.set(f::estimates::OMEGA_HAT_Q16, self.omega_hat);
        t.set(f::estimates::TAU_D_COUNTS, self.fusion.tau_d_counts());
        t.set(f::estimates::I_LIM_COUNTS, self.i_lim);
        t.set(f::estimates::T_WINDING_CC, self.thermal.t_cc());
        t.set(f::estimates::VBUS_COUNTS, self.vbus.vbus_counts());
        t.set(
            f::estimates::OMEGA_BEMF_CPS,
            bemf::omega_cps_i16(self.omega_bemf.unwrap_or(0)),
        );
        t.set(f::state::MODE_ACTIVE, self.ctl.life.mode as u8);
        t.set(f::state::FAULT_CODE, faults.code());
        t.set(f::estimates::OMEGA_HAT_SRC, self.omega_bemf.is_some() as u8);
        t.set(f::common::FAULT_FLAGS, faults.mask());
        t.set(f::state::LIMIT_FLAGS, self.limit_flags);
        t.set(f::estimates::T_NTC_CC, self.thermal.t_ntc_cc());
        t.set(f::estimates::THERM_FLAGS, self.thermal.flags());
        #[cfg(feature = "loop-margin")]
        t.set(f::inject::BENCH_OMEGA_REF_Q16, self.omega_ref_q16);
    }
}
