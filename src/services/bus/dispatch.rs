use control_table::{RegisterFile, Snapshot};
use heapless::Vec;
use osc_protocol::FrameBytes;
use osc_protocol::frame::EnumReq;
use osc_protocol::wire::{Id, MAX_PAYLOAD, MgmtOp, ResultCode};
use osc_servo_abi::table::telemetry::StatusFlags;

use super::hooks::ControlTableHooks;
use crate::kernel;
use crate::persist::{CALIB_LEN, CONFIG_LEN, PROFILE_LEN, PersistTable, StoreError};
use crate::regions::burst::state as burst_state;
use crate::regions::control::addr::lifecycle::MODE;
use crate::regions::field::profile::slots::PROFILE_WORDS;
use crate::regions::profile::{PROFILE_SLOTS, SPANS_PER_SLOT, SpanWord};
use crate::regions::{
    CALIB_BASE_ADDR, CALIB_REGION_SIZE, CONFIG_BASE_ADDR, CONFIG_REGION_SIZE, PROFILE_BASE_ADDR,
    PROFILE_REGION_SIZE, SAVED_END, SAVED_START,
};
use crate::tel::{Chunk, Chunks};
use crate::traits::{
    Dispatch, Dispatched, GATHER_MAX, Payload, Reboot, Reply, Request, RequestCtx, Status,
};
use crate::{Error, STAGE_WRITES, Shared, StagedWrites};

/// A span overlapping the kernel's inputs: its commit runs under an odd
/// configuration count (`Shared::config_commit_begin`).
fn reaches_the_kernel(addr: u16, len: u16) -> bool {
    addr < kernel::SPAN_END && addr + len > kernel::SPAN_START
}

/// The `mode` byte a write `[addr, ..)` of `head` then `tail` lands, if it
/// covers it.
fn mode_in(addr: u16, head: &[u8], tail: &[u8]) -> Option<u8> {
    let off = MODE.wrapping_sub(addr) as usize;
    head.get(off)
        .or_else(|| tail.get(off.wrapping_sub(head.len())))
        .copied()
}

/// Map a control-table write/stage failure onto an osc-native result code
/// (protocol sec 4.3 layer 2). Read-only writes are `Access`; field-rule rejections are
/// `Validation`; the rest (bounds, staging-full) are `Range`.
fn error_to_result(e: Error) -> ResultCode {
    match e {
        Error::Access => ResultCode::Access,
        Error::Validation(_) => ResultCode::Validation,
        _ => ResultCode::Range,
    }
}

/// A write checked before its CRC verdict (the dispatch spine). The bus
/// rebuilds the [`Dispatcher`] each wake, so this lives in the [`Session`]
/// and outlives the dispatcher that checked it.
///
/// [`Session`]: super::session::Session
pub(crate) enum PendingWrite {
    /// No write waits for a verdict. The first variant, so an idle session
    /// is all zero bytes and its static needs no flash image.
    Idle,
    /// The verdict stores the request bytes in place (the
    /// [`Dispatch::commit`] contract keeps them readable until then).
    Plain {
        addr: u16,
        head: *const [u8],
        tail: *const [u8],
    },
    /// Staged above `snap`; the verdict keeps it for a later COMMIT.
    Held { snap: Snapshot },
}

// SAFETY: the pointers are plain data until `Dispatch::commit` reads them,
// on the bus, under its contract.
unsafe impl Sync for PendingWrite {}

impl PendingWrite {
    /// Leaves the slot idle and returns what it held.
    fn take(&mut self) -> Self {
        core::mem::replace(self, Self::Idle)
    }

    #[cfg(test)]
    pub(crate) fn is_idle(&self) -> bool {
        matches!(self, Self::Idle)
    }
}

/// Stateless single-shot dispatcher. Holds only borrowed shared state, the
/// HOLD-write staging buffer, and the pending-write slot -- no per-frame
/// reassembly; each [`Dispatch::dispatch`] call carries its whole payload.
pub struct Dispatcher<'a> {
    shared: &'a Shared,
    staged: &'a mut StagedWrites,
    pending: &'a mut PendingWrite,
}

impl<'a> Dispatcher<'a> {
    pub(crate) fn new(
        shared: &'a Shared,
        staged: &'a mut StagedWrites,
        pending: &'a mut PendingWrite,
    ) -> Self {
        Self {
            shared,
            staged,
            pending,
        }
    }

    /// Discard a pending write left dangling by a frame that died before its
    /// CRC verdict (the bus has no dispatcher in the break ISR, so cleanup is
    /// lazy). MUST run before any path that reads the staging buffer from the
    /// zero watermark -- otherwise a real COMMIT would apply the phantom bytes.
    fn revert_dangling(&mut self) {
        if let PendingWrite::Held { snap } = self.pending.take() {
            self.staged.revert_to(&snap);
        }
    }

    /// Device-level ALERT bit: set on every status while the alarm register is
    /// nonzero (protocol sec 4.3 layer 3).
    fn alert(&self) -> bool {
        !self
            .shared
            .table
            .get(crate::regions::field::telemetry::common::FAULT_FLAGS)
            .is_empty()
    }
}

impl Dispatch for Dispatcher<'_> {
    fn dispatch<R: Reply>(
        &mut self,
        req: &Request<'_>,
        ctx: RequestCtx,
        reply: &mut R,
    ) -> Dispatched {
        // A prior frame that died without its verdict left a dangling pending
        // write -- drop it here (see revert_dangling) before this frame reads
        // or stages anything.
        self.revert_dangling();
        let alert = self.alert();
        let dispatched = match *req {
            Request::Ping => {
                self.ping(alert, &ctx, reply);
                Dispatched::Done
            }
            Request::Read { addr, count } => {
                self.read(alert, &ctx, addr, count, reply);
                Dispatched::Done
            }
            Request::ReadProfile { slot } => {
                self.read_profile(alert, &ctx, slot, reply);
                Dispatched::Done
            }
            Request::Write { addr, data, hold } => self.write(alert, &ctx, addr, data, hold, reply),
            // Verdict-first ops (trait contract): the bus CRC-checked the
            // frame before dispatching, so applying directly is sound.
            Request::Commit => {
                self.apply_commit(alert, &ctx, reply);
                Dispatched::Done
            }
            Request::Enumerate { prefix_len, prefix } => {
                self.enumerate(alert, &ctx, prefix_len, prefix, reply);
                Dispatched::Done
            }
            Request::Assign { uid, new_id } => {
                self.assign(alert, &ctx, uid, new_id, reply);
                Dispatched::Done
            }
            // protocol sec 8.3: broadcast-only (decode enforces), so no ack precedes the
            // train -- an ack's own break would count as a ruler mark.
            Request::Calibrate { gap_us, gaps } => {
                reply.begin_clock_cal(gap_us, gaps);
                Dispatched::Done
            }
            Request::Mgmt { op, args } => {
                self.mgmt(alert, &ctx, op, args, reply);
                Dispatched::Done
            }
            Request::Unsupported => {
                self.instruction_error(alert, &ctx, reply);
                Dispatched::Done
            }
        };
        // behind the arms: a COMMIT applies inside them, and the dead-man
        // takes a field under the step that follows its store
        self.shared.bus_touch();
        dispatched
    }

    unsafe fn commit<R: Reply>(&mut self, reply: &mut R) {
        // Held entries stay staged until a real COMMIT.
        let PendingWrite::Plain { addr, head, tail } = self.pending.take() else {
            return;
        };
        // SAFETY: the caller keeps the request bytes readable and unchanged
        // until this verdict (trait contract).
        let (head, tail) = unsafe { (&*head, &*tail) };
        let len = (head.len() + tail.len()) as u16;
        let config = reaches_the_kernel(addr, len);
        if let Some(mode) = mode_in(addr, head, tail) {
            self.shared.goals_at_rest_before(mode);
        }
        if config {
            self.shared.config_commit_begin();
        }
        // SAFETY: `write` checked these bytes at `addr` on this table with
        // `check_split` and the caller kept them unchanged (trait contract);
        // on one core no typed access overlaps one of the stores.
        unsafe { self.shared.table.store_split(addr, head, tail) };
        if config {
            self.shared.config_commit_end();
        }
        self.shared.bus_touch();
        self.after_commit(addr, len);
        let mut hooks = ControlTableHooks::new(reply);
        self.shared.table.run_hooks(addr, len, &mut hooks);
        hooks.finish(|| self.tel_chunks());
    }

    fn revert(&mut self) {
        self.revert_dangling();
    }
}

impl Dispatcher<'_> {
    /// The row a `tel_count` write arms with: none while a shunt burst is
    /// ARMED or CAPTURING, or its arm is committed and the kernel has not
    /// judged it yet (IDLE with `burst_arm` at 1: the kernel judges at its next
    /// tick, which can land before this arm's lend), so the arm parks and
    /// the write still acks. DONE holds nothing: the capture is over.
    fn tel_chunks(&self) -> Chunks {
        use crate::regions::field::{burst::window, control};
        let t = &self.shared.table;
        match t.get(window::BURST_STATE) {
            burst_state::ARMED | burst_state::CAPTURING => Chunks::NONE,
            burst_state::IDLE if t.get(control::burst::BURST_ARM) == 1 => Chunks::NONE,
            _ => {
                use control::tel as c;
                Chunks::two(
                    Chunk::new(t.get(c::TEL_CHUNK0_ADDR), t.get(c::TEL_CHUNK0_LEN)),
                    Chunk::new(t.get(c::TEL_CHUNK1_ADDR), t.get(c::TEL_CHUNK1_LEN)),
                )
            }
        }
    }

    fn send<R: Reply>(reply: &mut R, status: Status) {
        // TX overflow is a sizing bug, not a runtime error -- bench telemetry
        // catches it at integration.
        let _ = reply.send_status(status);
    }

    /// Empty-payload status gated on the reply contract (protocol sec 4.3 layer 2).
    fn ack<R: Reply>(alert: bool, ctx: &RequestCtx, result: Result<(), Error>, reply: &mut R) {
        let code = match result {
            Ok(()) => ResultCode::Ok,
            Err(e) => error_to_result(e),
        };
        Self::ack_code(alert, ctx, code, reply);
    }

    /// As [`Self::ack`] with an explicit result code (the store's `hardware`
    /// verdict has no `Error` mapping).
    fn ack_code<R: Reply>(alert: bool, ctx: &RequestCtx, code: ResultCode, reply: &mut R) {
        if !ctx.may_reply {
            return;
        }
        Self::send(
            reply,
            Status {
                result: code,
                alert,
                data: Payload::EMPTY,
            },
        );
    }

    /// The post-commit bookkeeping every committed span gets: the unsaved
    /// bit, a position table command, a stall permit grant, then the
    /// generation a posted COMMIT's verdict is judged under.
    fn after_commit(&self, addr: u16, len: u16) {
        self.mark_unsaved_if_persistent(addr, len);
        self.shared.pos_lut_after_commit(addr, len);
        self.shared.permit_after_commit(addr, len);
        self.shared.data_state_after_commit(addr, len);
    }

    /// protocol sec 8.4 unsaved: a committed span landing in CONFIG, CALIB or
    /// PROFILE sets the telemetry unsaved bit (a successful SAVE clears
    /// it); a position table STORE or COMMIT marks it at its run
    /// (`pos_lut_after_commit`).
    fn mark_unsaved_if_persistent(&self, addr: u16, len: u16) {
        // CONFIG, CALIB and PROFILE are adjacent (`regions::SAVED_START`),
        // so one range is their whole intersect test.
        let end = addr.saturating_add(len);
        if addr < SAVED_END && end > SAVED_START {
            let f = crate::regions::field::telemetry::common::STATUS_FLAGS;
            let t = &self.shared.table;
            t.set(f, t.get(f) | StatusFlags::UNSAVED);
        }
    }

    fn instruction_error<R: Reply>(&mut self, alert: bool, ctx: &RequestCtx, reply: &mut R) {
        if !ctx.may_reply {
            return;
        }
        Self::send(
            reply,
            Status {
                result: ResultCode::Instruction,
                alert,
                data: Payload::EMPTY,
            },
        );
    }

    fn ping<R: Reply>(&mut self, alert: bool, ctx: &RequestCtx, reply: &mut R) {
        if !ctx.may_reply {
            return;
        }
        // model_number + firmware_version are contiguous at the common-block
        // front, 4-aligned: the TX engine copies them with one word load.
        let data = self
            .shared
            .table
            .span(crate::regions::identity::addr::common::MODEL_NUMBER, 4)
            .unwrap_or(&[]);
        // SAFETY: the span lies in the shared table, which outlives the reply,
        // and every store into it is one whole unit on this core.
        let data = unsafe { Payload::new(data) };
        Self::send(
            reply,
            Status {
                result: ResultCode::Ok,
                alert,
                data,
            },
        );
    }

    fn read<R: Reply>(
        &mut self,
        alert: bool,
        ctx: &RequestCtx,
        addr: u16,
        count: u16,
        reply: &mut R,
    ) {
        if !ctx.may_reply {
            return;
        }
        if count == 0 {
            return Self::send(
                reply,
                Status {
                    result: ResultCode::Range,
                    alert,
                    data: Payload::EMPTY,
                },
            );
        }
        if count > MAX_PAYLOAD as u16 {
            return Self::send(
                reply,
                Status {
                    result: ResultCode::Limit,
                    alert,
                    data: Payload::EMPTY,
                },
            );
        }
        match self.shared.table.span(addr, count) {
            Ok(data) => Self::send(
                reply,
                Status {
                    result: ResultCode::Ok,
                    alert,
                    // SAFETY: as in `ping`.
                    data: unsafe { Payload::new(data) },
                },
            ),
            Err(_) => Self::send(
                reply,
                Status {
                    result: ResultCode::Range,
                    alert,
                    data: Payload::EMPTY,
                },
            ),
        }
    }

    /// PROFILE read (protocol sec 4.2): resolve the slot's span words against the live
    /// table and gather-send the concatenation. Errors are read-time (protocol sec 4.3):
    /// a bad slot index, an empty slot, or an out-of-bounds span is `range`;
    /// a total past the frame ceiling is `limit`.
    fn read_profile<R: Reply>(&mut self, alert: bool, ctx: &RequestCtx, slot: u8, reply: &mut R) {
        if !ctx.may_reply {
            return;
        }
        let nack = |reply: &mut R, result: ResultCode| {
            Self::send(
                reply,
                Status {
                    result,
                    alert,
                    data: Payload::EMPTY,
                },
            )
        };
        if slot as usize >= PROFILE_SLOTS {
            return nack(reply, ResultCode::Range);
        }
        let first = slot as usize * SPANS_PER_SLOT;
        let words: [SpanWord; SPANS_PER_SLOT] = core::array::from_fn(|i| {
            PROFILE_WORDS
                .at(first + i)
                .map_or(SpanWord::DISABLED, |w| self.shared.table.get(w))
        });
        const { assert!(SPANS_PER_SLOT <= GATHER_MAX) };
        let mut spans: Vec<Payload, GATHER_MAX> = Vec::new();
        let mut total: u16 = 0;
        for w in words {
            let Some((addr, count)) = w.span() else {
                continue; // disabled word: skipped, not a terminator (protocol sec 4.2)
            };
            let count = u16::from(count);
            let Ok(data) = self.shared.table.span(addr, count) else {
                return nack(reply, ResultCode::Range);
            };
            // SAFETY: as in `ping`.
            if spans.push(unsafe { Payload::new(data) }).is_err() {
                return nack(reply, ResultCode::Limit);
            }
            total += count;
        }
        // The slice is taken once, before the empty test. A borrow after the
        // test costs every reply, because the shared reply staging then loses
        // the fact that each caller passes at least one span.
        let spans = spans.as_slice();
        if spans.is_empty() {
            return nack(reply, ResultCode::Range);
        }
        if total > MAX_PAYLOAD as u16 {
            return nack(reply, ResultCode::Limit);
        }
        let _ = reply.send_status_gather(ResultCode::Ok, alert, spans);
    }

    /// Write, the spine way: check it (a held write also stages above a
    /// watermark), ack per the reply contract, but leave the live table
    /// untouched until the verdict's [`Dispatch::commit`]. A validation reject
    /// nacks with nothing staged (`Done`, no commit owed); a held write
    /// overflowing the staging buffer (a COMMIT drains it) nacks `Busy`,
    /// nothing staged.
    fn write<R: Reply>(
        &mut self,
        alert: bool,
        ctx: &RequestCtx,
        addr: u16,
        data: FrameBytes<'_>,
        hold: bool,
        reply: &mut R,
    ) -> Dispatched {
        let (head, tail) = data.segments();
        let mut checked = self.shared.table.check_split(addr, head, tail);
        let pending = if hold {
            let snap = self.staged.snapshot();
            if checked.is_ok() {
                // SAFETY: `head` and `tail` passed `check_split` at `addr` on
                // this table just above and are the same slices.
                checked = unsafe {
                    self.shared
                        .table
                        .stage_split_unchecked(addr, head, tail, self.staged)
                };
            }
            PendingWrite::Held { snap }
        } else {
            PendingWrite::Plain { addr, head, tail }
        };
        match checked {
            Ok(()) => {
                Self::ack(alert, ctx, Ok(()), reply);
                *self.pending = pending;
                Dispatched::Pending
            }
            Err(Error::StagingFull) => {
                if ctx.may_reply {
                    Self::send(
                        reply,
                        Status {
                            result: ResultCode::Busy,
                            alert,
                            data: Payload::EMPTY,
                        },
                    );
                }
                Dispatched::Done
            }
            // Bounds / rule / lock reject: validate pushed nothing. Nack now;
            // the error reply is sequenced iff the CRC passes.
            Err(e) => {
                Self::ack(alert, ctx, Err(e), reply);
                Dispatched::Done
            }
        }
    }

    fn apply_commit<R: Reply>(&mut self, alert: bool, ctx: &RequestCtx, reply: &mut R) {
        // Capture each entry's span before the commit clears the buffer, so
        // hooks fire on the applied values (apply-then-events, mirroring write).
        let mut spans: Vec<(u16, u16), STAGE_WRITES> = Vec::new();
        let mut config = false;
        let mut mode = None;
        for (addr, data) in self.staged.iter() {
            let len = data.len() as u16;
            config |= reaches_the_kernel(addr, len);
            mode = mode_in(addr, data, &[]).or(mode);
            // SAFETY: `StagedWrites::iter` gives at most `STAGE_WRITES` writes,
            // the capacity of `spans`.
            unsafe { spans.push_unchecked((addr, len)) };
        }
        if let Some(mode) = mode {
            self.shared.goals_at_rest_before(mode);
        }
        // one count pair per frame: every span of the COMMIT is one set
        if config {
            self.shared.config_commit_begin();
        }
        for (addr, data) in self.staged.iter() {
            // SAFETY: `write` staged each entry on this table type only
            // after `check_split` passed it, and on one core no typed access
            // overlaps one of the stores.
            unsafe { self.shared.table.store_split(addr, data, &[]) };
        }
        self.staged.clear();
        Self::ack(alert, ctx, Ok(()), reply);
        let mut hooks = ControlTableHooks::new(reply);
        for &(addr, len) in spans.iter() {
            self.after_commit(addr, len);
            self.shared.table.run_hooks(addr, len, &mut hooks);
        }
        hooks.finish(|| self.tel_chunks());
        // closed after the hooks, not right behind the stores: the ack
        // between would be compiled twice, once per outcome
        if config {
            self.shared.config_commit_end();
        }
    }

    /// protocol sec 8.2 ENUM: reply with the full UID iff ours begins with the queried
    /// prefix. A mismatch stays silent -- on the broadcast wire, silence and
    /// collision garbage are the host's two tree-descent signals, and a nack
    /// would only manufacture collisions.
    fn enumerate<R: Reply>(
        &mut self,
        alert: bool,
        ctx: &RequestCtx,
        prefix_len: u8,
        prefix: FrameBytes<'_>,
        reply: &mut R,
    ) {
        if !ctx.may_reply {
            return;
        }
        let uid = self.shared.uid();
        if !(EnumReq { prefix_len, prefix }).matches(uid) {
            return;
        }
        Self::send(
            reply,
            Status {
                result: ResultCode::Ok,
                alert,
                // SAFETY: the UID is written only before interrupts are on
                // and lives as long as `Shared`.
                data: unsafe { Payload::new(uid) },
            },
        );
    }

    /// protocol sec 8.2 ASSIGN: the servo whose UID matches takes the id -- applied
    /// immediately (`set_id`, not the deferred `stage_id`) so the ack leaves
    /// from the new id, and mirrored into the config ID register so a later
    /// SAVE persists it (volatile until then). Non-matching servos stay
    /// silent; the sole matching servo can nack without colliding.
    fn assign<R: Reply>(
        &mut self,
        alert: bool,
        ctx: &RequestCtx,
        uid: FrameBytes<'_>,
        new_id: u8,
        reply: &mut R,
    ) {
        if uid != FrameBytes::from(&self.shared.uid()[..]) {
            return;
        }
        if Id::try_unicast(new_id).is_none() {
            let e = Error::Validation(control_table::ValidationKind::Compare);
            return Self::ack(alert, ctx, Err(e), reply);
        }
        use crate::regions::field::{config, telemetry};
        let t = &self.shared.table;
        t.set(config::common::ID, new_id);
        let f = telemetry::common::STATUS_FLAGS;
        t.set(f, t.get(f) | StatusFlags::UNSAVED);
        reply.set_id(new_id);
        Self::ack(alert, ctx, Ok(()), reply);
    }

    fn mgmt<R: Reply>(
        &mut self,
        alert: bool,
        ctx: &RequestCtx,
        op: MgmtOp,
        args: FrameBytes,
        reply: &mut R,
    ) {
        match op {
            MgmtOp::Save => self.save(alert, ctx, reply),
            MgmtOp::Factory => self.factory(alert, ctx, reply),
            MgmtOp::Reboot => self.reboot(alert, ctx, args, reply),
            // ENUM/ASSIGN/CAL decode to dedicated Request variants; one
            // arriving Mgmt-wrapped is answered like any unknown op, and so
            // is a sub-op this firmware does not know.
            _ => self.instruction_error(alert, ctx, reply),
        }
    }

    /// protocol sec 8.4 SAVE -- the only flash-touching operation. Torque gates it (the
    /// ms-scale program stall is the mid-motion hazard, not the data), and
    /// the ack leaves AFTER the store returns: ack == durable, and a failed
    /// program surfaces as `hardware` instead of a lie. A posted data job
    /// runs here first (a COMMIT the main loop has not judged yet must not
    /// persist as the identity) and the position table settles to what the
    /// kernel applies; success clears the unsaved bit and both store bits
    /// (`StatusFlags::SAVE_CLEARS`).
    fn save<R: Reply>(&mut self, alert: bool, ctx: &RequestCtx, reply: &mut R) {
        if self
            .shared
            .table
            .get(crate::regions::field::control::lifecycle::TORQUE_ENABLE)
        {
            return Self::ack(alert, ctx, Err(Error::Access), reply);
        }
        self.shared.data_job_service();
        self.shared.pos_lut_settle();
        let saved = self.persist_table();
        let code = match saved {
            Ok(()) => {
                let f = crate::regions::field::telemetry::common::STATUS_FLAGS;
                let t = &self.shared.table;
                t.set(f, t.get(f) - StatusFlags::SAVE_CLEARS);
                ResultCode::Ok
            }
            Err(StoreError) => ResultCode::Hardware,
        };
        Self::ack_code(alert, ctx, code, reply);
    }

    /// Stream the persisted regions into the store -- the slices borrow the
    /// table in place (no staging copy); blocking for the erase +
    /// program duration.
    fn persist_table(&self) -> Result<(), StoreError> {
        let store = self.shared.store().ok_or(StoreError)?;
        self.shared.table.zero_reserved_persistent();
        // Bounded by the region consts -- the reads cannot fail; the fallback
        // keeps the no-panic contract.
        // SAFETY: SAVE runs in bus dispatch, the only context that stores
        // CONFIG, PROFILE and CALIB after boot, and the slices end with
        // this call.
        let region = |addr, len| unsafe { self.shared.table.span(addr, len).map(|s| &*s) };
        let config: &[u8; CONFIG_LEN] = region(CONFIG_BASE_ADDR, CONFIG_REGION_SIZE)
            .ok()
            .and_then(|s| s.try_into().ok())
            .ok_or(StoreError)?;
        let profile: &[u8; PROFILE_LEN] = region(PROFILE_BASE_ADDR, PROFILE_REGION_SIZE)
            .ok()
            .and_then(|s| s.try_into().ok())
            .ok_or(StoreError)?;
        let calib: &[u8; CALIB_LEN] = region(CALIB_BASE_ADDR, CALIB_REGION_SIZE)
            .ok()
            .and_then(|s| s.try_into().ok())
            .ok_or(StoreError)?;
        self.shared.with_pos_lut(|k| {
            let lut = k.first_chunk().ok_or(StoreError)?;
            store.save(config, profile, calib, lut)
        })
    }

    /// protocol sec 8.5 REBOOT: the mode, and the bootloader's rate (protocol sec 8.6), are
    /// required args; without them the REBOOT nacks `range` and the servo
    /// stays up.
    fn reboot<R: Reply>(&mut self, alert: bool, ctx: &RequestCtx, args: FrameBytes, reply: &mut R) {
        let Some(reboot) = Reboot::parse(args) else {
            return Self::ack_code(alert, ctx, ResultCode::Range, reply);
        };
        Self::ack(alert, ctx, Ok(()), reply);
        reply.stage_reboot(reboot);
    }

    /// protocol sec 8.5 FACTORY: wipe both saved slots, ack, then stage the reboot that
    /// re-seeds board defaults -- the erased store IS the factory state.
    /// Same torque gate as SAVE (erase is the same stall class, and it ends
    /// in a reboot); a failed wipe nacks `hardware` and does NOT reboot.
    fn factory<R: Reply>(&mut self, alert: bool, ctx: &RequestCtx, reply: &mut R) {
        if self
            .shared
            .table
            .get(crate::regions::field::control::lifecycle::TORQUE_ENABLE)
        {
            return Self::ack(alert, ctx, Err(Error::Access), reply);
        }
        let wiped = self.shared.store().ok_or(StoreError).and_then(|s| s.wipe());
        match wiped {
            Ok(()) => {
                Self::ack(alert, ctx, Ok(()), reply);
                // FACTORY takes no args: it always comes back as the app.
                reply.stage_reboot(Reboot::App);
            }
            Err(StoreError) => Self::ack_code(alert, ctx, ResultCode::Hardware, reply),
        }
    }
}
