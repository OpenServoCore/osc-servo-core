use osc_protocol::FrameBytes;
use osc_protocol::wire::{MgmtOp, ResultCode};

use crate::BaudRate;
use crate::tel::Chunks;

/// MGMT REBOOT args at this servo's rates.
pub type Reboot = osc_protocol::frame::RebootReq<BaudRate>;

/// Reply-side runtime failure. Overflow is a sizing bug (reply exceeds the
/// bus's staging buffer); Busy means a previous reply is still draining.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SendError {
    Busy,
    Overflow,
}

/// One encoded status reply, data-centric per driver-pattern sec 7.4: the bus
/// derives all wire placement (frame layout, chain slot timing, PAD) from
/// its cached request state; core hands only result + payload.
/// `alert` mirrors the device-level alarm state (protocol sec 4.3 layer 3).
pub struct Status {
    pub result: ResultCode,
    pub alert: bool,
    pub data: Payload,
}

/// A reply's bytes, or one span of a gathered reply: a raw span that can
/// point into the shared table (`RegisterFile::span`), which another context
/// stores, so it is read one load per field and never as a slice.
#[repr(transparent)]
#[derive(Copy, Clone)]
pub struct Payload(*const [u8]);

impl Payload {
    pub const EMPTY: Payload = Payload(&[]);

    /// # Safety
    ///
    /// `data` stays readable for its length until the reply that carries
    /// it is staged, and whatever stores those bytes meanwhile stores whole
    /// fields.
    pub const unsafe fn new(data: *const [u8]) -> Self {
        Payload(data)
    }

    pub fn as_ptr(self) -> *const [u8] {
        self.0
    }

    /// `spans` as the raw spans they hold.
    pub fn raw(spans: &[Payload]) -> &[*const [u8]] {
        // SAFETY: `Payload` is `repr(transparent)` over `*const [u8]`.
        unsafe { &*(spans as *const [Payload] as *const [*const [u8]]) }
    }
}

/// A decoded instruction addressed to this servo; addressing and group-op
/// slot resolution already done by the bus. Core sees no wire bytes.
pub enum Request<'a> {
    Ping,
    Read {
        addr: u16,
        count: u16,
    },
    /// READ/GREAD with the PROFILE flag: reply with the named slot's spans
    /// concatenated (protocol sec 4.2).
    ReadProfile {
        slot: u8,
    },
    Write {
        addr: u16,
        data: FrameBytes<'a>,
        hold: bool,
    },
    Commit,
    /// MGMT ENUM (protocol sec 8.2): reply with the full UID iff ours begins with the
    /// prefix; silent otherwise.
    Enumerate {
        prefix_len: u8,
        prefix: FrameBytes<'a>,
    },
    /// MGMT ASSIGN (protocol sec 8.2): the servo whose UID matches takes `new_id`
    /// immediately and acks from it.
    Assign {
        uid: FrameBytes<'a>,
        new_id: u8,
    },
    /// MGMT CAL (protocol sec 8.3, broadcast-only): `gaps + 1` bare breaks spaced
    /// `gap_us` apart follow this frame -- the host-crystal ruler the bus
    /// measures its clock against.
    Calibrate {
        gap_us: u16,
        gaps: u8,
    },
    Mgmt {
        op: MgmtOp,
        args: FrameBytes<'a>,
    },
    /// Valid frame the bus cannot resolve (unknown opcode/flag combination).
    /// Dispatch answers `ResultCode::Instruction` (protocol sec 4.3 layer 2).
    Unsupported,
}

/// Bus-derived context core may not derive itself.
#[derive(Copy, Clone)]
pub struct RequestCtx {
    /// The wire contract permits a status for this request (false for
    /// NOREPLY-flagged instructions and non-acking broadcasts).
    pub may_reply: bool,
}

/// Max spans per gathered status -- mirrors the profile region's slot width
/// (`regions::profile::SPANS_PER_SLOT`).
pub const GATHER_MAX: usize = 8;

/// Dispatcher-facing reply surface.
pub trait Reply {
    fn send_status(&mut self, status: Status) -> Result<(), SendError>;
    /// Scattered status (protocol sec 4.2): the payload is `spans` concatenated in order --
    /// the bus copies them once into its snapshot and streams one frame.
    /// `spans` holds at most [`GATHER_MAX`] entries.
    fn send_status_gather(
        &mut self,
        result: ResultCode,
        alert: bool,
        spans: &[Payload],
    ) -> Result<(), SendError>;
    /// Deferred ID change -- applies after the in-flight TX completes.
    fn stage_id(&mut self, id: u8);
    /// Immediate ID change -- a status staged after this call already carries
    /// the new id (the ASSIGN ack leaves from it, protocol sec 8.2).
    fn set_id(&mut self, id: u8);
    /// Deferred baud change -- applied at TX complete so the ack leaves at the old rate.
    fn stage_baud(&mut self, baud: BaudRate);
    /// Immediate: the bus caches this for chain-reclaim timing (protocol sec 5).
    fn set_response_deadline(&mut self, us: u16);
    /// TEL burst arm, fired once per commit that wrote `tel_count`: stream
    /// `count` rows of `chunks` as `Stream` status frames once the line is
    /// host-silent. `count` 0 disarms (the dispatcher passes 0 for chunks
    /// that are no row, `RowCheck::valid`), and so does a line not at
    /// `tel::BAUD`. The bus zeroes `tel_count` once the arm ends: refused,
    /// its lend dropped, or its LAST frame out (protocol sec 4.4).
    fn tel_arm(&mut self, chunks: Chunks, count: u16);
    /// Deferred reboot, honored after any in-flight TX drains.
    fn stage_reboot(&mut self, reboot: Reboot);
    /// MGMT CAL accepted (protocol sec 8.3): the bus measures the announced break train
    /// against its own clock and trims the oscillator from it.
    fn begin_clock_cal(&mut self, gap_us: u16, gaps: u8);
}

/// Outcome of a [`Dispatch::dispatch`]: whether a table effect was staged.
pub enum Dispatched {
    /// No table effect -- nothing awaits a verdict in the dispatcher (any
    /// staged reply is the bus's wire effect to gate).
    Done,
    /// A table effect is staged; the caller owes the verdict --
    /// [`Dispatch::commit`] on CRC pass, [`Dispatch::revert`] on fail.
    Pending,
}

/// Single-shot typed dispatch: the bus hands one fully-decoded request plus
/// its ctx. `R` is generic per call so the hot path avoids `dyn Reply`.
///
/// Dispatch-before-verdict is the spine: `dispatch` runs before the frame's
/// CRC verdict and STAGES effects -- the reply through `R` (the wire effect,
/// sent or dropped by the bus) and checked writes (the table effect, gated by
/// [`Self::commit`]/[`Self::revert`]). COMMIT and MGMT
/// cannot stage their effects; the bus routes them verdict-first (CRC checked
/// before dispatch), and `dispatch` applies them directly on that contract.
pub trait Dispatch {
    fn dispatch<R: Reply>(
        &mut self,
        req: &Request<'_>,
        ctx: RequestCtx,
        reply: &mut R,
    ) -> Dispatched;

    /// Verdict pass: promote the staged table effect -- a plain write applies
    /// into the live table and fires its hooks; a held write keeps its
    /// entries for a later COMMIT. The bus commits before it sequences the
    /// staged reply, so the ack never leaves ahead of the effect.
    ///
    /// # Safety
    /// The bytes of the request whose `dispatch` returned
    /// [`Dispatched::Pending`] must still be readable and unchanged: a plain
    /// write stores straight from them. A frame's bytes stay in the RX ring
    /// until the host sends about another 254 bytes.
    unsafe fn commit<R: Reply>(&mut self, reply: &mut R);

    /// Verdict fail (or frame died): discard the staged table effect.
    fn revert(&mut self);
}
