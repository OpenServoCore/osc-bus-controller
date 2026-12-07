//! `BusController`: the bus controller's engine composite. One outstanding
//! command; every protocol deadline (RESPONSE_DEADLINE windows, fault
//! pacing, the CAL train grid, the rescue pulse) executes here, never
//! client-side.
//!
//! Sans-io surface: `submit` accepts one [`StagedCommand`], whose bytes are already
//! in the [`FrameStore`] where the frame is sent from. The chip (or a
//! simulation) calls `poll` freely plus `on_tx_complete`/`on_deadline` from
//! its ISRs,
//! and `poll` yields [`Event`]s - streamed statuses, then exactly one
//! [`Terminal`]. Only the CAL train is time-critical inside `on_deadline`
//! (break placement rides ISR entry); every other transition times off
//! `now()` in `poll`, so the hardware compare is just a wake.

mod framer;
mod payload;
mod shape;
mod tb_framer;

#[cfg(test)]
mod tests;

use dma_buffers::ring::RingArray;
use osc_protocol::frame::Header;
use osc_protocol::tel;
use osc_protocol::wire::{self, Id, Inst};
use osc_servo_abi::baud::BaudRate;
use osc_servo_abi::table::config::DEFAULT_RESPONSE_DEADLINE_US;

use core::ops::Range;

use crate::command::{Command, Outcome, TbExpect};
use crate::traits::{
    AfterSend, Deadline, FrameStore, Providers, RxRing, TxWire, UsartBaud, tick_reached,
};

/// The instrument side door; a same-shaped no-op without `instrument`.
#[cfg_attr(not(feature = "instrument"), path = "wireop_stub.rs")]
mod wireop;
use framer::{Framer, Step};
use shape::{Replies, Shape};
use tb_framer::{TbFramer, TbStep};

pub use payload::{Overrun, Payload};
pub use shape::InvalidReason;

/// The byte ring and the mark ring of the providers `P`.
type RxBytes<P> = <<P as Providers>::Ring as RxRing>::Bytes;
type RxMarks<P> = <<P as Providers>::Ring as RxRing>::Marks;

/// Where bytes are in the frame store.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Span {
    pub at: usize,
    pub len: usize,
}

impl Span {
    /// One past the last byte, or `usize::MAX` for a span that does not
    /// fit in `usize`.
    pub const fn end(self) -> usize {
        self.at.saturating_add(self.len)
    }
}

/// One bus command as the engine takes it: [`Command`] with each payload
/// named by where it is in the frame store. The engine writes the frame's
/// header in the bytes ahead of the payload ([`OSC_HEAD`] or [`TB_HEAD`] of
/// them) and the CRC in the two behind it, and sends the frame from there.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum StagedCommand {
    /// [`Command::Exchange`].
    Exchange { id: Id, inst: Inst, payload: Span },
    /// [`Command::ExchangeStream`].
    ExchangeStream {
        id: Id,
        inst: Inst,
        payload: Span,
        window_us: u32,
    },
    /// [`Command::Rescue`].
    Rescue,
    /// [`Command::BusBaud`].
    BusBaud { bps: u32 },
    /// [`Command::SetResponseDeadline`].
    SetResponseDeadline { us: u16, flash_stall_us: u32 },
    /// [`Command::TbExchange`].
    TbExchange {
        cmd: u8,
        addr: u32,
        flags: u8,
        data: Span,
        expect: TbExpect,
    },
}

/// Bytes an osc frame's header takes ahead of its payload: `ID LEN INST`.
pub const OSC_HEAD: usize = 3;
/// Bytes a tinyboot frame's header takes ahead of its data
/// (adapter-protocol sec 8.1).
pub const TB_HEAD: usize = tb_framer::HEADER;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum SubmitError {
    /// One outstanding command, ever - including an unconsumed terminal.
    Busy,
    /// Refused before the wire, for the reason given.
    Invalid(InvalidReason),
}

impl core::fmt::Display for SubmitError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            SubmitError::Busy => f.write_str("a command is outstanding"),
            SubmitError::Invalid(r) => write!(f, "invalid command: {r}"),
        }
    }
}

impl core::error::Error for SubmitError {}

/// Wire-level evidence gathered over one command, attached to its terminal.
/// The ENUM walk's collision verdicts (clean / garble / quiet) are client
/// policy over these counts - the walk never lives in the engine.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct WireEvidence {
    /// CRC-clean status frames delivered (a TEL burst can run to
    /// thousands).
    pub statuses: u16,
    /// Ring bytes that anchored no clean status (junk, CRC failures, and
    /// any rogue non-status frame).
    pub garble: u16,
    /// Garble arrived after the last clean frame - the protocol sec 8.2 trailing-
    /// energy signal.
    pub garble_after_last_frame: bool,
    /// Whole RX rings that landed before the walk read them (the consumer
    /// stalled, not the wire); the garble that follows is their wreckage.
    pub laps: u16,
}

/// The one record that closes a command. `tick` is raw engine ticks
/// (`Deadline::TICKS_PER_US` converts); the adapter protocol advertises the
/// rate once rather than converting per record.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct Terminal {
    pub outcome: Outcome,
    pub tick: u32,
    pub evidence: WireEvidence,
}

/// Pulled by the caller until `None`; an adapter's protocol server turns
/// these into response records. Statuses stream before their terminal.
///
/// A reply's payload stays in the receive ring as a [`Payload`], which the
/// caller copies out before its next call to the engine. The engine reads a
/// frame's header and CRC in the ring too, before the event. A payload copy
/// that succeeds also proves that those bytes were intact. The event of a
/// payload that is not copied has no such check.
#[non_exhaustive]
pub enum Event<'a, R: RxRing> {
    Status {
        /// GREAD list position; 0 for unicast; arrival order under Collect.
        /// For TEL burst frames a wrapping arrival index - the payload's
        /// stream_seq is the real ordering.
        slot: u8,
        id: Id,
        inst: Inst,
        payload: Payload<'a, R>,
    },
    /// A clean tinyboot reply (adapter-protocol sec 8.2); `slot` is its
    /// arrival index.
    TbFrame {
        slot: u8,
        cmd: u8,
        status: u8,
        addr: u32,
        flags: u8,
        data: Payload<'a, R>,
    },
    Done(Terminal),
    /// An instrument wire op (raw send / burst / pulse) finished; `tick` is
    /// the wire-release moment. Never emitted without `instrument`.
    WireDone {
        tick: u32,
    },
}

// By hand: a derive would ask `R: Debug` of every provider.
impl<R: RxRing> core::fmt::Debug for Event<'_, R> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Event::Status {
                slot,
                id,
                inst,
                payload,
            } => f
                .debug_struct("Status")
                .field("slot", slot)
                .field("id", id)
                .field("inst", inst)
                .field("payload", payload)
                .finish(),
            Event::TbFrame {
                slot,
                cmd,
                status,
                addr,
                flags,
                data,
            } => f
                .debug_struct("TbFrame")
                .field("slot", slot)
                .field("cmd", cmd)
                .field("status", status)
                .field("addr", addr)
                .field("flags", flags)
                .field("data", data)
                .finish(),
            Event::Done(t) => f.debug_tuple("Done").field(t).finish(),
            Event::WireDone { tick } => f.debug_struct("WireDone").field("tick", tick).finish(),
        }
    }
}

enum State {
    Idle,
    /// Enforced bus silence before the TX (protocol sec 3.4): after garble, a
    /// rate change or a cancel.
    Pacing(Plan),
    /// Frame armed on the wire; waiting for the chip's `on_tx_complete`.
    Transmitting(Plan),
    /// CAL train: `left` breaks still to send on the `gap`-tick grid.
    Training {
        left: u16,
        gap: u32,
    },
    /// Rescue pulse held dominant until the deadline.
    RescueHold,
    /// An osc exchange's replies.
    Awaiting(Await),
    /// A tinyboot exchange's replies, in one fixed window. With `collect`
    /// the await gathers every reply until the window ends, else the first
    /// clean reply completes it.
    TbAwaiting {
        collect: bool,
    },
    /// An instrument wire op owns the engine.
    #[cfg_attr(not(feature = "instrument"), allow(dead_code))]
    Wire(wireop::Phase),
}

/// The frame of the exchange being sent, and what it owes back.
#[derive(Copy, Clone)]
enum Plan {
    Osc(Shape),
    Tb(TbPlan),
}

/// What an osc await waits for. A shape that owes no reply never awaits.
#[derive(Copy, Clone)]
enum Want {
    /// This many statuses: one for a unicast, one per slot of a chain.
    Count(u8),
    /// ENUM replies, until the window ends quiet.
    Collect,
    /// TEL statuses until one carries LAST, in one window never re-armed.
    Stream,
}

impl Want {
    fn of(replies: Replies) -> Option<Want> {
        match replies {
            Replies::None => None,
            Replies::Single => Some(Want::Count(1)),
            Replies::Chain(n) => Some(Want::Count(n)),
            Replies::Collect => Some(Want::Collect),
            Replies::Stream { .. } => Some(Want::Stream),
        }
    }
}

/// An osc await, set when its frame has left.
#[derive(Copy, Clone)]
struct Await {
    want: Want,
    /// The window, ticks, before the allowance per chain slot.
    window: u32,
    /// The allowance per chain slot still owed, ticks (protocol sec 7): the
    /// largest of RESPONSE_DEADLINE, the readiness lag and the wire time of
    /// the largest frame. 0 outside a chain.
    per_slot: u32,
    /// One starve horizon at the await's rate, ticks: the quiet that
    /// garble behind a completing status paces.
    horizon: u32,
}

impl Await {
    /// A stream's window is fixed. Every other window is pushed out by wire
    /// progress.
    fn fixed(self) -> bool {
        matches!(self.want, Want::Stream)
    }

    /// The window once `got` statuses have come. A silent slot's successor
    /// reclaims one RESPONSE_DEADLINE after it is ready (protocol sec 5),
    /// so silent slots in a row delay the next status by one each.
    fn window(self, got: u8) -> u32 {
        let Want::Count(n) = self.want else {
            return self.window;
        };
        let owed = n.saturating_sub(got) as u32;
        self.window
            .saturating_add(owed.saturating_mul(self.per_slot))
            .min(u32::MAX / 2)
    }

    /// What wire progress pushes the window out by, and what each byte a
    /// cancel leaves behind restarts the quiet by. 0 for a fixed window.
    fn rearm(self, got: u8) -> u32 {
        if self.fixed() { 0 } else { self.window(got) }
    }
}

/// Rescue pulse hold: the least a bus controller sends (protocol sec 8.1). The release
/// waits for the deadline, so the low is never shorter.
const RESCUE_HOLD_US: u32 = 1_000;
/// Await-window slack beyond deadline + reply frame time, in byte-times -
/// covers the reply gap and scheduling fuzz at any baud.
const WINDOW_MARGIN_BYTES: u32 = 16;
/// The SAVE / FACTORY flash stall the engine allows for until a
/// [`Command::SetResponseDeadline`] states one (protocol sec 8.4). Measured
/// on the OSC servo, a SAVE acks 25.7 to 25.9 ms after its request ends and
/// a FACTORY 30.4 ms, and 50 ms covers both.
pub const DEFAULT_FLASH_STALL_US: u32 = 50_000;
/// How late after a GREAD's end its slots can be ready: the readiness lag
/// of protocol sec 6, which a bus controller allows for (protocol sec 7).
pub const CHAIN_READY_LAG_US: u32 = 5_000;
/// The slowest rate the engine times, the tinyboot catalog's floor; below
/// it the byte-time arithmetic leaves u32.
pub const MIN_BPS: u32 = 9_600;
/// The fastest tick the engine times: a byte-time in ticks is computed in
/// u32 as `TICKS_PER_US * 10_000_000 / bps`.
const MAX_TICKS_PER_US: u32 = u32::MAX / (wire::CHAR_BIT_TIMES * 1_000_000);
/// Largest tinyboot data the engine sends or accepts, as large as the
/// largest osc payload.
pub const MAX_TB_PAYLOAD: usize = wire::MAX_PAYLOAD as usize;

/// Whether a client window fits: the deadline compare sees half the tick
/// range ahead.
pub const fn window_fits<D: Deadline>(window_us: u32) -> bool {
    match window_us.checked_mul(D::TICKS_PER_US) {
        Some(ticks) => ticks <= u32::MAX / 2,
        None => false,
    }
}

/// The active TbExchange's plan.
#[derive(Copy, Clone)]
struct TbPlan {
    expect: TbExpect,
    /// The fixed reply window, ticks.
    window: u32,
}

pub struct BusController<P: Providers> {
    ring: P::Ring,
    deadline: P::Deadline,
    tx: P::Tx,
    baud: P::Baud,
    framer: Framer<RxBytes<P>, RxMarks<P>>,
    tb_framer: TbFramer<RxBytes<P>>,
    store: P::Store,
    /// The frame in the store from the break on, while it is held: from
    /// submit until the wire is released.
    frame: Span,
    state: State,
    /// The UART's rate; every byte-time derives from it.
    bps: u32,
    response_deadline_us: u16,
    flash_stall_us: u32,
    /// Enforced-quiet end after garble evidence / a baud change / a
    /// cancel; `None` once reached. Quiet means ring silence (protocol sec 3.4):
    /// bytes received since `quiet_mark` restart it.
    pace_until: Option<u32>,
    quiet_mark: u32,
    /// A cancelled exchange's reply window: while its replies may still
    /// come, each received byte restarts the quiet by this much, as the
    /// await would have re-armed. 0 outside a cancel.
    rearm: u32,
    /// Current state's deadline tick (window end, pulse end, train slot).
    deadline_at: u32,
    /// Frames delivered by the active await.
    got: u8,
    /// The ring's count at the active await's last look.
    last_written: u32,
    evidence: WireEvidence,
    pending_done: Option<Terminal>,
    wire: wireop::Wire,
}

impl<P: Providers> BusController<P> {
    const STORE_LEN: usize = <P::Store as FrameStore>::LEN;

    /// `rate` is the UART's current rate as the provider configured it.
    pub fn new(
        ring: P::Ring,
        deadline: P::Deadline,
        tx: P::Tx,
        baud: P::Baud,
        store: P::Store,
        rate: BaudRate,
    ) -> Self {
        const {
            assert!(
                P::Deadline::TICKS_PER_US >= 1 && P::Deadline::TICKS_PER_US <= MAX_TICKS_PER_US,
                "Deadline::TICKS_PER_US must be from 1 to 429"
            );
            assert!(
                <RxBytes<P> as RingArray>::LEN > wire::MAX_FRAME,
                "the RX byte ring must be longer than the largest frame, 258 bytes"
            );
            assert!(
                Self::STORE_LEN >= TB_HEAD + MAX_TB_PAYLOAD + 2,
                "the frame store must hold the largest frame, 264 bytes"
            );
        }
        Self {
            ring,
            deadline,
            tx,
            baud,
            framer: Framer::new(),
            tb_framer: TbFramer::new(),
            store,
            frame: Span { at: 0, len: 0 },
            state: State::Idle,
            bps: rate.as_hz(),
            response_deadline_us: DEFAULT_RESPONSE_DEADLINE_US,
            flash_stall_us: DEFAULT_FLASH_STALL_US,
            pace_until: None,
            quiet_mark: 0,
            rearm: 0,
            deadline_at: 0,
            got: 0,
            last_written: 0,
            evidence: WireEvidence::default(),
            pending_done: None,
            wire: wireop::Wire::new(),
        }
    }

    /// One outstanding op ever, an unconsumed terminal included.
    pub fn busy(&self) -> bool {
        !matches!(self.state, State::Idle) || self.pending_done.is_some() || self.wire.busy()
    }

    /// The current engine tick, in the tick domain of every terminal and
    /// wire release.
    pub fn now(&self) -> u32 {
        self.deadline.now()
    }

    /// The UART's rate, raw bps (off-catalog rates included).
    pub fn bps(&self) -> u32 {
        self.bps
    }

    pub fn response_deadline_us(&self) -> u16 {
        self.response_deadline_us
    }

    /// The SAVE / FACTORY flash stall the reply windows allow for, us.
    pub fn flash_stall_us(&self) -> u32 {
        self.flash_stall_us
    }

    /// The bytes at `range` of the frame store, for the caller that parses
    /// requests where they are.
    ///
    /// # Errors
    ///
    /// [`SubmitError::Busy`] when `range` shares a byte with the frame the
    /// engine still sends from ([`held`](Self::held)).
    ///
    /// # Panics
    ///
    /// Panics if `range` reaches past the store.
    pub fn store(&mut self, range: Range<usize>) -> Result<&mut [u8], SubmitError> {
        if let Some(h) = self.held()
            && range.start < h.end()
            && h.at < range.end
        {
            return Err(SubmitError::Busy);
        }
        Ok(self.store.bytes(range))
    }

    /// The bytes of the frame store the engine still sends from: a frame
    /// from its submit until the wire is released. `None` when it holds
    /// none.
    pub fn held(&self) -> Option<Span> {
        match self.state {
            State::Pacing(_) | State::Transmitting(_) => Some(self.frame),
            State::Wire(phase) => self.wire_held(phase),
            _ => None,
        }
    }

    /// Abandon the outstanding op for a new session (adapter-protocol sec 2):
    /// stop driving the wire, mid-span if need be, and drop its unconsumed
    /// events. The next frame waits until whatever the old exchange still
    /// draws from the bus has landed: the rest of its reply window, then a
    /// starve horizon of silence. A UART left at a non-osc rate returns to
    /// the rescue rate.
    pub fn cancel(&mut self) {
        let was_busy = self.busy();
        let now = self.deadline.now();
        // A cut frame may still have left whole (the UART drains what it
        // holds), so a transmitting exchange is owed its replies too.
        // A stream or tinyboot window is fixed: no byte re-arms its drain.
        let drain = match self.state {
            State::Awaiting(a) => Some((self.deadline_at, a.rearm(self.got))),
            State::TbAwaiting { .. } => Some((self.deadline_at, 0)),
            State::Transmitting(plan) => {
                let tx = self.frame.len as u32 * self.byte_ticks();
                let owed = match plan {
                    Plan::Osc(shape) => self.await_for(&shape).map(|a| (a.window(0), a.rearm(0))),
                    Plan::Tb(tb) => {
                        (!matches!(tb.expect, TbExpect::None)).then_some((tb.window, 0))
                    }
                };
                owed.map(|(window, rearm)| (now.wrapping_add(tx + window), rearm))
            }
            _ => None,
        };
        if matches!(
            self.state,
            State::Transmitting(_) | State::Training { .. } | State::RescueHold | State::Wire(_)
        ) {
            self.tx.release();
        }
        if !matches!(self.state, State::Idle) {
            self.deadline.cancel();
        }
        self.state = State::Idle;
        self.pending_done = None;
        self.evidence = WireEvidence::default();
        self.wire.cancel();
        if BaudRate::from_hz(self.bps).is_none() {
            self.set_rate(BaudRate::RESCUE);
        } else if was_busy {
            self.pace();
        }
        if let Some((end, rearm)) = drain {
            self.rearm = rearm;
            if self.pace_until.is_none_or(|until| tick_reached(end, until)) {
                self.pace_until = Some(end);
            }
        }
    }

    /// Rate change: apply, then pace (protocol sec 3.4). An osc rate keeps the
    /// provider's exact divisor; any other rate rounds one, or is refused
    /// with the rate in force kept.
    fn set_bps(&mut self, bps: u32) -> Result<(), SubmitError> {
        match BaudRate::from_hz(bps) {
            Some(rate) => self.set_rate(rate),
            None => {
                self.baud
                    .apply_raw(bps)
                    .map_err(|_| SubmitError::Invalid(InvalidReason::BadRate))?;
                self.bps = bps;
                self.pace();
            }
        }
        Ok(())
    }

    fn set_rate(&mut self, rate: BaudRate) {
        self.baud.apply(rate);
        self.bps = rate.as_hz();
        self.pace();
    }

    /// Copies the payload of `cmd` into the frame store at `at` and returns
    /// the command as the engine takes it. For a caller whose payload is not
    /// in the store yet (a simulation, a test). `at` is [`TB_HEAD`] or more.
    /// A payload that does not fit in the store is not copied, and `submit`
    /// refuses the command.
    ///
    /// # Errors
    ///
    /// [`SubmitError::Busy`] while the engine is busy, before any byte is
    /// written: the frame it may still send stays as it is.
    pub fn stage(&mut self, cmd: Command<'_>, at: usize) -> Result<StagedCommand, SubmitError> {
        if self.busy() {
            return Err(SubmitError::Busy);
        }
        // Idle, the engine holds no frame, so any byte of the store is free.
        let mut put = |bytes: &[u8]| {
            let span = Span {
                at,
                len: bytes.len(),
            };
            if span.end() <= Self::STORE_LEN {
                self.store.bytes(at..span.end()).copy_from_slice(bytes);
            }
            span
        };
        Ok(match cmd {
            Command::Exchange { id, inst, payload } => StagedCommand::Exchange {
                id,
                inst,
                payload: put(payload),
            },
            Command::ExchangeStream {
                id,
                inst,
                payload,
                window_us,
            } => StagedCommand::ExchangeStream {
                id,
                inst,
                payload: put(payload),
                window_us,
            },
            Command::Rescue => StagedCommand::Rescue,
            Command::BusBaud { bps } => StagedCommand::BusBaud { bps },
            Command::SetResponseDeadline { us, flash_stall_us } => {
                StagedCommand::SetResponseDeadline { us, flash_stall_us }
            }
            Command::TbExchange {
                cmd,
                addr,
                flags,
                data,
                expect,
            } => StagedCommand::TbExchange {
                cmd,
                addr,
                flags,
                data: put(data),
                expect,
            },
        })
    }

    pub fn submit(&mut self, req: StagedCommand) -> Result<(), SubmitError> {
        if self.busy() {
            return Err(SubmitError::Busy);
        }
        self.evidence = WireEvidence::default();
        match req {
            StagedCommand::SetResponseDeadline { us, flash_stall_us } => {
                Self::window_ticks(flash_stall_us)?;
                self.response_deadline_us = us;
                self.flash_stall_us = flash_stall_us;
                self.finish(Outcome::Complete);
            }
            StagedCommand::BusBaud { bps } => {
                if bps < MIN_BPS {
                    return Err(SubmitError::Invalid(InvalidReason::BadRate));
                }
                self.set_bps(bps)?;
                self.finish(Outcome::Complete);
            }
            StagedCommand::Rescue => {
                self.tx.claim();
                self.tx.hold_low();
                self.state = State::RescueHold;
                self.arm(
                    self.deadline
                        .now()
                        .wrapping_add(RESCUE_HOLD_US * P::Deadline::TICKS_PER_US),
                );
            }
            StagedCommand::Exchange { id, inst, payload } => {
                self.start_exchange(id, inst, payload, None)?;
            }
            StagedCommand::ExchangeStream {
                id,
                inst,
                payload,
                window_us,
            } => {
                self.start_exchange(id, inst, payload, Some(window_us))?;
            }
            StagedCommand::TbExchange {
                cmd,
                addr,
                flags,
                data,
                expect,
            } => {
                self.start_tb(cmd, addr, flags, data, expect)?;
            }
        }
        Ok(())
    }

    fn start_exchange(
        &mut self,
        id: Id,
        inst: Inst,
        payload: Span,
        stream_window_us: Option<u32>,
    ) -> Result<(), SubmitError> {
        if payload.at < OSC_HEAD || payload.end() > Self::STORE_LEN - 2 {
            return Err(SubmitError::Invalid(InvalidReason::BadSpan));
        }
        let at = payload.at - OSC_HEAD;
        let frame = Span {
            at,
            len: payload.end() + 2 - at,
        };
        let b = self.store.bytes(at..frame.end());
        let end = OSC_HEAD + payload.len;
        let mut plan = Shape::derive(id, inst, &b[OSC_HEAD..end]).map_err(SubmitError::Invalid)?;
        // The train's grid cannot be kept with breaks longer than its gap.
        if let Some((gap_us, _)) = plan.train
            && (gap_us as u32) < (wire::BREAK_BIT_TIMES * 1_000_000).div_ceil(self.bps)
        {
            return Err(SubmitError::Invalid(InvalidReason::BadPayload));
        }
        if let Some(us) = stream_window_us {
            Self::window_ticks(us)?;
            plan = plan.stream(us).map_err(SubmitError::Invalid)?;
        }
        // `derive` refuses a payload over `wire::MAX_PAYLOAD`.
        b[..OSC_HEAD].copy_from_slice(&[
            id.as_byte(),
            wire::len_for(payload.len as u8),
            inst.as_byte(),
        ]);
        let crc = osc_protocol::crc::checksum(&b[..end]);
        b[end..end + 2].copy_from_slice(&crc.to_le_bytes());
        self.frame = frame;
        self.gate_tx(Plan::Osc(plan));
        Ok(())
    }

    /// Seal the tinyboot frame around its data in the store
    /// (adapter-protocol sec 8.1):
    /// `AA 55 cmd 00 addr(3) flags len(2) data crc(2)`, all LE.
    fn start_tb(
        &mut self,
        cmd: u8,
        addr: u32,
        flags: u8,
        data: Span,
        expect: TbExpect,
    ) -> Result<(), SubmitError> {
        if data.len > MAX_TB_PAYLOAD {
            return Err(SubmitError::Invalid(InvalidReason::TooLong));
        }
        if addr > 0xFF_FFFF {
            return Err(SubmitError::Invalid(InvalidReason::BadPayload));
        }
        let window = Self::window_ticks(expect.window_us())?;
        if data.at < TB_HEAD || data.end() > Self::STORE_LEN - 2 {
            return Err(SubmitError::Invalid(InvalidReason::BadSpan));
        }
        let at = data.at - TB_HEAD;
        let frame = Span {
            at,
            len: data.end() + 2 - at,
        };
        let b = self.store.bytes(at..frame.end());
        let end = TB_HEAD + data.len;
        let [a0, a1, a2, _] = addr.to_le_bytes();
        let [n0, n1] = (data.len as u16).to_le_bytes();
        let [s0, s1] = tb_framer::SYNC;
        b[..TB_HEAD].copy_from_slice(&[
            s0,
            s1,
            cmd,
            tb_framer::STATUS_REQUEST,
            a0,
            a1,
            a2,
            flags,
            n0,
            n1,
        ]);
        let crc = tb_framer::tb_crc(0xFFFF, &b[..end]);
        b[end..end + 2].copy_from_slice(&crc.to_le_bytes());
        self.frame = frame;
        self.gate_tx(Plan::Tb(TbPlan { expect, window }));
        Ok(())
    }

    /// A client window in ticks; one that does not [`window_fits`] is
    /// refused.
    fn window_ticks(window_us: u32) -> Result<u32, SubmitError> {
        if !window_fits::<P::Deadline>(window_us) {
            return Err(SubmitError::Invalid(InvalidReason::BadPayload));
        }
        Ok(window_us * P::Deadline::TICKS_PER_US)
    }

    /// TX now, or pace first (protocol sec 3.4).
    fn gate_tx(&mut self, plan: Plan) {
        self.track_quiet(self.deadline.now());
        match self.pace_until {
            Some(until) => {
                self.state = State::Pacing(plan);
                self.arm(until);
            }
            None => self.start_tx(plan),
        }
    }

    /// Chip TC ISR: the armed frame span drained (never fired for bare
    /// breaks - see [`TxWire::send_break`]).
    pub fn on_tx_complete(&mut self) {
        match self.state {
            State::Wire(phase) => self.wire_tx_complete(phase),
            State::Transmitting(Plan::Osc(shape)) => self.osc_sent(shape),
            State::Transmitting(Plan::Tb(tb)) => self.tb_sent(tb),
            // The TC of a frame a cancel cut finds the engine idle.
            _ => {}
        }
    }

    fn osc_sent(&mut self, shape: Shape) {
        if let Some((gap_us, gaps)) = shape.train {
            // The wire stays claimed for the whole train: broadcast CAL
            // draws no reply.
            let gap = gap_us as u32 * P::Deadline::TICKS_PER_US;
            self.state = State::Training {
                left: gaps as u16 + 1,
                gap,
            };
            // The grid starts here, at the engine level, so masked main-loop
            // work served with the announce moves the whole train and keeps
            // its spacing. A section opened mid-train delays the break it covers.
            self.arm(self.deadline.now().wrapping_add(gap));
            return;
        }
        self.tx.release();
        let Some(a) = self.await_for(&shape) else {
            return self.finish(Outcome::Sent);
        };
        self.got = 0;
        self.last_written = self.ring.written();
        self.state = State::Awaiting(a);
        self.arm(self.deadline.now().wrapping_add(a.window(0)));
    }

    fn tb_sent(&mut self, tb: TbPlan) {
        self.tx.release();
        let collect = match tb.expect {
            TbExpect::None => return self.finish(Outcome::Sent),
            TbExpect::One { .. } => false,
            TbExpect::Collect { .. } => true,
        };
        self.got = 0;
        self.state = State::TbAwaiting { collect };
        self.arm(self.deadline.now().wrapping_add(tb.window));
    }

    /// Chip tick-compare ISR. Only the CAL train acts here (break placement
    /// is time-critical); everything else treats the compare as a wake and
    /// advances in `poll`.
    pub fn on_deadline(&mut self) {
        match self.state {
            State::Training { left, gap } => {
                self.tx.send_break();
                if left <= 1 {
                    self.tx.release();
                    self.finish(Outcome::Sent);
                } else {
                    self.state = State::Training {
                        left: left - 1,
                        gap,
                    };
                    // Next slot on the grid from the previous target, not
                    // from `now` - ISR entry jitter must not accumulate
                    // down the train (protocol sec 8.3: the bus controller's
                    // crystal keeps the spacing).
                    self.deadline_at = self.deadline_at.wrapping_add(gap);
                    self.deadline.set(self.deadline_at);
                }
            }
            State::Wire(phase) => self.wire_deadline(phase),
            _ => {}
        }
    }

    /// Advance the engine from ring + clock state; at most one event per
    /// call, so callers loop until `None`. Callable at any frequency.
    #[must_use = "a dropped event is lost, a terminal with it"]
    pub fn poll(&mut self) -> Option<Event<'_, P::Ring>> {
        if let Some(done) = self.pending_done.take() {
            return Some(Event::Done(done));
        }
        if let Some(tick) = self.wire.take_done() {
            return Some(Event::WireDone { tick });
        }
        let now = self.deadline.now();
        match self.state {
            State::Idle => self.track_quiet(now),
            State::Transmitting(_) | State::Training { .. } => {}
            State::Pacing(plan) => {
                self.track_quiet(now);
                match self.pace_until {
                    None => self.start_tx(plan),
                    Some(until) if until != self.deadline_at => self.arm(until),
                    Some(_) => {}
                }
            }
            State::RescueHold => {
                if tick_reached(now, self.deadline_at) {
                    self.tx.release();
                    self.set_rate(BaudRate::RESCUE);
                    self.finish(Outcome::Sent);
                }
            }
            State::Wire(phase) => self.wire_poll(now, phase),
            State::Awaiting(a) => return self.poll_await(now, a),
            State::TbAwaiting { collect } => return self.poll_tb_await(now, collect),
        }
        if let Some(tick) = self.wire.take_done() {
            return Some(Event::WireDone { tick });
        }
        self.pending_done.take().map(Event::Done)
    }

    fn poll_await(&mut self, now: u32, a: Await) -> Option<Event<'_, P::Ring>> {
        let mut emit = None;
        loop {
            let marked = self.ring.marked();
            let written = self.ring.written();
            match self
                .framer
                .step(self.ring.bytes(), written, self.ring.marks(), marked)
            {
                Step::Frame(f) if f.inst.is_status() => {
                    let last = a.fixed() && tel::stream_last(f.inst, f.payload.into());
                    emit = Some(f);
                    self.await_status(now, written, a, last);
                    break;
                }
                Step::Frame(f) => {
                    // A CRC-clean non-status while awaiting: a rogue talker.
                    // Junk for evidence purposes, but still wire progress.
                    let footprint = wire::footprint(wire::len_for(f.payload.len() as u8)) as u16;
                    self.await_junk(now, a, footprint);
                }
                Step::Garble(n) => self.await_junk(now, a, n),
                Step::Lapped(n) => {
                    self.evidence.laps = self.evidence.laps.saturating_add(n);
                }
                Step::Partial | Step::Idle => break,
            }
        }
        if let Some(f) = emit {
            let len = f.payload.len() as u16;
            return Some(Event::Status {
                slot: self.got.wrapping_sub(1),
                id: f.id,
                inst: f.inst,
                payload: self.payload(f.at, Header::SIZE, len),
            });
        }
        self.await_quiet(now, a);
        self.pending_done.take().map(Event::Done)
    }

    /// A clean status: the await completes on it (`last` is a stream's LAST
    /// flag) or re-arms.
    fn await_status(&mut self, now: u32, written: u32, a: Await, last: bool) {
        self.got = self.got.wrapping_add(1);
        self.evidence.statuses = self.evidence.statuses.saturating_add(1);
        self.evidence.garble_after_last_frame = false;
        let done = match a.want {
            Want::Count(n) => self.got == n,
            Want::Collect => false,
            Want::Stream => last,
        };
        if done {
            self.deadline.cancel();
            self.state = State::Idle;
            // Ring content no verdict consumed by terminal time is evidence,
            // not silence (see the horizon path).
            self.fold_unresolved(self.framer.unresolved(written));
            if self.evidence.garble > 0 {
                self.pace_until = Some(now.wrapping_add(a.horizon));
                self.quiet_mark = written;
            }
            self.pending_done = Some(Terminal {
                outcome: Outcome::Complete,
                tick: now,
                evidence: core::mem::take(&mut self.evidence),
            });
        } else {
            self.rearm_window(now, a);
        }
        self.last_written = written;
    }

    /// `n` ring bytes that anchored no clean status: evidence, and still
    /// wire progress.
    fn await_junk(&mut self, now: u32, a: Await, n: u16) {
        self.evidence.garble = self.evidence.garble.saturating_add(n);
        self.evidence.garble_after_last_frame = true;
        self.rearm_window(now, a);
    }

    /// No status this poll: byte-level progress since the previous poll
    /// extends the window (ring-derived, never IDLE-derived), and a window
    /// that ends closes the await.
    fn await_quiet(&mut self, now: u32, a: Await) {
        let written = self.ring.written();
        let progressed = written != self.last_written;
        self.last_written = written;
        if progressed && !a.fixed() {
            self.rearm_window(now, a);
        } else if tick_reached(now, self.deadline_at) {
            self.deadline.cancel();
            // Superimposed ENUM replies can wire-AND into a plausible frame
            // PREFIX that parks the resolver: at the horizon those bytes are
            // collision evidence, not silence - without this fold an
            // all-matcher collision reads exactly like an empty subtree.
            self.fold_unresolved(self.framer.unresolved(written));
            let outcome = match a.want {
                // Quiet horizon reached: that IS collect's completion.
                Want::Collect => Outcome::Complete,
                _ => Outcome::Timeout { slot: self.got },
            };
            self.finish(outcome);
        }
    }

    /// Wire progress pushes the window out, unless it is fixed.
    fn rearm_window(&mut self, now: u32, a: Await) {
        if !a.fixed() {
            self.deadline_at = now.wrapping_add(a.window(self.got));
            self.deadline.set(self.deadline_at);
        }
    }

    /// The tinyboot await: one fixed window, never re-armed by frames,
    /// garble or byte progress (adapter-protocol sec 8.1).
    fn poll_tb_await(&mut self, now: u32, collect: bool) -> Option<Event<'_, P::Ring>> {
        let mut emit = None;
        loop {
            let written = self.ring.written();
            match self
                .tb_framer
                .step(self.ring.bytes(), written, MAX_TB_PAYLOAD as u16)
            {
                TbStep::Frame(f) => {
                    self.got = self.got.wrapping_add(1);
                    self.evidence.statuses = self.evidence.statuses.saturating_add(1);
                    self.evidence.garble_after_last_frame = false;
                    emit = Some(f);
                    if !collect {
                        self.deadline.cancel();
                        self.fold_unresolved(self.tb_framer.unresolved(written));
                        self.finish(Outcome::Complete);
                    }
                    break;
                }
                TbStep::Garble(n) => {
                    self.evidence.garble = self.evidence.garble.saturating_add(n);
                    self.evidence.garble_after_last_frame = true;
                }
                TbStep::Lapped(n) => {
                    self.evidence.laps = self.evidence.laps.saturating_add(n);
                }
                TbStep::Partial | TbStep::Idle => break,
            }
        }
        if let Some(f) = emit {
            let len = f.data.len() as u16;
            return Some(Event::TbFrame {
                slot: self.got.wrapping_sub(1),
                cmd: f.cmd,
                status: f.status,
                addr: f.addr,
                flags: f.flags,
                data: self.payload(f.at, tb_framer::HEADER, len),
            });
        }
        if tick_reached(now, self.deadline_at) {
            self.deadline.cancel();
            self.fold_unresolved(self.tb_framer.unresolved(self.ring.written()));
            let outcome = if collect {
                Outcome::Complete
            } else {
                Outcome::Timeout { slot: 0 }
            };
            self.finish(outcome);
        }
        self.pending_done.take().map(Event::Done)
    }

    /// The handle of a reply payload `skip` bytes into the frame at `at`. A
    /// lost copy counts in the evidence the command's terminal carries:
    /// already frozen when the reply ended the command.
    fn payload(&mut self, at: u32, skip: usize, len: u16) -> Payload<'_, P::Ring> {
        let laps = match &mut self.pending_done {
            Some(t) => &mut t.evidence.laps,
            None => &mut self.evidence.laps,
        };
        Payload::new(&self.ring, laps, at, skip as u8, len)
    }

    /// `left` ring bytes no verdict consumed by terminal time: evidence,
    /// not silence.
    fn fold_unresolved(&mut self, left: u16) {
        if left > 0 {
            self.evidence.garble = self.evidence.garble.saturating_add(left);
            self.evidence.garble_after_last_frame = true;
        }
    }

    fn start_tx(&mut self, plan: Plan) {
        // Quiet-bus bootstrap: drop anything unconsumed before the TX
        // window opens. The bus controller schedules the bus, so nothing
        // received before its own frame can belong to the reply.
        match plan {
            Plan::Tb(_) => {
                // tinyboot frames carry no break (adapter-protocol sec 8.1).
                self.tb_framer.resync(self.ring.written());
                self.tx.claim();
            }
            Plan::Osc(_) => {
                self.framer.resync(self.ring.written(), self.ring.marked());
                self.tx.claim();
                self.tx.send_break();
            }
        }
        // A CAL train keeps the wire for its breaks. Every other frame gets
        // the receiver back at TC, before `on_tx_complete` can run.
        let after = match plan {
            Plan::Osc(shape) if shape.train.is_some() => AfterSend::Keep,
            _ => AfterSend::Release,
        };
        let f = self.frame;
        self.tx.send(self.store.bytes(f.at..f.end()), after);
        self.state = State::Transmitting(plan);
    }

    /// Close the command: garble evidence arms the protocol sec 3.4 pacing gap, the
    /// terminal is queued for the next `poll`.
    fn finish(&mut self, outcome: Outcome) {
        if self.evidence.garble > 0 {
            self.pace();
        }
        self.pending_done = Some(Terminal {
            outcome,
            tick: self.deadline.now(),
            evidence: core::mem::take(&mut self.evidence),
        });
        self.state = State::Idle;
    }

    /// One starve horizon of enforced bus silence at the current rate. A
    /// quiet already armed to end later, such as a cancel's drain, stands.
    fn pace(&mut self) {
        let end = self.deadline.now().wrapping_add(self.horizon());
        if self.pace_until.is_none_or(|until| tick_reached(end, until)) {
            self.pace_until = Some(end);
        }
        self.quiet_mark = self.ring.written();
    }

    /// Advance the quiet: bytes received since the last look restart it
    /// (protocol sec 3.4 counts silence), and it ends once reached.
    fn track_quiet(&mut self, now: u32) {
        let Some(until) = self.pace_until else {
            return;
        };
        let written = self.ring.written();
        if written != self.quiet_mark {
            self.quiet_mark = written;
            let fresh = now.wrapping_add(self.horizon().max(self.rearm));
            if tick_reached(fresh, until) {
                self.pace_until = Some(fresh);
            }
        } else if tick_reached(now, until) {
            self.pace_until = None;
            self.rearm = 0;
        }
    }

    fn horizon(&self) -> u32 {
        wire::STARVE_HORIZON_BYTE_TIMES * self.byte_ticks()
    }

    fn arm(&mut self, at: u32) {
        self.deadline_at = at;
        self.deadline.set(at);
    }

    /// The await that follows the TX of `shape`. `None` when it owes no
    /// reply.
    fn await_for(&self, shape: &Shape) -> Option<Await> {
        // A predecessor that breaks and then stalls holds its successor for
        // the largest frame's wire time plus RESPONSE_DEADLINE (protocol
        // sec 5): past the readiness lag at slow rates.
        let per_slot = match shape.replies {
            Replies::Chain(_) => (CHAIN_READY_LAG_US.max(self.response_deadline_us as u32)
                * P::Deadline::TICKS_PER_US)
                .max(wire::MAX_FRAME as u32 * self.byte_ticks()),
            _ => 0,
        };
        Some(Await {
            want: Want::of(shape.replies)?,
            window: self.window_for(shape),
            per_slot,
            horizon: self.horizon(),
        })
    }

    /// Await window: RESPONSE_DEADLINE + the expected reply's wire time +
    /// margin (+ the ENUM slot draw under Collect, + the flash-stall
    /// allowance on slow ops). A chain adds its slots' allowance on top
    /// (`Await::window`). An upper bound for failure detection, not a
    /// grid.
    fn window_for(&self, plan: &Shape) -> u32 {
        let t = P::Deadline::TICKS_PER_US;
        if let Replies::Stream { window_us } = plan.replies {
            return window_us.saturating_mul(t);
        }
        let byte = self.byte_ticks();
        let mut w = self.response_deadline_us as u32 * t
            + plan.reply_footprint as u32 * byte
            + WINDOW_MARGIN_BYTES * byte;
        if let Replies::Collect = plan.replies {
            w += wire::ENUM_REPLY_SLOTS as u32 * byte;
        }
        if plan.slow {
            w += self.flash_stall_us * t;
        }
        w
    }

    /// Ticks per 10-bit character at the current rate. Exact at the osc
    /// rates, rounded up elsewhere so a quiet or window never shortens;
    /// inside u32 for every `TICKS_PER_US` that `new` accepts.
    fn byte_ticks(&self) -> u32 {
        (P::Deadline::TICKS_PER_US * wire::CHAR_BIT_TIMES * 1_000_000).div_ceil(self.bps)
    }
}
