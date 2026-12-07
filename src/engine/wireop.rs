//! Instrument raw wire ops: the engine-owned side door behind the adapter
//! protocol's 0x6x family. Deliberately outside the command pipeline - no
//! Shape validation (malformed frames are the point), no reply awaits, no
//! protocol sec 3.4 pacing. What it shares with commands is the wire
//! itself: the same TxWire provider and drive discipline, the same TC
//! completion routing, and the one-owner rule - a wire op and a command
//! reject each other as Busy through the same State machine.

use crate::traits::{
    AfterSend, Deadline, FrameStore, Providers, REQUEST_BUFFER_LEN, TxWire, UsartBaud, tick_reached,
};

use super::shape::InvalidReason;
use super::{BusController, MIN_BPS, Span, State, SubmitError};

enum Mode {
    /// One break-framed span: the whole op.
    Single,
    /// Length-prefixed frames (`len(1) bytes` repeated), fired
    /// back-to-back: each TC chains the next break + span.
    Stream,
}

/// Which instrument op owns the engine while `State::Wire`.
#[derive(Clone, Copy)]
pub(super) enum Phase {
    /// Raw TX in flight; `on_tx_complete` advances it.
    Tx,
    /// Low pulse held until the deadline.
    Pulse,
    /// Break train: `left` bare breaks on the `gap`-tick grid. The
    /// Training twin whose gap is caller-chosen instead of parsed from the
    /// announce - a lying announce is the trim suite's clock-offset
    /// injector.
    Train { left: u8, gap: u32 },
}

/// Instrument state the engine carries only under `bench`.
pub(super) struct Wire<P: Providers> {
    edges: P::Edges,
    /// The op's bytes in the frame store, sent where they are.
    bytes: Span,
    /// Next burst frame's length byte, an offset in the store.
    cursor: usize,
    mode: Mode,
    /// Break train staged behind the announce: the announce's TC anchors
    /// the grid, exactly like the engine's own CAL handoff.
    train: Option<(u8, u32)>,
    /// Wire-release tick of a finished op, queued for the next `poll`.
    pending_done: Option<u32>,
}

impl<P: Providers> Wire<P> {
    pub(super) fn new() -> Self {
        Self {
            edges: P::Edges::default(),
            bytes: Span { at: 0, len: 0 },
            cursor: 0,
            mode: Mode::Single,
            train: None,
            pending_done: None,
        }
    }

    /// An unconsumed WireDone still owns the engine.
    pub(super) fn busy(&self) -> bool {
        self.pending_done.is_some()
    }

    pub(super) fn take_done(&mut self) -> Option<u32> {
        self.pending_done.take()
    }

    /// Forget the op the engine just abandoned.
    pub(super) fn cancel(&mut self) {
        self.train = None;
        self.pending_done = None;
    }
}

impl<P: Providers> BusController<P> {
    /// The instrument's capture organ, served by the adapter protocol (edge
    /// drains).
    pub fn edges(&mut self) -> &mut P::Edges {
        &mut self.wire.edges
    }

    /// The op's bytes while a frame of them may still be sent.
    pub(super) fn wire_held(&self, phase: Phase) -> Option<Span> {
        matches!(phase, Phase::Tx).then_some(self.wire.bytes)
    }

    /// Current engine tick - the drain reply's unwrap reference.
    pub fn now(&self) -> u32 {
        self.deadline.now()
    }

    fn wire_ready(&self) -> Result<(), SubmitError> {
        if self.busy() {
            return Err(SubmitError::Busy);
        }
        Ok(())
    }

    fn in_store(span: Span) -> Result<(), SubmitError> {
        if span.end() > REQUEST_BUFFER_LEN {
            return Err(SubmitError::Invalid(InvalidReason::TooLong));
        }
        Ok(())
    }

    /// One law break + the `bytes` of the frame store, raw. Completion
    /// surfaces as [`Event::WireDone`](super::Event::WireDone).
    pub fn wire_send(&mut self, bytes: Span) -> Result<(), SubmitError> {
        self.wire_ready()?;
        if bytes.len == 0 {
            // A bare break never raises TC (TxWire contract) - an empty
            // send would wedge WireTx, so it is not a legal op.
            return Err(SubmitError::Invalid(InvalidReason::BadPayload));
        }
        Self::in_store(bytes)?;
        self.wire.bytes = bytes;
        self.wire.mode = Mode::Single;
        self.wire.train = None;
        self.wire_single();
        Ok(())
    }

    fn wire_single(&mut self) {
        let b = self.wire.bytes;
        let after = match self.wire.train {
            Some(_) => AfterSend::Keep,
            None => AfterSend::Release,
        };
        self.tx.claim();
        self.tx.send_break();
        self.tx.send(self.store.bytes(b.at..b.end()), after);
        self.state = State::Wire(Phase::Tx);
    }

    /// Announce frame + `breaks` bare law breaks spaced `gap_us` apart on
    /// the deadline grid. The Training twin with the gap DECOUPLED from the
    /// announce payload: a lying announce injects a known clock-offset
    /// reading (the trim suite's plant-direction gate), a truthful one is
    /// an ordinary CAL the engine never has to parse.
    pub fn wire_train(
        &mut self,
        announce: Span,
        gap_us: u16,
        breaks: u8,
    ) -> Result<(), SubmitError> {
        self.wire_ready()?;
        if announce.len == 0 || gap_us == 0 || breaks == 0 {
            return Err(SubmitError::Invalid(InvalidReason::BadPayload));
        }
        Self::in_store(announce)?;
        self.wire.bytes = announce;
        self.wire.mode = Mode::Single;
        self.wire.train = Some((breaks, gap_us as u32 * P::Deadline::TICKS_PER_US));
        self.wire_single();
        Ok(())
    }

    /// Arbitrary bus controller UART rate, divisor-raw (off-catalog detunes
    /// are the trim suite's host-detune probe); protocol sec 3.4 pacing arms
    /// as for any rate change. Completes immediately.
    pub fn wire_baud(&mut self, bps: u32) -> Result<(), SubmitError> {
        self.wire_ready()?;
        if bps < MIN_BPS {
            return Err(SubmitError::Invalid(InvalidReason::BadPayload));
        }
        self.baud
            .apply_raw(bps)
            .map_err(|_| SubmitError::Invalid(InvalidReason::BadRate))?;
        self.bps = bps;
        self.pace();
        self.wire.pending_done = Some(self.deadline.now());
        Ok(())
    }

    /// Length-prefixed frames fired back-to-back, each break-framed. The
    /// inter-frame gap is one TC service - microseconds, under a character
    /// time at every operational baud.
    pub fn wire_burst(&mut self, stream: Span) -> Result<(), SubmitError> {
        self.wire_ready()?;
        Self::in_store(stream)?;
        let b = self.store.bytes(stream.at..stream.end());
        let mut at = 0usize;
        while at < b.len() {
            let flen = b[at] as usize;
            if flen == 0 || at + 1 + flen > b.len() {
                return Err(SubmitError::Invalid(InvalidReason::BadPayload));
            }
            at += 1 + flen;
        }
        if at == 0 {
            return Err(SubmitError::Invalid(InvalidReason::BadPayload));
        }
        self.wire.bytes = stream;
        self.wire.cursor = stream.at;
        self.wire.mode = Mode::Stream;
        self.tx.claim();
        self.wire_next_frame();
        self.state = State::Wire(Phase::Tx);
        Ok(())
    }

    /// Hold the wire dominant for `us` microseconds (any width - the
    /// engine's rescue verb owns the protocol-shaped 1 ms pulse; this is
    /// the instrument's sweepable version).
    pub fn wire_pulse_low(&mut self, us: u16) -> Result<(), SubmitError> {
        self.wire_ready()?;
        if us == 0 {
            return Err(SubmitError::Invalid(InvalidReason::BadPayload));
        }
        self.tx.claim();
        self.tx.hold_low();
        self.state = State::Wire(Phase::Pulse);
        self.arm(
            self.deadline
                .now()
                .wrapping_add(us as u32 * P::Deadline::TICKS_PER_US),
        );
        Ok(())
    }

    /// TC while `State::Wire`: chain the next burst frame, hand off to the
    /// break-train grid, or close the op.
    pub(super) fn wire_tx_complete(&mut self, phase: Phase) {
        if !matches!(phase, Phase::Tx) {
            return;
        }
        if let Some((left, gap)) = self.wire.train.take() {
            // The wire stays claimed for the whole train (the engine's own
            // CAL discipline).
            self.state = State::Wire(Phase::Train { left, gap });
            self.arm(self.deadline.now().wrapping_add(gap));
            return;
        }
        let more =
            matches!(self.wire.mode, Mode::Stream) && self.wire.cursor < self.wire.bytes.end();
        if more {
            self.wire_next_frame();
        } else {
            self.wire_finish();
        }
    }

    /// Deadline while `State::Wire`: the train's next break (time-critical
    /// in the ISR, like the engine's own CAL train).
    pub(super) fn wire_deadline(&mut self, phase: Phase) {
        let Phase::Train { left, gap } = phase else {
            return;
        };
        self.tx.send_break();
        if left <= 1 {
            self.wire_finish();
        } else {
            self.state = State::Wire(Phase::Train {
                left: left - 1,
                gap,
            });
            self.deadline_at = self.deadline_at.wrapping_add(gap);
            self.deadline.set(self.deadline_at);
        }
    }

    /// `poll` while `State::Wire`: only the pulse advances here (TX and
    /// the train ride their ISRs).
    pub(super) fn wire_poll(&mut self, now: u32, phase: Phase) {
        if matches!(phase, Phase::Pulse) && tick_reached(now, self.deadline_at) {
            self.wire_finish();
        }
    }

    fn wire_next_frame(&mut self) {
        let at = self.wire.cursor;
        let flen = self.store.bytes(at..at + 1)[0] as usize;
        self.wire.cursor = at + 1 + flen;
        let after = if self.wire.cursor < self.wire.bytes.end() {
            AfterSend::Keep
        } else {
            AfterSend::Release
        };
        self.tx.send_break();
        self.tx.send(self.store.bytes(at + 1..at + 1 + flen), after);
    }

    fn wire_finish(&mut self) {
        self.tx.release();
        self.state = State::Idle;
        self.wire.pending_done = Some(self.deadline.now());
    }
}
