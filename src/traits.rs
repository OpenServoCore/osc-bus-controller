//! The bus controller's transport interfaces, engine-owned (driver-pattern
//! sec 5.1); chip providers implement them over real peripherals, tests
//! over recording fakes. Deliberately absent (see the crate doc for the grid
//! rationale): a break wake (all bus controller RX is solicited; breaks
//! reach the framer as ring marks, never as an event), a CRC engine
//! (software CRC from osc-protocol: the bus controller has cycles to
//! spare), and a separate monotonic (`Deadline::now` covers it, and the
//! main-loop drivers take the tick count as an argument).

use core::ops::Range;

use dma_buffers::ring::{Ring, RingArray};
use osc_servo_abi::baud::BaudRate;

/// Counted circular RX DMA ring, armed once, plus the break marks: every
/// received break, at the `written` count of its `0x00` ring byte, in a
/// second counted circular buffer. Contract: neither ever contains the
/// bus controller's own TX (the provider mutes its receiver, the framer
/// assumes it); a mark is published only after its byte has landed, so a
/// reader that loads `marked` before `written` never sees a mark past
/// `written`. Both lengths are powers of two, which [`RingArray`] checks at
/// build time. The byte ring is longer than the largest legal frame (258
/// bytes), which the engine checks at build time, with polling margin.
///
/// A port places every received break in the byte stream exactly, to the
/// byte (protocol sec 3.4, sec 7). A receiver that reports a break only as
/// an event, with no position in the stream, cannot provide this trait.
pub trait RxRing {
    /// The byte ring's storage type, such as `[u8; 1024]`.
    type Bytes: RingArray<Item = u8>;
    /// The mark ring's storage type, such as `[u32; 256]`.
    type Marks: RingArray<Item = u32>;
    fn bytes(&self) -> Ring<Self::Bytes>;
    /// Bytes ever received, wrapping; the low bits index where the next
    /// one lands. A running count, so a consumer that falls a whole ring
    /// behind sees a lap instead of an empty ring. A provider whose DMA
    /// writes the ring folds the DMA position with
    /// [`WriteCount::update`](dma_buffers::ring::WriteCount::update), so no
    /// read of the bytes moves ahead of the read of the position.
    ///
    /// The count is exact at every call: the provider folds the DMA position
    /// at least once per ring time, from a context the main loop cannot
    /// stall. A reply payload's overrun check rests on it.
    fn written(&self) -> u32;
    fn marks(&self) -> Ring<Self::Marks>;
    /// Marks ever published, wrapping, indexed like [`written`](Self::written).
    fn marked(&self) -> u32;
}

/// One-shot compare on the bus controller's tick domain. The bus controller
/// is crystal-clocked - it is the bus's syntonization root (protocol sec
/// 8.3) - so there is no trim-step constant here. `set` arms the compare;
/// the chip ISR it fires calls back into the engine's `on_deadline`.
///
/// A port supplies two things:
///
/// - A whole number of ticks per microsecond, `TICKS_PER_US`, from 1 to
///   429. The engine turns every time it keeps in microseconds into ticks
///   by multiplying by it, and checks the range at build time.
/// - A free-running `u32` count over the full range, wrapping from
///   `u32::MAX` to 0. Ticks are compared by wrapping difference
///   ([`tick_reached`]), so a narrower hardware counter is extended to 32
///   bits in software.
pub trait Deadline {
    const TICKS_PER_US: u32;
    /// The free-running tick count, at the moment of the call.
    fn now(&self) -> u32;
    /// Arms the compare for tick `at`, in place of any target already
    /// armed. A target at or before [`now`](Self::now) fires at once. A CAL
    /// break train (protocol sec 8.3) advances only in `on_deadline`, so a
    /// compare that never fires for a passed target stalls the engine.
    ///
    /// An `on_deadline` with no target due changes nothing, except inside a
    /// break train, where it sends the next break early.
    fn set(&mut self, at: u32);
    /// Disarms the compare armed by [`set`](Self::set).
    fn cancel(&mut self);
}

/// What the wire does when the span of a [`TxWire::send`] has left.
#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub enum AfterSend {
    /// The receiver comes back on when the last stop bit is out.
    Release,
    /// The wire stays claimed, because a break or another span follows.
    Keep,
}

/// TX side of the wire: drive discipline + law break + byte streaming.
/// Send completion surfaces as the chip calling the engine's
/// `on_tx_complete`. The provider owns break/M-bit sequencing internally -
/// a `send` queued behind a break is legal, and blocking a character time
/// inside the provider is acceptable.
pub trait TxWire {
    /// Claim the wire for own TX. An echoing receiver is gated off here;
    /// an open-drain bus end has no drive to switch.
    fn claim(&mut self);
    /// One law break: a 10-bit `0x00` character (protocol sec 3). Wire
    /// claimed. Never the off-law hardware SBK (~14 bits).
    ///
    /// A break raises no completion: only the span of a
    /// [`send`](Self::send) calls the engine's `on_tx_complete`. The engine
    /// takes that call as the end of the frame and releases the wire, so a
    /// completion raised by a break would cut short the frame behind it.
    fn send_break(&mut self);
    /// Stream one span (DMA arm or PIO - provider's choice). The span's
    /// bytes stay unchanged until the wire is released or the next span is
    /// sent, so a DMA arm may read them in place.
    ///
    /// With [`AfterSend::Release`] the provider turns its receiver back on
    /// as soon as the last stop bit is out, from the earliest context it
    /// has (on a chip, the vector of the transmit-complete flag), whatever
    /// the main loop masks at that moment. A servo may reply 12 us after
    /// the frame ends (protocol sec 6), and `on_tx_complete` can run later
    /// than that. The engine still calls [`release`](Self::release) from
    /// `on_tx_complete`, and that later call is harmless.
    fn send(&mut self, span: &[u8], after: AfterSend);
    /// Drive the line dominant and hold it (rescue pulse, protocol sec 8.1);
    /// ends at [`release`](Self::release). The engine times the pulse.
    fn hold_low(&mut self);
    /// Release the wire: TX off, receiver back on, a held low ended. Legal
    /// mid-span: the span is cut short, though the characters already in
    /// the UART still leave.
    fn release(&mut self);
}

/// The bytes a frame is sent from: the request buffer the requests are
/// received into, word-aligned, [`LEN`](Self::LEN) bytes. The engine
/// writes a frame's header and CRC around a payload that is already in
/// place and hands the frame to [`TxWire::send`], so an adapter's provider
/// binds the same memory its USB endpoints write OUT packets into.
pub trait FrameStore {
    /// The store's length in bytes. The engine sends no frame past it, and
    /// checks at build time that it holds the largest frame, 264 bytes.
    const LEN: usize;

    /// Returns the store's bytes at `range`, and no byte outside it. The
    /// engine asks only for bytes it owns: a request the server handed it,
    /// or the frame it still sends from. A slice the engine holds in an
    /// interrupt and one the pipe holds in the main loop thus never share a
    /// byte.
    ///
    /// # Panics
    ///
    /// Panics if `range` reaches past the store.
    fn bytes(&mut self, range: Range<usize>) -> &mut [u8];
}

/// The bus controller's UART rate: the four operational rates;
/// `BaudRate::RESCUE` is the protocol sec 8.1 floor the rescue verb drops
/// to.
pub trait UsartBaud {
    fn apply(&mut self, baud: BaudRate);
    /// Any rate from [`MIN_BPS`](crate::engine::MIN_BPS) up. The provider
    /// rounds its divisor. Carries the tinyboot catalog rates and the
    /// instrument's off-catalog detunes alike. A rate the divider cannot
    /// produce is refused and the rate in force stays. The adapter answers
    /// the request that asked for it with `BAD_RATE` (adapter-protocol
    /// sec 3.4).
    fn apply_raw(&mut self, bps: u32) -> Result<(), RateRefused>;
}

/// A UART rate the provider's divider cannot produce.
#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub struct RateRefused;

impl core::fmt::Display for RateRefused {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("the UART divider cannot make the rate")
    }
}

impl core::error::Error for RateRefused {}

/// Timestamped wire-edge capture, the adapter-as-instrument organ: both
/// polarities of every wire transition, hardware-stamped on the `Deadline`
/// tick domain's low 16 bits, captured continuously from boot (never
/// re-armed - re-arming mangles captures). Drains
/// are consumer-paced like the rest of the instrument surface; a ring lap
/// between drains sets the sticky overflow flag rather than lying.
///
/// A port stamps each edge in the [`Deadline`] tick domain. The capture
/// counter runs at `Deadline::TICKS_PER_US` and is aligned to
/// [`Deadline::now`], so a stamp is the low 16 bits of `now` at the edge,
/// give or take a constant offset. A client unwraps the stamps against a
/// 32-bit `now`.
///
/// Capture-fidelity contract the PC decoder must honor (measured on silicon):
/// data-region edges are exact; break edges are not captured faithfully
/// (phantoms inside the break span, break fall never present), so frames
/// anchor on their byte-0 start fall and break geometry is law-derived.
#[cfg(feature = "instrument")]
pub trait EdgeCapture {
    /// Pops falling-edge ticks in capture order into `out`, as many as it
    /// holds, and returns how many.
    fn drain_falls(&mut self, out: &mut [u16]) -> usize;
    /// Pops rising-edge ticks in capture order into `out`, as many as it
    /// holds, and returns how many.
    fn drain_rises(&mut self, out: &mut [u16]) -> usize;
    /// A ring lapped undrained captures since the last reset - sticky.
    fn overflow(&self) -> bool;
    /// Drop unread captures and the overflow flag.
    fn reset(&mut self);
}

/// Role bundle for the `BusController` composite (driver-pattern sec 5.4).
pub trait Providers {
    type Ring: RxRing;
    type Deadline: Deadline;
    type Tx: TxWire;
    type Baud: UsartBaud;
    type Store: FrameStore;
}

/// The providers of an engine that also serves the instrument surface: the
/// raw wire operations and the edge capture. A port that serves none
/// implements [`Providers`] only, with or without the `instrument` feature.
#[cfg(feature = "instrument")]
pub trait InstrumentProviders: Providers {
    /// `Default`: the capture is a handle to rings armed at boot. The engine
    /// makes a handle at each [`edges`](crate::engine::BusController::edges)
    /// call, so every handle reads the same captures.
    type Edges: EdgeCapture + Default;
}

/// Wrap-aware "`a` is at or after `b`" on the u32 tick domain.
#[inline]
pub const fn tick_reached(a: u32, b: u32) -> bool {
    a.wrapping_sub(b) < u32::MAX / 2
}
