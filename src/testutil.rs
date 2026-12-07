//! Recording fake providers for the engine's tests and for the tests of
//! crates built on it (the drivers-crate mock spirit: cloneable `Rc` state
//! companions, one clone moved into the engine).
#![allow(clippy::new_without_default)]

use std::boxed::Box;
use std::cell::{Cell, RefCell, UnsafeCell};
use std::ops::Range;
use std::rc::Rc;
use std::vec::Vec;

use dma_buffers::ring::Ring;

use osc_protocol::buf::FrameBuf;
use osc_protocol::wire::{Id, Inst, ResultCode};
use osc_servo_abi::baud::BaudRate;

use crate::command::Command;
#[cfg(feature = "instrument")]
use crate::engine::Span;
use crate::engine::{BusController, SubmitError, stage};
use crate::traits;

pub const RING_LEN: usize = 512;
/// The length of a [`FakeStore`], as large as the request buffer of the
/// adapter.
pub const STORE_LEN: usize = 2048;
pub const MARKS_LEN: usize = 64;

type RingBytes = [u8; RING_LEN];
type RingMarks = [u32; MARKS_LEN];

struct RingState {
    /// Freed when the last clone drops, after the engine that reads it.
    buf: *mut RingBytes,
    written: Cell<u32>,
    marks: *mut RingMarks,
    marked: Cell<u32>,
    /// The receiver is on. A [`FakeWire`] built over the ring switches it.
    receiving: Cell<bool>,
    /// Reads of the count still to pass before a lap lands.
    lap_after: Cell<Option<u32>>,
}

/// Counted RX ring the test feeds like the wire would. Bytes and breaks
/// that arrive while the wire's receiver is off are lost.
#[derive(Clone)]
pub struct FakeRing(Rc<RingState>);

impl FakeRing {
    pub fn new() -> Self {
        FakeRing(Rc::new(RingState {
            buf: Box::into_raw(Box::new([0xFF; RING_LEN])),
            written: Cell::new(0),
            marks: Box::into_raw(Box::new([0; MARKS_LEN])),
            marked: Cell::new(0),
            receiving: Cell::new(true),
            lap_after: Cell::new(None),
        }))
    }

    /// One ring of `0xEE` lands just before the read of the count that
    /// follows the next `reads` reads: the DMA writing while the main loop
    /// works between two of its reads.
    pub fn lap_after_reads(&self, reads: u32) {
        self.0.lap_after.set(Some(reads));
    }

    /// A break plus the bytes behind it: `bytes[0]` is the break's ring
    /// byte and gets the detector's mark.
    pub fn frame(&self, bytes: &[u8]) {
        if !self.0.receiving.get() {
            return;
        }
        let at = self.0.written.get();
        self.feed(bytes);
        let n = self.0.marked.get();
        // SAFETY: as `feed`.
        unsafe { (*self.0.marks)[n as usize % MARKS_LEN] = at };
        self.0.marked.set(n.wrapping_add(1));
    }

    /// Ring bytes no break heads, in at the cursor - one wire arrival.
    pub fn feed(&self, bytes: &[u8]) {
        if !self.0.receiving.get() {
            return;
        }
        let mut w = self.0.written.get();
        for &b in bytes {
            // SAFETY: test-only, single-threaded; the storage lives as long
            // as the state, and the engine never reads it while a test feeds
            // it.
            unsafe { (*self.0.buf)[w as usize % RING_LEN] = b };
            w = w.wrapping_add(1);
        }
        self.0.written.set(w);
    }
}

impl Drop for RingState {
    fn drop(&mut self) {
        // SAFETY: both from `Box::into_raw` in `FakeRing::new`, freed once.
        drop(unsafe { (Box::from_raw(self.buf), Box::from_raw(self.marks)) });
    }
}

impl traits::RxRing for FakeRing {
    type Bytes = RingBytes;
    type Marks = RingMarks;

    fn bytes(&self) -> Ring<RingBytes> {
        // SAFETY: the storage lives as long as the engine's clone, and a test
        // feeds it only while the
        // engine does not read it (see `feed`).
        unsafe { Ring::from_ptr(self.0.buf) }
    }

    fn written(&self) -> u32 {
        match self.0.lap_after.get() {
            Some(0) => {
                self.0.lap_after.set(None);
                self.feed(&[0xEE; RING_LEN]);
            }
            Some(n) => self.0.lap_after.set(Some(n - 1)),
            None => {}
        }
        self.0.written.get()
    }

    fn marks(&self) -> Ring<RingMarks> {
        // SAFETY: as `bytes`.
        unsafe { Ring::from_ptr(self.0.marks) }
    }

    fn marked(&self) -> u32 {
        self.0.marked.get()
    }
}

struct ClockState {
    now: Cell<u32>,
    armed: Cell<Option<u32>>,
}

/// Settable clock + a record of the armed compare, at `T` ticks per us
/// (the chip's SysTick runs at 18).
#[derive(Clone)]
pub struct FakeDeadline<const T: u32 = 1>(Rc<ClockState>);

impl<const T: u32> FakeDeadline<T> {
    pub fn new() -> Self {
        FakeDeadline(Rc::new(ClockState {
            now: Cell::new(0),
            armed: Cell::new(None),
        }))
    }

    pub fn advance(&self, ticks: u32) {
        self.0.now.set(self.0.now.get().wrapping_add(ticks));
    }

    pub fn advance_us(&self, us: u32) {
        self.advance(us * T);
    }

    pub fn armed(&self) -> Option<u32> {
        self.0.armed.get()
    }
}

impl<const T: u32> traits::Deadline for FakeDeadline<T> {
    const TICKS_PER_US: u32 = T;

    fn now(&self) -> u32 {
        self.0.now.get()
    }

    fn set(&mut self, at: u32) {
        self.0.armed.set(Some(at));
    }

    fn cancel(&mut self) {
        self.0.armed.set(None);
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum WireOp {
    Claim,
    Break,
    Send(Vec<u8>),
    HoldLow,
    Release,
}

/// The request buffer, word-aligned as the controller's DMA requires.
#[repr(align(4))]
struct RequestBuffer([u8; STORE_LEN]);

struct StoreState {
    bytes: UnsafeCell<RequestBuffer>,
    /// The span the wire reads, as a store offset, and its bytes when it
    /// was sent.
    in_flight: RefCell<Option<(usize, Vec<u8>)>>,
    /// The bytes the engine still sends from, as last reported to the pipe.
    held: RefCell<Option<Range<usize>>>,
}

/// The request buffer the fake endpoints write OUT packets into, the
/// engine's frame store and what the fake wire sends from: one memory, as
/// on the chip.
#[derive(Clone)]
pub struct FakeStore(Rc<StoreState>);

impl FakeStore {
    pub fn new() -> Self {
        FakeStore(Rc::new(StoreState {
            bytes: UnsafeCell::new(RequestBuffer([0; STORE_LEN])),
            in_flight: RefCell::new(None),
            held: RefCell::new(None),
        }))
    }

    fn base(&self) -> *mut u8 {
        // SAFETY: the cell's pointer is valid while `self` is, and `&raw`
        // makes no reference.
        unsafe { (&raw mut (*self.0.bytes.get()).0).cast() }
    }

    /// The bytes at `range`, built from the raw pointer as the chip's
    /// provider builds them, so a slice covers only the bytes asked for.
    #[allow(clippy::mut_from_ref)]
    fn slice(&self, range: Range<usize>) -> &mut [u8] {
        assert!(range.start <= range.end && range.end <= STORE_LEN);
        // SAFETY: in bounds by the assert. Test-only, single-threaded: each
        // caller asks for bytes no other live slice covers.
        unsafe { std::slice::from_raw_parts_mut(self.base().add(range.start), range.len()) }
    }

    /// A copy of the bytes at `range`.
    pub fn read(&self, range: Range<usize>) -> Vec<u8> {
        self.slice(range).to_vec()
    }

    /// Writes `bytes` at `at`, as the controller or a test does.
    pub fn write(&self, at: usize, bytes: &[u8]) {
        self.slice(at..at + bytes.len()).copy_from_slice(bytes);
    }

    /// The store span the wire still reads, if any.
    pub fn in_flight(&self) -> Option<Range<usize>> {
        self.0
            .in_flight
            .borrow()
            .as_ref()
            .map(|(at, b)| *at..at + b.len())
    }

    /// The bytes the engine still sends from, as the test reported them to
    /// the pipe last ([`BusController::held`]). A frame sealed and still pacing
    /// is held before the wire reads it, and a burst holds its whole stream.
    pub fn report_held(&self, held: Option<Range<usize>>) {
        *self.0.held.borrow_mut() = held;
    }

    /// Panics if `span` reaches the frame on the wire or the bytes last
    /// reported held.
    pub fn check_clear(&self, span: Range<usize>, what: &str) {
        let wire = self.in_flight();
        let held = self.0.held.borrow().clone();
        for (name, busy) in [("on the wire", wire), ("held", held)] {
            if let Some(busy) = busy {
                assert!(
                    !overlaps(span.clone(), busy.clone()),
                    "{what} {span:?} over the frame {name} at {busy:?}"
                );
            }
        }
    }

    /// The wire has read its span to the end: its bytes are as they were
    /// when it was sent, and they are free.
    pub fn check_in_flight(&self) {
        if let Some((at, bytes)) = self.0.in_flight.borrow_mut().take() {
            assert_eq!(
                self.read(at..at + bytes.len()),
                bytes,
                "the bytes of the frame on the wire changed"
            );
        }
    }
}

impl traits::FrameStore for FakeStore {
    const LEN: usize = STORE_LEN;

    fn bytes(&mut self, range: Range<usize>) -> &mut [u8] {
        self.slice(range)
    }
}

/// The TX wire: a log of the calls, and the span it reads checked unchanged
/// from its send until the wire is done with it (the next span, a break,
/// a release, or a test's [`complete`](Self::complete)). It switches the
/// receiver of its ring as a chip does: off at a claim, on at a release
/// and at the completion of a send that asked for it.
#[derive(Clone)]
pub struct FakeWire {
    log: Rc<RefCell<Vec<WireOp>>>,
    store: FakeStore,
    ring: FakeRing,
    /// What the span in flight asked for at its end.
    after: Rc<Cell<Option<traits::AfterSend>>>,
}

impl FakeWire {
    pub fn new(store: &FakeStore, ring: &FakeRing) -> Self {
        Self {
            log: Rc::default(),
            store: store.clone(),
            ring: ring.clone(),
            after: Rc::default(),
        }
    }

    /// The receiver is on.
    pub fn receiving(&self) -> bool {
        self.ring.0.receiving.get()
    }

    fn set_receiving(&self, on: bool) {
        self.ring.0.receiving.set(on);
    }

    pub fn log(&self) -> Vec<WireOp> {
        self.log.borrow().clone()
    }

    pub fn clear(&self) {
        self.log.borrow_mut().clear();
    }

    /// The last byte of the span in flight left: TC, before the engine
    /// hears of it. The receiver comes on here if the send asked for it.
    pub fn complete(&self) {
        self.store.check_in_flight();
        if self.after.take() == Some(traits::AfterSend::Release) {
            self.set_receiving(true);
        }
    }
}

impl traits::TxWire for FakeWire {
    fn claim(&mut self) {
        self.set_receiving(false);
        self.log.borrow_mut().push(WireOp::Claim);
    }
    fn send_break(&mut self) {
        self.store.check_in_flight();
        self.log.borrow_mut().push(WireOp::Break);
    }
    fn send(&mut self, span: &[u8], after: traits::AfterSend) {
        self.store.check_in_flight();
        self.after.set(Some(after));
        let at = (span.as_ptr() as usize).wrapping_sub(self.store.base() as usize);
        assert!(
            at + span.len() <= STORE_LEN,
            "a span outside the frame store"
        );
        *self.store.0.in_flight.borrow_mut() = Some((at, span.to_vec()));
        self.log.borrow_mut().push(WireOp::Send(span.to_vec()));
    }
    fn hold_low(&mut self) {
        self.store.check_in_flight();
        self.log.borrow_mut().push(WireOp::HoldLow);
    }
    fn release(&mut self) {
        self.store.check_in_flight();
        self.after.set(None);
        self.set_receiving(true);
        self.log.borrow_mut().push(WireOp::Release);
    }
}

#[derive(Clone, Default)]
pub struct FakeBaud {
    applied: Rc<RefCell<Vec<BaudRate>>>,
    raw: Rc<RefCell<Vec<u32>>>,
    refuse_raw: Rc<Cell<bool>>,
}

impl FakeBaud {
    /// Refuses every raw rate from now on, as a divider that cannot reach
    /// them.
    pub fn refuse_raw(&self) {
        self.refuse_raw.set(true);
    }

    pub fn applied(&self) -> Vec<BaudRate> {
        self.applied.borrow().clone()
    }

    pub fn applied_raw(&self) -> Vec<u32> {
        self.raw.borrow().clone()
    }
}

impl traits::UsartBaud for FakeBaud {
    fn apply(&mut self, baud: BaudRate) {
        self.applied.borrow_mut().push(baud);
    }

    fn apply_raw(&mut self, bps: u32) -> Result<(), traits::RateRefused> {
        if self.refuse_raw.get() {
            return Err(traits::RateRefused);
        }
        self.raw.borrow_mut().push(bps);
        Ok(())
    }
}

/// True when the two spans share a byte.
pub fn overlaps(a: Range<usize>, b: Range<usize>) -> bool {
    a.start < b.end && b.start < a.end
}

/// The fakes, the clock at `T` ticks per us.
pub struct TestProviders<const T: u32 = 1>;
impl<const T: u32> traits::Providers for TestProviders<T> {
    type Ring = FakeRing;
    type Deadline = FakeDeadline<T>;
    type Tx = FakeWire;
    type Baud = FakeBaud;
    type Store = FakeStore;
}

#[cfg(feature = "instrument")]
impl<const T: u32> traits::InstrumentProviders for TestProviders<T> {
    type Edges = instrument::FakeEdges;
}

/// Where a test stages bytes in the store: clear of the frame the engine
/// still sends from, so a wire op the engine refuses as busy changes no byte
/// on the wire.
fn stage_at<const T: u32>(bus: &BusController<TestProviders<T>>) -> usize {
    const AT: usize = 16;
    match bus.held() {
        Some(h) if h.at < STORE_LEN / 2 => STORE_LEN / 2 + AT,
        _ => AT,
    }
}

impl<const T: u32> BusController<TestProviders<T>> {
    /// Submits a client command, its payload staged in the store first.
    pub fn submit_cmd(&mut self, cmd: Command<'_>) -> Result<(), SubmitError> {
        let at = stage_at(self);
        let req = stage(cmd, self, at)?;
        self.submit(req)
    }

    /// Puts `bytes` in the store and returns where.
    #[cfg(feature = "instrument")]
    fn put(&mut self, bytes: &[u8]) -> Span {
        let at = stage_at(self);
        self.store(at..at + bytes.len())
            .expect("staged clear of the held frame")
            .copy_from_slice(bytes);
        Span {
            at,
            len: bytes.len(),
        }
    }

    #[cfg(feature = "instrument")]
    pub fn wire_send_bytes(&mut self, bytes: &[u8]) -> Result<(), SubmitError> {
        let span = self.put(bytes);
        self.wire_send(span)
    }

    #[cfg(feature = "instrument")]
    pub fn wire_burst_bytes(&mut self, stream: &[u8]) -> Result<(), SubmitError> {
        let span = self.put(stream);
        self.wire_burst(span)
    }

    #[cfg(feature = "instrument")]
    pub fn wire_train_bytes(
        &mut self,
        announce: &[u8],
        gap_us: u16,
        breaks: u8,
    ) -> Result<(), SubmitError> {
        let span = self.put(announce);
        self.wire_train(span, gap_us, breaks)
    }
}

pub fn sealed_status(id: u8, result: ResultCode, payload: &[u8]) -> Vec<u8> {
    let mut b = FrameBuf::<264>::new();
    b.start(Id::new(id), Inst::status(result, false));
    b.payload_mut()[..payload.len()].copy_from_slice(payload);
    b.finish(payload.len()).unwrap().seal().to_vec()
}

/// The instrument side of the fakes.
#[cfg(feature = "instrument")]
pub mod instrument {
    use std::cell::RefCell;
    use std::vec::Vec;

    use super::traits;

    #[derive(Default)]
    struct Captures {
        falls: Vec<u16>,
        rises: Vec<u16>,
        overflow: bool,
        resets: u32,
    }

    std::thread_local! {
        static CAPTURES: RefCell<Captures> = RefCell::default();
    }

    /// Preloadable edge-capture fake, reached through `BusController::edges`:
    /// tests stage ticks, drains pop in order. A handle: every handle on a
    /// thread shares one set of captures, as every handle on a chip shares
    /// its capture rings.
    #[derive(Default)]
    pub struct FakeEdges;

    impl FakeEdges {
        pub fn stage(&mut self, falls: &[u16], rises: &[u16]) {
            CAPTURES.with_borrow_mut(|c| {
                c.falls.extend_from_slice(falls);
                c.rises.extend_from_slice(rises);
            });
        }

        pub fn set_overflow(&mut self) {
            CAPTURES.with_borrow_mut(|c| c.overflow = true);
        }

        pub fn resets(&self) -> u32 {
            CAPTURES.with_borrow(|c| c.resets)
        }
    }

    fn pop(staged: &mut Vec<u16>, out: &mut [u16]) -> usize {
        let n = out.len().min(staged.len());
        out[..n].copy_from_slice(&staged[..n]);
        staged.drain(..n);
        n
    }

    impl traits::EdgeCapture for FakeEdges {
        fn drain_falls(&mut self, out: &mut [u16]) -> usize {
            CAPTURES.with_borrow_mut(|c| pop(&mut c.falls, out))
        }

        fn drain_rises(&mut self, out: &mut [u16]) -> usize {
            CAPTURES.with_borrow_mut(|c| pop(&mut c.rises, out))
        }

        fn overflow(&self) -> bool {
            CAPTURES.with_borrow(|c| c.overflow)
        }

        fn reset(&mut self) {
            CAPTURES.with_borrow_mut(|c| {
                c.falls.clear();
                c.rises.clear();
                c.overflow = false;
                c.resets += 1;
            });
        }
    }
}
