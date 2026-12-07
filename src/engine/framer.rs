//! Bus controller RX framer: a ring walker anchored by break marks.
//!
//! The chip marks every received break with the ring position of its `0x00`
//! byte (`RxRing::marks`). A candidate frame starts only at a mark, the
//! header makes its end computable (LEN at byte 2), and the CRC verdict is
//! the only accept authority. A frame never contains a break, so a claim
//! that spans a later mark is junk and the walk restarts exactly at that
//! mark; bytes no mark heads are junk too. Positions come from the marks and
//! the ring count only (protocol sec 3.4); every clock stays in the engine.
//!
//! A mark trails its byte by the detector's service time, so the walk never
//! passes the last mark: bytes behind it stay unresolved until the next
//! mark lands or the engine's window closes.

use dma_buffers::ring::{Reader, Region, Ring, RingArray};
use osc_protocol::crc::{checksum as osc_crc, update as osc_crc_continue};
use osc_protocol::frame::Header;
use osc_protocol::wire::{self, Id, Inst};

/// One CRC-clean frame view over the ring.
#[derive(Debug)]
pub struct Frame {
    /// The running count of the frame's anchor byte.
    pub at: u32,
    pub id: Id,
    pub inst: Inst,
    pub payload: Region<'static, u8>,
}

/// Outcome of one [`Framer::step`]; callers loop until `Idle` or `Partial`.
#[derive(Debug)]
pub enum Step {
    /// No unconsumed bytes.
    Idle,
    /// Unconsumed bytes wait for a frame's remainder or the next mark;
    /// positions hold. Whether either ever lands is the engine's deadline.
    Partial,
    /// One frame consumed.
    Frame(Frame),
    /// `n` ring bytes skipped that anchored no frame.
    Garble(u16),
    /// `n` whole rings landed unread: the walk resumes at the same ring
    /// index, over newer bytes.
    Lapped(u16),
}

/// The walker over a byte ring `A` and its marks `M`. It holds one reader
/// on the [`RxRing::written`](crate::traits::RxRing::written) count and one
/// on the marks.
pub struct Framer<A: RingArray<Item = u8>, M: RingArray<Item = u32>> {
    rx: Reader<A>,
    /// The next mark not yet spent.
    marks: Reader<M>,
}

impl<A: RingArray<Item = u8>, M: RingArray<Item = u32>> Framer<A, M> {
    pub const fn new() -> Self {
        Self {
            rx: Reader::new(0),
            marks: Reader::new(0),
        }
    }

    /// Jump to `written`/`marked`, discarding anything unconsumed. Called
    /// only when the bus is provably quiet (before a TX window opens).
    pub fn resync(&mut self, written: u32, marked: u32) {
        self.rx.set_pos(written);
        self.marks.set_pos(marked);
    }

    /// Ring content no verdict has consumed (a frame still ringing, junk no
    /// later mark has closed).
    pub fn unresolved(&self, written: u32) -> u16 {
        u16::try_from(written.wrapping_sub(self.rx.pos())).unwrap_or(u16::MAX)
    }

    /// Walk one step. `marked` must be loaded before `written` (trait
    /// contract).
    pub fn step(&mut self, ring: Ring<A>, written: u32, marks: Ring<M>, marked: u32) -> Step {
        let unread = match self.rx.unread(written) {
            Ok(n) => n,
            Err(_) => {
                let laps = self.rx.skip_laps(written);
                return Step::Lapped(u16::try_from(laps).unwrap_or(u16::MAX));
            }
        };
        let Some(at_mark) = self.next_mark(marks, marked, unread) else {
            return if unread == 0 {
                Step::Idle
            } else {
                Step::Partial
            };
        };
        if at_mark != self.rx.pos() {
            return self.skip_to(at_mark);
        }
        let at = self.rx.pos() as usize;
        let verdict = probe(ring, at, unread as usize);
        let here = self.marks.pos();
        self.marks.advance(1);
        if let Probe::Clean { id, inst, len } = verdict {
            let payload = ring.region(at + Header::SIZE, wire::payload_len(len) as usize);
            let at = self.rx.pos();
            self.rx.advance(wire::footprint(len) as u32);
            return Step::Frame(Frame {
                at,
                id,
                inst,
                payload,
            });
        }
        // Dead, or a claim that a later mark lands inside: the walk
        // restarts at that mark. A dead break stays spent; a plausible
        // claim with no later mark keeps waiting.
        match self.next_mark(marks, marked, unread) {
            Some(next) => self.skip_to(next),
            None => {
                if let Probe::Partial = verdict {
                    self.marks.set_pos(here);
                }
                Step::Partial
            }
        }
    }

    /// The first unspent mark at or past the anchor whose byte has landed.
    /// Marks behind the anchor are spent; a lapped mark buffer resumes at
    /// its oldest entry still intact.
    fn next_mark(&mut self, marks: Ring<M>, marked: u32, unread: u32) -> Option<u32> {
        self.marks.keep_newest(marked);
        while self.marks.pos() != marked {
            let at = marks.at(self.marks.pos() as usize);
            let ahead = at.wrapping_sub(self.rx.pos());
            if (ahead as i32) >= 0 {
                return (ahead < unread).then_some(at);
            }
            self.marks.advance(1);
        }
        None
    }

    fn skip_to(&mut self, at: u32) -> Step {
        let n = at.wrapping_sub(self.rx.pos());
        self.rx.set_pos(at);
        Step::Garble(n as u16)
    }
}

impl<A: RingArray<Item = u8>, M: RingArray<Item = u32>> Default for Framer<A, M> {
    fn default() -> Self {
        Self::new()
    }
}

/// Verdict on the candidate anchored at ring position `at` with `avail`
/// ring bytes from it.
enum Probe {
    /// Dead by shape or CRC.
    Junk,
    /// Plausible so far; its footprint has not fully ringed.
    Partial,
    Clean {
        id: Id,
        inst: Inst,
        len: u8,
    },
}

fn probe<A: RingArray<Item = u8>>(ring: Ring<A>, at: usize, avail: usize) -> Probe {
    if ring.at(at) != wire::ANCHOR_BYTE {
        return Probe::Junk;
    }
    if avail < Header::SIZE {
        return Probe::Partial;
    }
    let hb: [u8; Header::SIZE] = ring.array(at);
    let h = Header::from_bytes(&hb);
    if h.validate().is_err() || h.frame_end() > A::LEN {
        return Probe::Junk;
    }
    let &Header { id, len, inst, .. } = h;
    if avail < h.frame_end() {
        return Probe::Partial;
    }

    // CRC over the anchor-inclusive covered span: the leading 0x00 is an
    // init-0 no-op (protocol sec 3.2), so feeding from the anchor equals
    // the wire checksum over ID..payload.
    let clen = wire::covered_len(len);
    let crc = ring_crc(ring, at, clen);
    if crc != u16::from_le_bytes(ring.array(at + clen)) {
        return Probe::Junk;
    }
    Probe::Clean { id, inst, len }
}

/// osc-CRC over a possibly-wrapped ring span.
fn ring_crc<A: RingArray<Item = u8>>(ring: Ring<A>, start: usize, n: usize) -> u16 {
    let (head, tail) = ring.region(start, n).segments();
    let crc = osc_crc(head);
    if tail.is_empty() {
        crc
    } else {
        osc_crc_continue(crc, tail)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use osc_protocol::buf::FrameBuf;
    use osc_protocol::wire::{Opcode, ResultCode};

    type Bytes = [u8; 64];
    type Marks = [u32; 8];
    type Framer = super::Framer<Bytes, Marks>;

    /// A 64-byte test ring with a running write count and 8 break marks.
    /// It frees its storage when it drops, after every view a test makes.
    struct Ring {
        buf: *mut Bytes,
        written: u32,
        marks: *mut Marks,
        marked: u32,
    }

    impl Drop for Ring {
        fn drop(&mut self) {
            // SAFETY: both from `Box::into_raw` in `new`, freed once.
            drop(unsafe {
                (
                    std::boxed::Box::from_raw(self.buf),
                    std::boxed::Box::from_raw(self.marks),
                )
            });
        }
    }

    impl Ring {
        fn new() -> Self {
            Ring {
                buf: std::boxed::Box::into_raw(std::boxed::Box::new([0xFF; 64])),
                written: 0,
                marks: std::boxed::Box::into_raw(std::boxed::Box::new([0; 8])),
                marked: 0,
            }
        }

        /// Bytes no break heads.
        fn feed(&mut self, bytes: &[u8]) {
            for &b in bytes {
                // SAFETY: the storage lives as long as this ring, and only
                // this ring writes it, never while a view reads it.
                unsafe { (*self.buf)[self.written as usize & 63] = b };
                self.written += 1;
            }
        }

        /// A break's byte plus what follows it: marked as the detector would.
        fn frame(&mut self, bytes: &[u8]) {
            let at = self.written;
            self.feed(bytes);
            self.mark(at);
        }

        fn mark(&mut self, at: u32) {
            // SAFETY: as `feed`.
            unsafe { (*self.marks)[self.marked as usize & 7] = at };
            self.marked += 1;
        }

        fn step(&self, f: &mut Framer) -> Step {
            // SAFETY: the storage outlives every view a test makes, and is
            // not written while the step reads it.
            let (bytes, marks) = unsafe {
                (
                    dma_buffers::ring::Ring::from_ptr(self.buf),
                    dma_buffers::ring::Ring::from_ptr(self.marks),
                )
            };
            f.step(bytes, self.written, marks, self.marked)
        }
    }

    fn status_frame(id: u8, result: ResultCode, payload: &[u8]) -> heapless_vec::Vec {
        let mut b = FrameBuf::<64>::new();
        b.start(Id::new(id), Inst::status(result, false));
        b.payload_mut()[..payload.len()].copy_from_slice(payload);
        heapless_vec::Vec::from(b.finish(payload.len()).unwrap().seal())
    }

    /// Minimal fixed vec so tests stay no_std-friendly without heapless.
    mod heapless_vec {
        pub struct Vec {
            buf: [u8; 64],
            len: usize,
        }
        impl Vec {
            pub fn from(s: &[u8]) -> Self {
                let mut buf = [0u8; 64];
                buf[..s.len()].copy_from_slice(s);
                Vec { buf, len: s.len() }
            }
            pub fn as_slice(&self) -> &[u8] {
                &self.buf[..self.len]
            }
        }
    }

    fn expect_frame(step: Step) -> Frame {
        match step {
            Step::Frame(f) => f,
            other => panic!("expected Frame, got {other:?}"),
        }
    }

    /// Walk to `Idle` or `Partial`; the ids of the frames found.
    fn walk(f: &mut Framer, ring: &Ring) -> std::vec::Vec<Id> {
        let mut ids = std::vec::Vec::new();
        loop {
            match ring.step(f) {
                Step::Frame(fr) => ids.push(fr.id),
                Step::Garble(_) | Step::Lapped(_) => {}
                Step::Partial | Step::Idle => return ids,
            }
        }
    }

    #[test]
    fn clean_status_frame_parses() {
        let mut ring = Ring::new();
        let mut f = Framer::new();
        ring.frame(status_frame(5, ResultCode::Ok, &[0xAA, 0xBB]).as_slice());

        let got = expect_frame(ring.step(&mut f));
        assert_eq!(got.id, Id::new(5));
        assert!(got.inst.is_status());
        assert_eq!(got.inst.result(), Some(ResultCode::Ok));
        assert!(got.payload.iter().eq([0xAA, 0xBB]));
        assert!(matches!(ring.step(&mut f), Step::Idle));
    }

    #[test]
    fn back_to_back_frames_walk_in_order() {
        let mut ring = Ring::new();
        let mut f = Framer::new();
        ring.frame(status_frame(1, ResultCode::Ok, &[1]).as_slice());
        ring.frame(status_frame(2, ResultCode::Ok, &[2]).as_slice());

        assert_eq!(expect_frame(ring.step(&mut f)).id, Id::new(1));
        assert_eq!(expect_frame(ring.step(&mut f)).id, Id::new(2));
        assert!(matches!(ring.step(&mut f), Step::Idle));
    }

    #[test]
    fn frame_split_across_the_wrap_parses() {
        let mut ring = Ring::new();
        let mut f = Framer::new();
        // Park the cursor near the top so the frame wraps.
        ring.feed(&[0xEE; 60]);
        f.resync(60, ring.marked);
        ring.frame(status_frame(7, ResultCode::Ok, &[0x11, 0x22, 0x33]).as_slice());

        let got = expect_frame(ring.step(&mut f));
        assert_eq!(got.id, Id::new(7));
        assert!(got.payload.iter().eq([0x11, 0x22, 0x33]));
    }

    #[test]
    fn bytes_no_break_heads_are_skipped_up_to_the_next_break() {
        let mut ring = Ring::new();
        let mut f = Framer::new();
        ring.feed(&[0xAA, 0x00, 0xCC]);
        ring.frame(status_frame(3, ResultCode::Ok, &[]).as_slice());

        assert!(matches!(ring.step(&mut f), Step::Garble(3)));
        assert_eq!(expect_frame(ring.step(&mut f)).id, Id::new(3));
    }

    #[test]
    fn a_corrupt_frame_is_junk_and_never_a_frame() {
        let mut ring = Ring::new();
        let mut f = Framer::new();
        let good = status_frame(4, ResultCode::Ok, &[9, 9]);
        let mut bad = [0u8; 64];
        let n = good.as_slice().len();
        bad[..n].copy_from_slice(good.as_slice());
        bad[n - 1] ^= 0xFF;
        ring.frame(&bad[..n]);

        assert_eq!(walk(&mut f, &ring), []);
        assert_eq!(f.unresolved(ring.written), n as u16);
        ring.frame(status_frame(2, ResultCode::Ok, &[7]).as_slice());
        assert_eq!(walk(&mut f, &ring), [Id::new(2)]);
    }

    #[test]
    fn partial_frame_holds_then_completes() {
        let mut ring = Ring::new();
        let mut f = Framer::new();
        let frame = status_frame(6, ResultCode::Ok, &[1, 2, 3, 4]);
        let bytes = frame.as_slice();
        ring.frame(&bytes[..3]);
        assert!(matches!(ring.step(&mut f), Step::Partial));
        ring.feed(&bytes[3..5]);
        assert!(matches!(ring.step(&mut f), Step::Partial));
        ring.feed(&bytes[5..]);
        assert_eq!(expect_frame(ring.step(&mut f)).id, Id::new(6));
    }

    #[test]
    fn payload_zeros_do_not_confuse_the_walk() {
        let mut ring = Ring::new();
        let mut f = Framer::new();
        ring.frame(status_frame(8, ResultCode::Ok, &[0, 0, 0, 0]).as_slice());
        ring.frame(status_frame(9, ResultCode::Ok, &[0]).as_slice());

        assert_eq!(expect_frame(ring.step(&mut f)).id, Id::new(8));
        assert_eq!(expect_frame(ring.step(&mut f)).id, Id::new(9));
    }

    #[test]
    fn a_false_length_never_holds_the_walk_over_the_next_break() {
        let mut ring = Ring::new();
        let mut f = Framer::new();
        // A break whose header claims 51 bytes; the next break lands 6
        // bytes later, inside the claim.
        ring.frame(&[0x00, 0x05, 0x30, 0xA4, 1, 2]);
        assert_eq!(walk(&mut f, &ring), []);
        ring.frame(status_frame(2, ResultCode::Ok, &[7]).as_slice());

        assert_eq!(walk(&mut f, &ring), [Id::new(2)]);
        assert_eq!(f.unresolved(ring.written), 0);
    }

    #[test]
    fn a_long_masquerade_in_a_corrupt_frame_never_parks_the_walk_over_the_next() {
        let mut ring = Ring::new();
        let mut f = Framer::new();
        // A data 0x00 whose next bytes read as id 5, LEN 0x30, a status INST:
        // a 51-byte claim that outruns everything left on the wire. A flipped
        // body byte behind it fails the real frame's CRC.
        let good = status_frame(4, ResultCode::Ok, &[0x00, 0x05, 0x30, 0xA4, 1, 2, 3]);
        let mut bad = [0u8; 64];
        let n = good.as_slice().len();
        bad[..n].copy_from_slice(good.as_slice());
        bad[9] ^= 0xFF;
        ring.frame(&bad[..n]);
        ring.frame(status_frame(2, ResultCode::Ok, &[7]).as_slice());

        assert_eq!(walk(&mut f, &ring), [Id::new(2)]);
    }

    #[test]
    fn a_frame_still_ringing_is_never_overtaken_by_an_image_inside_it() {
        let mut ring = Ring::new();
        let mut f = Framer::new();
        let inner = status_frame(3, ResultCode::Ok, &[1]);
        let mut payload = [9u8; 12];
        payload[..inner.as_slice().len()].copy_from_slice(inner.as_slice());
        let outer = status_frame(6, ResultCode::Ok, &payload);
        let bytes = outer.as_slice();
        // Through the inner image's last byte: it is whole and CRC-clean.
        ring.frame(&bytes[..4 + inner.as_slice().len() + 1]);
        assert_eq!(walk(&mut f, &ring), []);
        ring.feed(&bytes[4 + inner.as_slice().len() + 1..]);
        assert_eq!(walk(&mut f, &ring), [Id::new(6)]);
    }

    #[test]
    fn a_frame_whose_mark_has_not_landed_waits_for_it() {
        let mut ring = Ring::new();
        let mut f = Framer::new();
        ring.frame(status_frame(1, ResultCode::Ok, &[1]).as_slice());
        let at = ring.written;
        ring.feed(status_frame(2, ResultCode::Ok, &[2]).as_slice());

        assert_eq!(walk(&mut f, &ring), [Id::new(1)]);
        assert_eq!(f.unresolved(ring.written), 7);
        ring.mark(at);
        assert_eq!(walk(&mut f, &ring), [Id::new(2)]);
    }

    #[test]
    fn a_mark_past_the_written_count_is_not_yet_visible() {
        let mut ring = Ring::new();
        let mut f = Framer::new();
        let frame = status_frame(1, ResultCode::Ok, &[1]);
        ring.frame(&frame.as_slice()[..3]);
        ring.mark(ring.written + 2);
        assert!(matches!(ring.step(&mut f), Step::Partial));
        ring.feed(&frame.as_slice()[3..]);
        assert_eq!(walk(&mut f, &ring), [Id::new(1)]);
    }

    #[test]
    fn a_mark_on_a_data_byte_is_junk() {
        let mut ring = Ring::new();
        let mut f = Framer::new();
        let at = ring.written + 1;
        ring.feed(status_frame(1, ResultCode::Ok, &[1]).as_slice());
        ring.mark(at);
        assert_eq!(walk(&mut f, &ring), []);
        ring.frame(status_frame(2, ResultCode::Ok, &[2]).as_slice());
        assert_eq!(walk(&mut f, &ring), [Id::new(2)]);
    }

    #[test]
    fn a_lapped_mark_buffer_resumes_at_its_oldest_mark() {
        let mut ring = Ring::new();
        let mut f = Framer::new();
        for _ in 0..9 {
            ring.frame(&[0x00]);
        }
        ring.frame(status_frame(2, ResultCode::Ok, &[2]).as_slice());
        assert_eq!(walk(&mut f, &ring), [Id::new(2)]);
    }

    #[test]
    fn a_ring_landed_unread_is_a_lap_not_an_empty_ring() {
        let mut ring = Ring::new();
        let mut f = Framer::new();
        ring.feed(&[0xEE; 64]);
        assert!(matches!(ring.step(&mut f), Step::Lapped(1)));
        assert!(matches!(ring.step(&mut f), Step::Idle));

        ring.feed(&[0xEE; 3 * 64 + 10]);
        assert!(matches!(ring.step(&mut f), Step::Lapped(3)));
        assert!(matches!(ring.step(&mut f), Step::Partial));
        ring.frame(status_frame(2, ResultCode::Ok, &[2]).as_slice());
        assert!(matches!(ring.step(&mut f), Step::Garble(10)));
        assert_eq!(expect_frame(ring.step(&mut f)).id, Id::new(2));
    }

    #[test]
    fn instruction_frames_parse_too() {
        // The walker is direction-neutral: a snooped instruction (or a
        // rogue-talker frame) parses and classifies by INST bit 7.
        let mut ring = Ring::new();
        let mut f = Framer::new();
        let mut b = FrameBuf::<64>::new();
        b.start(Id::new(1), Inst::instruction(Opcode::Ping, 0));
        ring.frame(b.finish(0).unwrap().seal());

        let got = expect_frame(ring.step(&mut f));
        assert!(!got.inst.is_status());
        assert_eq!(got.inst.opcode(), Some(Opcode::Ping));
    }
}
