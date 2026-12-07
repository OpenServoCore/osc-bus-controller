//! The reply payload handle: a payload still in the receive ring, read only
//! by a copy that checks the ring after it reads.

use core::fmt;
use core::sync::atomic::{Ordering, compiler_fence};

use dma_buffers::ring::Reader;

use crate::traits::RxRing;

/// The DMA wrote over a reply payload before the copy of it ended.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Overrun;

impl fmt::Display for Overrun {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("the receive ring overran the payload before it was copied")
    }
}

impl core::error::Error for Overrun {}

/// A reply payload still in the receive ring: the payload of an
/// [`Event::Status`](super::Event::Status) or the data of an
/// [`Event::TbFrame`](super::Event::TbFrame). It gives out no slice of the
/// ring. [`copy_to`](Self::copy_to) is its only reader.
///
/// The DMA keeps writing the ring while the caller holds the handle. The copy
/// checks after it reads that the DMA has not reached the frame, so a payload
/// copied too late is an [`Overrun`], never wrong bytes. The handle borrows
/// the engine, so the next `poll` or command waits until the handle is used
/// or dropped:
///
/// ```
/// use osc_bus_controller::engine::{BusController, Event, Overrun};
/// use osc_bus_controller::traits::Providers;
///
/// fn first_status<P: Providers>(bus: &mut BusController<P>, buf: &mut [u8]) -> Option<usize> {
///     while let Some(event) = bus.poll() {
///         if let Event::Status { payload, .. } = event {
///             return match payload.copy_to(buf) {
///                 Ok(n) => Some(n),
///                 Err(Overrun) => None,
///             };
///         }
///     }
///     None
/// }
/// ```
///
/// A handle kept across the next `poll` does not compile:
///
/// ```compile_fail,E0499
/// use osc_bus_controller::engine::{BusController, Event};
/// use osc_bus_controller::traits::Providers;
///
/// fn held<P: Providers>(bus: &mut BusController<P>) {
///     let Some(Event::Status { payload, .. }) = bus.poll() else {
///         return;
///     };
///     let _ = bus.poll();
///     let _ = payload.copy_to(&mut [0; 4]);
/// }
/// ```
pub struct Payload<'a, R: RxRing> {
    rx: &'a R,
    /// The `laps` count of the evidence the command's terminal carries.
    laps: &'a mut u16,
    /// The running count of the frame's first byte.
    frame: u32,
    /// Frame bytes ahead of the payload.
    skip: u8,
    len: u16,
}

impl<'a, R: RxRing> Payload<'a, R> {
    pub(super) fn new(rx: &'a R, laps: &'a mut u16, frame: u32, skip: u8, len: u16) -> Self {
        Self {
            rx,
            laps,
            frame,
            skip,
            len,
        }
    }

    /// The payload's length in bytes.
    pub fn len(&self) -> usize {
        self.len as usize
    }

    /// True for a reply with no payload bytes.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Copies the first `min(len, dst.len())` payload bytes into `dst` and
    /// returns that count.
    ///
    /// The handle is used up: one frame lost counts one lap in the
    /// [`WireEvidence`](super::WireEvidence) of the command's terminal.
    ///
    /// # Errors
    ///
    /// [`Overrun`] when the DMA reached the frame before the copy ended. The
    /// bytes in `dst` are then not the payload.
    pub fn copy_to(self, dst: &mut [u8]) -> Result<usize, Overrun> {
        let at = self.frame.wrapping_add(self.skip as u32) as usize;
        let n = self.rx.bytes().region(at, self.len()).copy_to(dst);
        // The count read stays behind every ring read of the copy, whatever
        // the provider's `written` orders.
        compiler_fence(Ordering::SeqCst);
        match Reader::<R::Bytes>::new(self.frame).unread(self.rx.written()) {
            Ok(_) => Ok(n),
            Err(_) => {
                *self.laps = self.laps.saturating_add(1);
                Err(Overrun)
            }
        }
    }
}

impl<R: RxRing> fmt::Debug for Payload<'_, R> {
    /// Prints the position and the length. It does not read the ring.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Payload")
            .field("frame", &self.frame)
            .field("len", &self.len)
            .finish()
    }
}
