//! osc-bus-controller: the bus engine of an OSC servo bus.
//!
//! Grid position ([driver-pattern sec 2.6](
//! https://github.com/OpenServoCore/osc-servo-drivers/blob/main/docs/driver-pattern.md)):
//! core-lib row, bus controller column. Depends on the foundation row
//! only; sans-io, alloc-free, no statics - multi-instance by construction.
//! The engine schedules the wire
//! (one outstanding command, every protocol deadline runs here, never in
//! the host). A USB adapter, a simulator and a robot's brain chip run the
//! same engine over their own providers.
//!
//! - [`command`] holds the bus commands a host hands the bus controller
//!   and the outcomes that end them.
//! - [`engine`] holds [`BusController`](engine::BusController), the
//!   framers and the exchange shapes.
//! - [`traits`] holds the provider interfaces the engine runs on.
//!
//! The provider traits in [`traits`] belong to this crate, their consumer
//! (driver-pattern sec 5.1). No crate is shared with the bus devices,
//! because the two ends of the bus meet only on the wire (driver-pattern
//! sec 2.6, grid law 2).
#![no_std]

#[cfg(any(test, feature = "test-util"))]
extern crate std;

pub mod command;
pub mod engine;
pub mod traits;

#[cfg(any(test, feature = "test-util"))]
#[doc(hidden)]
pub mod testutil;
