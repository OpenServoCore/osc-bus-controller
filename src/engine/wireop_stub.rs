//! `wireop` without the `bench` feature: the names the engine calls, every
//! body a no-op, so the engine's call sites carry no cfg.

use core::marker::PhantomData;

use crate::traits::Providers;

use super::{BusController, Span};

pub(super) struct Wire<P>(PhantomData<P>);

/// No wire op exists without `bench`, so the engine never enters
/// `State::Wire`.
#[derive(Clone, Copy)]
pub(super) enum Phase {}

impl<P: Providers> Wire<P> {
    pub(super) fn new() -> Self {
        Self(PhantomData)
    }

    pub(super) fn busy(&self) -> bool {
        false
    }

    pub(super) fn take_done(&mut self) -> Option<u32> {
        None
    }

    pub(super) fn cancel(&mut self) {}
}

impl<P: Providers> BusController<P> {
    pub(super) fn wire_held(&self, phase: Phase) -> Option<Span> {
        match phase {}
    }

    pub(super) fn wire_tx_complete(&mut self, phase: Phase) {
        match phase {}
    }

    pub(super) fn wire_deadline(&mut self, phase: Phase) {
        match phase {}
    }

    pub(super) fn wire_poll(&mut self, _now: u32, phase: Phase) {
        match phase {}
    }
}
