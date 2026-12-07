//! `BusController` scenarios over recording fakes (the drivers-crate mock spirit:
//! cloneable `Rc` state companions, one clone moved into the engine).

use std::vec;
use std::vec::Vec;

use osc_protocol::build;
use osc_protocol::wire::{Id, Inst, Opcode, ResultCode, UID_LEN};
use osc_servo_abi::baud::BaudRate;

use super::*;
use crate::testutil::{
    FakeBaud, FakeDeadline, FakeRing, FakeStore, FakeWire, RING_LEN, STORE_LEN, TestProviders,
    WireOp, sealed_status,
};

/// Each named scenario, generic over the fake clock's ticks per us, runs at
/// 1 and at the chip's 18.
macro_rules! at_both_rates {
    ($($name:ident),* $(,)?) => {$(
        mod $name {
            #[test]
            fn at_1_tick_per_us() {
                super::$name::<1>();
            }

            #[test]
            fn at_18_ticks_per_us() {
                super::$name::<18>();
            }
        }
    )*};
}

/// The value worked out by hand for the fake clock's rate.
fn by_rate<const T: u32>(at_1: u32, at_18: u32) -> u32 {
    match T {
        1 => at_1,
        18 => at_18,
        _ => panic!("no value worked out at {T} ticks per us"),
    }
}

struct Rig<const T: u32 = 1> {
    bus: BusController<TestProviders<T>>,
    ring: FakeRing,
    clock: FakeDeadline<T>,
    wire: FakeWire,
    baud: FakeBaud,
}

fn rig() -> Rig {
    rig_at()
}

fn rig_at<const T: u32>() -> Rig<T> {
    let ring = FakeRing::new();
    let clock = FakeDeadline::new();
    let store = FakeStore::new();
    let wire = FakeWire::new(&store, &ring);
    let baud = FakeBaud::default();
    let bus = BusController::new(
        ring.clone(),
        clock.clone(),
        wire.clone(),
        baud.clone(),
        store,
        BaudRate::B1000000,
    );
    Rig {
        bus,
        ring,
        clock,
        wire,
        baud,
    }
}

fn ping(id: u8) -> (Id, Inst) {
    (Id::new(id), Inst::instruction(Opcode::Ping, 0))
}

/// Submit + drive the TX to completion (claim/break/send observed).
fn exchange<const T: u32>(r: &mut Rig<T>, id: Id, inst: Inst, payload: &[u8]) {
    r.bus
        .submit_cmd(Command::Exchange { id, inst, payload })
        .expect("valid exchange");
    r.bus.on_tx_complete();
}

fn expect_done<const T: u32>(r: &mut Rig<T>) -> Terminal {
    match r.bus.poll() {
        Some(Event::Done(t)) => t,
        other => panic!("expected Done, got {other:?}"),
    }
}

fn expect_status<const T: u32>(r: &mut Rig<T>) -> (u8, Id) {
    match r.bus.poll() {
        Some(Event::Status { slot, id, .. }) => (slot, id),
        other => panic!("expected Status, got {other:?}"),
    }
}

#[test]
fn ping_round_trip() {
    let mut r = rig();
    let (id, inst) = ping(1);
    r.bus
        .submit_cmd(Command::Exchange {
            id,
            inst,
            payload: &[],
        })
        .unwrap();

    // Claim -> law break -> one arm carrying the sealed frame sans the
    // alignment byte (the break is the wire's 0x00). The bytes are the
    // protocol sec 3.2 PING id 1 vector.
    let log = r.wire.log();
    assert_eq!(log[0], WireOp::Claim);
    assert_eq!(log[1], WireOp::Break);
    assert_eq!(log[2], WireOp::Send(vec![0x01, 0x03, 0x10, 0x50, 0xFC]));

    r.bus.on_tx_complete();
    assert_eq!(r.wire.log()[3], WireOp::Release);

    r.ring
        .frame(&sealed_status(1, ResultCode::Ok, &[0x2A, 0x00, 0x01]));
    let (slot, sid) = expect_status(&mut r);
    assert_eq!((slot, sid), (0, Id::new(1)));

    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
    assert_eq!(t.evidence.statuses, 1);
    assert_eq!(t.evidence.garble, 0);
    assert!(r.bus.poll().is_none());

    // The engine is idle again.
    let (id, inst) = ping(5);
    assert!(
        r.bus
            .submit_cmd(Command::Exchange {
                id,
                inst,
                payload: &[]
            })
            .is_ok()
    );
}

#[test]
fn one_outstanding_command_ever() {
    let mut r = rig();
    let (id, inst) = ping(5);
    r.bus
        .submit_cmd(Command::Exchange {
            id,
            inst,
            payload: &[],
        })
        .unwrap();
    assert_eq!(
        r.bus.submit_cmd(Command::Rescue),
        Err(SubmitError::Busy),
        "mid-exchange"
    );

    r.bus.on_tx_complete();
    r.ring.frame(&sealed_status(5, ResultCode::Ok, &[1, 2, 3]));
    let _ = expect_status(&mut r);
    // Terminal queued but unconsumed: still busy.
    assert_eq!(r.bus.submit_cmd(Command::Rescue), Err(SubmitError::Busy));
    let _ = expect_done(&mut r);
    assert!(r.bus.submit_cmd(Command::Rescue).is_ok());
}

#[test]
fn invalid_exchange_never_touches_the_wire() {
    let mut r = rig();
    let err = r.bus.submit_cmd(Command::Exchange {
        id: Id::new(0),
        inst: Inst::instruction(Opcode::Ping, 0),
        payload: &[],
    });
    assert_eq!(err, Err(SubmitError::Invalid(shape::InvalidReason::BadId)));
    assert!(r.wire.log().is_empty());
    // And the engine stayed idle - a refused submit costs nothing.
    let (id, inst) = ping(1);
    assert!(
        r.bus
            .submit_cmd(Command::Exchange {
                id,
                inst,
                payload: &[]
            })
            .is_ok()
    );
}

#[test]
fn noreply_write_completes_at_wire_end() {
    let mut r = rig();
    let mut p = [0u8; 8];
    let n = build::write(&mut p, 0x0180, &[0x2C, 0x01]).unwrap();
    exchange(
        &mut r,
        Id::new(5),
        Inst::instruction(Opcode::Write, Inst::FLAG_NOREPLY),
        &p[..n],
    );
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Sent);
    assert_eq!(*r.wire.log().last().unwrap(), WireOp::Release);
}

fn timeout_when_the_bus_stays_silent<const T: u32>() {
    let mut r = rig_at::<T>();
    let (id, inst) = ping(5);
    exchange(&mut r, id, inst, &[]);
    assert!(r.bus.poll().is_none());

    // Window: RESPONSE_DEADLINE(1000) + (10 + 16 margin) bytes x 10 us = 1260.
    r.clock.advance(1260 * T - 1);
    assert!(r.bus.poll().is_none());
    r.clock.advance(1);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Timeout { slot: 0 });
    assert_eq!(t.evidence.statuses, 0);
}
at_both_rates!(timeout_when_the_bus_stays_silent);

#[test]
fn gread_chain_streams_slots_in_order() {
    let mut r = rig();
    let mut p = [0u8; 16];
    let ids = [Id::new(1), Id::new(2), Id::new(3)];
    let n = build::gread_uniform(&mut p, 0x0084, 4, &ids).unwrap();
    exchange(
        &mut r,
        Id::BROADCAST,
        Inst::instruction(Opcode::Gread, 0),
        &p[..n],
    );

    for (k, id) in ids.iter().enumerate() {
        r.ring
            .frame(&sealed_status(id.as_byte(), ResultCode::Ok, &[0; 4]));
        let (slot, sid) = expect_status(&mut r);
        assert_eq!((slot, sid), (k as u8, *id));
    }
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
    assert_eq!(t.evidence.statuses, 3);
}

fn chain_timeout_names_the_missing_slot<const T: u32>() {
    let mut r = rig_at::<T>();
    let mut p = [0u8; 16];
    let ids = [Id::new(1), Id::new(2), Id::new(3)];
    let n = build::gread_uniform(&mut p, 0x0084, 4, &ids).unwrap();
    exchange(
        &mut r,
        Id::BROADCAST,
        Inst::instruction(Opcode::Gread, 0),
        &p[..n],
    );

    r.ring.frame(&sealed_status(1, ResultCode::Ok, &[0; 4]));
    let _ = expect_status(&mut r);
    r.ring.frame(&sealed_status(2, ResultCode::Ok, &[0; 4]));
    let _ = expect_status(&mut r);

    r.clock.advance_us(10_000);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Timeout { slot: 2 });
    assert_eq!(t.evidence.statuses, 2);
}
at_both_rates!(chain_timeout_names_the_missing_slot);

fn a_chain_waits_out_a_reclaim_behind_silent_slots<const T: u32>() {
    let mut r = rig_at::<T>();
    r.bus
        .submit_cmd(Command::SetResponseDeadline {
            us: 10_000,
            flash_stall_us: DEFAULT_FLASH_STALL_US,
        })
        .unwrap();
    let _ = expect_done(&mut r);
    let mut p = [0u8; 16];
    let ids = [1, 2, 3, 4, 5].map(Id::new);
    let n = build::gread_uniform(&mut p, 0x0084, 4, &ids).unwrap();
    exchange(
        &mut r,
        Id::BROADCAST,
        Inst::instruction(Opcode::Gread, 0),
        &p[..n],
    );
    r.ring.frame(&sealed_status(1, ResultCode::Ok, &[0; 4]));
    assert_eq!(expect_status(&mut r), (0, Id::new(1)));

    // Slots 1 to 3 are silent. Slot 4 reclaims once per silent slot ahead
    // of it, one RESPONSE_DEADLINE (10 ms) each (protocol sec 5), and
    // replies one reply gap after the third.
    r.clock.advance_us(30_012);
    assert!(r.bus.poll().is_none(), "slot 4 is still owed its reclaims");
    r.ring
        .frame(&sealed_status(5, ResultCode::PredecessorSilent, &[0; 4]));
    assert_eq!(expect_status(&mut r), (1, Id::new(5)));

    // Three slots still owed: RESPONSE_DEADLINE plus 10 reply and 16
    // margin byte-times of 10 us, plus max(RESPONSE_DEADLINE, 5 ms) per slot
    // (protocol sec 7).
    r.clock.advance((10_000 + 26 * 10 + 3 * 10_000) * T - 1);
    assert!(r.bus.poll().is_none());
    r.clock.advance(1);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Timeout { slot: 2 });
    assert_eq!(t.evidence.statuses, 2);
}
at_both_rates!(a_chain_waits_out_a_reclaim_behind_silent_slots);

/// A full uniform GREAD at 1M, RESPONSE_DEADLINE 1013 us: RESPONSE_DEADLINE
/// plus 10 reply and 16 margin byte-times of 10 us, plus max(RESPONSE_DEADLINE,
/// 5 ms) for each of the 248 slots owed (protocol sec 7). A status re-arms
/// the window for the 247 still owed.
fn a_full_chain_waits_the_allowance_of_every_owed_slot<const T: u32>() {
    let mut r = rig_at::<T>();
    r.bus
        .submit_cmd(Command::SetResponseDeadline {
            us: 1_013,
            flash_stall_us: DEFAULT_FLASH_STALL_US,
        })
        .unwrap();
    let _ = expect_done(&mut r);
    let mut p = [0u8; 252];
    let ids: Vec<Id> = (1..=248).map(Id::new).collect();
    let n = build::gread_uniform(&mut p, 0x0084, 4, &ids).unwrap();
    exchange(
        &mut r,
        Id::BROADCAST,
        Inst::instruction(Opcode::Gread, 0),
        &p[..n],
    );
    r.clock.advance(3_000 * T);
    r.ring.frame(&sealed_status(1, ResultCode::Ok, &[0; 4]));
    assert_eq!(expect_status(&mut r), (0, Id::new(1)));

    r.clock.advance((1_013 + 26 * 10 + 247 * 5_000) * T - 1);
    assert!(r.bus.poll().is_none(), "247 slots are still owed");
    r.clock.advance(1);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Timeout { slot: 1 });
}
at_both_rates!(a_full_chain_waits_the_allowance_of_every_owed_slot);

fn a_silent_chain_times_out_after_every_owed_slot<const T: u32>() {
    let mut r = rig_at::<T>();
    r.bus
        .submit_cmd(Command::SetResponseDeadline {
            us: 1_013,
            flash_stall_us: DEFAULT_FLASH_STALL_US,
        })
        .unwrap();
    let _ = expect_done(&mut r);
    let mut p = [0u8; 252];
    let ids: Vec<Id> = (1..=248).map(Id::new).collect();
    let n = build::gread_uniform(&mut p, 0x0084, 4, &ids).unwrap();
    exchange(
        &mut r,
        Id::BROADCAST,
        Inst::instruction(Opcode::Gread, 0),
        &p[..n],
    );
    r.clock.advance((1_013 + 26 * 10 + 248 * 5_000) * T - 1);
    assert!(r.bus.poll().is_none(), "248 slots are still owed");
    r.clock.advance(1);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Timeout { slot: 0 });
}
at_both_rates!(a_silent_chain_times_out_after_every_owed_slot);

/// At 115200 a byte-time is 87 ticks (86.8 us rounded up) at 1 tick per us
/// and 1563 ticks (1562.5 rounded up) at 18, and the largest frame, 258
/// byte-times, takes 22.4 ms: longer than RESPONSE_DEADLINE (1000 us) and
/// the 5 ms readiness lag. A predecessor that breaks and then stalls holds
/// its successor that long plus RESPONSE_DEADLINE (protocol sec 5). The
/// window of a silent GREAD of 3 slots of 4 bytes is RESPONSE_DEADLINE
/// plus 10 reply and 16 margin byte-times, plus 258 byte-times per slot
/// owed: 1000 + 26 x 87 + 3 x 258 x 87 = 70600 ticks at 1, and
/// 18000 + 26 x 1563 + 3 x 258 x 1563 = 1268400 ticks at 18.
fn a_chain_at_a_slow_rate_waits_the_largest_frame_per_owed_slot<const T: u32>() {
    let mut r = rig_at::<T>();
    bus_baud(&mut r, 115_200);
    // The rate change paces one starve horizon of 64 byte-times.
    r.clock.advance(by_rate::<T>(64 * 87, 64 * 1563));
    assert!(r.bus.poll().is_none());
    let mut p = [0u8; 16];
    let ids = [1, 2, 3].map(Id::new);
    let n = build::gread_uniform(&mut p, 0x0084, 4, &ids).unwrap();
    exchange(
        &mut r,
        Id::BROADCAST,
        Inst::instruction(Opcode::Gread, 0),
        &p[..n],
    );
    r.clock.advance(by_rate::<T>(70_600, 1_268_400) - 1);
    assert!(r.bus.poll().is_none(), "3 slots are still owed");
    r.clock.advance(1);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Timeout { slot: 0 });
}
at_both_rates!(a_chain_at_a_slow_rate_waits_the_largest_frame_per_owed_slot);

#[test]
fn a_long_chain_window_stays_inside_the_tick_horizon() {
    let mut r = rig_at::<429>();
    r.bus
        .submit_cmd(Command::SetResponseDeadline {
            us: u16::MAX,
            flash_stall_us: DEFAULT_FLASH_STALL_US,
        })
        .unwrap();
    let _ = expect_done(&mut r);
    let mut p = [0u8; 252];
    let ids: Vec<Id> = (1..=240).map(Id::new).collect();
    let n = build::gread_uniform(&mut p, 0x0084, 1, &ids).unwrap();
    exchange(
        &mut r,
        Id::BROADCAST,
        Inst::instruction(Opcode::Gread, 0),
        &p[..n],
    );
    // 240 slots of 65.5 ms at 429 ticks per us pass half the tick range,
    // past which the compare reads the window as already over.
    assert_eq!(r.clock.armed(), Some(u32::MAX / 2));
    assert!(r.bus.poll().is_none(), "the window is still open");
}

fn broadcast_enum_collects_until_quiet<const T: u32>() {
    let mut r = rig_at::<T>();
    let mut p = [0u8; 24];
    let prefix = [0u8; UID_LEN];
    let n = build::mgmt_enum(&mut p, 0, &prefix).unwrap();
    exchange(
        &mut r,
        Id::BROADCAST,
        Inst::instruction(Opcode::Mgmt, 0),
        &p[..n],
    );

    r.ring
        .frame(&sealed_status(10, ResultCode::Ok, &[0xAA; UID_LEN]));
    let (slot, _) = expect_status(&mut r);
    assert_eq!(slot, 0);
    r.ring
        .frame(&sealed_status(11, ResultCode::Ok, &[0xBB; UID_LEN]));
    let (slot, _) = expect_status(&mut r);
    assert_eq!(slot, 1);

    // Quiet horizon reached: collect completes rather than timing out.
    r.clock.advance_us(10_000);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
    assert_eq!(t.evidence.statuses, 2);
}
at_both_rates!(broadcast_enum_collects_until_quiet);

fn garble_is_evidence_and_paces_the_next_exchange<const T: u32>() {
    let mut r = rig_at::<T>();
    let (id, inst) = ping(5);
    exchange(&mut r, id, inst, &[]);

    // Junk, then the clean reply: garble counted, not trailing.
    r.ring.feed(&[0xAA, 0xBB, 0xCC]);
    r.ring.frame(&sealed_status(5, ResultCode::Ok, &[1, 2, 3]));
    let _ = expect_status(&mut r);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
    assert_eq!(t.evidence.garble, 3);
    assert!(!t.evidence.garble_after_last_frame);

    // The protocol sec 3.4 pacing gap: the next exchange holds off the wire for one
    // starve horizon (64 byte-times = 640 us at 1M).
    r.wire.clear();
    let (id, inst) = ping(5);
    r.bus
        .submit_cmd(Command::Exchange {
            id,
            inst,
            payload: &[],
        })
        .unwrap();
    assert!(r.bus.poll().is_none());
    assert!(r.wire.log().is_empty(), "paced: nothing on the wire yet");
    r.clock.advance_us(641);
    assert!(r.bus.poll().is_none());
    assert_eq!(r.wire.log()[0], WireOp::Claim, "pacing gap elapsed -> TX");
}
at_both_rates!(garble_is_evidence_and_paces_the_next_exchange);

fn pacing_waits_for_ring_silence_and_drops_what_it_heard<const T: u32>() {
    let mut r = rig_at::<T>();
    let (id, inst) = ping(5);
    exchange(&mut r, id, inst, &[]);
    r.ring.feed(&[0xAA]);
    r.ring.frame(&sealed_status(5, ResultCode::Ok, &[]));
    let _ = expect_status(&mut r);
    let _ = expect_done(&mut r);

    r.wire.clear();
    r.bus
        .submit_cmd(Command::Exchange {
            id,
            inst,
            payload: &[],
        })
        .unwrap();
    // A late reply lands mid-quiet: the quiet restarts from it.
    r.clock.advance_us(500);
    r.ring.frame(&sealed_status(5, ResultCode::Ok, &[9]));
    assert!(r.bus.poll().is_none());
    r.clock.advance_us(400);
    assert!(r.bus.poll().is_none());
    assert!(r.wire.log().is_empty(), "900 us in, 400 us of silence");
    r.clock.advance_us(241);
    assert!(r.bus.poll().is_none());
    assert_eq!(r.wire.log()[0], WireOp::Claim, "640 us of silence -> TX");

    // The late reply was dropped at TX: only the real one is collected.
    r.bus.on_tx_complete();
    r.ring.frame(&sealed_status(5, ResultCode::Ok, &[1]));
    match r.bus.poll() {
        Some(Event::Status { payload, .. }) => assert_eq!(copied(payload), [1]),
        other => panic!("expected Status, got {other:?}"),
    }
    assert_eq!(expect_done(&mut r).evidence.statuses, 1);
}
at_both_rates!(pacing_waits_for_ring_silence_and_drops_what_it_heard);

fn cancel_mid_await_keeps_the_old_reply_window_quiet<const T: u32>() {
    let mut r = rig_at::<T>();
    let (id, inst) = ping(5);
    exchange(&mut r, id, inst, &[]);
    let window = r.bus.window_for(&Shape::derive(id, inst, &[]).unwrap());
    r.bus.cancel();
    assert!(!r.bus.busy());

    r.wire.clear();
    r.bus
        .submit_cmd(Command::Exchange {
            id,
            inst,
            payload: &[],
        })
        .unwrap();
    // The servo may answer up to its deadline: no frame before the old
    // window ends, though the horizon alone is long past.
    r.clock.advance(window - 1);
    assert!(r.bus.poll().is_none());
    assert!(
        r.wire.log().is_empty(),
        "the old reply window is still open"
    );
    // Its late reply lands: nobody's, and the quiet re-arms by the window,
    // as the await would have.
    r.ring.frame(&sealed_status(5, ResultCode::Ok, &[]));
    assert!(r.bus.poll().is_none(), "the old reply is nobody's");
    r.clock.advance(window - 1);
    assert!(r.bus.poll().is_none());
    assert!(r.wire.log().is_empty());
    r.clock.advance(2);
    assert!(r.bus.poll().is_none());
    assert_eq!(r.wire.log()[0], WireOp::Claim);
}
at_both_rates!(cancel_mid_await_keeps_the_old_reply_window_quiet);

fn a_rate_change_after_cancel_keeps_the_old_reply_window_quiet<const T: u32>() {
    for rate_change in [false, true] {
        let mut r = rig_at::<T>();
        let (id, inst) = ping(5);
        exchange(&mut r, id, inst, &[]);
        r.bus.cancel();
        if rate_change {
            bus_baud(&mut r, BaudRate::B1000000.as_hz());
        }

        r.wire.clear();
        r.bus
            .submit_cmd(Command::Exchange {
                id,
                inst,
                payload: &[],
            })
            .unwrap();
        // The PING window, RESPONSE_DEADLINE (1000 us) plus 10 reply and 16
        // margin byte-times of 10 us, outlasts the rate change's horizon of
        // 640 us.
        r.clock.advance(1_260 * T - 1);
        assert!(r.bus.poll().is_none());
        assert!(
            r.wire.log().is_empty(),
            "the old reply window is still open (rate change: {rate_change})"
        );
        r.clock.advance(1);
        assert!(r.bus.poll().is_none());
        assert_eq!(r.wire.log()[0], WireOp::Claim);
    }
}
at_both_rates!(a_rate_change_after_cancel_keeps_the_old_reply_window_quiet);

fn a_rate_change_after_cancel_paces_to_the_later_of_window_and_horizon<const T: u32>() {
    let mut r = rig_at::<T>();
    let (id, inst) = ping(5);
    exchange(&mut r, id, inst, &[]);
    r.bus.cancel();
    bus_baud(&mut r, 115_200);

    r.wire.clear();
    r.bus
        .submit_cmd(Command::Exchange {
            id,
            inst,
            payload: &[],
        })
        .unwrap();
    // 64 byte-times of 87 ticks at 1 tick per us, of 1563 ticks at 18: past
    // the old 1260 us window.
    let horizon = by_rate::<T>(64 * 87, 64 * 1563);
    r.clock.advance(horizon - 1);
    assert!(r.bus.poll().is_none());
    assert!(r.wire.log().is_empty(), "1 tick of the horizon left");
    r.clock.advance(1);
    assert!(r.bus.poll().is_none());
    assert_eq!(r.wire.log()[0], WireOp::Claim);
}
at_both_rates!(a_rate_change_after_cancel_paces_to_the_later_of_window_and_horizon);

fn cancel_mid_stream_holds_the_bus_to_the_burst_window<const T: u32>() {
    let mut r = rig_at::<T>();
    arm_stream(&mut r, Id::new(5), 50_000);
    r.ring.frame(&sealed_status(5, ResultCode::Ok, &[]));
    let _ = expect_status(&mut r);
    r.clock.advance_us(1_000);
    r.bus.cancel();

    r.wire.clear();
    let (id, inst) = ping(5);
    r.bus
        .submit_cmd(Command::Exchange {
            id,
            inst,
            payload: &[],
        })
        .unwrap();
    // Burst frames ms apart: silence between them never opens the bus.
    for _ in 0..4 {
        r.clock.advance_us(10_000);
        r.ring
            .frame(&sealed_status(5, ResultCode::Stream, &[0, 0, 1, 0, 8, 8]));
        assert!(r.bus.poll().is_none());
        assert!(r.wire.log().is_empty(), "inside the burst window");
    }
    r.clock.advance(9_000 * T - 1);
    assert!(r.bus.poll().is_none());
    assert!(r.wire.log().is_empty(), "the burst window has 1 tick left");
    r.clock.advance(1);
    assert!(r.bus.poll().is_none());
    assert_eq!(r.wire.log()[0], WireOp::Claim, "the burst window ended");
}
at_both_rates!(cancel_mid_stream_holds_the_bus_to_the_burst_window);

#[test]
fn cancel_mid_transmit_releases_the_wire() {
    let mut r = rig();
    let (id, inst) = ping(5);
    r.bus
        .submit_cmd(Command::Exchange {
            id,
            inst,
            payload: &[],
        })
        .unwrap();
    r.bus.cancel();
    assert_eq!(r.wire.log().last(), Some(&WireOp::Release));
    // The cut frame's TC changes nothing.
    r.bus.on_tx_complete();
    assert!(r.bus.poll().is_none());
    assert!(!r.bus.busy());
}

#[test]
fn cancel_when_idle_costs_no_quiet() {
    let mut r = rig();
    r.bus.cancel();
    let (id, inst) = ping(5);
    r.bus
        .submit_cmd(Command::Exchange {
            id,
            inst,
            payload: &[],
        })
        .unwrap();
    assert_eq!(r.wire.log()[0], WireOp::Claim);
}

fn trailing_energy_is_flagged<const T: u32>() {
    let mut r = rig_at::<T>();
    let mut p = [0u8; 24];
    let prefix = [0u8; UID_LEN];
    let n = build::mgmt_enum(&mut p, 0, &prefix).unwrap();
    exchange(
        &mut r,
        Id::BROADCAST,
        Inst::instruction(Opcode::Mgmt, 0),
        &p[..n],
    );

    r.ring
        .frame(&sealed_status(10, ResultCode::Ok, &[0xAA; UID_LEN]));
    let _ = expect_status(&mut r);
    // Collision residue after the clean frame.
    r.ring.feed(&[0x48, 0x12]);
    assert!(r.bus.poll().is_none());

    r.clock.advance_us(10_000);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
    assert!(t.evidence.garble_after_last_frame);
}
at_both_rates!(trailing_energy_is_flagged);

fn parked_collision_residue_is_still_evidence<const T: u32>() {
    // Superimposed ENUM replies can wire-AND into a plausible frame PREFIX
    // that parks the resolver (real-fleet finding): the quiet horizon then
    // completes the collect having killed nothing - indistinguishable from
    // an empty subtree unless unresolved ring bytes count as garble.
    let mut r = rig_at::<T>();
    let mut p = [0u8; 24];
    let prefix = [0u8; UID_LEN];
    let n = build::mgmt_enum(&mut p, 0, &prefix).unwrap();
    exchange(
        &mut r,
        Id::BROADCAST,
        Inst::instruction(Opcode::Mgmt, 0),
        &p[..n],
    );

    // Break byte + a header claiming a 30-byte frame that never arrives.
    r.ring.frame(&[0x00, 0x05, 30, 0x80]);
    assert!(r.bus.poll().is_none());

    r.clock.advance_us(10_000);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
    assert_eq!(t.evidence.statuses, 0);
    assert_eq!(t.evidence.garble, 4, "parked bytes are collision evidence");
    assert!(t.evidence.garble_after_last_frame);
}
at_both_rates!(parked_collision_residue_is_still_evidence);

#[test]
fn junk_behind_the_completing_status_is_trailing_evidence() {
    let mut r = rig();
    let (id, inst) = ping(5);
    exchange(&mut r, id, inst, &[]);

    // Reply and tail junk arrive together: completion at the clean frame
    // must still see the tail (the protocol sec 8.2 trailing-energy signal).
    r.ring.frame(&sealed_status(5, ResultCode::Ok, &[1, 2, 3]));
    r.ring.feed(&[0x00, 0x99]);
    let _ = expect_status(&mut r);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
    assert_eq!(t.evidence.garble, 2);
    assert!(t.evidence.garble_after_last_frame);
}

fn cal_train_rides_a_drift_free_grid<const T: u32>() {
    let mut r = rig_at::<T>();
    let mut p = [0u8; 8];
    let n = build::mgmt_cal(&mut p, 400, 3).unwrap();
    exchange(
        &mut r,
        Id::BROADCAST,
        Inst::instruction(Opcode::Mgmt, 0),
        &p[..n],
    );

    // gaps + 1 = 4 breaks, each armed at the previous target + gap - ISR
    // lateness must not accumulate down the train.
    let mut grid = Vec::new();
    for _ in 0..4 {
        grid.push(r.clock.armed().expect("train slot armed"));
        r.bus.on_deadline();
    }
    assert_eq!(grid, vec![400 * T, 800 * T, 1200 * T, 1600 * T]);

    let breaks = r
        .wire
        .log()
        .iter()
        .filter(|op| **op == WireOp::Break)
        .count();
    assert_eq!(breaks, 5, "announce break + 4 train breaks");
    assert_eq!(*r.wire.log().last().unwrap(), WireOp::Release);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Sent);
}
at_both_rates!(cal_train_rides_a_drift_free_grid);

fn a_cal_of_255_gaps_sends_256_train_breaks<const T: u32>() {
    let mut r = rig_at::<T>();
    let mut p = [0u8; 8];
    let n = build::mgmt_cal(&mut p, 400, 255).unwrap();
    exchange(
        &mut r,
        Id::BROADCAST,
        Inst::instruction(Opcode::Mgmt, 0),
        &p[..n],
    );

    // gaps + 1 = 256 breaks (protocol sec 8.3), the last on slot 256 of
    // the grid.
    let mut last = 0;
    for _ in 0..256 {
        assert!(r.bus.busy(), "the train still owes breaks");
        last = r.clock.armed().expect("train slot armed");
        r.bus.on_deadline();
    }
    assert_eq!(last, 256 * 400 * T);
    let breaks = r
        .wire
        .log()
        .iter()
        .filter(|op| **op == WireOp::Break)
        .count();
    assert_eq!(breaks, 257, "announce break + 256 train breaks");
    assert_eq!(*r.wire.log().last().unwrap(), WireOp::Release);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Sent);
}
at_both_rates!(a_cal_of_255_gaps_sends_256_train_breaks);

fn cal<const T: u32>(r: &mut Rig<T>, gap_us: u16) -> Result<(), SubmitError> {
    let mut p = [0u8; 8];
    let n = build::mgmt_cal(&mut p, gap_us, 3).unwrap();
    r.bus.submit_cmd(Command::Exchange {
        id: Id::BROADCAST,
        inst: Inst::instruction(Opcode::Mgmt, 0),
        payload: &p[..n],
    })
}

fn a_cal_gap_shorter_than_a_break_is_refused<const T: u32>() {
    // A break takes 11 bit-times: 11 us at 1M, 95.49 us at 115200.
    for (bps, limit_us) in [(BaudRate::B1000000.as_hz(), 11), (115_200, 96)] {
        let mut r = rig_at::<T>();
        bus_baud(&mut r, bps);
        assert_eq!(
            cal(&mut r, limit_us - 1),
            Err(SubmitError::Invalid(InvalidReason::BadPayload)),
            "{limit_us} us - 1 at {bps}"
        );
        assert!(r.wire.log().is_empty(), "refused before the wire");
        assert_eq!(cal(&mut r, limit_us), Ok(()), "{limit_us} us at {bps}");
    }
}
at_both_rates!(a_cal_gap_shorter_than_a_break_is_refused);

#[test]
fn a_span_past_the_frame_store_is_refused() {
    let mut r = rig();
    let bad_span = Err(SubmitError::Invalid(InvalidReason::BadSpan));
    let write = Command::Exchange {
        id: Id::new(5),
        inst: Inst::instruction(Opcode::Write, 0),
        payload: &[0; 16],
    };
    let req = r.bus.stage(write, STORE_LEN - 8).unwrap();
    assert_eq!(r.bus.submit(req), bad_span);

    let past = Span {
        at: usize::MAX - 1,
        len: 4,
    };
    let (id, inst) = ping(5);
    let exchange = StagedCommand::Exchange {
        id,
        inst,
        payload: past,
    };
    assert_eq!(r.bus.submit(exchange), bad_span);
    let tb = StagedCommand::TbExchange {
        cmd: 3,
        addr: 0,
        flags: 0,
        data: past,
        expect: TbExpect::One { window_us: 1_000 },
    };
    assert_eq!(r.bus.submit(tb), bad_span);
    assert!(r.wire.log().is_empty(), "refused before the wire");
    assert!(!r.bus.busy());
}

#[test]
fn a_span_with_no_room_for_the_header_is_refused() {
    let mut r = rig();
    let bad_span = Err(SubmitError::Invalid(InvalidReason::BadSpan));
    let (id, inst) = ping(5);
    let exchange = StagedCommand::Exchange {
        id,
        inst,
        payload: Span {
            at: OSC_HEAD - 1,
            len: 0,
        },
    };
    assert_eq!(r.bus.submit(exchange), bad_span);
    let tb = StagedCommand::TbExchange {
        cmd: 3,
        addr: 0,
        flags: 0,
        data: Span {
            at: TB_HEAD - 1,
            len: 1,
        },
        expect: TbExpect::One { window_us: 1_000 },
    };
    assert_eq!(r.bus.submit(tb), bad_span);
    assert!(r.wire.log().is_empty(), "refused before the wire");
}

#[test]
fn the_top_tick_rate_times_a_byte_without_overflow() {
    // 10 bits at 1M take 10 us, which is 4290 ticks at 429 ticks per us;
    // at 9600 they take 1041.67 us, 446875 ticks.
    let mut r = rig_at::<429>();
    assert_eq!(r.bus.byte_ticks(), 4_290);
    bus_baud(&mut r, MIN_BPS);
    assert_eq!(r.bus.byte_ticks(), 446_875);
}

fn a_reply_that_arrives_before_on_tx_complete_completes_the_exchange<const T: u32>() {
    let mut r = rig_at::<T>();
    let (id, inst) = ping(5);
    r.bus
        .submit_cmd(Command::Exchange {
            id,
            inst,
            payload: &[],
        })
        .unwrap();
    assert!(!r.wire.receiving(), "off while the frame is sent");

    // TC: the receiver is back before the engine level runs, and the
    // whole reply, break and all, arrives while `on_tx_complete` waits.
    r.wire.complete();
    assert!(r.wire.receiving());
    r.ring.frame(&sealed_status(5, ResultCode::Ok, &[0x2A]));
    r.clock.advance_us(300);
    r.bus.on_tx_complete();

    assert_eq!(expect_status(&mut r), (0, Id::new(5)));
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
    assert_eq!(t.evidence.garble, 0);
}
at_both_rates!(a_reply_that_arrives_before_on_tx_complete_completes_the_exchange);

fn a_reply_begun_before_on_tx_complete_keeps_the_whole_window<const T: u32>() {
    let mut r = rig_at::<T>();
    let (id, inst) = ping(5);
    r.bus
        .submit_cmd(Command::Exchange {
            id,
            inst,
            payload: &[],
        })
        .unwrap();
    let reply = sealed_status(5, ResultCode::Ok, &[0x2A]);
    r.wire.complete();
    r.ring.frame(&reply[..3]);
    r.clock.advance_us(300);
    r.bus.on_tx_complete();
    assert!(r.bus.poll().is_none());

    // Window: RESPONSE_DEADLINE(1000) + (10 + 16 margin) bytes x 10 us =
    // 1260, counted from `on_tx_complete`, not from the bytes before it.
    r.clock.advance(1260 * T - 1);
    assert!(r.bus.poll().is_none(), "the window still runs");
    r.ring.feed(&reply[3..]);
    assert_eq!(expect_status(&mut r), (0, Id::new(5)));
    assert_eq!(expect_done(&mut r).outcome, Outcome::Complete);
}
at_both_rates!(a_reply_begun_before_on_tx_complete_keeps_the_whole_window);

fn a_cal_train_leaves_the_receiver_off_between_its_breaks<const T: u32>() {
    let mut r = rig_at::<T>();
    let mut p = [0u8; 8];
    let n = build::mgmt_cal(&mut p, 400, 3).unwrap();
    r.bus
        .submit_cmd(Command::Exchange {
            id: Id::BROADCAST,
            inst: Inst::instruction(Opcode::Mgmt, 0),
            payload: &p[..n],
        })
        .unwrap();
    r.wire.complete();
    assert!(!r.wire.receiving(), "the announce's TC keeps the wire");
    r.bus.on_tx_complete();
    for _ in 0..3 {
        r.clock.advance_us(400);
        r.bus.on_deadline();
        assert!(!r.wire.receiving(), "off between the breaks");
    }
    r.clock.advance_us(400);
    r.bus.on_deadline();
    assert!(r.wire.receiving(), "on after the last break");
    assert_eq!(expect_done(&mut r).outcome, Outcome::Sent);
}
at_both_rates!(a_cal_train_leaves_the_receiver_off_between_its_breaks);

fn rescue_pulses_then_drops_to_the_rescue_rate<const T: u32>() {
    let mut r = rig_at::<T>();
    r.bus.submit_cmd(Command::Rescue).unwrap();
    assert_eq!(r.wire.log(), vec![WireOp::Claim, WireOp::HoldLow]);
    assert!(r.bus.poll().is_none(), "pulse still held");

    r.clock.advance_us(1_001);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Sent);
    assert_eq!(*r.wire.log().last().unwrap(), WireOp::Release);
    assert_eq!(r.baud.applied(), vec![BaudRate::RESCUE]);

    // Rescued servos need the pacing gap before crisp turnarounds.
    r.wire.clear();
    let (id, inst) = ping(5);
    r.bus
        .submit_cmd(Command::Exchange {
            id,
            inst,
            payload: &[],
        })
        .unwrap();
    assert!(r.wire.log().is_empty(), "paced after rescue");
}
at_both_rates!(rescue_pulses_then_drops_to_the_rescue_rate);

#[test]
fn bus_baud_applies_and_completes() {
    let mut r = rig();
    r.bus
        .submit_cmd(Command::BusBaud {
            bps: BaudRate::B3000000.as_hz(),
        })
        .unwrap();
    assert_eq!(r.baud.applied(), vec![BaudRate::B3000000]);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
}

fn bus_baud<const T: u32>(r: &mut Rig<T>, bps: u32) {
    r.bus.submit_cmd(Command::BusBaud { bps }).unwrap();
    assert_eq!(expect_done(r).outcome, Outcome::Complete);
}

fn bus_baud_to_a_non_osc_rate_applies_raw_and_paces_at_it<const T: u32>() {
    let mut r = rig_at::<T>();
    bus_baud(&mut r, 115_200);
    assert_eq!(r.baud.applied_raw(), vec![115_200]);
    assert!(r.baud.applied().is_empty());
    assert_eq!(r.bus.bps(), 115_200);

    // 64 byte-times of 87 ticks (86.8 us) at 1 tick per us, of 1563 ticks
    // (1562.5 rounded up) at 18.
    let horizon = by_rate::<T>(64 * 87, 64 * 1563);
    let (id, inst) = ping(5);
    r.bus
        .submit_cmd(Command::Exchange {
            id,
            inst,
            payload: &[],
        })
        .unwrap();
    r.clock.advance(horizon - 1);
    assert!(r.bus.poll().is_none());
    assert!(r.wire.log().is_empty(), "paced at 115200's byte-time");
    r.clock.advance(1);
    assert!(r.bus.poll().is_none());
    assert_eq!(r.wire.log()[0], WireOp::Claim, "horizon elapsed -> TX");
}
at_both_rates!(bus_baud_to_a_non_osc_rate_applies_raw_and_paces_at_it);

fn garble_behind_a_completion_paces_one_horizon_from_its_poll<const T: u32>() {
    let mut r = rig_at::<T>();
    bus_baud(&mut r, 115_200);
    // 64 byte-times of 87 ticks at 1 tick per us, of 1563 ticks at 18.
    let horizon = by_rate::<T>(64 * 87, 64 * 1563);
    r.clock.advance(horizon);
    let (id, inst) = ping(5);
    exchange(&mut r, id, inst, &[]);
    r.ring.feed(&[0xAA]);
    r.ring.frame(&sealed_status(5, ResultCode::Ok, &[]));
    r.clock.advance(100 * T);
    let _ = expect_status(&mut r);
    assert_eq!(expect_done(&mut r).evidence.garble, 1);

    r.wire.clear();
    r.bus
        .submit_cmd(Command::Exchange {
            id,
            inst,
            payload: &[],
        })
        .unwrap();
    r.clock.advance(horizon - 1);
    assert!(r.bus.poll().is_none());
    assert!(r.wire.log().is_empty(), "1 tick of the horizon left");
    r.clock.advance(1);
    assert!(r.bus.poll().is_none());
    assert_eq!(r.wire.log()[0], WireOp::Claim);
}
at_both_rates!(garble_behind_a_completion_paces_one_horizon_from_its_poll);

#[test]
fn bus_baud_below_the_floor_is_refused() {
    let mut r = rig();
    for bps in [0, MIN_BPS - 1] {
        assert_eq!(
            r.bus.submit_cmd(Command::BusBaud { bps }),
            Err(SubmitError::Invalid(InvalidReason::BadRate))
        );
    }
    assert!(r.baud.applied_raw().is_empty());
    bus_baud(&mut r, MIN_BPS);
    assert_eq!(r.baud.applied_raw(), vec![MIN_BPS]);
}

#[test]
fn a_raw_rate_the_provider_refuses_is_invalid_and_keeps_the_rate() {
    let mut r = rig();
    let before = r.bus.bps();
    r.baud.refuse_raw();
    assert_eq!(
        r.bus.submit_cmd(Command::BusBaud { bps: 115_200 }),
        Err(SubmitError::Invalid(InvalidReason::BadRate))
    );
    assert_eq!(r.bus.bps(), before);
    assert!(r.bus.poll().is_none(), "no terminal for a refused request");
    bus_baud(&mut r, BaudRate::B3000000.as_hz());
    assert_eq!(r.baud.applied(), vec![BaudRate::B3000000], "osc rates stay");
}

fn byte_ticks_round_up_off_the_osc_rates<const T: u32>() {
    let mut r = rig_at::<T>();
    // 10 bits at 921600 take 10.85 us, which is 10.85 ticks at 1 tick per
    // us and 195.31 at 18.
    bus_baud(&mut r, 921_600);
    assert_eq!(r.bus.byte_ticks(), by_rate::<T>(11, 196));
}
at_both_rates!(byte_ticks_round_up_off_the_osc_rates);

#[test]
fn cancel_returns_a_non_osc_rate_to_the_rescue_rate() {
    let mut r = rig();
    bus_baud(&mut r, 115_200);
    r.bus.cancel();
    assert_eq!(r.baud.applied(), vec![BaudRate::B500000]);
    assert_eq!(r.bus.bps(), 500_000);
}

fn byte_time_and_ping_window_by_hand<const T: u32>() {
    let mut r = rig_at::<T>();
    let (id, inst) = ping(5);
    let plan = Shape::derive(id, inst, &[]).unwrap();
    // A PING window is RESPONSE_DEADLINE (1000 us) plus 10 reply and 16
    // margin byte-times. At 3M a byte takes 3.33 us, which is 4 ticks at 1
    // tick per us and 60 at 18.
    bus_baud(&mut r, BaudRate::B3000000.as_hz());
    assert_eq!(r.bus.byte_ticks(), by_rate::<T>(4, 60));
    assert_eq!(
        r.bus.window_for(&plan),
        by_rate::<T>(1_000 + 26 * 4, 18_000 + 26 * 60)
    );
    // At 115200 a byte takes 86.81 us, which is 87 ticks at 1 tick per us
    // and 1563 at 18.
    bus_baud(&mut r, 115_200);
    assert_eq!(r.bus.byte_ticks(), by_rate::<T>(87, 1563));
    assert_eq!(
        r.bus.window_for(&plan),
        by_rate::<T>(1_000 + 26 * 87, 18_000 + 26 * 1563)
    );
}
at_both_rates!(byte_time_and_ping_window_by_hand);

fn response_deadline_setting_stretches_the_window<const T: u32>() {
    let mut r = rig_at::<T>();
    r.bus
        .submit_cmd(Command::SetResponseDeadline {
            us: 1_000,
            flash_stall_us: DEFAULT_FLASH_STALL_US,
        })
        .unwrap();
    let _ = expect_done(&mut r);

    let (id, inst) = ping(5);
    exchange(&mut r, id, inst, &[]);
    // The old 310-tick window would have expired; the widened one holds.
    r.clock.advance_us(700);
    assert!(r.bus.poll().is_none());
    r.ring.frame(&sealed_status(5, ResultCode::Ok, &[1, 2, 3]));
    let _ = expect_status(&mut r);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
}
at_both_rates!(response_deadline_setting_stretches_the_window);

/// Submit a stream-tagged tel_count WRITE and drive its TX out.
fn arm_stream<const T: u32>(r: &mut Rig<T>, id: Id, window_us: u32) {
    let mut p = [0u8; 8];
    let n = build::write(&mut p, 0x0192, &[2, 0]).unwrap();
    r.bus
        .submit_cmd(Command::ExchangeStream {
            id,
            inst: Inst::instruction(Opcode::Write, 0),
            payload: &p[..n],
            window_us,
        })
        .expect("valid stream exchange");
    r.bus.on_tx_complete();
}

#[test]
fn stream_collects_frames_until_last() {
    let mut r = rig();
    arm_stream(&mut r, Id::new(5), 5_000);

    r.ring.frame(&sealed_status(5, ResultCode::Ok, &[]));
    let (slot, _) = expect_status(&mut r);
    assert_eq!(slot, 0, "the arm's own ack streams first");
    assert!(r.bus.poll().is_none(), "the ack does not finish a stream");

    r.ring
        .frame(&sealed_status(5, ResultCode::Stream, &[0, 0, 1, 0, 8, 8]));
    let (slot, _) = expect_status(&mut r);
    assert_eq!(slot, 1);
    assert!(r.bus.poll().is_none());

    r.ring
        .frame(&sealed_status(5, ResultCode::Stream, &[1, 1, 1, 0, 9, 9]));
    let (slot, _) = expect_status(&mut r);
    assert_eq!(slot, 2);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
    assert_eq!(t.evidence.statuses, 3);
    assert_eq!(t.evidence.garble, 0);
}

#[test]
fn broadcast_stream_arm_owes_no_ack_but_still_collects() {
    let mut r = rig();
    // Broadcast COMMIT as the carrier: silent arm, the burst still streams.
    r.bus
        .submit_cmd(Command::ExchangeStream {
            id: Id::BROADCAST,
            inst: Inst::instruction(Opcode::Commit, 0),
            payload: &[],
            window_us: 5_000,
        })
        .unwrap();
    r.bus.on_tx_complete();
    assert!(r.bus.poll().is_none(), "awaiting the stream, not Sent");

    r.ring
        .frame(&sealed_status(5, ResultCode::Stream, &[0, 1, 1, 0, 8, 8]));
    let (slot, _) = expect_status(&mut r);
    assert_eq!(slot, 0);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
    assert_eq!(t.evidence.statuses, 1);
}

#[test]
fn corrupt_stream_frame_is_garble_never_a_status() {
    let mut r = rig();
    arm_stream(&mut r, Id::new(5), 5_000);
    r.ring.frame(&sealed_status(5, ResultCode::Ok, &[]));
    let _ = expect_status(&mut r);

    // Frame seq 0 arrives with its CRC flipped: no status may surface.
    let mut bad = sealed_status(5, ResultCode::Stream, &[0, 2, 1, 0, 8, 8]);
    let at = bad.len() - 1;
    bad[at] ^= 0xFF;
    r.ring.frame(&bad);
    assert!(r.bus.poll().is_none(), "corrupt frame yields no status");

    r.ring
        .frame(&sealed_status(5, ResultCode::Stream, &[1, 1, 1, 0, 9, 9]));
    let (slot, _) = expect_status(&mut r);
    assert_eq!(slot, 1, "the clean LAST frame is the second arrival");
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
    assert_eq!(
        t.evidence.statuses, 2,
        "ack + LAST; the corrupt frame is not counted"
    );
    assert!(t.evidence.garble > 0, "the corrupt frame is evidence");
}

#[test]
fn a_corrupt_len_right_after_a_clean_frame_never_holds_last() {
    let mut r = rig();
    arm_stream(&mut r, Id::new(5), 5_000);
    r.ring.frame(&sealed_status(5, ResultCode::Ok, &[]));
    let _ = expect_status(&mut r);

    // Garble on frame seq 0's LEN: a 243-byte claim from a real break, with
    // LAST's break inside it and nothing after.
    let mut bad = sealed_status(5, ResultCode::Stream, &[0, 0, 1, 0, 8, 8]);
    bad[2] = 0xF0;
    r.ring.frame(&bad);
    r.ring
        .frame(&sealed_status(5, ResultCode::Stream, &[1, 1, 1, 0, 9, 9]));

    let (slot, _) = expect_status(&mut r);
    assert_eq!(slot, 1, "LAST, the second clean arrival");
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
    assert_eq!(t.evidence.statuses, 2);
    assert_eq!(usize::from(t.evidence.garble), bad.len());
}

#[test]
fn a_ring_lap_mid_stream_is_counted_not_silent() {
    let mut r = rig();
    arm_stream(&mut r, Id::new(5), 5_000);
    r.ring.frame(&sealed_status(5, ResultCode::Ok, &[]));
    let _ = expect_status(&mut r);

    // Nine 64 B frames land while the consumer is stalled: the first eight
    // are one whole ring, overwritten by the ninth before any walk.
    let filler = |seq: u8| {
        let mut p = [0x55; 58];
        p[0] = seq;
        p[1] = 0;
        sealed_status(5, ResultCode::Stream, &p)
    };
    assert_eq!(filler(0).len() * 8, crate::testutil::RING_LEN);
    for seq in 0..9 {
        r.ring.frame(&filler(seq));
    }
    r.ring
        .frame(&sealed_status(5, ResultCode::Stream, &[9, 1, 1, 0, 9, 9]));

    let mut seqs = Vec::new();
    let t = loop {
        match r.bus.poll() {
            Some(Event::Status { payload, .. }) => seqs.push(copied(payload).first().copied()),
            Some(Event::Done(t)) => break t,
            None => panic!("stream never finished"),
            Some(other) => panic!("unexpected {other:?}"),
        }
    };
    assert_eq!(
        seqs,
        [Some(8), Some(9)],
        "the walk resumes at the lapped index"
    );
    assert_eq!(t.outcome, Outcome::Complete);
    assert_eq!(t.evidence.laps, 1);
    assert_eq!(t.evidence.garble, 0);
}

fn stream_window_never_rearms_on_progress<const T: u32>() {
    let mut r = rig_at::<T>();
    arm_stream(&mut r, Id::new(5), 1_000);
    r.ring.frame(&sealed_status(5, ResultCode::Ok, &[]));
    let _ = expect_status(&mut r);

    // Frames keep arriving but LAST never does: the one wide window
    // expires on schedule despite continuous wire progress.
    r.clock.advance_us(600);
    r.ring
        .frame(&sealed_status(5, ResultCode::Stream, &[0, 0, 1, 0, 8, 8]));
    let _ = expect_status(&mut r);
    r.clock.advance_us(600);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Timeout { slot: 2 });
    assert_eq!(t.evidence.statuses, 2);
}
at_both_rates!(stream_window_never_rearms_on_progress);

#[test]
fn stream_refuses_chain_and_collect_carriers() {
    let mut r = rig();
    let mut p = [0u8; 16];
    let ids = [Id::new(1), Id::new(2)];
    let n = build::gread_uniform(&mut p, 0x0084, 4, &ids).unwrap();
    assert!(matches!(
        r.bus.submit_cmd(Command::ExchangeStream {
            id: Id::BROADCAST,
            inst: Inst::instruction(Opcode::Gread, 0),
            payload: &p[..n],
            window_us: 5_000,
        }),
        Err(SubmitError::Invalid(shape::InvalidReason::BadInst))
    ));
    assert!(r.wire.log().is_empty(), "refused before the wire");
}

/// Submit a TbExchange with a fixed header around `data`.
fn tb_submit<const T: u32>(
    r: &mut Rig<T>,
    data: &[u8],
    expect: TbExpect,
) -> Result<(), SubmitError> {
    r.bus.submit_cmd(Command::TbExchange {
        cmd: 3,
        addr: 0x0008_0400,
        flags: 0x01,
        data,
        expect,
    })
}

/// Submit a TbExchange and drive its TX out.
fn tb_exchange<const T: u32>(r: &mut Rig<T>, expect: TbExpect) {
    tb_submit(r, &[1, 2, 3], expect).expect("valid tb exchange");
    r.bus.on_tx_complete();
}

/// A sealed tinyboot frame as it lands on the wire.
fn tb_wire(cmd: u8, status: u8, addr: u32, flags: u8, data: &[u8]) -> Vec<u8> {
    let a = addr.to_le_bytes();
    let n = (data.len() as u16).to_le_bytes();
    let mut f = vec![0xAA, 0x55, cmd, status, a[0], a[1], a[2], flags, n[0], n[1]];
    f.extend_from_slice(data);
    let crc = tb_framer::tb_crc(0xFFFF, &f);
    f.extend_from_slice(&crc.to_le_bytes());
    f
}

fn tb_reply(cmd: u8, data: &[u8]) -> Vec<u8> {
    tb_wire(cmd, 1, 0x0012_3456, 0x80, data)
}

/// `(slot, cmd, status, addr, flags, data)`.
fn expect_tb_frame<const T: u32>(r: &mut Rig<T>) -> (u8, u8, u8, u32, u8, Vec<u8>) {
    match r.bus.poll() {
        Some(Event::TbFrame {
            slot,
            cmd,
            status,
            addr,
            flags,
            data,
        }) => (slot, cmd, status, addr, flags, copied(data)),
        other => panic!("expected TbFrame, got {other:?}"),
    }
}

#[test]
fn tb_exchange_sends_the_sealed_frame_with_no_break() {
    let mut r = rig();
    tb_submit(
        &mut r,
        &[0xDE, 0xAD, 0xBE],
        TbExpect::One { window_us: 5_000 },
    )
    .unwrap();
    let mut frame = vec![
        0xAA, 0x55, 3, 0x00, 0x00, 0x04, 0x08, 0x01, 3, 0, 0xDE, 0xAD, 0xBE,
    ];
    let crc = tb_framer::tb_crc(0xFFFF, &frame);
    frame.extend_from_slice(&crc.to_le_bytes());
    assert_eq!(r.wire.log(), vec![WireOp::Claim, WireOp::Send(frame)]);

    r.bus.on_tx_complete();
    assert_eq!(r.wire.log().last(), Some(&WireOp::Release));
    assert!(!r.wire.log().contains(&WireOp::Break));
    assert!(r.bus.poll().is_none(), "awaiting the reply");
}

#[test]
fn tb_expect_none_is_sent_at_tx_end() {
    let mut r = rig();
    tb_submit(&mut r, &[1], TbExpect::None).unwrap();
    assert!(r.bus.poll().is_none(), "in flight until TC");
    r.bus.on_tx_complete();
    assert_eq!(r.wire.log().last(), Some(&WireOp::Release));
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Sent);
    assert!(!r.bus.busy());
}

#[test]
fn tb_expect_one_completes_on_the_first_clean_reply() {
    let mut r = rig();
    tb_exchange(&mut r, TbExpect::One { window_us: 5_000 });
    r.ring
        .feed(&tb_wire(3, 2, 0x0008_0400, 0x40, &[9, 8, 7, 6]));

    assert_eq!(
        expect_tb_frame(&mut r),
        (0, 3, 2, 0x0008_0400, 0x40, vec![9, 8, 7, 6])
    );
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
    assert_eq!(t.evidence.statuses, 1);
    assert_eq!(t.evidence.garble, 0);
    assert!(!r.bus.busy());
}

#[test]
fn a_tinyboot_reply_that_arrives_before_on_tx_complete_completes_the_exchange() {
    let mut r = rig();
    tb_submit(&mut r, &[1], TbExpect::One { window_us: 5_000 }).unwrap();
    r.wire.complete();
    r.ring.feed(&tb_reply(3, &[9, 8]));
    r.bus.on_tx_complete();
    let (slot, cmd, ..) = expect_tb_frame(&mut r);
    assert_eq!((slot, cmd), (0, 3));
    assert_eq!(expect_done(&mut r).outcome, Outcome::Complete);
}

fn tb_expect_one_times_out_at_the_fixed_window<const T: u32>() {
    let mut r = rig_at::<T>();
    tb_exchange(&mut r, TbExpect::One { window_us: 1_000 });

    // Garble mid-window: evidence, never a re-arm.
    r.clock.advance_us(600);
    r.ring.feed(&[0x12, 0x34]);
    assert!(r.bus.poll().is_none());
    r.clock.advance(400 * T - 1);
    assert!(r.bus.poll().is_none(), "1 tick of the window left");
    r.clock.advance(1);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Timeout { slot: 0 });
    assert_eq!(t.evidence.statuses, 0);
    assert_eq!(t.evidence.garble, 2);
}
at_both_rates!(tb_expect_one_times_out_at_the_fixed_window);

#[test]
fn a_zero_tb_window_ends_at_the_frame_end() {
    let mut r = rig();
    tb_exchange(&mut r, TbExpect::One { window_us: 0 });
    assert_eq!(expect_done(&mut r).outcome, Outcome::Timeout { slot: 0 });
    tb_exchange(&mut r, TbExpect::Collect { window_us: 0 });
    assert_eq!(expect_done(&mut r).outcome, Outcome::Complete);
}

fn tb_collect_gathers_every_reply_until_the_window_ends<const T: u32>() {
    let mut r = rig_at::<T>();
    tb_exchange(&mut r, TbExpect::Collect { window_us: 2_000 });

    r.clock.advance_us(300);
    r.ring.feed(&tb_reply(4, &[0xA1; 12]));
    assert_eq!(expect_tb_frame(&mut r).0, 0);
    assert!(r.bus.poll().is_none(), "collect keeps the window running");
    r.clock.advance_us(300);
    r.ring.feed(&tb_reply(4, &[0xB2; 12]));
    let (slot, _, _, _, _, data) = expect_tb_frame(&mut r);
    assert_eq!((slot, data), (1, vec![0xB2; 12]));
    assert!(r.bus.poll().is_none());

    r.clock.advance(1_400 * T - 1);
    assert!(r.bus.poll().is_none(), "1 tick of the window left");
    r.clock.advance(1);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
    assert_eq!(t.evidence.statuses, 2);
    assert_eq!(t.evidence.garble, 0);
}
at_both_rates!(tb_collect_gathers_every_reply_until_the_window_ends);

fn tb_collect_counts_a_collision_as_garble<const T: u32>() {
    let mut r = rig_at::<T>();
    tb_exchange(&mut r, TbExpect::Collect { window_us: 2_000 });

    // Two 24-byte Select replies 3 byte-times apart, wire-ANDed.
    let a = tb_reply(4, &[0xA1; 12]);
    let b = tb_reply(4, &[0x5E; 12]);
    let k = 3;
    let mut wire = a.clone();
    wire.extend_from_slice(&[0xFF; 3]);
    for (i, &byte) in b.iter().enumerate() {
        wire[i + k] &= byte;
    }
    r.ring.feed(&wire);
    assert!(r.bus.poll().is_none(), "no clean frame");

    r.clock.advance_us(2_000);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
    assert_eq!(t.evidence.statuses, 0);
    assert_eq!(usize::from(t.evidence.garble), wire.len());
}
at_both_rates!(tb_collect_counts_a_collision_as_garble);

fn tb_partial_reply_at_the_window_end_folds_into_garble<const T: u32>() {
    let mut r = rig_at::<T>();
    tb_exchange(&mut r, TbExpect::One { window_us: 1_000 });
    r.ring.feed(&tb_reply(4, &[1, 2, 3, 4])[..8]);
    assert!(r.bus.poll().is_none(), "a header still landing");

    r.clock.advance_us(1_000);
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Timeout { slot: 0 });
    assert_eq!(t.evidence.garble, 8);
    assert!(t.evidence.garble_after_last_frame);
}
at_both_rates!(tb_partial_reply_at_the_window_end_folds_into_garble);

#[test]
fn tb_submit_rejects_bad_bodies() {
    let mut r = rig();
    let long = [0u8; MAX_TB_PAYLOAD + 1];
    let bad = |reason| Err(SubmitError::Invalid(reason));
    assert_eq!(
        tb_submit(&mut r, &long, TbExpect::One { window_us: 1_000 }),
        bad(InvalidReason::TooLong)
    );
    assert_eq!(
        r.bus.submit_cmd(Command::TbExchange {
            cmd: 3,
            addr: 0x0100_0000,
            flags: 0,
            data: &[],
            expect: TbExpect::One { window_us: 1_000 },
        }),
        bad(InvalidReason::BadPayload),
        "addr over 24 bits"
    );
    assert!(r.wire.log().is_empty(), "refused before the wire");

    // The largest legal data goes out whole.
    let max = [0u8; MAX_TB_PAYLOAD];
    tb_submit(&mut r, &max, TbExpect::None).unwrap();
    match &r.wire.log()[1] {
        WireOp::Send(f) => assert_eq!(f.len(), tb_framer::OVERHEAD + MAX_TB_PAYLOAD),
        other => panic!("expected Send, got {other:?}"),
    }
}

fn tb_cancel_mid_await_keeps_the_fixed_window_quiet<const T: u32>() {
    let mut r = rig_at::<T>();
    tb_exchange(&mut r, TbExpect::One { window_us: 2_000 });
    r.clock.advance_us(500);
    r.bus.cancel();
    assert!(!r.bus.busy());

    r.wire.clear();
    let (id, inst) = ping(5);
    r.bus
        .submit_cmd(Command::Exchange {
            id,
            inst,
            payload: &[],
        })
        .unwrap();
    // The device may answer until the old window ends, though the horizon
    // alone is long past.
    r.clock.advance_us(999);
    assert!(r.bus.poll().is_none());
    assert!(r.wire.log().is_empty(), "the old window is still open");
    // Its late reply lands: nobody's, and it restarts only the starve
    // horizon (640 us at 1M), never the fixed window.
    r.clock.advance_us(1);
    r.ring.feed(&tb_reply(3, &[1]));
    assert!(r.bus.poll().is_none(), "the old reply is nobody's");
    r.clock.advance(640 * T - 1);
    assert!(r.bus.poll().is_none());
    assert!(r.wire.log().is_empty(), "1 tick of the horizon left");
    r.clock.advance(1);
    assert!(r.bus.poll().is_none());
    assert_eq!(r.wire.log()[0], WireOp::Claim);
}
at_both_rates!(tb_cancel_mid_await_keeps_the_fixed_window_quiet);

fn tb_exchange_waits_out_pacing<const T: u32>() {
    let mut r = rig_at::<T>();
    tb_exchange(&mut r, TbExpect::One { window_us: 5_000 });
    r.ring.feed(&[0x01, 0x02]);
    r.ring.feed(&tb_reply(3, &[]));
    let _ = expect_tb_frame(&mut r);
    assert_eq!(expect_done(&mut r).evidence.garble, 2);

    r.wire.clear();
    tb_submit(&mut r, &[1], TbExpect::One { window_us: 5_000 }).unwrap();
    assert!(r.bus.poll().is_none());
    r.clock.advance(640 * T - 1);
    assert!(r.bus.poll().is_none());
    assert!(r.wire.log().is_empty(), "paced: 1 tick of the horizon left");
    r.clock.advance(1);
    assert!(r.bus.poll().is_none());
    let log = r.wire.log();
    assert_eq!(log[0], WireOp::Claim, "horizon elapsed -> TX");
    assert!(matches!(log[1], WireOp::Send(_)), "no break");
}
at_both_rates!(tb_exchange_waits_out_pacing);

/// The largest window whose ticks the deadline compare can still see.
const fn max_window_us<const T: u32>() -> u32 {
    u32::MAX / 2 / T
}

fn tb_window_past_the_tick_horizon_is_refused<const T: u32>() {
    let mut r = rig_at::<T>();
    let max = max_window_us::<T>();
    for expect in [
        TbExpect::One { window_us: max + 1 },
        TbExpect::Collect { window_us: max + 1 },
    ] {
        assert_eq!(
            tb_submit(&mut r, &[1], expect),
            Err(SubmitError::Invalid(InvalidReason::BadPayload)),
            "{expect:?}"
        );
    }
    assert_eq!(
        tb_submit(
            &mut r,
            &[1],
            TbExpect::One {
                window_us: u32::MAX
            }
        ),
        Err(SubmitError::Invalid(InvalidReason::BadPayload))
    );
    assert!(r.wire.log().is_empty(), "refused before the wire");

    tb_exchange(&mut r, TbExpect::One { window_us: max });
    r.clock.advance(max * T - 1);
    assert!(r.bus.poll().is_none(), "the window still runs");
    r.clock.advance(1);
    assert_eq!(expect_done(&mut r).outcome, Outcome::Timeout { slot: 0 });
}
at_both_rates!(tb_window_past_the_tick_horizon_is_refused);

fn stream_window_past_the_tick_horizon_is_refused<const T: u32>() {
    let mut r = rig_at::<T>();
    let max = max_window_us::<T>();
    let mut p = [0u8; 8];
    let n = build::write(&mut p, 0x0192, &[2, 0]).unwrap();
    for window_us in [max + 1, u32::MAX] {
        assert_eq!(
            r.bus.submit_cmd(Command::ExchangeStream {
                id: Id::new(5),
                inst: Inst::instruction(Opcode::Write, 0),
                payload: &p[..n],
                window_us,
            }),
            Err(SubmitError::Invalid(InvalidReason::BadPayload)),
            "{window_us}"
        );
    }
    assert!(r.wire.log().is_empty(), "refused before the wire");

    arm_stream(&mut r, Id::new(5), max);
    r.clock.advance(max * T - 1);
    assert!(r.bus.poll().is_none(), "the window still runs");
    r.clock.advance(1);
    assert_eq!(expect_done(&mut r).outcome, Outcome::Timeout { slot: 0 });
}
at_both_rates!(stream_window_past_the_tick_horizon_is_refused);

#[test]
fn osc_and_tinyboot_exchanges_alternate_cleanly() {
    let mut r = rig();
    let (id, inst) = ping(5);
    let osc_round = |r: &mut Rig, data: u8| {
        r.wire.clear();
        exchange(r, id, inst, &[]);
        assert_eq!(r.wire.log()[1], WireOp::Break, "osc frames ride a break");
        r.ring.frame(&sealed_status(5, ResultCode::Ok, &[data]));
        match r.bus.poll() {
            Some(Event::Status { slot, payload, .. }) => {
                assert_eq!((slot, copied(payload)), (0, vec![data]))
            }
            other => panic!("expected Status, got {other:?}"),
        }
        let t = expect_done(r);
        assert_eq!(t.outcome, Outcome::Complete);
        assert_eq!((t.evidence.statuses, t.evidence.garble), (1, 0));
    };

    osc_round(&mut r, 0x11);

    r.wire.clear();
    tb_exchange(&mut r, TbExpect::One { window_us: 5_000 });
    assert!(!r.wire.log().contains(&WireOp::Break));
    r.ring.feed(&tb_reply(3, &[0x22]));
    let (slot, cmd, _, _, _, data) = expect_tb_frame(&mut r);
    assert_eq!((slot, cmd, data), (0, 3, vec![0x22]));
    let t = expect_done(&mut r);
    assert_eq!(t.outcome, Outcome::Complete);
    assert_eq!((t.evidence.statuses, t.evidence.garble), (1, 0));

    osc_round(&mut r, 0x33);
}

/// The next command, staged over the frame still on the wire, is refused
/// before it writes a byte: the wire's check at TC finds the frame as sent.
#[test]
fn stage_while_busy_is_refused_and_leaves_the_frame_on_the_wire() {
    let mut r = rig();
    let (id, inst) = ping(5);
    let first = Command::Exchange {
        id,
        inst,
        payload: &[],
    };
    let req = r.bus.stage(first, TB_HEAD).unwrap();
    r.bus.submit(req).unwrap();
    let held = r.bus.held().expect("frame held");
    let mut p = [0u8; 8];
    let n = build::write(&mut p, 0x0180, &[1, 2]).unwrap();
    let next = Command::Exchange {
        id: Id::new(9),
        inst: Inst::instruction(Opcode::Write, 0),
        payload: &p[..n],
    };
    assert_eq!(r.bus.stage(next, held.at).err(), Some(SubmitError::Busy));
    r.wire.complete();
    r.bus.on_tx_complete();
}

#[test]
fn store_refuses_the_bytes_of_the_held_frame_only() {
    let mut r = rig();
    let (id, inst) = ping(5);
    r.bus
        .submit_cmd(Command::Exchange {
            id,
            inst,
            payload: &[],
        })
        .unwrap();
    let held = r.bus.held().expect("frame held");
    for range in [
        held.at..held.at + 1,
        held.end() - 1..held.end() + 4,
        0..held.end(),
    ] {
        assert_eq!(
            r.bus.store(range.clone()).err(),
            Some(SubmitError::Busy),
            "{range:?}"
        );
    }
    assert_eq!(
        r.bus.store(held.end()..held.end() + 4).map(|b| b.len()),
        Ok(4)
    );
    assert_eq!(r.bus.store(0..held.at).map(|b| b.len()), Ok(held.at));
    r.wire.complete();
    r.bus.on_tx_complete();
    assert_eq!(r.bus.held(), None);
    assert!(r.bus.store(held.at..held.end()).is_ok(), "released at TC");
}

/// The bytes of a payload, copied at once.
fn copied(payload: Payload<'_, FakeRing>) -> Vec<u8> {
    let mut buf = vec![0; payload.len()];
    let n = payload
        .copy_to(&mut buf)
        .expect("copied before the ring moves");
    buf.truncate(n);
    buf
}

/// A ping to servo 5, sent and awaiting its reply.
fn ping_5<const T: u32>(r: &mut Rig<T>) {
    let (id, inst) = ping(5);
    exchange(r, id, inst, &[]);
}

#[test]
fn a_status_payload_copied_at_once_is_whole() {
    let mut r = rig();
    ping_5(&mut r);
    r.ring
        .frame(&sealed_status(5, ResultCode::Ok, &[1, 2, 3, 4]));
    let Some(Event::Status { payload, .. }) = r.bus.poll() else {
        panic!("expected a status");
    };
    let mut buf = [0; 8];
    assert_eq!(payload.copy_to(&mut buf), Ok(4));
    assert_eq!(&buf[..4], &[1, 2, 3, 4]);
    assert_eq!(expect_done(&mut r).evidence.laps, 0);
}

/// The payload is held while a lap of later bytes lands. The status ended
/// the command, so its terminal had frozen the evidence before the copy:
/// the lost payload still counts there.
#[test]
fn a_status_payload_held_across_a_lap_is_an_overrun() {
    let mut r = rig();
    ping_5(&mut r);
    r.ring
        .frame(&sealed_status(5, ResultCode::Ok, &[1, 2, 3, 4]));
    let Some(Event::Status { payload, .. }) = r.bus.poll() else {
        panic!("expected a status");
    };
    r.ring.feed(&[0xEE; RING_LEN]);
    assert_eq!(payload.copy_to(&mut [0; 4]), Err(Overrun));
    let t = expect_done(&mut r);
    assert_eq!(
        (t.outcome, t.evidence.statuses, t.evidence.laps),
        (Outcome::Complete, 1, 1)
    );
}

/// One full ring behind the frame start is less than a ring behind the
/// walk, which already stands past the frame: the chain goes on, and the
/// handle's count is the only evidence of the lost payload.
#[test]
fn an_overrun_counts_in_the_laps_of_a_command_still_open() {
    let mut r = rig();
    let mut p = [0u8; 16];
    let ids = [Id::new(1), Id::new(2)];
    let n = build::gread_uniform(&mut p, 0x0084, 4, &ids).unwrap();
    exchange(
        &mut r,
        Id::BROADCAST,
        Inst::instruction(Opcode::Gread, 0),
        &p[..n],
    );
    let first = sealed_status(1, ResultCode::Ok, &[1; 4]);
    let next = sealed_status(2, ResultCode::Ok, &[2; 4]);
    r.ring.frame(&first);
    let Some(Event::Status { payload, .. }) = r.bus.poll() else {
        panic!("expected the first status");
    };
    r.ring
        .feed(&vec![0xEE; RING_LEN - first.len() - next.len()]);
    r.ring.frame(&next);
    assert_eq!(payload.copy_to(&mut [0; 4]), Err(Overrun));

    let Some(Event::Status { id, payload, .. }) = r.bus.poll() else {
        panic!("expected the second status");
    };
    assert_eq!((id, copied(payload)), (Id::new(2), vec![2; 4]));
    let t = expect_done(&mut r);
    assert_eq!(
        (t.outcome, t.evidence.statuses, t.evidence.laps),
        (Outcome::Complete, 2, 1)
    );
}

/// The edge is the reader's: one ring less one byte behind is whole, one
/// full ring behind is an overrun, because the next byte lands on the
/// frame's first byte.
#[test]
fn the_overrun_edge_is_one_full_ring_behind_the_frame_start() {
    for (more, want) in [(0, Ok(4)), (1, Err(Overrun))] {
        let mut r = rig();
        ping_5(&mut r);
        let f = sealed_status(5, ResultCode::Ok, &[1, 2, 3, 4]);
        r.ring.frame(&f);
        let Some(Event::Status { payload, .. }) = r.bus.poll() else {
            panic!("expected a status");
        };
        r.ring.feed(&vec![0xEE; RING_LEN - f.len() - 1 + more]);
        let mut buf = [0; 4];
        assert_eq!(payload.copy_to(&mut buf), want, "{more} more");
        if want.is_ok() {
            assert_eq!(buf, [1, 2, 3, 4]);
        }
    }
}

#[test]
fn a_payload_that_wraps_the_ring_end_copies_in_order() {
    let mut r = rig();
    // Bytes from before the exchange, dropped at its TX: the reply's anchor
    // lands 6 bytes before the ring end and its payload wraps.
    r.ring.feed(&[0xEE; RING_LEN - 6]);
    ping_5(&mut r);
    r.ring.frame(&sealed_status(
        5,
        ResultCode::Ok,
        &[10, 11, 12, 13, 14, 15, 16, 17],
    ));
    let Some(Event::Status { payload, .. }) = r.bus.poll() else {
        panic!("expected a status");
    };
    assert_eq!(copied(payload), [10, 11, 12, 13, 14, 15, 16, 17]);
}

#[test]
fn a_short_destination_takes_the_first_bytes() {
    let mut r = rig();
    ping_5(&mut r);
    r.ring
        .frame(&sealed_status(5, ResultCode::Ok, &[1, 2, 3, 4]));
    let Some(Event::Status { payload, .. }) = r.bus.poll() else {
        panic!("expected a status");
    };
    let mut buf = [0; 2];
    assert_eq!((payload.len(), payload.copy_to(&mut buf)), (4, Ok(2)));
    assert_eq!(buf, [1, 2]);
}

#[test]
fn an_empty_payload_is_checked_too() {
    for (lap, want) in [(0, Ok(0)), (RING_LEN, Err(Overrun))] {
        let mut r = rig();
        ping_5(&mut r);
        r.ring.frame(&sealed_status(5, ResultCode::Ok, &[]));
        let Some(Event::Status { payload, .. }) = r.bus.poll() else {
            panic!("expected a status");
        };
        assert!(payload.is_empty());
        r.ring.feed(&vec![0xEE; lap]);
        assert_eq!(payload.copy_to(&mut []), want, "{lap} bytes later");
    }
}

#[test]
fn a_tinyboot_reply_held_across_a_lap_is_an_overrun() {
    let mut r = rig();
    tb_exchange(&mut r, TbExpect::One { window_us: 5_000 });
    r.ring.feed(&tb_reply(3, &[0x22, 0x33]));
    let Some(Event::TbFrame { data, .. }) = r.bus.poll() else {
        panic!("expected a tinyboot reply");
    };
    assert_eq!(data.len(), 2);
    r.ring.feed(&[0xEE; RING_LEN]);
    assert_eq!(data.copy_to(&mut [0; 2]), Err(Overrun));
    let t = expect_done(&mut r);
    assert_eq!((t.outcome, t.evidence.laps), (Outcome::Complete, 1));
}

/// A caller that builds a record, `id inst payload`, for each status: the
/// payload goes from the ring into the record once, and an overrun builds
/// nothing. `stall` runs between the poll and the copy.
fn pump_one(bus: &mut BusController<TestProviders>, out: &mut [u8], stall: impl FnOnce()) -> usize {
    match bus.poll() {
        Some(Event::Status {
            id, inst, payload, ..
        }) => {
            stall();
            let n = payload.len();
            let Some(room) = out.get_mut(2..2 + n) else {
                return 0;
            };
            if payload.copy_to(room).is_err() {
                return 0;
            }
            out[..2].copy_from_slice(&[id.as_byte(), inst.as_byte()]);
            2 + n
        }
        _ => 0,
    }
}

#[test]
fn a_pump_copies_each_payload_once_and_builds_nothing_on_an_overrun() {
    let mut r = rig();
    let mut p = [0u8; 16];
    let ids = [Id::new(1), Id::new(2), Id::new(3)];
    let n = build::gread_uniform(&mut p, 0x0084, 4, &ids).unwrap();
    exchange(
        &mut r,
        Id::BROADCAST,
        Inst::instruction(Opcode::Gread, 0),
        &p[..n],
    );
    let mut out = [0u8; 32];
    r.ring
        .frame(&sealed_status(1, ResultCode::Ok, &[1, 2, 3, 4]));
    let n = pump_one(&mut r.bus, &mut out, || {});
    let ok = Inst::status(ResultCode::Ok, false).as_byte();
    assert_eq!(&out[..n], &[1, ok, 1, 2, 3, 4]);

    r.ring.frame(&sealed_status(2, ResultCode::Ok, &[9, 9]));
    let lap = r.ring.clone();
    assert_eq!(
        pump_one(&mut r.bus, &mut out, || lap.feed(&[0xEE; RING_LEN])),
        0
    );
}

/// A port written without the instrument surface: it implements
/// [`Providers`] only, and it builds whatever features the graph turns on.
struct PlainPort;

impl Providers for PlainPort {
    type Ring = FakeRing;
    type Deadline = FakeDeadline;
    type Tx = FakeWire;
    type Baud = FakeBaud;
    type Store = FakeStore;
}

#[test]
fn a_port_without_the_instrument_surface_builds_with_every_feature() {
    let ring = FakeRing::new();
    let store = FakeStore::new();
    let wire = FakeWire::new(&store, &ring);
    let mut bus = BusController::<PlainPort>::new(
        ring,
        FakeDeadline::new(),
        wire,
        FakeBaud::default(),
        store,
        BaudRate::B1000000,
    );
    let (id, inst) = ping(5);
    let req = bus
        .stage(
            Command::Exchange {
                id,
                inst,
                payload: &[],
            },
            TB_HEAD,
        )
        .unwrap();
    assert_eq!(bus.submit(req), Ok(()));
}

/// The tick a unicast SAVE's reply window ends at, under `flash_stall_us`.
fn save_window_end<const T: u32>(flash_stall_us: u32) -> u32 {
    let mut r = rig_at::<T>();
    r.bus
        .submit_cmd(Command::SetResponseDeadline {
            us: 1_000,
            flash_stall_us,
        })
        .unwrap();
    let _ = expect_done(&mut r);
    assert_eq!(r.bus.flash_stall_us(), flash_stall_us);
    let mut p = [0u8; 8];
    let n = build::mgmt_save(&mut p).unwrap();
    exchange(
        &mut r,
        Id::new(5),
        Inst::instruction(Opcode::Mgmt, 0),
        &p[..n],
    );
    let end = r.clock.armed().expect("the reply window is armed");
    r.clock.advance(end - 1);
    assert!(r.bus.poll().is_none(), "the window still runs");
    r.clock.advance(1);
    assert_eq!(expect_done(&mut r).outcome, Outcome::Timeout { slot: 0 });
    end
}

fn a_save_waits_the_stated_flash_stall<const T: u32>() {
    let default = save_window_end::<T>(DEFAULT_FLASH_STALL_US);
    assert_eq!(save_window_end::<T>(80_000), default + 30_000 * T);
    assert_eq!(
        save_window_end::<T>(0),
        default - DEFAULT_FLASH_STALL_US * T
    );
}
at_both_rates!(a_save_waits_the_stated_flash_stall);

#[test]
fn a_flash_stall_past_the_tick_horizon_is_refused_and_changes_nothing() {
    let mut r = rig();
    let refused = r.bus.submit_cmd(Command::SetResponseDeadline {
        us: 1_000,
        flash_stall_us: u32::MAX / 2 + 1,
    });
    assert_eq!(
        refused,
        Err(SubmitError::Invalid(InvalidReason::BadPayload))
    );
    assert_eq!(
        (r.bus.response_deadline_us(), r.bus.flash_stall_us()),
        (DEFAULT_RESPONSE_DEADLINE_US, DEFAULT_FLASH_STALL_US)
    );
    assert!(!r.bus.busy());
}

#[test]
fn a_refusal_says_why() {
    use std::string::ToString;

    let errors: [&dyn core::error::Error; 3] = [
        &SubmitError::Busy,
        &SubmitError::Invalid(InvalidReason::BadId),
        &crate::traits::RateRefused,
    ];
    let said = errors.map(|e| e.to_string());
    assert_eq!(
        said,
        [
            "a command is outstanding",
            "invalid command: the id is not a valid target",
            "the UART divider cannot make the rate",
        ]
    );
}

/// A store shorter than the fakes' own: a range past it is a bug of the
/// engine.
struct ShortStore(FakeStore);

impl FrameStore for ShortStore {
    const LEN: usize = 300;

    fn bytes(&mut self, range: Range<usize>) -> &mut [u8] {
        assert!(range.end <= Self::LEN, "{range:?} past the store");
        self.0.bytes(range)
    }
}

struct ShortPort;

impl Providers for ShortPort {
    type Ring = FakeRing;
    type Deadline = FakeDeadline;
    type Tx = FakeWire;
    type Baud = FakeBaud;
    type Store = ShortStore;
}

#[test]
fn the_store_length_bounds_every_frame() {
    let ring = FakeRing::new();
    let store = FakeStore::new();
    let wire = FakeWire::new(&store, &ring);
    let mut bus = BusController::<ShortPort>::new(
        ring,
        FakeDeadline::new(),
        wire.clone(),
        FakeBaud::default(),
        ShortStore(store),
        BaudRate::B1000000,
    );
    let (id, inst) = ping(5);
    let mut ping_at = |at| {
        let cmd = Command::Exchange {
            id,
            inst,
            payload: &[],
        };
        let req = bus.stage(cmd, at).unwrap();
        bus.submit(req)
    };
    // The CRC of a frame whose payload ends at 299 lands past the store.
    assert_eq!(
        ping_at(299),
        Err(SubmitError::Invalid(InvalidReason::BadSpan))
    );
    assert!(wire.log().is_empty(), "refused before the wire");
    assert_eq!(ping_at(298), Ok(()));
    let WireOp::Send(frame) = &wire.log()[2] else {
        panic!("expected the frame");
    };
    assert_eq!((frame.len(), &frame[..3]), (5, &[0x05, 0x03, 0x10][..]));
}

#[cfg(feature = "instrument")]
mod wire {
    use super::*;

    fn expect_wire_done<const T: u32>(r: &mut Rig<T>) -> u32 {
        match r.bus.poll() {
            Some(Event::WireDone { tick }) => tick,
            other => panic!("expected WireDone, got {other:?}"),
        }
    }

    fn wire_send_is_break_plus_raw_bytes_then_wire_done<const T: u32>() {
        let mut r = rig_at::<T>();
        // Deliberately not a legal frame - raw means raw.
        r.bus.wire_send_bytes(&[0xDE, 0xAD]).unwrap();
        let log = r.wire.log();
        assert_eq!(log[0], WireOp::Claim);
        assert_eq!(log[1], WireOp::Break);
        assert_eq!(log[2], WireOp::Send(vec![0xDE, 0xAD]));
        assert!(r.bus.poll().is_none(), "in flight until TC");

        r.clock.advance_us(70);
        r.bus.on_tx_complete();
        assert_eq!(r.wire.log().last(), Some(&WireOp::Release));
        assert_eq!(
            expect_wire_done(&mut r),
            70 * T,
            "tick = wire release moment"
        );
        assert!(r.bus.poll().is_none(), "consumed");
    }
    at_both_rates!(wire_send_is_break_plus_raw_bytes_then_wire_done);

    #[test]
    fn wire_burst_chains_frames_on_tc() {
        let mut r = rig();
        r.bus.wire_burst_bytes(&[2, 0xAA, 0xBB, 1, 0xCC]).unwrap();
        let log = r.wire.log();
        assert_eq!(
            log,
            vec![WireOp::Claim, WireOp::Break, WireOp::Send(vec![0xAA, 0xBB])]
        );

        r.bus.on_tx_complete();
        let log = r.wire.log();
        assert_eq!(&log[3..], &[WireOp::Break, WireOp::Send(vec![0xCC])]);
        assert!(r.bus.poll().is_none(), "second frame still in flight");

        r.bus.on_tx_complete();
        assert_eq!(r.wire.log().last(), Some(&WireOp::Release));
        let _ = expect_wire_done(&mut r);
    }

    fn wire_pulse_holds_low_until_its_deadline<const T: u32>() {
        let mut r = rig_at::<T>();
        r.bus.wire_pulse_low(300).unwrap();
        let log = r.wire.log();
        assert_eq!(log, vec![WireOp::Claim, WireOp::HoldLow]);

        r.clock.advance(300 * T - 1);
        assert!(r.bus.poll().is_none(), "still held");
        r.clock.advance(1);
        let tick = expect_wire_done(&mut r);
        assert_eq!(tick, 300 * T);
        assert_eq!(r.wire.log().last(), Some(&WireOp::Release));
    }
    at_both_rates!(wire_pulse_holds_low_until_its_deadline);

    #[test]
    fn wire_ops_and_commands_reject_each_other_as_busy() {
        let mut r = rig();
        r.bus.wire_send_bytes(&[0x55]).unwrap();
        let (id, inst) = ping(1);
        assert_eq!(
            r.bus.submit_cmd(Command::Exchange {
                id,
                inst,
                payload: &[]
            }),
            Err(SubmitError::Busy),
            "command rejected while a wire op owns the wire"
        );
        assert_eq!(r.bus.wire_send_bytes(&[0x55]), Err(SubmitError::Busy));
        r.bus.on_tx_complete();
        assert_eq!(
            r.bus.wire_pulse_low(10),
            Err(SubmitError::Busy),
            "unconsumed WireDone still owns the engine"
        );
        let _ = expect_wire_done(&mut r);
        r.bus.wire_pulse_low(10).unwrap();

        // And the mirror: a command in flight rejects wire ops.
        let mut r = rig();
        r.bus
            .submit_cmd(Command::Exchange {
                id,
                inst,
                payload: &[],
            })
            .unwrap();
        assert_eq!(r.bus.wire_send_bytes(&[0x55]), Err(SubmitError::Busy));
    }

    #[test]
    fn malformed_wire_ops_reject_without_touching_the_wire() {
        let mut r = rig();
        assert!(matches!(
            r.bus.wire_send_bytes(&[]),
            Err(SubmitError::Invalid(_))
        ));
        assert!(matches!(
            r.bus.wire_burst_bytes(&[]),
            Err(SubmitError::Invalid(_))
        ));
        assert!(matches!(
            r.bus.wire_burst_bytes(&[0]),
            Err(SubmitError::Invalid(_)),
        ));
        assert!(matches!(
            r.bus.wire_burst_bytes(&[3, 0xAA]),
            Err(SubmitError::Invalid(_)),
        ));
        assert!(matches!(
            r.bus.wire_pulse_low(0),
            Err(SubmitError::Invalid(_))
        ));
        assert!(r.wire.log().is_empty(), "nothing reached the wire");
    }

    #[test]
    fn a_wire_op_span_past_the_frame_store_is_refused() {
        let mut r = rig();
        let bad_span = Err(SubmitError::Invalid(InvalidReason::BadSpan));
        for span in [
            Span { at: 2047, len: 10 },
            Span {
                at: usize::MAX - 1,
                len: 4,
            },
        ] {
            assert_eq!(r.bus.wire_send(span), bad_span, "{span:?}");
            assert_eq!(r.bus.wire_burst(span), bad_span, "{span:?}");
            assert_eq!(r.bus.wire_train(span, 400, 3), bad_span, "{span:?}");
        }
        assert!(r.wire.log().is_empty(), "nothing reached the wire");
        assert!(!r.bus.busy());
    }

    fn wire_train_paces_breaks_on_the_grid_after_the_announce<const T: u32>() {
        let mut r = rig_at::<T>();
        // Announce says 392, the wire paces 400: the lying-train injector the
        // engine's own CAL path cannot express.
        let mut p = [0u8; 8];
        let n = build::mgmt_cal(&mut p, 392, 3).unwrap();
        r.bus.wire_train_bytes(&p[..n], 400, 4).unwrap();
        assert_eq!(r.wire.log()[..2], [WireOp::Claim, WireOp::Break]);
        assert!(r.bus.poll().is_none(), "announce still in flight");

        // The announce's TC anchors the grid.
        r.bus.on_tx_complete();
        let mut grid = Vec::new();
        for _ in 0..4 {
            grid.push(r.clock.armed().expect("train slot armed"));
            r.bus.on_deadline();
        }
        assert_eq!(grid, vec![400 * T, 800 * T, 1200 * T, 1600 * T]);

        let breaks = r
            .wire
            .log()
            .iter()
            .filter(|op| **op == WireOp::Break)
            .count();
        assert_eq!(breaks, 5, "announce break + 4 train breaks");
        assert_eq!(*r.wire.log().last().unwrap(), WireOp::Release);
        let _ = expect_wire_done(&mut r);
    }
    at_both_rates!(wire_train_paces_breaks_on_the_grid_after_the_announce);

    fn a_wire_train_leaves_the_receiver_off_between_its_breaks<const T: u32>() {
        let mut r = rig_at::<T>();
        let mut p = [0u8; 8];
        let n = build::mgmt_cal(&mut p, 400, 3).unwrap();
        r.bus.wire_train_bytes(&p[..n], 400, 2).unwrap();
        r.wire.complete();
        assert!(!r.wire.receiving(), "the announce's TC keeps the wire");
        r.bus.on_tx_complete();
        r.bus.on_deadline();
        assert!(!r.wire.receiving(), "off between the breaks");
        r.bus.on_deadline();
        assert!(r.wire.receiving(), "on after the last break");
        let _ = expect_wire_done(&mut r);
    }
    at_both_rates!(a_wire_train_leaves_the_receiver_off_between_its_breaks);

    #[test]
    fn a_wire_burst_turns_the_receiver_on_at_its_last_frame_only() {
        let mut r = rig();
        r.bus.wire_burst_bytes(&[2, 0xAA, 0xBB, 1, 0xCC]).unwrap();
        r.wire.complete();
        assert!(!r.wire.receiving(), "a frame follows");
        r.bus.on_tx_complete();
        r.wire.complete();
        assert!(r.wire.receiving(), "the last frame's TC");
        r.bus.on_tx_complete();
        let _ = expect_wire_done(&mut r);
    }

    #[test]
    fn wire_train_rejects_empty_and_busy() {
        let mut r = rig();
        assert!(matches!(
            r.bus.wire_train_bytes(&[], 400, 4),
            Err(SubmitError::Invalid(_))
        ));
        assert!(matches!(
            r.bus.wire_train_bytes(&[0xFE], 0, 4),
            Err(SubmitError::Invalid(_))
        ));
        assert!(matches!(
            r.bus.wire_train_bytes(&[0xFE], 400, 0),
            Err(SubmitError::Invalid(_))
        ));
        r.bus.wire_send_bytes(&[0x55]).unwrap();
        assert_eq!(
            r.bus.wire_train_bytes(&[0xFE], 400, 4),
            Err(SubmitError::Busy)
        );
    }

    #[test]
    fn wire_baud_applies_raw_and_completes_immediately() {
        let mut r = rig();
        // One BRR step off 1M - the trim suite's host-detune probe rate.
        r.bus.wire_baud(993_103).unwrap();
        assert_eq!(r.baud.applied_raw(), vec![993_103]);
        let _ = expect_wire_done(&mut r);

        // The change paces like any baud change.
        let (id, inst) = ping(5);
        r.bus
            .submit_cmd(Command::Exchange {
                id,
                inst,
                payload: &[],
            })
            .unwrap();
        assert!(r.wire.log().is_empty(), "paced after the rate change");
    }

    #[test]
    fn cancel_returns_a_detuned_uart_to_the_rescue_rate() {
        let mut r = rig();
        r.bus.wire_baud(993_103).unwrap();
        let _ = expect_wire_done(&mut r);
        assert_eq!(r.bus.bps(), 993_103);
        r.bus.cancel();
        assert_eq!(r.bus.bps(), 500_000);
        assert_eq!(r.baud.applied().last(), Some(&BaudRate::B500000));
    }

    fn cancel_mid_pulse_ends_the_low_hold<const T: u32>() {
        let mut r = rig_at::<T>();
        r.bus.wire_pulse_low(5_000).unwrap();
        r.bus.cancel();
        assert_eq!(r.wire.log().last(), Some(&WireOp::Release));
        r.clock.advance_us(5_000);
        assert!(r.bus.poll().is_none(), "no WireDone for a cancelled pulse");
        assert!(!r.bus.busy());
    }
    at_both_rates!(cancel_mid_pulse_ends_the_low_hold);

    #[test]
    fn wire_baud_rejects_zero_and_busy() {
        let mut r = rig();
        assert!(matches!(r.bus.wire_baud(0), Err(SubmitError::Invalid(_))));
        r.bus.wire_send_bytes(&[0x55]).unwrap();
        assert_eq!(r.bus.wire_baud(1_000_000), Err(SubmitError::Busy));
    }

    #[test]
    fn wire_baud_below_the_floor_is_refused() {
        let mut r = rig();
        for bps in [0, MIN_BPS - 1] {
            assert_eq!(
                r.bus.wire_baud(bps),
                Err(SubmitError::Invalid(InvalidReason::BadRate))
            );
        }
        assert!(r.baud.applied_raw().is_empty());
        r.bus.wire_baud(MIN_BPS).unwrap();
        assert_eq!(r.baud.applied_raw(), vec![MIN_BPS]);
    }

    #[test]
    fn store_refuses_the_bytes_of_a_raw_send_until_its_tc() {
        let mut r = rig();
        r.bus.wire_send_bytes(&[0x55, 0xAA]).unwrap();
        let held = r.bus.held().expect("the raw bytes are held");
        assert_eq!(
            r.bus.store(held.at..held.end()).err(),
            Some(SubmitError::Busy)
        );
        r.wire.complete();
        r.bus.on_tx_complete();
        assert!(r.bus.store(held.at..held.end()).is_ok());
    }

    #[test]
    fn wire_baud_to_a_rate_the_provider_refuses_is_invalid() {
        let mut r = rig();
        let before = r.bus.bps();
        r.baud.refuse_raw();
        assert_eq!(
            r.bus.wire_baud(115_200),
            Err(SubmitError::Invalid(InvalidReason::BadRate))
        );
        assert_eq!(r.bus.bps(), before);
    }
}
