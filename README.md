# osc-bus-controller

[![CI](https://github.com/OpenServoCore/osc-bus-controller/actions/workflows/ci.yml/badge.svg)](https://github.com/OpenServoCore/osc-bus-controller/actions/workflows/ci.yml)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue)](#license)
[![Rust 1.92+](https://img.shields.io/badge/rust-1.92%2B-orange)](Cargo.toml)

osc-bus-controller is the bus controller of the [OSC protocol](https://github.com/OpenServoCore/osc-protocol). The OSC protocol is the servo bus of [OpenServoCore](https://github.com/OpenServoCore) smart servos. osc-bus-controller is the engine that runs the bus and keeps every protocol deadline on it.

A host decides what to send to its servos. Something on the bus still has to put each frame on the wire, open a reply window of the right length, collect the replies, keep the bus quiet in the gaps between frames and time the signals that reset and calibrate the servos. A servo may start its reply 12 µs after a frame ends. osc-bus-controller does this work on the microcontroller that drives the wire, so the host never times anything on it. The host hands the bus controller one command at a time and reads back the replies and one outcome.

## Highlights

- Keeps every timing rule of the OSC protocol: the reply windows, the quiet gaps between frames and the signals that return every servo to a known bus rate and calibrate the servos' clocks.
- Also talks to servos waiting in their bootloader, for firmware updates.
- `no_std`, allocation-free, no statics and no I/O. A chip supplies five small provider traits, and one engine runs per bus.
- Runs in the OSC USB adapter, in the bus simulator of osc-integration, and on a robot's own controller that drives its servo buses directly.
- A program on a PC does not use this crate. It goes through the USB adapter with [osc-client](https://github.com/OpenServoCore/osc-client).

## Getting started

The crate needs Rust 1.92 or later. It is not on crates.io, so it is taken from git. The examples below also use the frame types of osc-protocol and the bus rates of osc-servo-abi:

```toml
[dependencies]
osc-bus-controller = { git = "https://github.com/OpenServoCore/osc-bus-controller", branch = "main" }
osc-protocol = "0.1"
osc-servo-abi = { git = "https://github.com/OpenServoCore/osc-servo-abi", branch = "main" }
```

A port implements the five provider traits of `osc_bus_controller::traits` for its chip. They are `RxRing` (the receive ring and the break marks), `Deadline` (a tick counter with one compare), `TxWire` (the transmitter), `UsartBaud` (the UART rate) and `FrameStore` (the buffer frames are sent from). The port names the five types in one type that implements `Providers`, and builds one engine per bus from the five values:

```rust
use osc_bus_controller::engine::BusController;
use osc_servo_abi::baud::BaudRate;

// The last argument is the rate the UART runs at now.
let mut bus = BusController::<MyProviders>::new(ring, deadline, tx, baud, store, BaudRate::B1000000);
```

The chip's transmit-complete interrupt calls `bus.on_tx_complete()`, and its compare interrupt calls `bus.on_deadline()`. The port keeps the engine where both the interrupts and the main loop reach it, and masks those two interrupts during each main-loop call on it, such as one `submit` or one `poll`. The example below holds the engine for the whole exchange, as a test or a simulation can. On a chip, each of its calls runs under the mask. The main loop puts a command's payload into the frame store with `BusController::stage`, submits it and polls for its events. `TB_HEAD` is the smallest offset in the store that leaves room for the header of any frame:

```rust
use osc_bus_controller::command::{Command, Outcome};
use osc_bus_controller::engine::{BusController, Event, TB_HEAD};
use osc_bus_controller::traits::Providers;
use osc_protocol::wire::{Id, Inst, Opcode};

fn ping<P: Providers>(bus: &mut BusController<P>, id: u8) -> Outcome {
    let cmd = Command::Exchange {
        id: Id::new(id),
        inst: Inst::instruction(Opcode::Ping, 0),
        payload: &[],
    };
    let req = bus.stage(cmd, TB_HEAD).expect("the bus is idle");
    bus.submit(req).expect("a valid command");
    loop {
        match bus.poll() {
            Some(Event::Status { payload, .. }) => {
                // A reply. A group read or a broadcast draws several.
                let mut buf = [0; 252];
                let _ = payload.copy_to(&mut buf);
            }
            Some(Event::Done(terminal)) => return terminal.outcome,
            _ => {} // `None` while the exchange is still on the wire.
        }
    }
}
```

`Outcome::Complete` means every owed reply arrived. `Outcome::Timeout` means a reply did not come within its window. `Outcome::Sent` ends a command that owes no reply. `submit` refuses a command while another command is outstanding. It also refuses a command that the protocol does not allow. The providers of [osc-adapter-ch32](https://github.com/OpenServoCore/osc-adapter-ch32) are a complete port for a CH32V305.

## Feature flags

| Feature | Default | What it adds |
|---|---|---|
| `instrument` | off | The instrument surface for bench tools: raw wire operations and wire-edge capture, on an engine whose providers implement `InstrumentProviders` with an `EdgeCapture`. A port that implements `Providers` only builds with the feature on or off. |
| `test-util` | off | Recording fake providers, for the tests of crates built on the engine. |

## Concepts

**One command at a time.** The engine holds one outstanding command. `submit` returns `SubmitError::Busy` until the last event of the previous command has been read, so a caller polls until `Event::Done` before it submits again. `submit` also refuses a command the protocol does not allow, such as a bad id or a payload that does not fit the instruction, before anything goes on the wire.

**Interrupts and the main loop.** `on_tx_complete` and `on_deadline` run in interrupt context. `poll` and `submit` run in the main loop. All four work on the same engine. The port gives each one exclusive access, for example by masking those two interrupts during each main-loop call on the engine. `poll` returns at most one event per call, and it can be called at any rate. It returns the replies first, then exactly one `Event::Done`. `Event::Done` holds the outcome, the count of clean replies that arrived and the count of garbled bytes that arrived.

**Reply payloads.** A reply's payload stays in the receive ring, which the DMA keeps writing. `Payload::copy_to` copies it out and then checks that the DMA has not reached it. A payload copied too late gives `Overrun`, and the lost frame counts as a lap in the evidence of `Event::Done`. The payload borrows the engine, so the caller copies or drops it before the next call.

**The frame store.** The engine sends each frame from the bytes of its request, where they already are, and writes the header and the CRC around the payload. `BusController::stage` copies a command's payload into the store for a caller whose payload is somewhere else, and returns the `StagedCommand` that `submit` takes. An adapter receives its USB requests straight into the store, so a request is never copied. `BusController::held` names the bytes the engine still sends from. `stage` refuses while the engine is busy, and `BusController::store` refuses the held bytes, so no caller writes over a frame on the wire.

**What a receiver must provide.** `RxRing` places every received break at its exact byte in the receive stream. The receiver is off while the bus controller transmits. A UART that reports a break only as an event, with no position in the stream, cannot provide it. A servo may reply 12 µs after a frame ends, so `TxWire::send` turns the receiver back on from the earliest context the chip has, as the `AfterSend::Release` docs describe.

**Cancel.** `cancel` drops the outstanding command, for example when a new host session starts. The next frame waits until the old exchange's replies can no longer arrive.

## Further reading

- The API docs, built with `cargo doc --open` from a project that depends on the crate. They describe every provider contract in full.
- [OSC protocol specification](https://github.com/OpenServoCore/osc-protocol/blob/main/docs/specification.md): the frames, the reply timing and the reset and calibration signals that the engine keeps to.
- [OSC adapter protocol](https://github.com/OpenServoCore/osc-adapter-protocol/blob/main/docs/specification.md): how a client on a PC sends these commands through the USB adapter (sections 6 to 8).
- [osc-adapter-core](https://github.com/OpenServoCore/osc-adapter-core) and [osc-adapter-ch32](https://github.com/OpenServoCore/osc-adapter-ch32): the USB adapter firmware built on the engine.
- [osc-integration](https://github.com/OpenServoCore/osc-integration): the engine run against simulated servos on a desktop computer.
- [How the repositories fit together](https://github.com/OpenServoCore/.github/blob/main/docs/repositories.md).

## Contributing

There is no separate contributing guide. CI runs these checks on every pull request, and they can be run locally first:

```sh
cargo fmt --all -- --check
cargo clippy --all-targets --all-features -- -D warnings
cargo test
cargo test --features instrument
RUSTDOCFLAGS="-D warnings" cargo doc --no-deps --features instrument
```

CI also runs clippy without features, the tests with `instrument` on Rust 1.92, and the tests with `instrument` under Miri (`cargo +nightly miri test --features instrument`).

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.

Unless stated otherwise, any contribution submitted for inclusion in this work is licensed as above, without any additional terms or conditions.
