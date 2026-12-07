# Changelog

## Unreleased

The first release.

- The bus engine `BusController`, which runs one exchange at a time on the servo bus and keeps its reply windows, pacing gaps, rescue pulse and CAL train timing. It frames replies by the break, and tinyboot replies by their sync word.
- The bus commands `Command`, `TbExpect` and `Outcome`. `Command::BusBaud` sets the bus controller's own rate. A tinyboot exchange's reply window is part of its `TbExpect::One` or `TbExpect::Collect`.
- `Command::SetResponseDeadline` carries the SAVE / FACTORY flash stall the reply windows allow for beside the response deadline (protocol sec 8.4). `engine::DEFAULT_FLASH_STALL_US`, 50 ms, covers the OSC servo and is the engine's value until a command states one.
- `BusController::stage` copies a command's payload into the frame store and returns the `StagedCommand` that `submit` takes, with the variants of `Command`. `poll` is `#[must_use]`, and `BusController::now` is there with or without features.
- The framers and the exchange shapes are internal to the engine. `engine::InvalidReason` says why `submit` refused a command. A rate under `MIN_BPS` is `BadRate`, and a span the frame does not fit around in the frame store is `BadSpan`. `Command::BusBaud` applies any rate from `MIN_BPS` up that the provider can make.
- `Command`, `StagedCommand`, `Event`, `Outcome`, `TbExpect`, `SubmitError`, `InvalidReason`, `WireEvidence` and `Terminal` are `#[non_exhaustive]`. `Command` derives `Copy`, `Clone`, `Debug`, `PartialEq` and `Eq`, `StagedCommand` derives them too, and `Terminal` and `WireEvidence` are `Copy`. `SubmitError`, `InvalidReason` and `RateRefused` implement `Display` and `core::error::Error`.
- The provider traits the engine runs on: `RxRing`, `Deadline`, `TxWire`, `UsartBaud` and `FrameStore`, bundled by `Providers`. With the `instrument` feature, `InstrumentProviders` adds an `EdgeCapture` to them, and the raw wire operations need it. A port that implements `Providers` only builds with the feature on or off.
- The engine sends each frame from the bytes of its request, through a `FrameStore` over the buffer the requests are received into. `BusController::stage` refuses with `SubmitError::Busy` while the engine is busy, and `BusController::store` refuses a range that shares a byte with the frame the engine still sends from.
- `TxWire::send` takes an `AfterSend` that asks the provider to turn the receiver back on at transmit-complete, so a reply that starts while the main loop is busy is received in full. A CAL train keeps the receiver off between its breaks.
- `FrameStore::LEN` gives the length of the port's store, and the engine sends no frame past it. `BusController::new` checks at build time that `Deadline::TICKS_PER_US` is from 1 to 429, that the RX byte ring is longer than the largest frame, 258 bytes, and that the frame store holds the largest frame it sends, 264 bytes.
- `UsartBaud::apply_raw` returns a `Result`, so a provider can refuse a rate its divider cannot produce.
- `RxRing` gives the byte ring and the mark ring as `dma_buffers::ring::Ring` views, and the framers read them through a `ring::Reader`. A reply's payload is a `Payload` that stays in the ring and gives out no slice of it: `copy_to` copies it out and returns `Overrun` when the DMA reached it first.
- `EdgeCapture::drain_falls` and `drain_rises` fill a `&mut [u16]` that the caller gives and return the count.
- The `instrument` feature, with the instrument surface: raw wire operations and edge capture.
- The `test-util` feature, with the recording fake providers for the tests of crates built on the engine.
