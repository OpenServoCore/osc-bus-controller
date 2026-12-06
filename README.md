# osc-bus-controller

osc-bus-controller is the bus engine of an OSC servo bus. A host decides what to send; the bus controller runs the wire. It sends one command at a time, keeps every reply window and pacing gap of the [OSC protocol](https://github.com/OpenServoCore/osc-protocol), and collects the replies. The engine is `no_std`, allocation-free and sans-io: a chip, a simulator or a USB adapter supplies the providers it runs on. It was built for [OpenServoCore](https://github.com/OpenServoCore), an open smart servo project.

## Getting started

```toml
[dependencies]
osc-bus-controller = { git = "https://github.com/OpenServoCore/osc-bus-controller", branch = "main" }
```

The `bench` feature adds the instrument surface: raw wire operations and edge capture.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.

Unless stated otherwise, any contribution submitted for inclusion in this work is licensed as above, without any additional terms or conditions.
