# osc-servo-core

[![CI](https://github.com/OpenServoCore/osc-servo-core/actions/workflows/ci.yml/badge.svg)](https://github.com/OpenServoCore/osc-servo-core/actions/workflows/ci.yml)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](#license)

osc-servo-core is the chip-independent kernel of the [OpenServoCore](https://github.com/OpenServoCore) smart servo firmware. OpenServoCore is an open smart servo project.

A smart servo runs its control loops on every PWM period. It estimates speed, position and winding temperature from simple sensors (a potentiometer and a shunt). It protects its motor and gears, and it answers a host that reads and writes its registers over a bus. On a small microcontroller all of this shares one core, with no operating system. osc-servo-core holds that work and has no chip code. A chip crate such as [osc-servo-ch32](https://github.com/OpenServoCore/osc-servo-ch32) runs it from its interrupts and hands it the sensor samples.

## Highlights

- A cascade of current, velocity and position loops. The current loop runs on every 20 kHz PWM period, and the outer loops run at 2 kHz.
- Estimators for simple sensors: speed from the motor's back-EMF, position from an observer on the potentiometer, and the winding temperature.
- A fixed tick schedule in which every phase has a cost budget in CPU cycles.
- `no_std`, no heap and no chip code.
- It serves the OpenServoCore control table and bus protocol. It is not a general motor-control library.

## Getting started

To put the firmware on a servo, start from [osc-dev-v006](https://github.com/OpenServoCore/osc-dev-v006). osc-dev-v006 is a development board with a complete firmware image built on osc-servo-ch32.

A chip crate is the code that runs the kernel on one family of microcontrollers. A chip crate takes the kernel as a git dependency. [osc-servo-ch32](https://github.com/OpenServoCore/osc-servo-ch32), for the WCH CH32V006, is the only chip crate so far. osc-servo-core is not on crates.io yet:

```toml
[dependencies]
osc-servo-core = { git = "https://github.com/OpenServoCore/osc-servo-core", branch = "main" }
```

The crate builds on nightly Rust (`rust-toolchain.toml`). The traits a chip crate implements are in [Concepts](#concepts). The tests run on a desktop computer with `cargo test`.

## Feature flags

No feature is on by default.

| Feature | What it turns on |
| --- | --- |
| `experiment` | The experiment image's kernel. Open loop is the only mode, and the raw current trip and the bus dead-man are its protections. The loops and estimators compile out. |
| `loop-margin` | The loop-margin stimulus, a bench instrument on the production kernel. |
| `log` | The `log` module forwards to the `log` crate. |
| `defmt` | The `log` module forwards to `defmt`. With neither `log` nor `defmt`, the log macros compile to nothing. |

## Concepts

**The chip drives the kernel.** A chip crate implements the traits the kernel reads and writes through: `Sensors` and `Motor` (bundled by `ControlIo`), `ConfigStore` for the saved images, and `TelStream` for telemetry. It builds a `Kernel` with a `KernelTiming`, calls `boot` once, and calls `on_tick` once per PWM period from the tick interrupt. The tick index is the kernel's only clock. Nothing in the kernel reads a wall clock.

**The control table is the interface.** A host controls the servo by reading and writing the control table that [osc-servo-abi](https://github.com/OpenServoCore/osc-servo-abi) lays out. The bus services in this crate (`Dispatcher`) carry out those requests. The kernel reads the CONTROL block once per 2 kHz period. It takes a configuration change whole. It takes the change at one fixed phase, and never while a write is still being stored. Thus a loop never runs on half of a host's write.

**Board facts are converted at build time.** A board states its sense chain and its protection limits in physical units (`ProtectionDefaults`). They are converted to sensor counts at build time, together with the timing constants in `KernelTiming`, so the kernel never divides at run time. The `board` module also holds the board's rules, and the chip crate checks them when the image builds.

**The crate version is the firmware version.** Its major and minor must equal the control-table layout that osc-servo-abi names (`LAYOUT_MAJOR`, `LAYOUT_MINOR`), or the crate does not build. The servo reports the version to the host as `FIRMWARE_VERSION`.

## Further reading

- [docs/osc-servo-kernel.md](docs/osc-servo-kernel.md): the tick and its phases, interrupt priorities, the budget table, the discrete-event simulator, the telemetry lane, the configuration take and the code-shape rules.
- [docs/control-theory.md](docs/control-theory.md): the control path, from the sensor front ends to the loops, the estimators and the limits.
- [osc-servo-drivers](https://github.com/OpenServoCore/osc-servo-drivers): the bus driver and the servo's side of the transport.
- [osc-protocol](https://github.com/OpenServoCore/osc-protocol): the wire protocol specification.
- [osc-servo-abi](https://github.com/OpenServoCore/osc-servo-abi): the control table layout.
- [osc-integration](https://github.com/OpenServoCore/osc-integration): the simulated servo, the discrete-event simulator and the integration tests of the whole firmware.

## Contributing

Bug reports and pull requests are welcome on [GitHub](https://github.com/OpenServoCore/osc-servo-core). CI runs these on every pull request:

```sh
cargo fmt --all -- --check
cargo clippy --tests -- -D warnings
cargo build
cargo test
cargo clippy --tests --features experiment -- -D warnings
cargo test --features experiment
cargo clippy --tests --features loop-margin -- -D warnings
cargo test --features loop-margin
```

## License

osc-servo-core is licensed under either the [Apache License, Version 2.0](LICENSE-APACHE) or the [MIT license](LICENSE-MIT) at your option.
