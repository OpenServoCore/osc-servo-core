# osc-servo-core

osc-servo-core is the kernel of the OpenServoCore servo firmware. It holds the kernel tick and its phases, the current, velocity and position loops, the estimators (back-EMF, the pot observer, the speed blend, the winding temperature, the supply), the protections, the services behind the bus (dispatch of control-table requests, persistence of the saved images, the telemetry source) and the budget table the tick is scheduled by. It has no chip code. A chip crate such as [osc-servo-ch32](https://github.com/OpenServoCore/osc-servo-ch32) runs it from its interrupts and hands it the samples.

It was built for [OpenServoCore](https://github.com/OpenServoCore), an open smart servo project.

## Getting started

The crate is `no_std` and builds on nightly Rust (`rust-toolchain.toml`). It is not on crates.io yet:

```toml
[dependencies]
osc-servo-core = { git = "https://github.com/OpenServoCore/osc-servo-core", branch = "main" }
```

A board image does not use the kernel directly. It depends on a chip crate, which builds the kernel from the board's configuration.

## Features

- `experiment`: the experiment image's kernel. Open loop is the only mode, and the raw current trip and the bus dead-man are its protections. The loops and estimators compile out.
- `loop-margin`: the loop-margin stimulus, a bench instrument on the production kernel.
- `log`, `defmt`: the backends of the `log` module. With neither, the log macros compile to nothing.

## Documentation

- [docs/osc-servo-kernel.md](docs/osc-servo-kernel.md): the scheduling architecture, the tick and its phases, interrupt priorities, the budget table and the DES (discrete-event simulator).
- [docs/control-theory.md](docs/control-theory.md): the control path, from the sensor front ends to the loops and the limits.

The wire protocol is specified in [osc-protocol](https://github.com/OpenServoCore/osc-protocol), and the control table in [osc-servo-abi](https://github.com/OpenServoCore/osc-servo-abi). The simulation and integration tests of the whole firmware are in [osc-integration](https://github.com/OpenServoCore/osc-integration).

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.
