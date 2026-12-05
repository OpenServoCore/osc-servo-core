# Changelog

## 0.2.1 - unreleased

This is the first release. The crate version is the firmware version. Its major and minor equal the control-table layout version that osc-servo-abi names.

- The kernel tick and its static schedule, with the budget table of its costs.
- The current, velocity and position loops, the trajectory generator and the limits.
- The estimators: back-EMF speed, the potentiometer observer, the speed blend, the winding temperature and the supply.
- The protections and fault latch, and the bus dead-man.
- The bus services: dispatch of control-table requests, persistence of the saved images and the telemetry source.
- The `log` module, the logging facade that osc-servo-drivers and osc-servo-ch32 re-export.
- Features `experiment`, `loop-margin`, `log` and `defmt`.
- The kernel and control theory documents, in the `docs` folder.
