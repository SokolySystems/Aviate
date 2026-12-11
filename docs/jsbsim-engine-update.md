# JSBSim closed-loop flight-control verification

## Scope

Aviate validates its closed-loop X500 multirotor and Cessna 172S fixed-wing
flight-control stacks directly in-process against the pure-Rust `jsbsim` crate
(`jsbsim-rs`, excluded test workspace `tests/jsbsim-xil`) with zero external
sidecar subprocesses and zero reverse dependencies on downstream repositories
(`Pilotage`, `Simulate`). Full-stack `Pilotage` + `Aviate` + `Simulate` system
integration lives downstream in `SokolySystems/Simulate`.

`jsbsim-rs` (`LGPL-2.1-or-later`) is strictly isolated in the excluded
`tests/jsbsim-xil` crate and never enters the `env-flight` dependency closure
(`scripts/check_runtime_boundary.sh`).

## CI gate (`sitl_jsbsim`)

1. `cargo test --release --locked --manifest-path tests/jsbsim-xil/Cargo.toml`
   runs deterministic `DirectXilBoard` + `jsbsim-rs` closed-loop regressions for
   X500 hover/climb and Cessna 172S cruise, altitude hold/climb, coordinated turn,
   and bank-envelope limits.
2. `tests/jsbsim-xil/target/release/jsbsim-missions blocking` runs the six
   blocking X500 missions (`basic_flight`, `command_timeout`, `gnss_dropout`,
   `hover_stability`, `numeric_fault_inject`, `position_hold`) via in-process
   `DirectJsbsimBackend` + `SitlRunner`.
