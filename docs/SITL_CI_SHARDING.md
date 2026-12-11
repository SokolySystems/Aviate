# SITL CI missions

The `JSBSim XIL (X500 Missions & C172S)` job (`sitl_jsbsim`) flies the X500
missions in `tests/missions` and closed-loop X500/C172S regressions in-process
against pure-Rust `jsbsim-rs` (`tests/jsbsim-xil`). The harness runs unpaced:
lockstep with the flight controller, not wall time, sets the pace, so each
mission's tens of seconds of simulated flight take seconds of wall time.

- `tests/jsbsim-xil/target/release/jsbsim-missions blocking` flies every
  `gate=blocking` mission of `tests/missions/manifest.json` and fails the job
  when one misses its reliability bar (`pass_threshold` passes out of `runs`).
- `tests/jsbsim-xil/target/release/jsbsim-missions quarantine` flies the
  quarantined missions on pushes to `main` (non-blocking).
- `cargo test --release --locked --manifest-path tests/jsbsim-xil/Cargo.toml`
  verifies deterministic closed-loop X500 climb/hover and Cessna 172S
  cruise/altitude/turn/envelope control via `aviate-xil-direct`.

Full-stack integration across `Aviate` + `Pilotage` + `Simulate` lives downstream
in `SokolySystems/Simulate`.

## Running locally

```sh
cargo test --release --locked --manifest-path tests/jsbsim-xil/Cargo.toml
cargo build --release --locked --manifest-path tests/jsbsim-xil/Cargo.toml --bin jsbsim-missions
./tests/jsbsim-xil/target/release/jsbsim-missions blocking
./tests/jsbsim-xil/target/release/jsbsim-missions position_hold
```

A selection is `blocking`, a manifest shard, or a mission name. Each run writes a
per-sample trace CSV to the temporary directory.

## Adding or changing a mission

1. Add `tests/missions/<name>.toml` and an entry in
   `tests/missions/manifest.json`; `scripts/check_mission_manifest.py`
   enforces that every mission has one entry.
2. Fly it locally until it meets the bar you give it.
3. Land under position control (a `goto` to the ground with a
   `touchdown_velocity` check): a free fall from an open-loop thrust cut is a
   crash on JSBSim, and the disarm that follows is refused.
