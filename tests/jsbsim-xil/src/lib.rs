//! Direct in-process `jsbsim-rs` XIL harness for Aviate (`X500` and `C172S`).
//!
//! Replaces the out-of-process `Pilotage` sidecar and cross-repo `Simulate`
//! CI cycle with self-contained closed-loop JSBSim flight-control verification
//! strictly excluded from the flight firmware build closure.

pub mod c172_plant;
pub mod fdm;
pub mod motor;
pub mod x500_backend;
pub mod x500_plant;
