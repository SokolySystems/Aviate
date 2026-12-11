//! In-process `jsbsim-rs` Cessna 172S plant driven by `DirectActuatorCmd`.

use aviate_xil_direct::{DirectActuatorCmd, DirectMeasuredKinematics, DirectTruthSample};
use jsbsim::{Error as JsbsimError, Fdm, LoadOptions, NodeId, TrimMode};
use world_core::{GeodeticPosition, LocalTangentPlane};

use crate::fdm::{AircraftResolver, FdmTruth, FlatGround, TruthNodes, FEET_PER_METRE};

/// Control step (250 Hz, 4 ms) matching `aviate-xil-direct` fixed-wing rate.
pub const C172_DT_S: f64 = 0.004;

/// In-process JSBSim Cessna 172S rigid-body aerodynamic plant.
pub struct C172Plant {
    fdm: Fdm,
    truth_nodes: TruthNodes,
    aileron: NodeId,
    elevator: NodeId,
    rudder: NodeId,
    throttle: NodeId,
    plane: LocalTangentPlane,
    step_count: u64,
}

impl C172Plant {
    /// Spawns a trimmed, cruising Cessna 172S at `origin` heading true north at `airspeed_mps`.
    pub fn cruising(
        origin: GeodeticPosition,
        cruise_alt_m: f64,
        airspeed_mps: f64,
    ) -> Result<Self, JsbsimError> {
        let start =
            GeodeticPosition::wgs84(origin.latitude_deg, origin.longitude_deg, cruise_alt_m);
        let plane = LocalTangentPlane::new(origin).map_err(|e| JsbsimError::ResourceNotFound {
            path: format!("invalid origin: {e}"),
        })?;
        let mut fdm = Fdm::with_options(LoadOptions::new().with_strict(true))?;
        fdm.set_dt(C172_DT_S);
        fdm.load_model(&AircraftResolver, "aircraft", "c172s")?;
        fdm.set_ground_callback(Box::new(FlatGround::new(origin.ellipsoidal_height_m)));
        for (path, val) in [
            ("ic/lat-geod-deg", start.latitude_deg),
            ("ic/long-gc-deg", start.longitude_deg),
            ("ic/h-sl-ft", cruise_alt_m * FEET_PER_METRE),
            ("ic/psi-true-deg", 0.0),
            ("ic/vt-fps", airspeed_mps * FEET_PER_METRE),
            ("ic/alpha-deg", 2.0),
        ] {
            fdm.set_property(path, val)?;
        }
        // Start piston engine with full rich mixture and both magnetos on.
        fdm.set_property("propulsion/magneto_cmd", 3.0)?;
        fdm.set_property("fcs/mixture-cmd-norm", 1.0)?;
        fdm.set_property("propulsion/set-running", -1.0)?;
        fdm.run_ic()?;
        fdm.do_trim(TrimMode::Full)?;

        let req = |path: &str| {
            fdm.node(path)?
                .ok_or_else(|| JsbsimError::ResourceNotFound {
                    path: format!("missing C172 control node: {path}"),
                })
        };
        let truth_nodes = TruthNodes::resolve(&fdm)?;
        Ok(Self {
            aileron: req("fcs/aileron-cmd-norm")?,
            elevator: req("fcs/elevator-cmd-norm")?,
            rudder: req("fcs/rudder-cmd-norm")?,
            throttle: req("fcs/throttle-cmd-norm")?,
            fdm,
            truth_nodes,
            plane,
            step_count: 0,
        })
    }

    /// Reads the current vehicle truth state.
    pub fn truth(&mut self) -> Result<FdmTruth, JsbsimError> {
        self.truth_nodes.read(&mut self.fdm)
    }

    /// Converts current plant truth into a `DirectTruthSample` for `DirectXilBoard`.
    pub fn direct_sample(&mut self, generation: u32) -> Result<DirectTruthSample, JsbsimError> {
        let t = self.truth_nodes.read(&mut self.fdm)?;
        let pos = GeodeticPosition::wgs84(t.latitude_deg, t.longitude_deg, t.altitude_m);
        let ned = self
            .plane
            .to_ned(pos)
            .map_err(|e| JsbsimError::ResourceNotFound {
                path: format!("LTP out of domain: {e}"),
            })?;
        Ok(DirectTruthSample {
            time_us: (t.time_s * 1e6).round().max(0.0) as u64,
            reset_generation: generation,
            step: self.step_count,
            position_ned_m: [ned.north_m as f32, ned.east_m as f32, ned.down_m as f32],
            attitude_wxyz: t.attitude_wxyz,
            measured: Some(DirectMeasuredKinematics {
                velocity_ned_mps: t.velocity_ned_mps.map(|v| v as f32),
                body_rates_frd_rps: t.rates_frd_rps.map(|v| v as f32),
                specific_force_frd_mps2: t.specific_force_frd_mps2.map(|v| v as f32),
            }),
        })
    }

    /// Steps 4 ms of fixed-wing aerodynamics under `cmd`.
    ///
    /// Mixer lanes match `FixedWingMixer`: 0=throttle [0,1], 1=roll [0,1],
    /// 2=pitch [0,1], 3=yaw [0,1] (0.5 neutral). JSBSim elevator and rudder are
    /// negated relative to pilot sense.
    pub fn step(&mut self, cmd: &DirectActuatorCmd) -> Result<FdmTruth, JsbsimError> {
        let (throttle, aileron, elevator, rudder) = if cmd.armed {
            let ch = |idx: usize, neutral: f32| {
                f64::from(cmd.outputs.get(idx).copied().unwrap_or(neutral))
            };
            let thr = ch(0, 0.0).clamp(0.0, 1.0);
            let roll = (2.0 * ch(1, 0.5) - 1.0).clamp(-1.0, 1.0);
            let pitch = (2.0 * ch(2, 0.5) - 1.0).clamp(-1.0, 1.0);
            let yaw = (2.0 * ch(3, 0.5) - 1.0).clamp(-1.0, 1.0);
            (thr, roll, -pitch, -yaw)
        } else {
            (0.0, 0.0, 0.0, 0.0)
        };
        self.fdm.write_node(self.throttle, throttle)?;
        self.fdm.write_node(self.aileron, aileron)?;
        self.fdm.write_node(self.elevator, elevator)?;
        self.fdm.write_node(self.rudder, rudder)?;
        self.fdm.run()?;
        self.step_count = self.step_count.wrapping_add(1);
        self.truth_nodes.read(&mut self.fdm)
    }
}
