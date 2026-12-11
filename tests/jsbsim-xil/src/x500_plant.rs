//! In-process `jsbsim-rs` X500 quadrotor plant at 1 kHz physics rate.

use jsbsim::{Error as JsbsimError, Fdm, LoadOptions, NodeId, TrimMode};
use world_core::GeodeticPosition;

use crate::fdm::{
    AircraftResolver, FdmTruth, FlatGround, TruthNodes, FEET_PER_METRE, LBF_FT_PER_N_M, LBF_PER_N,
};
use crate::motor::{QuadMotors, X500_MOTOR};

/// Physics timestep (1 kHz) matching the X500 landing leg spring/damper stability limit.
pub const X500_DT_S: f64 = 0.001;
const X500_REST_HEIGHT_M: f64 = 0.12;

/// In-process JSBSim X500 rigid-body plant with rotor dynamics.
pub struct X500Plant {
    fdm: Fdm,
    truth_nodes: TruthNodes,
    rotor_nodes: [NodeId; 4],
    torque_node: NodeId,
    motors: QuadMotors,
}

impl X500Plant {
    /// Spawns a landed X500 at rest on level WGS84 ground at `origin`.
    pub fn spawn(origin: GeodeticPosition) -> Result<Self, JsbsimError> {
        let mut fdm = Fdm::with_options(LoadOptions::new().with_strict(true))?;
        fdm.set_dt(X500_DT_S);
        fdm.load_model(&AircraftResolver, "aircraft", "x500")?;
        fdm.set_ground_callback(Box::new(FlatGround::new(origin.ellipsoidal_height_m)));
        for (name, value) in [
            ("ic/lat-geod-deg", origin.latitude_deg),
            ("ic/long-gc-deg", origin.longitude_deg),
            ("ic/psi-true-deg", 0.0),
            ("ic/h-agl-ft", 0.0),
            ("ic/u-fps", 0.0),
            ("ic/v-fps", 0.0),
            ("ic/w-fps", 0.0),
        ] {
            fdm.set_property(name, value)?;
        }
        fdm.run_ic()?;
        if fdm.do_trim(TrimMode::Ground).is_err() {
            fdm.set_property("ic/h-agl-ft", (X500_REST_HEIGHT_M + 0.02) * FEET_PER_METRE)?;
            fdm.run_ic()?;
        }
        let truth_nodes = TruthNodes::resolve(&fdm)?;
        let req = |path: &str| {
            fdm.node(path)?
                .ok_or_else(|| JsbsimError::ResourceNotFound {
                    path: format!("missing X500 actuator node: {path}"),
                })
        };
        Ok(Self {
            rotor_nodes: [
                req("external_reactions/rotor0/magnitude")?,
                req("external_reactions/rotor1/magnitude")?,
                req("external_reactions/rotor2/magnitude")?,
                req("external_reactions/rotor3/magnitude")?,
            ],
            torque_node: req("external_reactions/rotor_drag/magnitude-lbsft")?,
            fdm,
            truth_nodes,
            motors: QuadMotors::new(X500_MOTOR),
        })
    }

    /// Reads the current instantaneous truth state.
    pub fn truth(&mut self) -> Result<FdmTruth, JsbsimError> {
        self.truth_nodes.read(&mut self.fdm)
    }

    /// Applies motor commands (when `armed`), steps 1 ms of physics, and returns updated truth.
    pub fn step(&mut self, commands: [f32; 4], armed: bool) -> Result<FdmTruth, JsbsimError> {
        let cmd = commands.map(f64::from);
        let rotors = self.motors.step(cmd, armed, X500_DT_S);
        for (node, newtons) in self.rotor_nodes.iter().zip(rotors.thrust_n) {
            self.fdm.write_node(*node, newtons * LBF_PER_N)?;
        }
        self.fdm
            .write_node(self.torque_node, rotors.yaw_torque_nm * LBF_FT_PER_N_M)?;
        self.fdm.run()?;
        self.truth_nodes.read(&mut self.fdm)
    }
}
