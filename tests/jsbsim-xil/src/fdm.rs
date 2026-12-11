//! Shared pure-Rust `jsbsim-rs` resolver, flat WGS84 ground callback, and truth readout.

use std::path::Path;

use jsbsim::math::{ColumnVector3, Location};
use jsbsim::{Contact, Error as JsbsimError, Fdm, GroundCallback, NodeId, Resolver};

/// Conversion factors aligned with JSBSim internal units.
pub const M_PER_FT: f64 = 0.3048;
/// Feet per metre.
pub const FEET_PER_METRE: f64 = 1.0 / M_PER_FT;
/// Newtons per pound-force.
pub const N_PER_LBF: f64 = 4.448_221_615_260_5;
/// Pounds-force per newton.
pub const LBF_PER_N: f64 = 1.0 / N_PER_LBF;
/// Pounds-force-feet per newton-metre.
pub const LBF_FT_PER_N_M: f64 = LBF_PER_N / M_PER_FT;
/// Kilograms per slug.
pub const KG_PER_SLUG: f64 = 14.593_902_937_206_4;
/// Pascals per pound per square foot.
pub const PA_PER_PSF: f64 = 47.880_258_888_9;

const SEMIMAJOR_FT: f64 = 20_925_646.325_46;
const SEMIMINOR_FT: f64 = 20_855_486.595_1;

/// Resolves bundled XML aircraft models from `tests/jsbsim-xil/aircraft/`.
pub struct AircraftResolver;

impl AircraftResolver {
    fn full_path(rel: &str) -> std::path::PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join(rel)
    }
}

impl Resolver for AircraftResolver {
    fn resolve(&self, path: &str) -> Result<Vec<u8>, JsbsimError> {
        let full = Self::full_path(path);
        std::fs::read(&full).map_err(|_| JsbsimError::ResourceNotFound {
            path: full.display().to_string(),
        })
    }

    fn exists(&self, path: &str) -> bool {
        Self::full_path(path).is_file()
    }
}

/// Level WGS84 ground at a constant ellipsoidal elevation in metres.
pub struct FlatGround {
    elevation_m: f64,
}

impl FlatGround {
    /// Creates a flat ellipsoid ground surface at `elevation_m`.
    #[must_use]
    pub const fn new(elevation_m: f64) -> Self {
        Self { elevation_m }
    }
}

impl GroundCallback for FlatGround {
    fn ag_level(&self, _time: f64, location: &Location) -> Contact {
        let mut position = *location;
        position.set_ellipse(SEMIMAJOR_FT, SEMIMINOR_FT);
        position.cache_derived();
        let lat = position.geod_latitude_rad();
        let lon = position.longitude();
        let height_ft = self.elevation_m * FEET_PER_METRE;
        let mut point = Location::default();
        point.set_ellipse(SEMIMAJOR_FT, SEMIMINOR_FT);
        point.set_position_geodetic(lon, lat, height_ft);
        let (slat, clat) = lat.sin_cos();
        let (slon, clon) = lon.sin_cos();
        Contact::new(
            position.geod_altitude() - height_ft,
            point,
            ColumnVector3::new(clat * clon, clat * slon, slat),
        )
    }
}

/// Body-to-NED `[w, x, y, z]` unit quaternion from Z-Y-X aerospace Euler angles.
#[must_use]
pub fn euler_to_quat_wxyz(roll: f64, pitch: f64, yaw: f64) -> [f32; 4] {
    let (sr, cr) = (0.5 * roll).sin_cos();
    let (sp, cp) = (0.5 * pitch).sin_cos();
    let (sy, cy) = (0.5 * yaw).sin_cos();
    [
        (cr * cp * cy + sr * sp * sy) as f32,
        (sr * cp * cy - cr * sp * sy) as f32,
        (cr * sp * cy + sr * cp * sy) as f32,
        (cr * cp * sy - sr * sp * cy) as f32,
    ]
}

/// Instantaneous rigid-body truth read from JSBSim in SI units and FRD/NED frames.
#[derive(Debug, Clone, Copy)]
pub struct FdmTruth {
    pub time_s: f64,
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub altitude_m: f64,
    pub velocity_ned_mps: [f64; 3],
    pub attitude_wxyz: [f32; 4],
    pub roll_rad: f64,
    pub pitch_rad: f64,
    pub yaw_rad: f64,
    pub rates_frd_rps: [f64; 3],
    pub specific_force_frd_mps2: [f64; 3],
    pub calibrated_airspeed_mps: f64,
    pub h_agl_m: f64,
}

/// Resolved property handles for fast zero-lookup step readout.
pub struct TruthNodes {
    lat_deg: NodeId,
    lon_deg: NodeId,
    alt_m: NodeId,
    vel_ned_fps: [NodeId; 3],
    euler_rad: [NodeId; 3],
    rates_rps: [NodeId; 3],
    forces_lbf: [NodeId; 3],
    mass_slug: NodeId,
    vc_fps: NodeId,
    h_agl_ft: NodeId,
}

impl TruthNodes {
    /// Resolves standard JSBSim kinematics and mass properties.
    pub fn resolve(fdm: &Fdm) -> Result<Self, JsbsimError> {
        let req = |name: &str| {
            fdm.node(name)?
                .ok_or_else(|| JsbsimError::ResourceNotFound {
                    path: format!("missing JSBSim property: {name}"),
                })
        };
        Ok(Self {
            lat_deg: req("position/lat-geod-deg")?,
            lon_deg: req("position/long-gc-deg")?,
            alt_m: req("position/h-sl-meters")?,
            vel_ned_fps: [
                req("velocities/v-north-fps")?,
                req("velocities/v-east-fps")?,
                req("velocities/v-down-fps")?,
            ],
            euler_rad: [
                req("attitude/phi-rad")?,
                req("attitude/theta-rad")?,
                req("attitude/psi-rad")?,
            ],
            rates_rps: [
                req("velocities/pi-rad_sec")?,
                req("velocities/qi-rad_sec")?,
                req("velocities/ri-rad_sec")?,
            ],
            forces_lbf: [
                req("forces/fbx-total-lbs")?,
                req("forces/fby-total-lbs")?,
                req("forces/fbz-total-lbs")?,
            ],
            mass_slug: req("inertia/mass-slugs")?,
            vc_fps: req("velocities/vc-fps")?,
            h_agl_ft: req("position/h-agl-ft")?,
        })
    }

    /// Reads the current vehicle truth state from `fdm`.
    pub fn read(&self, fdm: &mut Fdm) -> Result<FdmTruth, JsbsimError> {
        let mut r3 = |n: [NodeId; 3]| -> Result<[f64; 3], JsbsimError> {
            Ok([
                fdm.read_node(n[0])?,
                fdm.read_node(n[1])?,
                fdm.read_node(n[2])?,
            ])
        };
        let [roll_rad, pitch_rad, yaw_rad] = r3(self.euler_rad)?;
        let vel_fps = r3(self.vel_ned_fps)?;
        let force_lbf = r3(self.forces_lbf)?;
        let rates_frd_rps = r3(self.rates_rps)?;
        let mass_kg = fdm.read_node(self.mass_slug)? * KG_PER_SLUG;
        Ok(FdmTruth {
            time_s: fdm.sim_time(),
            latitude_deg: fdm.read_node(self.lat_deg)?,
            longitude_deg: fdm.read_node(self.lon_deg)?,
            altitude_m: fdm.read_node(self.alt_m)?,
            velocity_ned_mps: vel_fps.map(|v| v * M_PER_FT),
            attitude_wxyz: euler_to_quat_wxyz(roll_rad, pitch_rad, yaw_rad),
            roll_rad,
            pitch_rad,
            yaw_rad,
            rates_frd_rps,
            specific_force_frd_mps2: force_lbf.map(|f| (f * N_PER_LBF) / mass_kg),
            calibrated_airspeed_mps: fdm.read_node(self.vc_fps)? * M_PER_FT,
            h_agl_m: fdm.read_node(self.h_agl_ft)? * M_PER_FT,
        })
    }
}
