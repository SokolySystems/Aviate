//! Attitude initialization and runtime-to-transport synchronization helpers
//! for `SitlRunner`.

use aviate_core::hal::ActuatorHal;
use aviate_core::math::Quaternion;
use aviate_core::InitState;

use super::{init_state_to_mav_state, SitlRunner};

impl<C, M> SitlRunner<C, M>
where
    C: aviate_core::control::VehicleController,
    M: aviate_core::mixer::Mixer,
{
    /// Keep `board_hal` armed state and `transport` MAVLink status aligned
    /// with any kernel init-state transition (e.g. `Armed -> Fault`).
    pub(super) fn sync_post_update_state(&mut self, prev_state: InitState) {
        let curr_state = self.kernel.state.init_state;
        if curr_state != prev_state {
            self.transport
                .set_system_status(init_state_to_mav_state(curr_state));
            if !self.is_armed() {
                self.board_hal.disarm();
                self.transport.set_armed(false);
            }
        }
    }
}

/// Seed the EKF attitude quaternion from a single body-frame
/// accelerometer + magnetometer sample (TRIAD).
///
/// The accel vector at rest points opposite to NED gravity, so it
/// fixes roll and pitch. The mag vector resolves the remaining
/// rotation about the gravity axis (yaw). Seeding all three angles
/// at init avoids the cold-start scenario where a mag update on a
/// stationary vehicle routes its correction through the
/// attitude/gyro-bias covariance block and produces a phantom
/// gyro bias — which the predict step then integrates into real
/// vehicle motion once the rate loop is closed.
pub(super) fn triad_init_quat(
    accel_body: [f32; 3],
    mag_body: [f32; 3],
    declination: f32,
) -> Quaternion {
    use aviate_core::math::Vector3 as V3;
    let ax = accel_body[0];
    let ay = accel_body[1];
    let az = accel_body[2];
    let a_mag = (ax * ax + ay * ay + az * az).sqrt();
    if !(a_mag.is_finite()) || a_mag < 1.0 {
        return Quaternion::IDENTITY;
    }
    let mx = mag_body[0];
    let my = mag_body[1];
    let mz = mag_body[2];
    let m_mag = (mx * mx + my * my + mz * mz).sqrt();
    if !(m_mag.is_finite()) || m_mag < 1.0 {
        return Quaternion::IDENTITY;
    }

    // Roll and pitch from the at-rest specific force (FRD body, NED
    // world: the accelerometer reads the reaction against gravity).
    let roll = (-ay).atan2(-az);
    let pitch = ax.atan2((ay * ay + az * az).sqrt());

    // Yaw uses the SAME tilt-compensated formulation as the in-flight
    // mag update (`update_mag_state`), by construction: an initializer
    // with its own north-vector geometry can disagree with the update
    // path by a large angle in a steep-inclination field, and the
    // filter then spends its first tens of seconds slowly reconciling
    // the two — with the cascade closed, that reconciliation is a
    // physical yaw excursion on the runway.
    let (sin_r, cos_r) = (roll.sin(), roll.cos());
    let (sin_p, cos_p) = (pitch.sin(), pitch.cos());
    let mag_n_level = cos_p * mx + sin_p * sin_r * my + sin_p * cos_r * mz;
    let mag_e_level = cos_r * my - sin_r * mz;
    // The same true-north reference as the update: magnetic heading
    // plus the declination.
    let yaw = (-mag_e_level).atan2(mag_n_level) + declination;

    // q = Rz(yaw) · Ry(pitch) · Rx(roll), body FRD → world NED.
    let qz = Quaternion::from_axis_angle(V3::new(0.0, 0.0, 1.0), yaw);
    let qy = Quaternion::from_axis_angle(V3::new(0.0, 1.0, 0.0), pitch);
    let qx = Quaternion::from_axis_angle(V3::new(1.0, 0.0, 0.0), roll);
    qz.mul(&qy).mul(&qx)
}
