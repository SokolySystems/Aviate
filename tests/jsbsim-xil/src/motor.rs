//! First-order rotor lag and thrust/drag model matching PX4's Gazebo X500 airframe.

/// One rotor's aerodynamic and dynamic constants.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorConstants {
    /// Rotor speed at zero command while armed, rad/s.
    pub idle_rad_s: f64,
    /// Rotor speed at full command, rad/s.
    pub max_rad_s: f64,
    /// Thrust per squared rotor speed, N·s².
    pub thrust_per_rad2: f64,
    /// Drag torque per newton of thrust, m.
    pub torque_per_thrust_m: f64,
    /// Spin-up first-order time constant, s.
    pub spin_up_s: f64,
    /// Spin-down first-order time constant, s.
    pub spin_down_s: f64,
}

/// X500 motor constants (PX4 airframe 4001 / Gazebo X500).
pub const X500_MOTOR: MotorConstants = MotorConstants {
    idle_rad_s: 150.0,
    max_rad_s: 1000.0,
    thrust_per_rad2: 8.548_58e-6,
    torque_per_thrust_m: 0.016,
    spin_up_s: 0.0125,
    spin_down_s: 0.025,
};

/// Quad-X rotor yaw sign (FR CCW, RL CCW, FL CW, RR CW).
pub const QUAD_X_YAW_SIGN: [f64; 4] = [1.0, 1.0, -1.0, -1.0];

/// Thrusts and summed body-Z yaw drag torque of four rotors.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RotorOutput {
    /// Each rotor's thrust along body up, N.
    pub thrust_n: [f64; 4],
    /// Summed reaction yaw torque about body down, N·m.
    pub yaw_torque_nm: f64,
}

/// Four-rotor dynamic state.
#[derive(Debug, Clone, PartialEq)]
pub struct QuadMotors {
    constants: MotorConstants,
    speed_rad_s: [f64; 4],
}

impl QuadMotors {
    /// Constructs stopped rotors.
    #[must_use]
    pub const fn new(constants: MotorConstants) -> Self {
        Self {
            constants,
            speed_rad_s: [0.0; 4],
        }
    }

    /// Advances rotor speeds by `dt_s` toward normalized `[0, 1]` `commands`.
    pub fn step(&mut self, commands: [f64; 4], armed: bool, dt_s: f64) -> RotorOutput {
        let c = self.constants;
        let mut thrust_n = [0.0; 4];
        let mut yaw_torque_nm = 0.0;
        for (i, speed) in self.speed_rad_s.iter_mut().enumerate() {
            let target = if armed {
                let cmd = if commands[i].is_finite() {
                    commands[i].clamp(0.0, 1.0)
                } else {
                    0.0
                };
                c.idle_rad_s + (c.max_rad_s - c.idle_rad_s) * cmd
            } else {
                0.0
            };
            let tau = if target > *speed {
                c.spin_up_s
            } else {
                c.spin_down_s
            };
            *speed += (target - *speed) * (1.0 - (-dt_s / tau).exp());
            thrust_n[i] = c.thrust_per_rad2 * *speed * *speed;
            yaw_torque_nm += QUAD_X_YAW_SIGN[i] * c.torque_per_thrust_m * thrust_n[i];
        }
        RotorOutput {
            thrust_n,
            yaw_torque_nm,
        }
    }
}
