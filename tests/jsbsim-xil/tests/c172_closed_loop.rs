//! Closed-loop Cessna 172S fixed-wing flight-control tests directly on `jsbsim-rs`.

#![allow(clippy::expect_used, clippy::panic, clippy::unwrap_used)]

use aviate_airframe_fixed_wing::c172;
use aviate_core::control::fixed_wing::FixedWingController;
use aviate_core::control::{Command, CommandSource, ControlMode, Setpoint};
use aviate_core::math::Quaternion;
use aviate_core::mixer::fixed_wing::FixedWingMixer;
use aviate_core::time::{TimeSource, Timestamp};
use aviate_core::types::{Meters, MetersPerSecond, NormalizedThrust};
use aviate_hal_io::SystemCommand;
use aviate_jsbsim_xil::c172_plant::C172Plant;
use aviate_jsbsim_xil::fdm::FdmTruth;
use aviate_xil_direct::{
    DirectActuatorCmd, DirectBoardConfig, DirectNoiseTier, DirectSensorRates, DirectXilBoard,
};
use world_core::{DecimalYear, GeodeticPosition};

fn ts() -> Timestamp {
    Timestamp {
        ticks: 0,
        source: TimeSource::Internal,
    }
}

fn course_speed_height(course_rad: f32, airspeed: f32, height: f32) -> Setpoint {
    Setpoint {
        velocity: Some([
            MetersPerSecond(airspeed * course_rad.cos()),
            MetersPerSecond(airspeed * course_rad.sin()),
            MetersPerSecond(0.0),
        ]),
        altitude: Some(Meters(height)),
        ..Setpoint::default()
    }
}

struct C172Harness {
    plant: C172Plant,
    board: DirectXilBoard<FixedWingController, FixedWingMixer>,
    last_cmd: DirectActuatorCmd,
    seq: u32,
    arm_offset_us: u64,
    warmup_steps: u64,
}

impl C172Harness {
    fn new(noise: DirectNoiseTier, seed: u64, cruise_alt_m: f64, airspeed_mps: f64) -> Self {
        let origin = GeodeticPosition::wgs84(39.1582, -75.5244, 0.0);
        let plant = C172Plant::cruising(origin, cruise_alt_m, airspeed_mps).expect("spawn C172");
        let kernel = c172().kernel(ts).expect("build C172 kernel");
        let mut board = DirectXilBoard::new(
            kernel,
            DirectBoardConfig {
                origin,
                epoch: DecimalYear(2026.5),
                noise,
                noise_seed: seed,
                sys_id: 1,
                comp_id: 1,
            },
        )
        .expect("create DirectXilBoard");
        board.set_sensor_rates(DirectSensorRates::default().with_airspeed(40_000));
        let mut h = Self {
            plant,
            board,
            last_cmd: DirectActuatorCmd::default(),
            seq: 0,
            arm_offset_us: 0,
            warmup_steps: 0,
        };
        // Warm up the estimator at the frozen trimmed initial state while advancing simulation time.
        let mut warmup_sample = h.plant.direct_sample(1).expect("sample");
        for _ in 0..500 {
            if h.board.is_ready() {
                break;
            }
            let _ = h.board.step_truth(&warmup_sample);
            warmup_sample.step = warmup_sample.step.wrapping_add(1);
            warmup_sample.time_us = warmup_sample.time_us.wrapping_add(4_000);
        }
        assert!(h.board.is_ready(), "C172 kernel never became ready");
        h.board.send_command(SystemCommand::Arm);
        h.last_cmd = h.board.step_truth(&warmup_sample);
        h.arm_offset_us = warmup_sample.time_us.wrapping_add(4_000);
        h.warmup_steps = warmup_sample.step.wrapping_add(1);
        h
    }

    fn fly(
        &mut self,
        duration_s: f64,
        mode: ControlMode,
        mut setpoint: impl FnMut(&FdmTruth) -> Setpoint,
    ) -> (FdmTruth, f64, f64, f64) {
        let steps = (duration_s / 0.004).round() as u64;
        let mut min_alt = f64::INFINITY;
        let mut max_alt = f64::NEG_INFINITY;
        let mut max_bank_rad = 0.0_f64;
        let mut latest = self.plant.truth().expect("truth");
        for k in 0..steps {
            if k % 12 == 0 {
                self.seq = self.seq.wrapping_add(1);
                let sp = setpoint(&latest);
                self.board
                    .send_command(SystemCommand::FlightControl(Command {
                        mode,
                        setpoint: sp,
                        config_mode_request: None,
                        sensor_overrides: None,
                        sequence: self.seq,
                        source: CommandSource::Gcs,
                    }));
            }
            latest = self.plant.step(&self.last_cmd).expect("step");
            min_alt = min_alt.min(latest.altitude_m);
            max_alt = max_alt.max(latest.altitude_m);
            max_bank_rad = max_bank_rad.max(latest.roll_rad.abs());
            let mut sample = self.plant.direct_sample(1).expect("sample");
            sample.time_us = sample.time_us.wrapping_add(self.arm_offset_us);
            sample.step = sample.step.wrapping_add(self.warmup_steps);
            self.last_cmd = self.board.step_truth(&sample);
        }
        (latest, min_alt, max_alt, max_bank_rad)
    }
}

#[test]
fn c172_jsbsim_cruises_and_replays_bit_identically() {
    let run = |noise, seed| {
        let mut h = C172Harness::new(noise, seed, 450.0, 52.0);
        let (final_truth, _, _, _) = h.fly(5.0, ControlMode::Attitude, |_| Setpoint {
            attitude: Some(Quaternion::IDENTITY),
            collective_thrust: NormalizedThrust(0.68),
            ..Setpoint::default()
        });
        final_truth
    };
    let a = run(DirectNoiseTier::Consumer, 7);
    let b = run(DirectNoiseTier::Consumer, 7);
    assert_eq!(a.latitude_deg.to_bits(), b.latitude_deg.to_bits());
    assert_eq!(a.longitude_deg.to_bits(), b.longitude_deg.to_bits());
    assert_eq!(a.altitude_m.to_bits(), b.altitude_m.to_bits());
    assert_eq!(a.velocity_ned_mps, b.velocity_ned_mps);
    assert!(
        a.latitude_deg > 39.1582,
        "expected northward motion: {}",
        a.latitude_deg
    );

    let noiseless = run(DirectNoiseTier::Off, 1);
    assert!(noiseless.latitude_deg > 39.1582);
}

#[test]
fn c172_jsbsim_velocity_control_holds_altitude_climbs_and_turns() {
    let mut h = C172Harness::new(DirectNoiseTier::Industrial, 9, 450.0, 52.0);
    // Level cruise settle at 52 m/s, 450 m.
    let (_settle, min_alt, max_alt, max_bank) = h.fly(15.0, ControlMode::VelocityControl, |_| {
        course_speed_height(0.0, 52.0, 450.0)
    });
    assert!(
        min_alt > 442.0 && max_alt < 458.0,
        "altitude {min_alt:.1}..{max_alt:.1}"
    );
    assert!(
        max_bank.to_degrees() < 5.0,
        "level bank {:.2} deg",
        max_bank.to_degrees()
    );

    // Climb step to 500 m.
    let (climbed, _, max_climb_alt, _) = h.fly(35.0, ControlMode::VelocityControl, |_| {
        course_speed_height(0.0, 52.0, 500.0)
    });
    assert!(
        (climbed.altitude_m - 500.0).abs() < 8.0,
        "expected climb to 500 m, got {:.1} m (max {max_climb_alt:.1})",
        climbed.altitude_m
    );

    // Turn 90 deg east under route bank limit while holding altitude.
    let east = core::f32::consts::FRAC_PI_2;
    let (turned, turn_min_alt, turn_max_alt, turn_max_bank) =
        h.fly(25.0, ControlMode::VelocityControl, |_| {
            course_speed_height(east, 52.0, 500.0)
        });
    assert!(
        turn_max_bank.to_degrees() < 32.0,
        "route bank {:.1} deg",
        turn_max_bank.to_degrees()
    );
    assert!(
        turn_min_alt > 490.0 && turn_max_alt < 512.0,
        "turn alt {turn_min_alt:.1}..{turn_max_alt:.1}"
    );
    let heading_err_deg = (turned.yaw_rad - f64::from(east))
        .sin()
        .atan2((turned.yaw_rad - f64::from(east)).cos())
        .abs()
        .to_degrees();
    assert!(
        heading_err_deg < 10.0,
        "expected east heading, err {heading_err_deg:.1} deg"
    );
}

#[test]
fn c172_jsbsim_attitude_bank_respects_envelope_limit() {
    let mut h = C172Harness::new(DirectNoiseTier::Off, 1, 450.0, 52.0);
    let _ = h.fly(8.0, ControlMode::VelocityControl, |_| {
        course_speed_height(0.0, 52.0, 450.0)
    });
    let (sin, cos) = (0.5_f32 * 1.2).sin_cos();
    let steep = Quaternion::new(cos, sin, 0.0, 0.0);
    let (final_truth, _, _, max_bank) = h.fly(6.0, ControlMode::Attitude, |_| Setpoint {
        attitude: Some(steep),
        collective_thrust: NormalizedThrust(0.9),
        ..Setpoint::default()
    });
    assert!(
        max_bank.to_degrees() < 48.0 && final_truth.roll_rad.to_degrees() > 35.0,
        "expected envelope clamp near 45 deg: final={:.1} max={:.1}",
        final_truth.roll_rad.to_degrees(),
        max_bank.to_degrees()
    );
}
