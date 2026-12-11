//! Closed-loop X500 quadrotor flight-control tests directly on `jsbsim-rs`.

#![allow(clippy::expect_used, clippy::panic, clippy::unwrap_used)]

use aviate_app_sitl_gazebo_x500_kernel::build_x500_kernel;
use aviate_core::control::{Command, CommandSource, ControlMode, Setpoint};
use aviate_core::types::Meters;
use aviate_hal_io::SystemCommand;
use aviate_jsbsim_xil::fdm::FdmTruth;
use aviate_jsbsim_xil::x500_plant::X500Plant;
use aviate_xil_direct::{
    DirectBoardConfig, DirectMeasuredKinematics, DirectNoiseTier, DirectTruthSample, DirectXilBoard,
};
use world_core::{DecimalYear, GeodeticPosition, LocalTangentPlane};

fn thrust_to_x500_cmd(thrust: f32) -> f32 {
    let f = if thrust.is_nan() {
        0.0
    } else {
        thrust.clamp(0.0, 1.0)
    };
    let omega = f.sqrt() * 1000.0;
    ((omega - 150.0) / 850.0).clamp(0.0, 1.0)
}

fn to_direct_truth(truth: &FdmTruth, plane: &LocalTangentPlane, step: u64) -> DirectTruthSample {
    let pos = GeodeticPosition::wgs84(truth.latitude_deg, truth.longitude_deg, truth.altitude_m);
    let ned = plane.to_ned(pos).expect("inside local tangent plane");
    DirectTruthSample {
        time_us: (truth.time_s * 1e6).round().max(0.0) as u64,
        reset_generation: 1,
        step,
        position_ned_m: [ned.north_m as f32, ned.east_m as f32, ned.down_m as f32],
        attitude_wxyz: truth.attitude_wxyz,
        measured: Some(DirectMeasuredKinematics {
            velocity_ned_mps: truth.velocity_ned_mps.map(|v| v as f32),
            body_rates_frd_rps: truth.rates_frd_rps.map(|v| v as f32),
            specific_force_frd_mps2: truth.specific_force_frd_mps2.map(|v| v as f32),
        }),
    }
}

fn run_x500_climb(
    target_climb_m: f32,
    duration_s: f64,
    noise: DirectNoiseTier,
    seed: u64,
) -> FdmTruth {
    let origin = GeodeticPosition::wgs84(47.397_741_9, 8.545_593_8, 488.0);
    let plane = LocalTangentPlane::new(origin).expect("plane");
    let mut plant = X500Plant::spawn(origin).expect("spawn X500");
    let kernel = build_x500_kernel().expect("build X500 kernel");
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

    let mut step = 0_u64;
    for _ in 0..3_000 {
        if board.is_ready() {
            break;
        }
        let truth = plant.step([0.0; 4], false).expect("step");
        step = step.wrapping_add(1);
        let sample = to_direct_truth(&truth, &plane, step);
        let _ = board.step_truth(&sample);
    }
    assert!(board.is_ready(), "X500 kernel never became ready");

    let hold_cmd = |sequence: u32| {
        SystemCommand::FlightControl(Command {
            mode: ControlMode::PositionHold,
            setpoint: Setpoint {
                position: Some([Meters(0.0), Meters(0.0), Meters(-target_climb_m)]),
                ..Setpoint::default()
            },
            config_mode_request: None,
            sensor_overrides: None,
            sequence,
            source: CommandSource::Gcs,
        })
    };
    let mut seq = 1_u32;
    board.send_command(hold_cmd(seq));
    board.send_command(SystemCommand::Arm);

    let steps = (duration_s * 1_000.0).round() as u64;
    let mut last_cmd = [0.0_f32; 4];
    let mut armed = false;
    let mut latest = plant.truth().expect("truth");
    for k in 0..steps {
        if k > 0 && k % 100 == 0 {
            seq = seq.wrapping_add(1);
            board.send_command(hold_cmd(seq));
        }
        latest = plant.step(last_cmd, armed).expect("step");
        step = step.wrapping_add(1);
        let sample = to_direct_truth(&latest, &plane, step);
        let out = board.step_truth(&sample);
        armed = out.armed;
        last_cmd = if out.armed {
            [
                thrust_to_x500_cmd(out.outputs[0]),
                thrust_to_x500_cmd(out.outputs[1]),
                thrust_to_x500_cmd(out.outputs[2]),
                thrust_to_x500_cmd(out.outputs[3]),
            ]
        } else {
            [0.0; 4]
        };
    }
    latest
}

#[test]
fn x500_climbs_and_replays_bit_identically_with_industrial_noise() {
    let run_a = run_x500_climb(4.0, 5.0, DirectNoiseTier::Industrial, 42);
    let run_b = run_x500_climb(4.0, 5.0, DirectNoiseTier::Industrial, 42);

    assert_eq!(run_a.latitude_deg.to_bits(), run_b.latitude_deg.to_bits());
    assert_eq!(run_a.longitude_deg.to_bits(), run_b.longitude_deg.to_bits());
    assert_eq!(run_a.altitude_m.to_bits(), run_b.altitude_m.to_bits());
    assert_eq!(run_a.velocity_ned_mps, run_b.velocity_ned_mps);

    let climbed_m = run_a.altitude_m - 488.0;
    assert!(
        climbed_m > 2.5 && climbed_m < 6.0,
        "expected climb around 4 m, got {climbed_m:.3} m"
    );
}
