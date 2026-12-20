//! Closed-loop quadrotor hover, MAVLink wire parity, and world-reset integration tests.

#![allow(clippy::expect_used, clippy::panic, clippy::unwrap_used)]

use aviate_app_sitl_gazebo_x500_kernel::build_x500_kernel;
use aviate_core::control::{Command, CommandSource, ControlMode, Setpoint};
use aviate_core::types::Meters;
use aviate_hal_io::SystemCommand;
use aviate_link::mavlink::protocol::{
    position_target_typemask, CommandLong, SetPositionTargetLocalNed,
};
use aviate_link::mavlink::{
    mav_cmd, mav_result, parse_mavlink_frame, serialize_mavlink, MavAutopilot, MavMessage,
    MavModeFlag, MavState, MavType,
};
use aviate_xil_direct::{DirectBoardConfig, DirectNoiseTier, DirectXilBoard};
use world_core::{DecimalYear, GeodeticPosition};

#[path = "plant/x500.rs"]
mod x500_plant;
use x500_plant::QuadX500Plant;

fn test_origin() -> GeodeticPosition {
    GeodeticPosition::wgs84(39.1582, -75.5244, 15.0)
}

fn test_config(noise: DirectNoiseTier, noise_seed: u64) -> DirectBoardConfig {
    DirectBoardConfig {
        origin: test_origin(),
        epoch: DecimalYear(2026.5),
        noise,
        noise_seed,
        sys_id: 1,
        comp_id: 1,
    }
}

fn encode_position_hold_frame(seq: u8, target_z_ned: f32, time_boot_ms: u32) -> ([u8; 280], usize) {
    let mask = position_target_typemask::VX_IGNORE
        | position_target_typemask::VY_IGNORE
        | position_target_typemask::VZ_IGNORE
        | position_target_typemask::AX_IGNORE
        | position_target_typemask::AY_IGNORE
        | position_target_typemask::AZ_IGNORE
        | position_target_typemask::YAW_RATE_IGNORE;
    let msg = MavMessage::SetPositionTargetLocalNed(SetPositionTargetLocalNed {
        time_boot_ms,
        target_system: 1,
        target_component: 1,
        coordinate_frame: 1,
        type_mask: mask,
        x: 0.0,
        y: 0.0,
        z: target_z_ned,
        yaw: 0.0,
        ..SetPositionTargetLocalNed::default()
    });
    let mut buf = [0_u8; 280];
    let len = serialize_mavlink(&msg, seq, 255, 190, &mut buf).expect("serialize setpoint");
    (buf, len)
}

fn encode_arm_frame(seq: u8) -> ([u8; 280], usize) {
    let msg = MavMessage::CommandLong(CommandLong {
        param1: 1.0,
        command: mav_cmd::COMPONENT_ARM_DISARM,
        target_system: 1,
        target_component: 1,
        ..CommandLong::default()
    });
    let mut buf = [0_u8; 280];
    let len = serialize_mavlink(&msg, seq, 255, 190, &mut buf).expect("serialize arm");
    (buf, len)
}

#[derive(Default)]
struct DecodedTelemetryCounts {
    heartbeat_active: usize,
    sys_status: usize,
    attitude: usize,
    local_pos: usize,
    global_pos: usize,
    gps_raw: usize,
    estimator_status: usize,
    aviate_estimator_status: usize,
    geomag: usize,
    arm_ack_accepted: usize,
}

fn drain_and_count_telemetry<C, M>(
    board: &mut DirectXilBoard<C, M>,
    counts: &mut DecodedTelemetryCounts,
) where
    C: aviate_core::control::VehicleController,
    M: aviate_core::mixer::Mixer,
{
    let mut buf = [0_u8; 4096];
    let n = board.pop_mavlink_tx(&mut buf);
    let mut cursor = 0_usize;
    while cursor < n {
        let parsed = parse_mavlink_frame(&buf[cursor..n]).expect("valid outbound MAVLink v2 frame");
        cursor += parsed.consumed;
        match parsed.message {
            MavMessage::Heartbeat(hb) => {
                assert_eq!(hb.autopilot, MavAutopilot::Aviate as u8);
                assert_eq!(hb.mav_type, MavType::Quadrotor as u8);
                if hb.system_status == MavState::Active as u8
                    && (hb.base_mode & MavModeFlag::SAFETY_ARMED.0) != 0
                {
                    counts.heartbeat_active += 1;
                }
            }
            MavMessage::SysStatus(_) => counts.sys_status += 1,
            MavMessage::AttitudeQuaternion(_) => counts.attitude += 1,
            MavMessage::LocalPositionNed(_) => counts.local_pos += 1,
            MavMessage::GlobalPositionInt(_) => counts.global_pos += 1,
            MavMessage::GpsRawInt(_) => counts.gps_raw += 1,
            MavMessage::EstimatorStatus(_) => counts.estimator_status += 1,
            MavMessage::AviateEstimatorStatus(_) => counts.aviate_estimator_status += 1,
            MavMessage::AviateGeomagneticReference(_) => counts.geomag += 1,
            MavMessage::CommandAck(ack)
                if ack.command == mav_cmd::COMPONENT_ARM_DISARM
                    && ack.result == mav_result::ACCEPTED =>
            {
                // The arm frame came from system 255, component 190.
                assert_eq!((ack.target_system, ack.target_component), (255, 190));
                counts.arm_ack_accepted += 1;
            }
            _ => {}
        }
    }
}

#[test]
fn x500_boot_converge_arm_hover_hold_and_mavlink_wire_parity() {
    let kernel = build_x500_kernel().expect("build X500 kernel");
    let cfg = test_config(DirectNoiseTier::Off, 42);
    let mut board = DirectXilBoard::new(kernel, cfg).expect("create DirectXilBoard");
    let mut plant = QuadX500Plant::new_on_pad(cfg.origin);
    let mut counts = DecodedTelemetryCounts::default();

    let dt_us = 2_500_u64;
    let dt_s = 0.0025_f32;
    let mut step = 0_u64;

    while !board.is_ready() {
        assert!(step < 500, "kernel failed to reach Ready within 500 steps");
        let cmd = board.step_truth(&plant.truth(step * dt_us, 0, step));
        assert!(!cmd.armed);
        assert_eq!(cmd.outputs, [0.0; 16]);
        drain_and_count_telemetry(&mut board, &mut counts);
        step += 1;
    }

    let (sp_buf, sp_len) = encode_position_hold_frame(1, -5.0, (step * dt_us / 1_000) as u32);
    let (arm_buf, arm_len) = encode_arm_frame(2);
    assert_eq!(board.push_mavlink_rx(&sp_buf[..11]), 11);
    assert_eq!(board.push_mavlink_rx(&sp_buf[11..sp_len]), sp_len - 11);
    assert_eq!(board.push_mavlink_rx(&arm_buf[..7]), 7);
    assert_eq!(board.push_mavlink_rx(&arm_buf[7..arm_len]), arm_len - 7);

    let mut mav_seq = 3_u8;
    for k in 0..3_200_u64 {
        let time_us = step * dt_us;
        if k > 0 && k % 40 == 0 {
            let (buf, len) = encode_position_hold_frame(mav_seq, -5.0, (time_us / 1_000) as u32);
            mav_seq = mav_seq.wrapping_add(1);
            assert_eq!(board.push_mavlink_rx(&buf[..len]), len);
        }
        let cmd = board.step_truth(&plant.truth(time_us, 0, step));
        assert!(cmd.armed, "vehicle must stay armed during hover climb");
        plant.step(&cmd, dt_s);
        drain_and_count_telemetry(&mut board, &mut counts);
        step += 1;
    }

    assert!(board.is_armed());
    assert!(
        (plant.pos_ned[2] - (-5.0)).abs() < 0.25,
        "expected NED Z near -5.0 m, got {}",
        plant.pos_ned[2]
    );
    assert!(
        plant.vel_ned[2].abs() < 0.15,
        "expected vertical velocity settled near 0, got {}",
        plant.vel_ned[2]
    );
    assert_eq!(counts.arm_ack_accepted, 1);
    assert!(counts.heartbeat_active >= 7);
    assert!(counts.sys_status >= 14);
    assert!(counts.attitude >= 140);
    assert!(counts.local_pos >= 70);
    assert!(counts.global_pos >= 70);
    assert!(counts.gps_raw >= 70);
    assert!(counts.estimator_status >= 140);
    assert_eq!(counts.estimator_status, counts.aviate_estimator_status);
    assert!(counts.geomag >= 7);
}

#[test]
fn world_reset_generation_and_reset_with_kernel_disarm_and_reconverge() {
    let kernel = build_x500_kernel().expect("build X500 kernel");
    let cfg = test_config(DirectNoiseTier::Tactical, 7);
    let mut board = DirectXilBoard::new(kernel, cfg).expect("create board");
    let mut plant = QuadX500Plant::new_on_pad(cfg.origin);

    let dt_us = 2_500_u64;
    let mut step = 0_u64;
    while !board.is_ready() {
        let _ = board.step_truth(&plant.truth(step * dt_us, 0, step));
        step += 1;
    }

    let hold = Command {
        mode: ControlMode::PositionHold,
        setpoint: Setpoint {
            position: Some([Meters(0.0), Meters(0.0), Meters(-3.0)]),
            ..Setpoint::default()
        },
        config_mode_request: None,
        sensor_overrides: None,
        sequence: 1,
        source: CommandSource::Gcs,
    };
    board.send_command(SystemCommand::FlightControl(hold.clone()));
    board.send_command(SystemCommand::Arm);

    for _ in 0..200 {
        let cmd = board.step_truth(&plant.truth(step * dt_us, 0, step));
        assert!(cmd.armed);
        plant.step(&cmd, 0.0025);
        step += 1;
    }
    assert!(board.is_armed());

    plant = QuadX500Plant::new_on_pad(cfg.origin);
    let reset_cmd = board.step_truth(&plant.truth(0, 1, 0));
    assert!(!board.is_armed(), "world reset must disarm immediately");
    assert!(!reset_cmd.armed);
    assert_eq!(reset_cmd.outputs, [0.0; 16]);

    let mut step_gen1 = 1_u64;
    while !board.is_ready() {
        assert!(step_gen1 < 500, "failed to re-converge in generation 1");
        let _ = board.step_truth(&plant.truth(step_gen1 * dt_us, 1, step_gen1));
        step_gen1 += 1;
    }
    board.send_command(SystemCommand::FlightControl(hold.clone()));
    board.send_command(SystemCommand::Arm);
    let rearmed = board.step_truth(&plant.truth(step_gen1 * dt_us, 1, step_gen1));
    assert!(board.is_armed());
    assert!(rearmed.armed);

    board.reset_with_kernel(build_x500_kernel().expect("fresh X500 kernel"));
    assert!(!board.is_armed());
    assert!(!board.is_ready());
    let mut step_gen2 = 0_u64;
    while !board.is_ready() {
        assert!(step_gen2 < 500);
        let _ = board.step_truth(&plant.truth(step_gen2 * dt_us, 2, step_gen2));
        step_gen2 += 1;
    }
    board.send_command(SystemCommand::FlightControl(hold));
    board.send_command(SystemCommand::Arm);
    let after_swap = board.step_truth(&plant.truth(step_gen2 * dt_us, 2, step_gen2));
    assert!(after_swap.armed);
}

fn acks_in(
    board: &mut DirectXilBoard<
        impl aviate_core::control::VehicleController,
        impl aviate_core::mixer::Mixer,
    >,
) -> Vec<(u16, u8, u8, u8)> {
    let mut buf = [0_u8; 4096];
    let n = board.pop_mavlink_tx(&mut buf);
    let mut acks = Vec::new();
    let mut cursor = 0_usize;
    while cursor < n {
        let parsed = parse_mavlink_frame(&buf[cursor..n]).expect("valid outbound frame");
        cursor += parsed.consumed;
        if let MavMessage::CommandAck(ack) = parsed.message {
            acks.push((
                ack.command,
                ack.result,
                ack.target_system,
                ack.target_component,
            ));
        }
    }
    acks
}

#[test]
fn command_ack_goes_back_to_the_sender_of_the_command() {
    let cfg = test_config(DirectNoiseTier::Off, 5);
    let mut board =
        DirectXilBoard::new(build_x500_kernel().expect("build X500 kernel"), cfg).expect("board");
    let plant = QuadX500Plant::new_on_pad(cfg.origin);
    let command_from = |system: u8, component: u8, command: u16| {
        let msg = MavMessage::CommandLong(CommandLong {
            param1: 1.0,
            command,
            target_system: 1,
            target_component: 1,
            ..CommandLong::default()
        });
        let mut buf = [0_u8; 280];
        let len = serialize_mavlink(&msg, 0, system, component, &mut buf).expect("serialize");
        (buf, len)
    };

    // Two commanders in one step: an arm request, which the board
    // refuses before it is ready, and a command it does not support.
    let (arm, arm_len) = command_from(42, 7, mav_cmd::COMPONENT_ARM_DISARM);
    const UNSUPPORTED_COMMAND: u16 = 31_000;
    let (other, other_len) = command_from(200, 3, UNSUPPORTED_COMMAND);
    assert_eq!(board.push_mavlink_rx(&arm[..arm_len]), arm_len);
    assert_eq!(board.push_mavlink_rx(&other[..other_len]), other_len);
    let _ = board.step_truth(&plant.truth(0, 0, 0));
    let _ = board.step_truth(&plant.truth(2_500, 0, 1));

    let acks = acks_in(&mut board);
    let arm_ack = acks
        .iter()
        .find(|ack| ack.0 == mav_cmd::COMPONENT_ARM_DISARM)
        .expect("arm acknowledgement");
    assert_ne!(arm_ack.1, mav_result::ACCEPTED, "the board is not ready");
    assert_eq!((arm_ack.2, arm_ack.3), (42, 7));
    let other_ack = acks
        .iter()
        .find(|ack| ack.0 == UNSUPPORTED_COMMAND)
        .expect("acknowledgement of the unsupported command");
    assert_eq!(other_ack.1, mav_result::UNSUPPORTED);
    assert_eq!((other_ack.2, other_ack.3), (200, 3));

    // A typed command has no sender on the link: its acknowledgement
    // goes to the ground-station system, all components.
    board.send_command(aviate_hal_io::SystemCommand::Arm);
    let _ = board.step_truth(&plant.truth(5_000, 0, 2));
    let acks = acks_in(&mut board);
    assert_eq!(acks.len(), 1);
    assert_eq!((acks[0].2, acks[0].3), (255, 0));
}

#[test]
fn direct_board_demotes_ready_on_high_throttle_and_disarms_hal_on_critical_fault() {
    use aviate_core::types::NormalizedThrust;

    let origin = test_origin();
    let plant = QuadX500Plant::new_on_pad(origin);
    let kernel = build_x500_kernel().expect("build X500 kernel");
    let mut board = DirectXilBoard::new(kernel, test_config(DirectNoiseTier::Off, 0))
        .expect("create DirectXilBoard");

    let mut t_us = 0_u64;
    for i in 0..400 {
        let truth = plant.truth(t_us, 0, i);
        let _ = board.step_truth(&truth);
        t_us += 2_500;
        if board.is_ready() {
            break;
        }
    }
    assert!(board.is_ready());

    // Sending a full-throttle command while Ready must demote Ready -> PreArm
    // and refuse the subsequent Arm command.
    board.send_command(SystemCommand::FlightControl(Command {
        mode: ControlMode::Attitude,
        setpoint: Setpoint {
            collective_thrust: NormalizedThrust(0.9),
            ..Default::default()
        },
        config_mode_request: None,
        sensor_overrides: None,
        sequence: 1,
        source: CommandSource::Pilot,
    }));
    board.send_command(SystemCommand::Arm);
    let _ = board.step_truth(&plant.truth(t_us, 0, 401));
    assert!(!board.is_armed(), "high throttle must block arming");

    // Return throttle to low and re-converge to arm.
    board.send_command(SystemCommand::FlightControl(Command {
        mode: ControlMode::Attitude,
        setpoint: Setpoint {
            collective_thrust: NormalizedThrust(0.0),
            ..Default::default()
        },
        config_mode_request: None,
        sensor_overrides: None,
        sequence: 2,
        source: CommandSource::Pilot,
    }));
    t_us += 2_500;
    let _ = board.step_truth(&plant.truth(t_us, 0, 402));
    t_us += 2_500;
    let _ = board.step_truth(&plant.truth(t_us, 0, 403));
    assert!(board.is_ready());
    board.send_command(SystemCommand::Arm);
    t_us += 2_500;
    let cmd = board.step_truth(&plant.truth(t_us, 0, 404));
    assert!(cmd.armed && board.is_armed());

    // Inject a critical numeric fault directly into the kernel state: the next
    // step must disarm the DirectXilBoard actuator output cleanly.
    board
        .kernel_mut()
        .state
        .faults
        .insert(aviate_core::fault::FaultFlags::NUMERIC_ERROR);
    t_us += 2_500;
    let post_fault = board.step_truth(&plant.truth(t_us, 0, 405));
    assert!(!board.is_armed());
    assert!(!post_fault.armed);
    assert_eq!(post_fault.outputs, [0.0; 16]);
}
