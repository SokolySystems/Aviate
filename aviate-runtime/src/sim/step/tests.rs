//! Arm-authorization and sensor-presence state-transition tests.

#![allow(clippy::expect_used)]

use aviate_core::control::multirotor::MultirotorController;
use aviate_core::ekf::Ekf;
use aviate_core::hal::{ActuatorHal as _, SensorHal as _};
use aviate_core::kernel::builder::AviateKernelBuilder;
use aviate_core::mixer::{QuadXMixer, Sanitizer};
use aviate_core::time::{TimeSource, Timestamp};
use aviate_core::ArmError;
use aviate_hal_io::{
    BoardHal, CommandOutcome, FakeActuator, FakeBaro, FakeGnss, FakeImu, FakeMag, SystemCommand,
};
use aviate_hal_xil::{
    SimBaroData, SimImuData, SimMagData, SimSensorPacket, SitlIO, XilConfig, XilNetConfig,
};

use super::super::{ArmAuthorizer, SitlRunner, SitlTime};

struct RejectArm;

impl ArmAuthorizer for RejectArm {
    fn authorize_arm(&self) -> Result<(), ArmError> {
        Err(ArmError::NotReady)
    }
}

fn timestamp() -> Timestamp {
    Timestamp {
        ticks: 0,
        source: TimeSource::Internal,
    }
}

fn runner() -> SitlRunner<MultirotorController, QuadXMixer> {
    let kernel = AviateKernelBuilder::new()
        .estimator(Ekf::default())
        .controller(MultirotorController::default())
        .mixer(QuadXMixer {
            timestamp_source: timestamp,
        })
        .sanitizer(Sanitizer)
        .build()
        .expect("valid test kernel");
    let transport = SitlIO::new(XilConfig::for_instance_with_net(
        0,
        XilNetConfig {
            base_port: 0,
            stride: 16,
        },
    ))
    .expect("ephemeral SITL transport");
    let board_hal = BoardHal::new(
        FakeImu::new(),
        FakeBaro::new(),
        FakeMag::new(),
        FakeGnss::new(),
        SitlTime::new(),
        FakeActuator::new(),
    );
    SitlRunner::new(transport, board_hal, kernel)
}

#[test]
fn inbound_arm_rejection_changes_no_arm_state() {
    let mut runner = runner();
    let kernel_state = runner.kernel.state.init_state;
    assert!(!runner.board_hal.is_armed());
    assert!(!runner.transport.is_armed());

    let outcome = runner.enact_discrete(&SystemCommand::Arm, &RejectArm);

    assert!(matches!(
        outcome,
        Some(CommandOutcome::ArmRejected {
            error: ArmError::NotReady,
            ..
        })
    ));
    assert_eq!(runner.kernel.state.init_state, kernel_state);
    assert!(!runner.board_hal.is_armed());
    assert!(!runner.transport.is_armed());
}

fn imu_sample() -> SimImuData {
    SimImuData {
        accel: [0.0, 0.0, -9.81],
        gyro: [0.0, 0.0, 0.0],
        temperature: None,
    }
}

#[test]
fn a_sample_without_a_pressure_lane_presents_no_pressure_reading() {
    let mut runner = runner();
    runner.transport.feed_sensor_packet(
        &SimSensorPacket::new(1)
            .with_imu(imu_sample())
            .with_baro(SimBaroData {
                pressure_pa: 100_000.0,
                differential_pressure_pa: None,
                pressure_altitude_m: None,
                temperature_c: 20.0,
            })
            .with_mag(SimMagData {
                field_ut: [20.0, 0.0, 45.0],
            }),
    );
    runner.feed_buffered_sensors();
    let complete = runner.board_hal.read_baro().expect("fed pressure reading");
    assert_eq!(
        complete
            .value
            .air
            .static_pressure
            .expect("static pressure")
            .0,
        100_000.0
    );
    assert_eq!(
        runner
            .board_hal
            .read_mag()
            .expect("fed magnetic reading")
            .value
            .field_ut[0]
            .0,
        20.0
    );

    runner
        .transport
        .feed_sensor_packet(&SimSensorPacket::new(2).with_imu(imu_sample()));
    runner.feed_buffered_sensors();

    assert!(
        runner.board_hal.read_baro().is_none(),
        "an absent pressure lane must present no reading, not a zero-pascal substitute"
    );
    assert!(
        runner.board_hal.read_mag().is_none(),
        "an absent magnetic lane must present no reading, not a zero-field substitute"
    );
    assert!(
        runner.board_hal.read_imu().is_some(),
        "the lane the sample carried must still reach the flight controller"
    );
}

fn still_sample(t_us: u64) -> SimSensorPacket {
    SimSensorPacket::new(t_us)
        .with_imu(imu_sample())
        .with_mag(SimMagData {
            field_ut: [20.0, 0.0, 45.0],
        })
}

/// A simulator that runs slower or faster than real time must still
/// give the kernel a cycle period equal to the simulation step, not
/// the host time between two calls.
#[test]
fn a_sim_clocked_step_runs_the_kernel_on_the_simulation_period() {
    let mut runner = runner();
    for (t_us, delta_us) in [(1_000, 1_000), (3_500, 2_500), (4_500, 1_000)] {
        runner.transport.feed_sensor_packet(&still_sample(t_us));
        runner.step_sim(delta_us);
        assert_eq!(
            u64::from(runner.kernel.state.timing_stats.last_cycle_us),
            delta_us,
            "the kernel period at t={t_us} us must be the simulation step"
        );
    }
}

#[test]
fn sitl_runner_demotes_ready_on_high_throttle_and_syncs_fault_and_disarm() {
    use aviate_core::control::{Command, CommandSource, ControlMode, Setpoint};
    use aviate_core::fault::FaultFlags;
    use aviate_core::types::NormalizedThrust;
    use aviate_core::InitState;
    use aviate_link::mavlink::MavState;

    let mut runner = runner();
    runner
        .board_hal
        .gnss_mut()
        .feed(aviate_hal_io::RawGnssReading {
            fix: aviate_hal_io::GnssFix::ThreeD,
            satellites: 10,
            h_acc: 1.0,
            v_acc: 1.5,
            ..Default::default()
        });
    let full_sample = |t_us| {
        still_sample(t_us).with_baro(SimBaroData {
            pressure_pa: 101_325.0,
            differential_pressure_pa: None,
            pressure_altitude_m: None,
            temperature_c: 20.0,
        })
    };
    let sample = full_sample(1_000);
    runner.kernel.state.checks.pre_arm.update_throttle(true);
    for step in 1..=150u64 {
        runner
            .transport
            .feed_sensor_packet(&full_sample(step * 2_500));
        runner.step_sim(2_500);
    }
    assert!(runner.kernel.is_ready());

    // Simulate a high-throttle check loss while Ready: step_sim still runs
    // init_step because !is_armed(), demoting Ready -> PreArm.
    runner.kernel.state.checks.pre_arm.update_throttle(false);
    runner
        .transport
        .feed_sensor_packet(&full_sample(151 * 2_500));
    runner.step_sim(2_500);
    assert_eq!(runner.kernel.state.init_state, InitState::PreArm);

    // Recover Ready, arm cleanly with retained setpoint, then inject a
    // critical numeric fault during update(): board_hal and transport must
    // disarm immediately and system_status must reach Critical.
    runner.kernel.state.checks.pre_arm.update_throttle(true);
    for step in 152..=155u64 {
        runner
            .transport
            .feed_sensor_packet(&full_sample(step * 2_500));
        runner.step_sim(2_500);
    }
    assert!(runner.kernel.is_ready());

    let cmd = SystemCommand::FlightControl(Command {
        mode: ControlMode::Attitude,
        setpoint: Setpoint {
            collective_thrust: NormalizedThrust(0.0),
            ..Default::default()
        },
        config_mode_request: None,
        sensor_overrides: None,
        sequence: 1,
        source: CommandSource::Pilot,
    });
    runner.ingress.receive(cmd, 155 * 2_500);
    let _ = runner.enact_discrete(&SystemCommand::Arm, &super::AllowArm);
    assert!(runner.is_armed());
    assert!(runner.board_hal.is_armed());
    assert!(runner.transport.is_armed());
    assert_eq!(runner.transport.system_status(), MavState::Active as u8);

    // Clear retained setpoint on disarm/terminate.
    let _ = runner.enact_discrete(&SystemCommand::Disarm, &super::AllowArm);
    assert!(runner.ingress.setpoint().is_none());

    // Re-converge after disarm, re-arm, and inject critical fault in kernel.update().
    for step in 156..=265u64 {
        runner
            .transport
            .feed_sensor_packet(&full_sample(step * 2_500));
        runner.step_sim(2_500);
    }
    assert!(runner.kernel.is_ready());
    let _ = runner.enact_discrete(&SystemCommand::Arm, &super::AllowArm);
    assert!(runner.is_armed());
    runner.kernel.state.faults.insert(FaultFlags::NUMERIC_ERROR);
    runner.transport.feed_sensor_packet(&sample);
    runner.step_sim(2_500);
    assert_eq!(runner.kernel.state.init_state, InitState::Fault);
    assert!(!runner.board_hal.is_armed());
    assert!(!runner.transport.is_armed());
    assert_eq!(runner.transport.system_status(), MavState::Critical as u8);
}
