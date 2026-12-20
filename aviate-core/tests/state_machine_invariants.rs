//! Regression tests covering every safety invariant verified in
//! `formal/tla/AviateKernelLifecycle.tla`.

#![allow(clippy::expect_used, clippy::panic, clippy::unwrap_used)]

use aviate_core::checks::{DegradationReason, InFlightFlags, PreArmFlags};
use aviate_core::control::multirotor::MultirotorController;
use aviate_core::control::{
    Command, CommandSource, ConfigMode, ControlLawV1, ControlMode, ModeEntryDecision, Setpoint,
};
use aviate_core::ekf::{Ekf, Estimator};
use aviate_core::fault::FaultFlags;
use aviate_core::flight_phase::FlightPhase;
use aviate_core::kernel_types::{
    ArmError, InitState, TerminalCause, TransitionError, TIMING_VIOLATION_THRESHOLD,
};
use aviate_core::math::{Quaternion, Vector3};
use aviate_core::mixer::{
    ActuatorCmd, ActuatorSanitizer, ActuatorState, ModeConfig, QuadXMixer, SanitizeReport,
    Sanitizer,
};
use aviate_core::sensor::{
    AirData, BaroData, GnssData, GnssFix, GnssHealth, ImuData, MagData, SensorHealth,
    SensorReading, SensorSet,
};
use aviate_core::state::EstimateQuality;
use aviate_core::time::{TimeDelta, TimeSource, Timestamp};
use aviate_core::types::{
    Celsius, Meters, MetersPerSecond, MetersPerSecondSquared, Microtesla, Normalized,
    NormalizedThrust, Pascals, RadiansPerSecond, Seconds,
};
use aviate_core::ChannelId;

type TestKernel = aviate_core::DefaultAviateKernel<MultirotorController, QuadXMixer>;

fn ts(ticks: u64) -> Timestamp {
    Timestamp {
        ticks,
        source: TimeSource::Internal,
    }
}

fn dt() -> TimeDelta {
    TimeDelta {
        dt_sec: Seconds(0.0025),
        tick_delta: 2500,
    }
}

fn valid_sensors() -> SensorSet {
    let t = ts(0);
    SensorSet {
        imus: [
            SensorReading {
                value: ImuData {
                    accel: [
                        MetersPerSecondSquared(0.0),
                        MetersPerSecondSquared(0.0),
                        MetersPerSecondSquared(-9.81),
                    ],
                    gyro: [
                        RadiansPerSecond(0.0),
                        RadiansPerSecond(0.0),
                        RadiansPerSecond(0.0),
                    ],
                },
                valid: true,
                source_id: 0,
                timestamp: t,
                health: SensorHealth::Good,
            },
            SensorReading::default(),
            SensorReading::default(),
        ],
        gnss: [
            SensorReading {
                value: GnssData {
                    position_ned: [Meters(0.0), Meters(0.0), Meters(0.0)],
                    velocity_ned: [
                        MetersPerSecond(0.0),
                        MetersPerSecond(0.0),
                        MetersPerSecond(0.0),
                    ],
                    fix: GnssFix::ThreeD,
                    health: GnssHealth::Good,
                },
                valid: true,
                source_id: 0,
                timestamp: t,
                health: SensorHealth::Good,
            },
            SensorReading::default(),
        ],
        mags: [
            SensorReading {
                value: MagData {
                    field_ut: [Microtesla(20.0), Microtesla(0.0), Microtesla(40.0)],
                },
                valid: true,
                source_id: 0,
                timestamp: t,
                health: SensorHealth::Good,
            },
            SensorReading::default(),
        ],
        baros: [
            SensorReading {
                value: BaroData {
                    altitude: Some(Meters(0.0)),
                    air: AirData {
                        static_pressure: Some(Pascals(101_325.0)),
                        dynamic_pressure: None,
                        total_pressure: None,
                        temperature: Some(Celsius(20.0)),
                        indicated_airspeed: None,
                        true_airspeed: None,
                    },
                },
                valid: true,
                source_id: 0,
                timestamp: t,
                health: SensorHealth::Good,
            },
            SensorReading::default(),
        ],
        airspeeds: [SensorReading::default(), SensorReading::default()],
        geometry: None,
        geomagnetic: None,
        actuator_authority: aviate_core::sensor::ActuatorAuthority::Available,
    }
}

fn make_kernel() -> TestKernel {
    let mut kernel = aviate_core::kernel::builder::AviateKernelBuilder::new()
        .estimator(Ekf::default())
        .controller(MultirotorController::default())
        .mixer(QuadXMixer {
            timestamp_source: || ts(0),
        })
        .sanitizer(Sanitizer)
        .pre_arm_required(
            PreArmFlags::IMU_HEALTHY
                | PreArmFlags::IMU_CONVERGED
                | PreArmFlags::EKF_CONVERGED
                | PreArmFlags::THROTTLE_LOW
                | PreArmFlags::CONFIG_VALID,
        )
        .mode_config(ModeConfig {
            mode: ConfigMode::Hover,
            groups: &[],
        })
        .build()
        .expect("default kernel builds");
    kernel.state.checks.pre_arm.update_throttle(true);
    kernel
}

fn seed_ekf(kernel: &mut TestKernel) {
    kernel.state.estimator.init(
        Vector3::new(Meters(0.0), Meters(0.0), Meters(0.0)),
        Vector3::new(
            MetersPerSecond(0.0),
            MetersPerSecond(0.0),
            MetersPerSecond(0.0),
        ),
        Quaternion::IDENTITY,
    );
}

fn reach_ready(kernel: &mut TestKernel) {
    seed_ekf(kernel);
    let sensors = valid_sensors();
    for i in 0..150 {
        kernel.init_step(&sensors, ts(i));
    }
    assert_eq!(kernel.state.init_state, InitState::Ready);
}

fn hover_cmd() -> Command {
    Command {
        mode: ControlMode::Attitude,
        setpoint: Setpoint {
            collective_thrust: NormalizedThrust(0.5),
            ..Default::default()
        },
        config_mode_request: None,
        sensor_overrides: None,
        sequence: 1,
        source: CommandSource::Pilot,
    }
}

#[test]
fn arm_refuses_unsatisfied_pre_arm_when_ready_stale_and_demotes() {
    let mut kernel = make_kernel();
    reach_ready(&mut kernel);

    // High throttle arrives while Ready (without calling init_step again).
    kernel.state.checks.pre_arm.update_throttle(false);
    assert_eq!(kernel.arm(), Err(ArmError::NotReady));
    assert_eq!(kernel.state.init_state, InitState::PreArm);

    // Re-converge with throttle low -> still refused if estimator is unusable.
    kernel.state.checks.pre_arm.update_throttle(true);
    reach_ready(&mut kernel);
    kernel.state.estimator.initialized = false;
    kernel.state.estimator.quat_fault = true;
    assert_eq!(
        kernel
            .pipeline()
            .estimator
            .estimate(&kernel.state.estimator)
            .quality,
        EstimateQuality::Unusable
    );
    assert_eq!(kernel.arm(), Err(ArmError::NotReady));
    assert_eq!(kernel.state.init_state, InitState::PreArm);
}

#[test]
fn fault_state_cannot_be_exited_via_disarm_or_terminate_or_bypass_init() {
    let mut kernel = make_kernel();
    // PowerOn cannot skip ConfigLoading/SensorInit via disarm/terminate.
    assert_eq!(kernel.state.init_state, InitState::PowerOn);
    kernel.disarm().expect("on ground");
    assert_eq!(kernel.state.init_state, InitState::PowerOn);
    kernel.terminate();
    assert_eq!(kernel.state.init_state, InitState::PowerOn);

    // Fault cannot be exited via disarm or terminate.
    reach_ready(&mut kernel);
    kernel.arm().expect("arm");
    kernel.state.faults.insert(FaultFlags::NUMERIC_ERROR);
    assert!(kernel.check_critical_faults());
    assert_eq!(kernel.state.init_state, InitState::Fault);
    assert_eq!(kernel.arm(), Err(ArmError::Faulted));

    // Even if faults were cleared externally without reset_from_fault, Fault blocks arming.
    kernel.state.faults = FaultFlags::empty();
    assert_eq!(kernel.arm(), Err(ArmError::InFaultState));
    kernel.disarm().expect("grounded");
    assert_eq!(kernel.state.init_state, InitState::Fault);
    kernel.terminate();
    assert_eq!(kernel.state.init_state, InitState::Fault);
}

#[test]
fn persistent_alternate_never_masks_direct_or_backup_and_preserves_monotonicity() {
    let mut kernel = make_kernel();
    reach_ready(&mut kernel);
    kernel.arm().expect("arm");

    // Require attitude + IMU + GPS + command recency.
    kernel.state.checks.in_flight.required = InFlightFlags::POSITION_FLIGHT;
    let sensors = valid_sensors();

    // 1. Trigger persistent timing violations + command timeout -> Direct MUST win.
    for _ in 0..TIMING_VIOLATION_THRESHOLD {
        kernel.report_timing_violation(true);
    }
    let r1 = kernel.update(
        ChannelId::PRIMARY,
        dt(),
        &sensors,
        &hover_cmd(),
        5_000, // stale > command_timeout_ms
        &ActuatorState::default(),
        None,
    );
    assert_eq!(r1.status.law, ControlLawV1::Direct);
    assert_eq!(
        kernel.state.terminal_cause,
        TerminalCause::CommandLossFromAlternate
    );
    assert!(kernel.state.faults.contains(FaultFlags::TIMING_PERSISTENT));

    // 2. Restore command recency -> MUST restore Alternate, NEVER Primary.
    kernel.report_timing_violation(false);
    let r2 = kernel.update(
        ChannelId::PRIMARY,
        dt(),
        &sensors,
        &hover_cmd(),
        0,
        &ActuatorState::default(),
        None,
    );
    assert_eq!(r2.status.law, ControlLawV1::Alternate);

    // 3. Attitude loss while timing violation is active -> Backup MUST win immediately.
    for _ in 0..TIMING_VIOLATION_THRESHOLD {
        kernel.report_timing_violation(true);
    }
    kernel.state.estimator.initialized = false; // clears ATTITUDE valid flag
    let r3 = kernel.update(
        ChannelId::PRIMARY,
        dt(),
        &sensors,
        &hover_cmd(),
        0,
        &ActuatorState::default(),
        None,
    );
    assert_eq!(r3.status.law, ControlLawV1::Backup);
}

#[test]
fn land_requested_during_command_loss_latches_commanded_and_never_cancels() {
    let mut kernel = make_kernel();
    reach_ready(&mut kernel);
    kernel.arm().expect("arm");

    let sensors = valid_sensors();
    let r1 = kernel.update(
        ChannelId::PRIMARY,
        dt(),
        &sensors,
        &hover_cmd(),
        5_000,
        &ActuatorState::default(),
        None,
    );
    assert_eq!(r1.status.law, ControlLawV1::Direct);
    assert_eq!(kernel.state.terminal_cause, TerminalCause::CommandLoss);

    // Explicit LandRequested arrives during recoverable CommandLoss descent.
    kernel.handle_degradation(DegradationReason::LandRequested, ts(10));
    assert_eq!(kernel.state.terminal_cause, TerminalCause::Commanded);

    // Restoring command recency MUST NOT cancel the commanded landing.
    let r2 = kernel.update(
        ChannelId::PRIMARY,
        dt(),
        &sensors,
        &hover_cmd(),
        0,
        &ActuatorState::default(),
        None,
    );
    assert_eq!(r2.status.law, ControlLawV1::Direct);
    assert_eq!(kernel.state.terminal_cause, TerminalCause::Commanded);
}

#[test]
fn flight_period_teardown_and_reset_from_fault_clear_transient_state() {
    let mut kernel = make_kernel();
    reach_ready(&mut kernel);
    kernel.arm().expect("arm");

    // Simulate active flight state: non-zero commanded outputs, consecutive timing violations,
    // airborne flight phase, non-hover mode, and fallback counters.
    kernel.state.actuator_state.commanded = [Normalized(0.7); 16];
    kernel.state.timing_stats.consecutive_violations = 5;
    kernel.state.fallback.consecutive_fallback[0] = 4;
    kernel.state.checks.transition.current = aviate_core::checks::TransitionFlags::all();
    kernel
        .request_config_mode(ConfigMode::Cruise)
        .expect("cruise");

    // Grounded disarm clears all transient flight state cleanly.
    kernel.disarm().expect("grounded disarm");
    assert_eq!(kernel.state.actuator_state.commanded, [Normalized(0.0); 16]);
    assert_eq!(kernel.state.timing_stats.consecutive_violations, 0);
    assert_eq!(kernel.state.fallback.consecutive_fallback[0], 0);
    assert_eq!(kernel.state.mode, ConfigMode::Hover);
    assert!(kernel.state.checks.transition.current.is_empty());

    // Simulate critical fault while airborne, then recover via reset_from_fault.
    reach_ready(&mut kernel);
    kernel.arm().expect("re-arm");
    kernel.state.estimator.pos.z = Meters(-20.0);
    kernel.state.flight_phase.begin_flight_period(
        &kernel
            .pipeline()
            .estimator
            .estimate(&kernel.state.estimator),
    );
    kernel.state.flight_phase.update(
        &kernel
            .pipeline()
            .estimator
            .estimate(&kernel.state.estimator),
        true,
        Seconds(0.1),
        &Default::default(),
    );
    kernel.state.actuator_state.commanded = [Normalized(0.8); 16];
    kernel.state.timing_stats.consecutive_violations = 3;
    kernel.state.faults.insert(FaultFlags::NUMERIC_ERROR);
    assert!(kernel.check_critical_faults());
    kernel.state.faults = FaultFlags::empty();
    kernel.state.checks.pre_arm.update_throttle(true);
    kernel
        .state
        .checks
        .pre_arm
        .current
        .insert(PreArmFlags::IMU_HEALTHY);
    kernel.reset_from_fault().expect("reset from fault");
    assert_eq!(kernel.state.flight_phase.phase(), FlightPhase::OnGround);
    assert_eq!(kernel.state.actuator_state.commanded, [Normalized(0.0); 16]);
    assert_eq!(kernel.state.timing_stats.consecutive_violations, 0);
    assert_eq!(kernel.state.mode, ConfigMode::Hover);
}

#[test]
fn request_config_mode_rejects_transition_and_degraded_pseudo_modes() {
    let mut kernel = make_kernel();
    reach_ready(&mut kernel);
    kernel.arm().expect("arm");
    kernel.state.checks.transition.current = aviate_core::checks::TransitionFlags::all();

    assert!(matches!(
        kernel.request_config_mode(ConfigMode::Transition),
        Err(TransitionError::ChecksFailed(_))
    ));
    assert_eq!(kernel.state.mode, ConfigMode::Hover);

    assert!(matches!(
        kernel.request_config_mode(ConfigMode::Degraded),
        Err(TransitionError::ChecksFailed(_))
    ));
    assert_eq!(kernel.state.mode, ConfigMode::Hover);

    assert_eq!(kernel.request_config_mode(ConfigMode::Cruise), Ok(()));
    assert_eq!(kernel.state.mode, ConfigMode::Cruise);
}

#[test]
fn mode_entry_refused_forces_safe_output_without_driving_controller() {
    let mut kernel = make_kernel();
    reach_ready(&mut kernel);
    kernel.arm().expect("arm");
    // Disable in-flight ATTITUDE requirement so AttitudeLost doesn't preempt step 6a,
    // then clear valid attitude so ModeEntryDecision evaluates to Refused.
    kernel.state.checks.in_flight.required = aviate_core::checks::InFlightFlags::empty();
    kernel.state.estimator.initialized = false;
    assert!(kernel
        .pipeline()
        .estimator
        .estimate(&kernel.state.estimator)
        .valid_flags
        .is_empty());

    let result = kernel.update(
        ChannelId::PRIMARY,
        dt(),
        &valid_sensors(),
        &hover_cmd(),
        0,
        &ActuatorState::default(),
        None,
    );
    assert!(matches!(
        result.status.mode_entry,
        ModeEntryDecision::Refused { .. }
    ));
    assert_eq!(result.actuator.outputs, kernel.cfg().safe_output);
    assert!(result.controller_observation.multirotor.is_none());
}

struct FailingSanitizer;

impl ActuatorSanitizer for FailingSanitizer {
    const ALGORITHM_ID: u64 = 0x5341_4E4D_4F43_4B00; // "SANMOCK\0" (registered [testing] ID)

    fn sanitize(
        &self,
        cmd: &mut ActuatorCmd,
        _mode_config: &ModeConfig,
        fallback: &mut aviate_core::mixer::ActuatorFallbackState,
    ) -> SanitizeReport {
        cmd.outputs = [Normalized(0.9); 16];
        fallback.consecutive_fallback[0] = 99;
        SanitizeReport {
            any_fallback: true,
            critical_failure: true,
            consecutive_fallback_limit_exceeded: true,
            ..Default::default()
        }
    }
}

#[test]
fn sanitizer_critical_failure_latches_fault_enters_backup_and_cuts_output() {
    let mut kernel = aviate_core::kernel::builder::AviateKernelBuilder::new()
        .estimator(Ekf::default())
        .controller(MultirotorController::default())
        .mixer(QuadXMixer {
            timestamp_source: || ts(0),
        })
        .sanitizer(FailingSanitizer)
        .pre_arm_required(
            PreArmFlags::IMU_HEALTHY
                | PreArmFlags::IMU_CONVERGED
                | PreArmFlags::EKF_CONVERGED
                | PreArmFlags::THROTTLE_LOW
                | PreArmFlags::CONFIG_VALID,
        )
        .mode_config(ModeConfig {
            mode: ConfigMode::Hover,
            groups: &[],
        })
        .build()
        .expect("kernel builds");
    kernel.state.checks.pre_arm.update_throttle(true);
    kernel.state.estimator.init(
        Vector3::new(Meters(0.0), Meters(0.0), Meters(0.0)),
        Vector3::new(
            MetersPerSecond(0.0),
            MetersPerSecond(0.0),
            MetersPerSecond(0.0),
        ),
        Quaternion::IDENTITY,
    );
    let sensors = valid_sensors();
    for i in 0..150 {
        kernel.init_step(&sensors, ts(i));
    }
    assert_eq!(kernel.state.init_state, InitState::Ready);
    kernel.arm().expect("arm");

    let result = kernel.update(
        ChannelId::PRIMARY,
        dt(),
        &sensors,
        &hover_cmd(),
        0,
        &ActuatorState::default(),
        None,
    );
    assert_eq!(kernel.state.init_state, InitState::Fault);
    assert_eq!(result.status.law, ControlLawV1::Backup);
    assert!(result.status.faults.contains(FaultFlags::ACTUATOR_NUMERIC));
    assert!(result.status.faults.contains(FaultFlags::ACTUATOR_FALLBACK));
    assert_eq!(result.actuator.outputs, kernel.cfg().safe_output);
}
