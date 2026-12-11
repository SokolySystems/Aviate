//! In-process `SimulatorBackend` driving `SitlRunner` directly over `X500Plant`.

use std::time::Duration;

use aviate_app_sitl_gazebo_x500_kernel::build_x500_kernel;
use aviate_app_sitl_jsbsim_x500::x500_controls;
use aviate_core::control::multirotor::MultirotorController;
use aviate_core::hal::{ActuatorHal, SystemHal};
use aviate_core::mixer::QuadXMixerX500;
use aviate_core::InitState;
use aviate_hal_io::{BoardHal, FakeActuator, FakeBaro, FakeGnss, FakeImu, FakeMag};
use aviate_hal_xil::synthesis::{
    apply_packet_noise, GeoOrigin, MeasuredKinematics, NoiseRng, NoiseTier, StepSynthesizer,
    TruthSample,
};
use aviate_hal_xil::{
    BackendStatus, DirectiveOutcome, DirectiveReceipt, FaultAck, FaultCommand, FaultController,
    FaultSensors, FrameEvent, ResetGeneration, SimActuatorCmd, SimulatorBackend,
    SimulatorDirective, SimulatorDirectiveKind, SimulatorError, SimulatorFrame, SimulatorLifecycle,
    SimulatorOperation, SitlConfig, SitlIO, VehicleState,
};
use aviate_runtime::telemetry::GeodeticOrigin;
use aviate_runtime::SitlRunner;
use world_core::{DecimalYear, GeodeticPosition, LocalTangentPlane};

use crate::fdm::FdmTruth;
use crate::x500_plant::X500Plant;

/// In-process lockstep X500 JSBSim backend for mission verification.
pub struct DirectJsbsimBackend {
    origin: GeoOrigin,
    epoch: DecimalYear,
    noise: NoiseTier,
    instance: u8,
    plane: LocalTangentPlane,
    plant: X500Plant,
    synthesizer: StepSynthesizer,
    runner: Option<SitlRunner<MultirotorController, QuadXMixerX500>>,
    noise_rng: NoiseRng,
    generation: ResetGeneration,
    step_index: u64,
    time_us: u64,
    lifecycle: SimulatorLifecycle,
    vehicle: VehicleState,
    last_cmd: SimActuatorCmd,
    connected: bool,
}

impl DirectJsbsimBackend {
    /// Creates an unstarted backend bound to `instance` at `origin`.
    pub fn new(
        instance: u8,
        origin: GeoOrigin,
        epoch: DecimalYear,
    ) -> Result<Self, SimulatorError> {
        let plane = origin
            .plane()
            .map_err(|e| conn_err("world origin", e.to_string()))?;
        let plant = X500Plant::spawn(origin.position)
            .map_err(|e| conn_err("jsbsim x500 spawn", e.to_string()))?;
        let synthesizer = StepSynthesizer::new(origin, epoch)
            .map_err(|e| conn_err("synthesizer", e.to_string()))?;
        let runner = build_runner(instance, origin)?;
        let mut backend = Self {
            origin,
            epoch,
            noise: NoiseTier::Off,
            instance,
            plane,
            plant,
            synthesizer,
            runner: Some(runner),
            noise_rng: NoiseRng::new(u64::from(instance)),
            generation: ResetGeneration::INITIAL,
            step_index: 0,
            time_us: 0,
            lifecycle: SimulatorLifecycle::Stopped,
            vehicle: VehicleState::default(),
            last_cmd: SimActuatorCmd::default(),
            connected: false,
        };
        let initial = backend
            .plant
            .truth()
            .map_err(|e| conn_err("initial truth", e.to_string()))?;
        if let Some((sample, vs)) =
            to_truth_and_vehicle(&initial, &backend.plane, backend.generation.get(), 0)
        {
            backend.time_us = sample.time_us;
            backend.vehicle = vs;
        }
        Ok(backend)
    }

    fn is_armed(&self) -> bool {
        self.runner
            .as_ref()
            .is_some_and(|r| r.kernel.state.init_state == InitState::Armed)
    }

    fn runner_mut(&mut self) -> &mut SitlRunner<MultirotorController, QuadXMixerX500> {
        #[allow(clippy::expect_used)]
        self.runner.as_mut().expect("runner always present")
    }

    fn step_once(&mut self) -> Result<(), SimulatorError> {
        let armed = self.is_armed();
        let active = !matches!(
            self.lifecycle,
            SimulatorLifecycle::Stopped | SimulatorLifecycle::Resetting
        );
        let motors = if armed && active {
            [
                self.last_cmd.outputs[0],
                self.last_cmd.outputs[1],
                self.last_cmd.outputs[2],
                self.last_cmd.outputs[3],
            ]
        } else {
            [0.0; 4]
        };
        let truth =
            self.plant
                .step(motors, armed && active)
                .map_err(|_| SimulatorError::BridgeLost {
                    generation: self.generation,
                    last_step: self.step_index,
                })?;
        self.step_index = self.step_index.wrapping_add(1);
        let Some((sample, vs)) =
            to_truth_and_vehicle(&truth, &self.plane, self.generation.get(), self.step_index)
        else {
            return Err(SimulatorError::BridgeLost {
                generation: self.generation,
                last_step: self.step_index,
            });
        };
        self.time_us = sample.time_us;
        self.vehicle = vs;
        if active {
            if let Some(mut packet) = self.synthesizer.next(&sample) {
                apply_packet_noise(&mut packet.packet, self.noise, &mut self.noise_rng);
                let cmd = {
                    let runner = self.runner_mut();
                    runner.transport_mut().feed_sensor_packet(&packet.packet);
                    runner.step_sim(packet.delta_us)
                };
                self.last_cmd = x500_controls(&cmd, self.is_armed());
            }
        } else {
            self.last_cmd = SimActuatorCmd::default();
        }
        self.observe_health();
        Ok(())
    }

    fn observe_health(&mut self) {
        let ready = self.runner.as_ref().is_some_and(|r| r.kernel.is_ready());
        match self.lifecycle {
            SimulatorLifecycle::Converging if ready => self.lifecycle = SimulatorLifecycle::Ready,
            SimulatorLifecycle::Ready if !ready && !self.is_armed() => {
                self.lifecycle = SimulatorLifecycle::Converging;
            }
            _ => {}
        }
    }

    fn reset_world(&mut self) -> Result<(), SimulatorError> {
        if let Some(mut runner) = self.runner.take() {
            runner.kernel.terminate();
            runner.board_hal.disarm();
            runner.transport.set_armed(false);
            drop(runner);
        }
        self.last_cmd = SimActuatorCmd::default();
        self.generation = self.generation.next();
        self.plant =
            X500Plant::spawn(self.origin.position).map_err(|e| SimulatorError::ResetFailed {
                generation: self.generation,
                detail: e.to_string(),
            })?;
        self.synthesizer = StepSynthesizer::new(self.origin, self.epoch).map_err(|e| {
            SimulatorError::ResetFailed {
                generation: self.generation,
                detail: e.to_string(),
            }
        })?;
        self.runner = Some(build_runner(self.instance, self.origin)?);
        self.noise_rng = NoiseRng::new(u64::from(self.instance));
        self.step_index = 0;
        self.time_us = 0;
        self.lifecycle = SimulatorLifecycle::Converging;
        let initial = self
            .plant
            .truth()
            .map_err(|e| SimulatorError::ResetFailed {
                generation: self.generation,
                detail: e.to_string(),
            })?;
        if let Some((sample, vs)) =
            to_truth_and_vehicle(&initial, &self.plane, self.generation.get(), 0)
        {
            self.time_us = sample.time_us;
            self.vehicle = vs;
        }
        Ok(())
    }

    fn receipt(
        &self,
        directive: &SimulatorDirective,
        outcome: DirectiveOutcome,
    ) -> DirectiveReceipt {
        DirectiveReceipt {
            id: directive.id,
            generation: self.generation,
            step: self.step_index,
            simulation_time: Duration::from_micros(self.time_us),
            outcome,
        }
    }

    fn require_ready(&self) -> Result<(), SimulatorError> {
        if self.lifecycle == SimulatorLifecycle::Ready {
            Ok(())
        } else {
            Err(SimulatorError::ReadinessFailed {
                generation: self.generation,
                detail: format!("the session is {:?}, not ready", self.lifecycle),
            })
        }
    }
}

impl SimulatorBackend for DirectJsbsimBackend {
    fn name(&self) -> &str {
        "jsbsim-direct"
    }

    fn connect(
        &mut self,
        instance: u8,
        _timeout: Duration,
    ) -> Result<BackendStatus, SimulatorError> {
        if instance != self.instance {
            return Err(SimulatorError::ConnectionFailed {
                backend: self.name().to_owned(),
                detail: format!("instance {instance} does not match {}", self.instance),
            });
        }
        self.connected = true;
        Ok(self.status())
    }

    fn status(&self) -> BackendStatus {
        BackendStatus {
            generation: self.generation,
            lifecycle: self.lifecycle,
            step: self.step_index,
            simulation_time: Duration::from_micros(self.time_us),
            armed: self.is_armed(),
        }
    }

    fn execute(
        &mut self,
        directive: SimulatorDirective,
        _timeout: Duration,
    ) -> Result<DirectiveReceipt, SimulatorError> {
        if directive.generation != self.generation {
            return Err(SimulatorError::StaleGeneration {
                expected: self.generation,
                received: directive.generation,
            });
        }
        match &directive.kind {
            SimulatorDirectiveKind::Start => {
                if self.lifecycle == SimulatorLifecycle::Stopped {
                    self.lifecycle = SimulatorLifecycle::Converging;
                    self.observe_health();
                }
                Ok(self.receipt(&directive, DirectiveOutcome::Started))
            }
            SimulatorDirectiveKind::Stop => {
                let runner = self.runner_mut();
                runner.kernel.terminate();
                runner.board_hal.disarm();
                runner.transport.set_armed(false);
                self.lifecycle = SimulatorLifecycle::Stopped;
                Ok(self.receipt(&directive, DirectiveOutcome::Stopped))
            }
            SimulatorDirectiveKind::Reset => {
                self.reset_world()?;
                Ok(self.receipt(&directive, DirectiveOutcome::ResetAccepted))
            }
            SimulatorDirectiveKind::CheckArmReadiness => {
                self.require_ready()?;
                if self.is_armed() {
                    return Err(SimulatorError::ReadinessFailed {
                        generation: self.generation,
                        detail: "already armed".to_owned(),
                    });
                }
                if !self.runner_mut().kernel.state.faults.is_empty() {
                    return Err(SimulatorError::ReadinessFailed {
                        generation: self.generation,
                        detail: "faults active".to_owned(),
                    });
                }
                Ok(self.receipt(&directive, DirectiveOutcome::ArmReady))
            }
            SimulatorDirectiveKind::Arm => {
                self.require_ready()?;
                let gen = self.generation;
                let runner = self.runner_mut();
                runner
                    .kernel
                    .arm()
                    .map_err(|e| SimulatorError::ArmRefused {
                        generation: gen,
                        detail: format!("{e:?}"),
                    })?;
                runner.board_hal.arm();
                runner.transport.set_armed(true);
                Ok(self.receipt(&directive, DirectiveOutcome::Armed))
            }
            SimulatorDirectiveKind::Setpoint(command) => {
                self.require_ready()?;
                let runner = self.runner_mut();
                runner.kernel.state.checks.pre_arm.update_throttle(
                    command.setpoint.collective_thrust
                        < aviate_core::kernel_types::THROTTLE_LOW_MAX_COLLECTIVE,
                );
                let now_ticks = runner.transport.now().ticks;
                runner.ingress.receive(
                    aviate_hal_io::SystemCommand::FlightControl(command.clone()),
                    now_ticks,
                );
                Ok(self.receipt(&directive, DirectiveOutcome::SetpointAccepted))
            }
            SimulatorDirectiveKind::Disarm => {
                let runner = self.runner_mut();
                runner
                    .kernel
                    .disarm()
                    .map_err(|e| SimulatorError::NotAvailable {
                        operation: SimulatorOperation::Disarm,
                        detail: format!("{e:?}"),
                    })?;
                runner.board_hal.disarm();
                runner.transport.set_armed(false);
                Ok(self.receipt(&directive, DirectiveOutcome::Disarmed))
            }
        }
    }

    fn next_frame(&mut self, _timeout: Duration) -> Result<FrameEvent, SimulatorError> {
        if matches!(
            self.lifecycle,
            SimulatorLifecycle::Stopped | SimulatorLifecycle::Resetting
        ) {
            return Err(SimulatorError::InvalidLifecycle {
                operation: SimulatorOperation::NextFrame,
                lifecycle: self.lifecycle,
            });
        }
        self.step_once()?;
        let status = self.status();
        Ok(FrameEvent::Frame(SimulatorFrame {
            generation: status.generation,
            step: status.step,
            simulation_time: status.simulation_time,
            lifecycle: status.lifecycle,
            vehicle: self.vehicle.clone(),
            armed: status.armed,
        }))
    }

    fn instance(&self) -> u8 {
        self.instance
    }

    fn apply_fault(&mut self, command: &FaultCommand) -> Option<FaultAck> {
        let (imu, baro, mag, gnss) = self.runner_mut().board_hal.sensors_mut();
        Some(FaultController::apply(
            command,
            &mut FaultSensors {
                imu,
                baro,
                mag,
                gnss,
            },
        ))
    }
}

fn conn_err(ctx: &str, detail: String) -> SimulatorError {
    SimulatorError::ConnectionFailed {
        backend: "jsbsim-direct".to_owned(),
        detail: format!("{ctx}: {detail}"),
    }
}

fn build_runner(
    instance: u8,
    origin: GeoOrigin,
) -> Result<SitlRunner<MultirotorController, QuadXMixerX500>, SimulatorError> {
    let kernel = build_x500_kernel().map_err(|e| conn_err("X500 kernel", format!("{e:?}")))?;
    let transport = SitlIO::new(SitlConfig::for_instance(instance))
        .map_err(|e| conn_err("XIL socket", e.to_string()))?;
    let board_hal = BoardHal::new(
        FakeImu::new(),
        FakeBaro::new(),
        FakeMag::new(),
        FakeGnss::new(),
        aviate_runtime::sim::SitlTime::new(),
        FakeActuator::new(),
    );
    let mut runner = SitlRunner::new(transport, board_hal, kernel);
    runner.set_geodetic_origin(GeodeticOrigin {
        latitude_deg: origin.position.latitude_deg,
        longitude_deg: origin.position.longitude_deg,
        altitude_msl_m: origin.position.ellipsoidal_height_m as f32,
    });
    Ok(runner)
}

fn to_truth_and_vehicle(
    truth: &FdmTruth,
    plane: &LocalTangentPlane,
    generation: u32,
    step: u64,
) -> Option<(TruthSample, VehicleState)> {
    let pos = GeodeticPosition::wgs84(truth.latitude_deg, truth.longitude_deg, truth.altitude_m);
    let ned = plane.to_ned(pos).ok()?;
    let time_us = (truth.time_s * 1e6).round().max(0.0) as u64;
    let position_ned_m = [ned.north_m as f32, ned.east_m as f32, ned.down_m as f32];
    let velocity_ned_mps = truth.velocity_ned_mps.map(|v| v as f32);
    let body_rates_rps = truth.rates_frd_rps.map(|v| v as f32);
    let specific_force_body_mps2 = truth.specific_force_frd_mps2.map(|v| v as f32);
    let sample = TruthSample {
        time_us,
        reset_generation: generation,
        step,
        position_ned_m,
        attitude: truth.attitude_wxyz,
        measured: Some(MeasuredKinematics {
            velocity_ned_mps,
            body_rates_rps,
            specific_force_body_mps2,
        }),
    };
    let vs = VehicleState {
        position: position_ned_m,
        velocity: velocity_ned_mps,
        orientation: truth.attitude_wxyz,
        angular_velocity: body_rates_rps,
        valid: true,
    };
    Some((sample, vs))
}
