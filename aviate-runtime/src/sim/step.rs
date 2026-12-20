//! The `SitlRunner::step()` per-cycle method.
//!
//! Extracted from `sim.rs` to keep that file under the 500-line cap.
//! Just an `impl SitlRunner` block split across files — no re-exports
//! (sidesteps rustc's coverage phantom-DA issue documented on the
//! control.rs split).

use log::{info, warn};

use super::{init_state_to_mav_state, AllowArm, ArmAuthorizer, SitlRunner};
use crate::telemetry::TelemetrySnapshot;

use aviate_core::hal::{ActuatorHal, SensorHal, SystemHal};
use aviate_core::math::Vector3;
use aviate_core::mixer::ActuatorCmd;
use aviate_core::sensor::SensorHealth;
use aviate_core::time::TimeDelta;
use aviate_core::types::{Meters, MetersPerSecond, Seconds};
use aviate_core::ChannelId;
use aviate_hal_io::{CommandHal, CommandOutcome, SystemCommand};
use aviate_hal_xil::SimActuatorCmd;

impl<C, M> SitlRunner<C, M>
where
    C: aviate_core::control::VehicleController,
    M: aviate_core::mixer::Mixer,
{
    /// Step the flight controller (extracted from GazeboSitlBoard::step)
    ///
    /// This is the ~165 lines of stepping logic that was duplicated across SITL boards.
    ///
    /// ## Steps:
    /// 1. Poll transport for incoming messages
    /// 2. Feed fake sensors with HIL data (via BoardHal accessors)
    /// 3. Read sensors via BoardHal's SensorHal implementation
    /// 4. Calculate dt from IMU timestamps
    /// 5. Cache sensor readings for EKF init
    /// 6. Receive commands via transport
    /// 7. Initialize EKF once we have sensor data (one-time)
    /// 8. Run kernel initialization state machine
    /// 9. Step kernel with sensor data and commands
    /// 10. Write actuator outputs via BoardHal
    /// 11. Forward actuator commands to simulator
    /// 12. Kick watchdog
    pub fn step(&mut self) -> ActuatorCmd {
        self.step_with_arm_authorizer(&AllowArm)
    }

    /// Step once for one simulator step that advanced simulation time
    /// by `sim_delta_us`.
    ///
    /// The kernel dt is then simulation time, not host time. A
    /// simulator that runs slower or faster than real time otherwise
    /// gives the estimator a dt that does not agree with the motion in
    /// the sensor data, and the error grows with the real-time factor.
    pub fn step_sim(&mut self, sim_delta_us: u64) -> ActuatorCmd {
        self.step_clocked(&AllowArm, Some(sim_delta_us))
    }

    /// Feed each buffered sensor section that the sample actually carried.
    ///
    /// A section the sample left out keeps the driver's current reading, so a
    /// partial sample cannot present a substitute value as a fresh reading.
    fn feed_buffered_sensors(&mut self) {
        let Some(sensor_data) = self.transport.take_sensor_data() else {
            return;
        };
        if let Some(imu) = sensor_data.imu {
            self.board_hal.imu_mut().feed(imu);
        }
        if let Some(baro) = sensor_data.baro {
            self.board_hal.baro_mut().feed(baro);
        }
        if let Some(mag) = sensor_data.mag {
            self.board_hal.mag_mut().feed(mag);
        }
    }

    /// Step with a live authorization check for each inbound Arm command.
    pub fn step_with_arm_authorizer<A>(&mut self, authorizer: &A) -> ActuatorCmd
    where
        A: ArmAuthorizer,
    {
        self.step_clocked(authorizer, None)
    }

    /// The kernel cycle period: the simulator's step when the caller
    /// supplies one, else the host-time gap between IMU samples.
    fn cycle_delta(&mut self, sim_delta_us: Option<u64>) -> TimeDelta {
        let mut delta_us = 1000u64;
        if let Some(imu) = self.board_hal.read_imu() {
            let current_time = imu.timestamp.ticks;
            if let Some(last) = self.last_imu_time {
                delta_us = current_time.saturating_sub(last);
            }
            self.last_imu_time = Some(current_time);
            self.sensor_cache.imu = Some(imu);
        }
        if let Some(sim_delta_us) = sim_delta_us {
            delta_us = sim_delta_us;
        }
        TimeDelta {
            dt_sec: Seconds(((delta_us as f32) * 1e-6).clamp(0.0001, 0.1)),
            tick_delta: delta_us,
        }
    }

    fn step_clocked<A>(&mut self, authorizer: &A, sim_delta_us: Option<u64>) -> ActuatorCmd
    where
        A: ArmAuthorizer,
    {
        // 0. A sample from a reset world starts a new power cycle.
        self.adopt_generation_change();

        // 1. Poll transport for incoming messages
        self.transport.poll();
        self.adopt_generation_change();

        // 1b. Poll the fault command listener (if bound). Inbound
        //     `FaultCommand`s are applied to the fake sensors here,
        //     BEFORE we feed them new HIL data — so a NaN-inject
        //     command takes effect on the very next sensor read,
        //     not the one after.
        if let Some(ref mut fault_ctrl) = self.fault_ctrl {
            let (imu, baro, mag, gnss) = self.board_hal.sensors_mut();
            let mut sensors = aviate_hal_xil::FaultSensors {
                imu,
                baro,
                mag,
                gnss,
            };
            fault_ctrl.poll(&mut sensors);
        }

        // 2. Feed fake sensors with HIL data (via BoardHal accessors)
        //    This is the key integration point - same pattern as real HW feeding real sensors
        self.feed_buffered_sensors();

        if let Some(gps_data) = self.transport.take_gps_data() {
            self.geomagnetic.observe_fix(&gps_data.gnss);
            self.geodetic.last_fix = Some(gps_data.gnss);
            self.board_hal.gnss_mut().feed(gps_data.gnss);
        }

        // 3. Read sensors via BoardHal's SensorHal implementation
        //    This is the SAME code path that real hardware uses!
        let time_delta = self.cycle_delta(sim_delta_us);

        if let Some(gnss) = self.board_hal.read_gnss() {
            self.sensor_cache.gnss = Some(gnss);
        }

        if let Some(baro) = self.board_hal.read_baro() {
            self.sensor_cache.baro = Some(baro);
        }

        if let Some(mag) = self.board_hal.read_mag() {
            self.sensor_cache.mag = Some(mag);
        }

        // 4. Receive commands via transport, routed through the same
        // ingress state machine the hardware runner uses (#133).
        // Discrete Arm/Disarm fire exactly once and never refresh the
        // setpoint age; an armed vehicle with no commander is
        // command-stale by definition — the CommandLoss terminal
        // engages (safe: zero-collective on the ground) and releases
        // on the first real setpoint per LLR-FLT-209. The old "anchor
        // freshness on arm" hack was exactly the #133 defect.
        for _ in 0..4 {
            let Some(received) = self.transport.recv_command_with_provenance() else {
                break;
            };
            let sys_cmd = received.command;
            let now_ticks = self.transport.now().ticks;
            if let SystemCommand::FlightControl(cmd) = &sys_cmd {
                self.last_command_provenance = received.provenance;
                self.kernel
                    .state
                    .checks
                    .pre_arm
                    // Throttle-low gate: commanded collective below 1 % of maximum
                    // thrust (force domain).
                    .update_throttle(
                        cmd.setpoint.collective_thrust
                            < aviate_core::kernel_types::THROTTLE_LOW_MAX_COLLECTIVE,
                    );
            }
            let outcome = self.enact_discrete(&sys_cmd, authorizer);
            if let Some(outcome) = outcome {
                // The link answers the operator; the log is for the
                // maintainer. Both, not either.
                self.transport.report_outcome(&sys_cmd, outcome);
            }
            self.ingress.receive(sys_cmd, now_ticks);
        }

        // Deliberately NO telemetry re-targeting here: the stream's
        // endpoint is fixed at `init_telemetry` from config. Learning
        // the commander's address governs command ACKs and heartbeat
        // replies inside SitlIO only — re-pointing the estimate
        // stream at whichever peer commanded last silently starves
        // the configured consumer (a GCS watching 14550 goes dark
        // the moment a test harness sends one command).

        // 5. Initialize EKF once we have sensor data.
        //
        // Seed the attitude estimate from the first IMU sample via
        // a TRIAD-style closed form: the gravity vector points
        // straight down in NED, so the IMU's specific-force vector
        // (which points up against gravity at rest) tells us the
        // body's tilt directly. Yaw is unobservable from accel
        // alone — leave it at zero and let the mag update refine
        // it. Initializing close to the truth avoids the cold-start
        // attitude transient that otherwise wrestles with the
        // closed-loop controller during takeoff and saturates
        // motors against an EKF that lags reality.
        let imu_ok = self
            .sensor_cache
            .imu
            .as_ref()
            .is_some_and(|s| s.valid && s.health == SensorHealth::Good);
        let mag_ok = self
            .sensor_cache
            .mag
            .as_ref()
            .is_some_and(|s| s.valid && s.health == SensorHealth::Good);
        if (!self.ekf_initialized || !self.kernel.state.estimator.initialized) && imu_ok && mag_ok {
            info!("Initializing EKF with sensor data");
            let init_quat = {
                let imu = self
                    .sensor_cache
                    .imu
                    .as_ref()
                    .map(|s| s.value)
                    .unwrap_or_default();
                let mag = self
                    .sensor_cache
                    .mag
                    .as_ref()
                    .map(|s| s.value)
                    .unwrap_or_default();
                super::sync::triad_init_quat(
                    [imu.accel[0].0, imu.accel[1].0, imu.accel[2].0],
                    [mag.field_ut[0].0, mag.field_ut[1].0, mag.field_ut[2].0],
                    self.geomagnetic.declination(),
                )
            };
            self.kernel.state.estimator.init(
                Vector3::new(Meters(0.0), Meters(0.0), Meters(0.0)),
                Vector3::new(
                    MetersPerSecond(0.0),
                    MetersPerSecond(0.0),
                    MetersPerSecond(0.0),
                ),
                init_quat,
            );
            self.ekf_initialized = true;
        }

        // 6. Run init state machine whenever not armed (including Ready so
        //    pre-arm loss demotes Ready -> PreArm, without mutating while Armed).
        let mut sensors = self.sensor_cache.to_sensor_set();
        sensors.geomagnetic = self.geomagnetic.reference();
        if !self.is_armed() {
            let ts = self.transport.now();
            let prev_state = self.kernel.state.init_state;
            self.kernel.init_step(&sensors, ts);

            // Log state transitions and update MAVLink system status
            if self.kernel.state.init_state != prev_state {
                info!(
                    "Init state: {:?} -> {:?}",
                    prev_state, self.kernel.state.init_state
                );
                // Update MAVLink system_status based on init state
                let mav_state = init_state_to_mav_state(self.kernel.state.init_state);
                self.transport.set_system_status(mav_state);
            }
        }

        // 7. Step kernel.
        //
        // Setpoint age comes from the shared ingress: only a
        // FlightControl receive refreshes it; u32::MAX before the
        // first so a fresh boot is command-stale (failsafe posture).
        let now_ticks = self.transport.now().ticks;
        let command_age_ms = self.ingress.setpoint_age_ms(now_ticks);
        let flight_cmd: aviate_core::control::Command = match self.ingress.setpoint() {
            Some(aviate_hal_io::SystemCommand::FlightControl(c)) => c.clone(),
            _ => crate::sim::default_command(),
        };
        let state_before_update = self.kernel.state.init_state;
        let result = self.kernel.update(
            ChannelId(0),
            time_delta,
            &sensors,
            &flight_cmd,
            command_age_ms,
            &aviate_core::mixer::ActuatorState::default(),
            None,
        );
        self.sync_post_update_state(state_before_update);
        self.last_effective_command = result.effective_command.clone();
        self.last_controller_observation = result.controller_observation;
        let actuator_cmd = result.actuator.clone();

        // 8. Write outputs via BoardHal (ActuatorHal implementation)
        //    This writes to FakeActuator, same path as real hardware
        self.board_hal.write(&actuator_cmd);

        // 9. Forward actuator command to simulator
        //    Take command from FakeActuator and set for backend to retrieve
        if let Some(raw_cmd) = self.board_hal.actuator_mut().take_cmd() {
            let sim_cmd = SimActuatorCmd {
                timestamp_us: self.transport.now_us(),
                outputs: raw_cmd.outputs,
                count: raw_cmd.count,
                armed: self.is_armed(),
            };
            self.transport.set_actuator_cmd(sim_cmd);
        }

        // 10. Update telemetry snapshot (HIGH-DAL: trivial field copies only)
        self.iteration = self.iteration.wrapping_add(1);
        // Telemetry's time_boot_ms means what MAVLink says it means:
        // milliseconds since THIS flight controller booted. The
        // simulation clock is the wrong stamp here — a HIL bridge's
        // clock runs continuously across FC restarts, so a restarted
        // process would resume mid-clock and no consumer could ever
        // see the reboot (a reset latch keyed on a fresh source epoch
        // then never clears).
        let time_ms = u32::try_from(self.process_start.elapsed().as_millis()).unwrap_or(u32::MAX);
        if let Some(ref mut telem) = self.telemetry {
            let baro = self.sensor_cache.baro.as_ref().map(|sample| sample.value);
            let snapshot = TelemetrySnapshot {
                time_ms,
                iteration: self.iteration,
                status: result.status,
                state: result.estimate,
                baro_pressure_pa: baro.and_then(|baro| baro.air.static_pressure).map(|p| p.0),
                baro_temperature_c: baro
                    .and_then(|baro| baro.air.temperature)
                    .map_or(0.0, |t| t.0),
                geomagnetic: sensors.geomagnetic,
                geodetic_origin: self.geodetic.origin,
                gnss_fix: self.geodetic.last_fix,
            };
            telem.update_state(snapshot); // Just copies, easy to audit
        }

        // 11. Format + queue + send telemetry (LOW-DAL: MAVLink formatting, I/O)
        if let Some(ref mut telem) = self.telemetry {
            telem.tick_and_flush(); // All MAVLink work happens here
        }

        // 12. Watchdog
        self.transport.kick_watchdog();

        actuator_cmd
    }

    /// Enact a discrete lifecycle command and report what happened.
    ///
    /// Returns `None` for commands that carry no discrete outcome (a
    /// flight setpoint is not accepted or refused, it is simply the
    /// latest one). Every other arm returns a `Some`, so the link always
    /// has something to answer with — the silence this replaces was the
    /// operator-visible defect, not the refusal itself.
    fn enact_discrete<A>(
        &mut self,
        sys_cmd: &SystemCommand,
        authorizer: &A,
    ) -> Option<CommandOutcome>
    where
        A: ArmAuthorizer,
    {
        match sys_cmd {
            SystemCommand::Arm => Some(self.enact_arm(authorizer)),
            SystemCommand::Disarm => Some(self.enact_disarm()),
            SystemCommand::EmergencyTerminate => {
                warn!("Emergency terminate: cutting outputs");
                self.kernel.terminate();
                self.board_hal.disarm();
                self.transport.set_armed(false);
                self.transport
                    .set_system_status(init_state_to_mav_state(self.kernel.state.init_state));
                self.ingress.clear();
                self.last_command_provenance = None;
                Some(CommandOutcome::Accepted)
            }
            SystemCommand::FlightControl(_) => None,
        }
    }

    fn enact_arm<A>(&mut self, authorizer: &A) -> CommandOutcome
    where
        A: ArmAuthorizer,
    {
        info!("Arm command (state={:?})", self.kernel.state.init_state);
        if let Err(error) = authorizer.authorize_arm() {
            let missing = self.kernel.state.checks.pre_arm.missing();
            warn!("Arming authorization refused: {error:?}");
            return CommandOutcome::ArmRejected { error, missing };
        }
        match self.kernel.arm() {
            Ok(()) => {
                info!("Armed successfully");
                // Only arm HAL and transport if kernel arm succeeded
                self.board_hal.arm();
                self.transport.set_armed(true);
                self.transport
                    .set_system_status(init_state_to_mav_state(self.kernel.state.init_state));
                CommandOutcome::Accepted
            }
            Err(error) => {
                let missing = self.kernel.state.checks.pre_arm.missing();
                warn!(
                    "Arming refused: {:?}; missing pre-arm: {:?}; faults: {:?}",
                    error, missing, self.kernel.state.faults
                );
                CommandOutcome::ArmRejected { error, missing }
            }
        }
    }

    fn enact_disarm(&mut self) -> CommandOutcome {
        match self.kernel.disarm() {
            Ok(()) => {
                info!("Disarm command");
                // Disarm through BoardHal and notify transport
                self.board_hal.disarm();
                self.transport.set_armed(false);
                self.transport
                    .set_system_status(init_state_to_mav_state(self.kernel.state.init_state));
                self.ingress.clear();
                self.last_command_provenance = None;
                CommandOutcome::Accepted
            }
            Err(error) => {
                // Nothing is touched on refusal: the aircraft keeps
                // flying on the control law it already had.
                warn!("Disarm refused: {:?}", error);
                CommandOutcome::DisarmRejected(error)
            }
        }
    }
}

#[cfg(test)]
mod tests;
