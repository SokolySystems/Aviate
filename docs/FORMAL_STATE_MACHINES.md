# Discovered State Machines and Formal Verification Results

This document records all explicit and implicit state machines discovered in the Aviate repository.
It also lists the defects found by TLA+ model checking and the fixes applied in this change.

## Inventory of State Machines (19 Total)

1. **Kernel Initialization Lifecycle (`InitState`)**: Defined in `aviate-core/src/kernel_types/init_state.rs`, `aviate-core/src/kernel_logic.rs`, and `aviate-core/src/kernel_logic/lifecycle.rs`. Manages `PowerOn -> ConfigLoading -> SensorInit -> EstimatorConverging -> PreArm <-> Ready -> Armed -> Disarmed -> PreArm` and `Fault`.
2. **Control Law Escalation (`ControlLawV1` and `TerminalCause`)**: Defined in `aviate-core/src/kernel_logic/degradation.rs` and `aviate-core/src/kernel_update.rs`. Escalates `Primary -> Alternate -> Direct -> Backup` and releases recoverable `CommandLoss` descents.
3. **In-Flight Degradation Monitor (`InFlightStatus` and `TimingStats`)**: Defined in `aviate-core/src/checks/in_flight.rs` and `aviate-core/src/kernel_update.rs`. Tracks validity flags, link timeouts, and consecutive deadline violations.
4. **Flight Phase Latch (`FlightPhaseState`)**: Defined in `aviate-core/src/flight_phase.rs`. Latches `OnGround <-> Airborne` with datum capture and touchdown debouncing.
5. **Configuration Mode Transitions (`ConfigMode` and `TransitionStatus`)**: Defined in `aviate-core/src/kernel_logic.rs` and `aviate-core/src/checks/transition.rs`. Gates mode switches between airframe configurations.
6. **Mode-Entry Gate and Effective Control Topology**: Defined in `aviate-core/src/control/mode_gate.rs`, `aviate-core/src/control/multirotor/step.rs`, and `aviate-core/src/control/fixed_wing/runtime_state.rs`. Gates outer-loop selection against estimator validity, underspeed latches, and pressure-hold latches.
7. **Actuator Sanitizer Fallback and Aging (`ActuatorFallbackState`)**: Defined in `aviate-core/src/mixer/sanitizer_impl.rs`. Holds per-group `last_good` values, fallback age counters, and consecutive fallback limits.
8. **EKF Lifecycle and Aiding Validity (`EkfState`)**: Defined in `aviate-core/src/ekf/`. Tracks filter initialization, quaternion faults, baro datum latches, and sensor aiding ages.
9. **Cross-Channel Lockstep Agreement (`ChannelSnapshot`)**: Defined in `aviate-core/src/kernel/snapshot.rs`. Validates configuration hashes, algorithm identity hashes, and canonical state agreement.
10. **FlightRunner Scheduler and Link Health (`FlightRunner`, `RunnerHealth`)**: Defined in `aviate-runtime/src/runner.rs`. Tracks bounded catch-up steps and command timeout health.
11. **Shared Command Ingress (`CommandIngress`)**: Defined in `aviate-runtime/src/command_ingress.rs`. Separates retained `Setpoint` freshness from one-shot `Discrete` events.
12. **SITL Composite Runtime (`SitlRunner`)**: Defined in `aviate-runtime/src/sim/step.rs`, `aviate-runtime/src/sim/sync.rs`, and `aviate-runtime/src/sim/lifecycle.rs`. Manages EKF initialization latches, `SensorCache`, `GeomagneticContext`, and world generation resets.
13. **Direct XIL Board Stepper (`DirectXilBoard`)**: Defined in `aviate-hal/xil/direct/src/board/step.rs`. Synchronizes host truth samples, endpoint states, and world resets.
14. **Security Command Gateway (`CommandGateway`)**: Defined in `aviate-security/src/gateway.rs` and `aviate-security/src/gateway/source_policy.rs`. Authenticates principals, computes clock bounds, and mints `VerificationReceipt` values.
15. **Anti-Replay Window (`AntiReplayWindow`)**: Defined in `aviate-security/src/anti_replay.rs`. Tracks per-principal monotonic counters and reboot freshness floors.
16. **Signature Authenticator (`SignedAuth`)**: Defined in `aviate-security/src/auth.rs` and `aviate-security/src/admission/`. Validates MAVLink 2 `sha256_48` signatures via HAL crypto traits.
17. **MAVLink Command Frame Parser and `TelemetryQueue`**: Defined in `aviate-link/src/mavlink/command.rs`, `aviate-link/src/command.rs`, and `aviate-link/src/queue.rs`. Parses arm/disarm/terminate frames and manages fixed ring buffers.
18. **Simulator Session Lifecycle (`SimulatorLifecycle`, `XPlaneSessionState`, `Fake*`)**: Defined in `aviate-hal/xil/src/backend.rs`, `aviate-hal/xil/src/sitl_io/command_link.rs`, `aviate-hal/io/src/fake.rs`, `aviate-boards/sitl-xplane/`, and `aviate-boards/sitl-jsbsim/`. Tracks session states (`Stopped`, `Resetting`, `Converging`, `Ready`) and injected sensor faults.
19. **Bootloader Flag Sequence (`BootFlags`)**: Defined in `aviate-boot-core/src/lib.rs`. Evaluates `crash_detected` and `want_bootloader` before application validation and DFU entry.

## Defects Found by TLA+ Verification and Fixed

1. **Stale `InitState::Ready` Allowed Arming with Failed Pre-Arm Checks**: `AviateKernelImpl::arm` now calls `check_arm_preconditions` to verify non-fault `PreArmFlags` and estimator usability, and demotes `Ready -> PreArm` on failure. Runtime step loops in `SitlRunner`, `DirectXilBoard`, and `MicoAirBoard` now call `init_step` while `!is_armed()`.
2. **Degradation Severity Masking and Monotonicity Loss**: `InFlightStatus::get_degradation_trigger` and `evaluate_in_flight_degradations` now evaluate all active triggers in strict severity order (`Backup > Direct > Alternate`). `TerminalCause::CommandLossFromAlternate` preserves prior `Alternate` degradations after command recovery. `handle_degradation` upgrades `CommandLoss` to `Commanded` when `LandRequested` arrives during command loss.
3. **`disarm` and `terminate` Bypassed `InitState::Fault` and Early Init States**: `end_flight_period` now transitions to `InitState::Disarmed` only from `Armed`, `Ready`, `PreArm`, or `Disarmed`.
4. **Cross-Flight and Post-Fault State Leakage**: `arm`, `end_flight_period`, and `reset_from_fault` now clear `flight_phase`, `actuator_state`, `fallback`, `timing_stats.consecutive_violations`, `checks.transition`, and `mode`.
5. **Unchecked `ENUM_INVALID`, `ModeEntryDecision::Refused`, `Sanitizer` Critical Failures, and Deadlocked `ConfigMode`**: `FaultFlags::ENUM_INVALID` is now in `CRITICAL_FAULTS` and triggers `check_critical_faults()`. `kernel_update.rs` forces safe output on `ModeEntryDecision::Refused`, handles `sanitize_report` failures, and `request_config_mode` rejects `ConfigMode::Transition` and `ConfigMode::Degraded`.
6. **Boot-Time `RunnerHealth::link_ok` and Catch-Up Off-By-One**: `RunnerHealth::update_link_status` now requires `ever_received`. `FlightRunner::run` samples time after `MAX_CATCH_UP` steps before incrementing `overrun_count`.
7. **Armed Triad Desync and Stale Retained Setpoints**: `SitlRunner` and `DirectXilBoard` now disarm HAL and transport when `kernel.update` enters `Fault`. `SitlRunner` clears `CommandIngress` on disarm or terminate.
8. **Gateway Clock Anchor Lockout, Mutation on Reject, and Epoch Revival**: `CommandGateway` now uses pure read-only `local_counter_at` and `plausible_ceiling` calculations with explicit `anchor_us`, and adds `begin_authority_epoch_at` to reject stale pre-recovery frames. `SignedAuth` now rejects short crypto outputs and keys under 16 bytes.
9. **MAVLink Force-Disarm Downgrade, Legacy `NaN` Disarm, Bounds, and Queue Guards**: `parse_system_command` maps `FORCE_ARM_DISARM_MAGIC` to `SystemCommand::EmergencyTerminate`. `MavlinkCommandLink` rejects `NaN` parameters and validates frame lengths. `SignatureMeta::signed_message` checks `raw_frame_len <= raw_frame.len()`. `TelemetryQueue::new` checks `N > 0` and `FRAME_SIZE <= u16::MAX` at compile time.
10. **HAL, Simulator, and Bootloader Stuck States**: `Fake*::data_ready` advances finite `SensorFault::Dropout` cycles so sensors recover under `BoardHal`. `SitlIO` protects `EmergencyTerminate` from later `Arm` or `Disarm` overwrites. `XPlaneBoard::begin_reset` validates and requests the bridge reset before setting `SimulatorLifecycle::Resetting`. `FlightLoop` checks `board.is_armed()` before auto-arming and records `truth_forwarded` after send success. `boot_sequence` clears both `crash_detected` and `want_bootloader` before crash blink delays.

## Separately Tracked Follow-Up Work

The audit found two additional items that require separate change sets due to repository certification and hardware-target constraints:

1. **`NaN` Setpoints in `SimpleEnvelopeProtector::constrain` (`aviate-core/src/control/envelope.rs`)**: Editing `aviate-core/src/control/` requires `ALGORITHM_ID` adjudication across all four vehicle controllers.
2. **STM32H743 RTC Backup Register Layout (`aviate-chips/stm32h743`, `aviate-boards/micoair-h743-v2/src/panic.rs`)**: Aligning backup register slots between panic handlers and `RtcCrashBackend` requires embedded ARM target testing.
