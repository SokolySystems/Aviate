# TLA+ Formal Verification Suite

This directory contains TLA+ specifications that model the critical state machines in Aviate.
A TLA+ specification uses mathematical states and transitions to describe system behavior.
TLC (the TLA+ model checker) explores every reachable state and checks each safety invariant and deadlock condition.

## Models and Configurations

Each model defines `Mode` as `"FIXED"` or `"BUGGY"`.
The `"FIXED"` configuration models the repaired logic.
The `"BUGGY"` configuration models the pre-fix baseline so TLC confirms each counterexample.

| Specification | Scope | Fixed Config | Buggy Config |
| --- | --- | --- | --- |
| [AviateKernelLifecycle.tla](AviateKernelLifecycle.tla) | Kernel lifecycle, degradation priority, terminal release, mode entry, and fault recovery | [AviateKernelLifecycle.cfg](AviateKernelLifecycle.cfg) | [AviateKernelLifecycle_Buggy.cfg](AviateKernelLifecycle_Buggy.cfg) |
| [AviateRuntimeIngress.tla](AviateRuntimeIngress.tla) | `RunnerHealth`, `CommandIngress`, `SitlRunner` armed sync, `FakeSensor` dropout, and `XPlaneSessionState` reset | [AviateRuntimeIngress.cfg](AviateRuntimeIngress.cfg) | [AviateRuntimeIngress_Buggy.cfg](AviateRuntimeIngress_Buggy.cfg) |
| [AviateSecurityGateway.tla](AviateSecurityGateway.tla) | `CommandGateway`, `AntiReplayWindow`, `TrustedCounter::Rtc`, `authority_epoch`, and `SignedAuth` | [AviateSecurityGateway.cfg](AviateSecurityGateway.cfg) | [AviateSecurityGateway_Buggy.cfg](AviateSecurityGateway_Buggy.cfg) |
| [AviateBootloader.tla](AviateBootloader.tla) | Persistent DFU and crash recovery flags in `boot_sequence` | [AviateBootloader.cfg](AviateBootloader.cfg) | [AviateBootloader_Buggy.cfg](AviateBootloader_Buggy.cfg) |

## Checked Safety Invariants

### Kernel Model (`AviateKernelLifecycle`)

- `InvNoArmWithUnsatisfiedPreArm`: `arm` does not enter `Armed` when a pre-arm condition is false.
- `InvFaultNeverExitedByDisarmOrTerminate`: `disarm` and `terminate` do not exit `InitState::Fault`.
- `InvInitSequenceNeverBypassed`: `disarm` and `terminate` do not skip initialization states to `InitState::Disarmed`.
- `InvControlLawMonotonic`: Release from `TerminalCause::CommandLoss` does not restore `ControlLawV1::Primary` after an `Alternate` fault latches.
- `InvCommandedLandNotCancelled`: Restored command recency does not cancel `DegradationReason::LandRequested`.
- `InvHighestSeverityDegradationWins`: Lower-severity `Alternate` faults do not mask `Backup` (`AttitudeLost`) or `Direct` (`CommandTimeout`).
- `InvEnumInvalidLatchesFault`: `FaultFlags::ENUM_INVALID` latches `InitState::Fault` and `ControlLawV1::Backup`.
- `InvNoControlOnRefusedMode`: `ModeEntryDecision::Refused` does not run the active controller.
- `InvCleanFlightBoundary`: A new armed flight starts with zeroed `actuator_state`, `fallback`, and `timing_stats.consecutive_violations`.
- `InvNoConfigModeDeadlock`: `request_config_mode` does not trap `ConfigMode` in `Transition` or `Degraded`.

### Runtime Model (`AviateRuntimeIngress`)

- `InvNoSpuriousBootLinkOk`: `RunnerHealth::link_ok` stays false before the first received command.
- `InvArmedTriadSynced`: `kernel.is_armed()`, `board_hal.is_armed()`, and `transport.is_armed()` stay equal.
- `InvMavStateSynced`: MAVLink `system_status` reflects `InitState::Armed` (`Active`) and `InitState::Fault` (`Critical`).
- `InvNoStaleSetpointAcrossFlights`: Disarming or terminating clears the retained setpoint before the next flight.
- `InvEmergencyTerminatePreserved`: Subsequent `Arm` or `Disarm` frames do not overwrite queued `SystemCommand::EmergencyTerminate`.
- `InvResetNeverWedged`: A failed `begin_reset` call does not leave `SimulatorLifecycle::Resetting` without a pending bridge reset.
- `InvDropoutProgresses`: `Fake*::data_ready` decrements finite `SensorFault::Dropout` counts so sensors recover.

### Security Model (`AviateSecurityGateway`)

- `InvNoMutationOnReject`: Rejected frames do not change gateway anchor state, replay slots, or high-water marks.
- `InvNoIdleRtcLockout`: Idle time before the first command under `TrustedCounter::Rtc` does not lock out synchronized peers.
- `InvNoStaleCommandAcrossEpoch`: A stale pre-recovery frame does not pass after `begin_authority_epoch_at`.
- `InvNoUnauthorizedSlotUse`: Unauthorized principals do not allocate replay slots.
- `InvForceDisarmNotDowngraded`: Signed `COMPONENT_ARM_DISARM` with `FORCE_ARM_DISARM_MAGIC` maps to `SystemCommand::EmergencyTerminate`.
- `InvNoShortSigOrEmptyKeyAccepted`: `SignedAuth` rejects empty/short keys and truncated crypto signatures.

### Bootloader Model (`AviateBootloader`)

- `InvNoDoubleDfuTrap`: Flash completion after `crash_detected` does not re-enter DFU when `want_bootloader` was also set.
- `InvAppBootRequiresValidApp`: `boot_sequence` jumps to the application only when `validate_app` returns true.

## Run TLC Verification

Install a Java runtime and place `tla2tools.jar` at `/tmp/tla/tla2tools.jar`, or set `TLA2TOOLS_JAR`.

Run the fixed models:

```bash
./scripts/verify_tla.sh
```

Run both the fixed models and the buggy baseline counterexamples:

```bash
./scripts/verify_tla.sh --check-buggy
```

## Observed Verification Metrics

| Specification | Mode | Generated States | Distinct States | Result |
| --- | --- | --- | --- | --- |
| `AviateKernelLifecycle` | `FIXED` | 1,055,169 | 45,056 | 0 errors, 0 deadlocks |
| `AviateRuntimeIngress` | `FIXED` | 49,011 | 6,240 | 0 errors, 0 deadlocks |
| `AviateSecurityGateway` | `FIXED` | 268,566 | 6,363 | 0 errors, 0 deadlocks |
| `AviateBootloader` | `FIXED` | 34 | 16 | 0 errors, 0 deadlocks |
| All 4 `_Buggy.cfg` models | `BUGGY` | Stopped on counterexample | Stopped on counterexample | Confirmed expected invariant violations |
