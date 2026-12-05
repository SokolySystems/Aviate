//! Kernel type definitions and constants.
//!
//! Every type here is a pure data shape used by `AviateKernelImpl` and
//! its public `AviateKernelTrait`. Behavior lives in `kernel.rs`,
//! `kernel_logic.rs`, and `kernel_trait.rs`.

use crate::checks::{DegradationReason, TransitionFailure};
use crate::control::envelope::ProtectionStatus;
use crate::control::{ConfigMode, ControlLawV1, ControlMode, ModeEntryDecision};
use crate::fault::FaultFlags;
use crate::mixer::{ActuatorCmd, SanitizeReport};
use crate::state::{EstimateQuality, StateEstimate};
use crate::time::Timestamp;
use crate::types::{Meters, MetersPerSecond, Radians, RadiansPerSecond};

// --- Critical faults ---

/// Critical faults that trigger immediate fault state entry
///
/// These are faults that require the aircraft to enter a safe state immediately.
/// The kernel will transition to InitState::Fault when any of these are detected.
pub const CRITICAL_FAULTS: FaultFlags = FaultFlags::ALL_IMU_FAILED
    .union(FaultFlags::NUMERIC_ERROR)
    .union(FaultFlags::ESTIMATOR_DIVERGED)
    .union(FaultFlags::ENUM_INVALID);

/// Faults that only say a position fix is missing. A vehicle that can
/// fly without a fix (a fixed wing on attitude, barometer and airspeed)
/// may arm with them; every other fault still refuses the arm.
pub const POSITION_FIX_FAULTS: FaultFlags = FaultFlags::GNSS0_LOST
    .union(FaultFlags::GNSS1_LOST)
    .union(FaultFlags::ALL_GNSS_LOST)
    .union(FaultFlags::POSITION_LOST)
    .union(FaultFlags::VELOCITY_LOST)
    .union(FaultFlags::POSITION_UNCERTAIN);

/// Default command timeout in milliseconds
pub const DEFAULT_COMMAND_TIMEOUT_MS: u32 = 500;

/// Throttle-low gate for the pre-arm check: a commanded collective
/// AT or ABOVE this force-domain fraction of maximum thrust blocks
/// arming (stick-safety, PreArmFlags::THROTTLE_LOW). 1 % of maximum
/// FORCE — a deliberate safety policy value, not a unit artifact:
/// it sits strictly below the cascade's disarmed-collective gate
/// (2 %, `DISARMED_COLLECTIVE_THRESHOLD`), so a collective that
/// permits arming is always also inside the on-ground gate that
/// silences axis torque.
pub const THROTTLE_LOW_MAX_COLLECTIVE: crate::types::NormalizedThrust =
    crate::types::NormalizedThrust(0.01);

// --- Spec §18: Timing Constants ---

/// Control loop period in microseconds (1 kHz)
pub const CONTROL_LOOP_PERIOD_US: u64 = 1000;

/// Control loop deadline in microseconds (80% utilization)
pub const CONTROL_LOOP_DEADLINE_US: u64 = 800;

/// Number of consecutive timing violations before degradation
pub const TIMING_VIOLATION_THRESHOLD: u32 = 3;

// --- Spec §15.3: Enum Validation Error ---

/// Error returned when enum validation fails (spec §15.3)
///
/// Used by TryFrom implementations for control-plane enums
/// to detect SEU (Single Event Upset) corruption.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct EnumValidationError;

// --- Spec §19: Configuration Types ---

/// Configuration block for loading from storage (spec §19 - stub for now)
///
/// NOTE: Using &'static per spec. For test injection from RAM, use helper wrapper.
#[derive(Clone, Debug)]
pub struct ConfigBlock {
    pub data: &'static [u8],
    pub version: u16,
    pub checksum: u32,
}

/// Error returned when configuration loading fails
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ConfigError {
    /// Configuration format is invalid
    InvalidFormat,
    /// Configuration version not supported
    UnsupportedVersion,
    /// Parameter value out of valid range
    OutOfRange,
    /// Checksum verification failed
    ChecksumMismatch,
}

// `Config` (a {limits, command_timeout_ms} placeholder) was removed in
// the Phase 1 ResolvedKernelConfig consolidation. The flight-period
// configuration surface now lives at `crate::kernel::config::ResolvedKernelConfig`,
// which is the single source of truth for limits, mode_config,
// fault_table, command_timeout_ms, and safe_output.
//
// `AviateKernelTrait::get_config()` correspondingly returns
// `&ResolvedKernelConfig` — see `kernel_trait.rs`.

// --- Init state machine ---
// Split into `kernel_types/init_state.rs` to keep this file under
// the 500-line cap.
pub mod init_state;
pub use init_state::InitState;

#[derive(Clone, Debug)]
pub struct InitResult {
    pub state: InitState,
    pub faults: FaultFlags,
    pub ready: bool,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ArmError {
    NotReady,
    Faulted,
    AlreadyArmed,
    ConfigInvalid,
    InFaultState,
}

/// Reason an ordinary disarm request was refused.
///
/// Ordinary disarm is a ground action. Arming is already a guarded,
/// typed transition (`ArmError`); making its inverse an infallible
/// setter left "cut the motors, wherever the vehicle is" as the
/// behaviour of a routine control. The emergency terminate path
/// (`AviateKernelImpl::terminate`) is deliberately unguarded and is the
/// only way to cut outputs in flight.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum DisarmError {
    /// The vehicle is holding itself up. Cutting the motors here drops
    /// it; the operator gets this refusal instead.
    Airborne,
}

/// Error returned when attempting a configuration mode transition
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum TransitionError {
    /// Not armed (transitions only allowed while armed)
    NotArmed,
    /// Already transitioning to another mode
    AlreadyTransitioning,
    /// Transition checks failed
    ChecksFailed(TransitionFailure),
    /// Target mode same as current mode
    AlreadyInMode,
    /// System in fault state
    InFaultState,
}

// --- Spec §16: Channel & Redundancy Model ---

/// Channel identifier for redundant flight controllers
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct ChannelId(pub u8);

impl ChannelId {
    pub const PRIMARY: Self = Self(0);
    pub const SECONDARY: Self = Self(1);
    pub const TERTIARY: Self = Self(2);
    pub const MAX_CHANNELS: usize = 3;
}

/// Multi-channel container for **derived** cross-channel signals
/// — estimates, health, commands, sequences. Used WITHIN
/// redundant mode for consensus / voting / FDIR; agreement model
/// is value-domain (a 0.001-m difference between two channels'
/// position estimates is normal). Distinct from
/// [`crate::kernel::snapshot::ChannelSnapshot`], which is the
/// byte-domain lockstep-ENTRY witness; see that module for the
/// full role boundary. Spec §16.
#[derive(Clone, Debug)]
pub struct CrossChannelData {
    pub estimates: [Option<StateEstimate>; ChannelId::MAX_CHANNELS],
    pub health: [Option<ChannelHealthV1>; ChannelId::MAX_CHANNELS],
    pub commands: [Option<ActuatorCmd>; ChannelId::MAX_CHANNELS],
    pub sequences: [Option<u32>; ChannelId::MAX_CHANNELS],
}

/// Channel health status (spec §16)
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default)]
pub enum ChannelHealthV1 {
    /// Channel fully operational
    #[default]
    Operative,
    /// Channel functional but with reduced capability
    Degraded,
    /// Channel has failed
    Failed,
    /// Channel in test/maintenance mode
    Offline,
}

impl ChannelHealthV1 {
    /// Center-codes with maximum Hamming distance (≥8 bits between any pair)
    const CODES: &'static [(Self, u16)] = &[
        (ChannelHealthV1::Operative, 0x0000),
        (ChannelHealthV1::Degraded, 0x5555),
        (ChannelHealthV1::Failed, 0xAAAA),
        (ChannelHealthV1::Offline, 0xFFFF),
    ];

    /// Decode with Hamming distance calculation (for wire/cross-channel decode)
    ///
    /// Returns (nearest_enum, hamming_distance, is_exact_center)
    pub fn decode_center(value: u16) -> (Self, u8, bool) {
        let mut best = (ChannelHealthV1::Operative, u8::MAX, false);
        for &(health, code) in Self::CODES {
            let d = (value ^ code).count_ones() as u8;
            if d < best.1 {
                best = (health, d, value == code);
            }
        }
        best
    }

    /// Returns the 16-bit center-code for this variant
    pub const fn to_code(self) -> u16 {
        match self {
            ChannelHealthV1::Operative => 0x0000,
            ChannelHealthV1::Degraded => 0x5555,
            ChannelHealthV1::Failed => 0xAAAA,
            ChannelHealthV1::Offline => 0xFFFF,
        }
    }
}

/// v0.5.1: Strict center-only decode - all non-center codes → EnumInvalid
impl TryFrom<u16> for ChannelHealthV1 {
    type Error = EnumValidationError;

    fn try_from(value: u16) -> Result<Self, Self::Error> {
        let (health, _d, is_center) = Self::decode_center(value);
        if is_center {
            Ok(health)
        } else {
            Err(EnumValidationError)
        }
    }
}

impl TryFrom<u8> for ChannelHealthV1 {
    type Error = EnumValidationError;

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(ChannelHealthV1::Operative),
            1 => Ok(ChannelHealthV1::Degraded),
            2 => Ok(ChannelHealthV1::Failed),
            3 => Ok(ChannelHealthV1::Offline),
            _ => Err(EnumValidationError),
        }
    }
}

// --- Spec §18: Timing ---

/// Timing statistics for control loop
#[derive(Copy, Clone, Debug, Default)]
pub struct TimingStats {
    pub last_cycle_us: u32,
    pub max_cycle_us: u32,
    pub min_cycle_us: u32,
    pub deadline_violations: u32,
    pub consecutive_violations: u32,
    pub total_cycles: u64,
}

impl crate::replicable::Replicable for TimingStats {
    // 5 × u32 + 1 × u64 = 28 bytes.
    const ENCODED_LEN: usize = 5 * 4 + 8;
    fn encode_canonical(&self, buf: &mut [u8]) -> usize {
        let mut w = 0usize;
        w += crate::replicable::copy_into(buf, w, &self.last_cycle_us.to_le_bytes());
        w += crate::replicable::copy_into(buf, w, &self.max_cycle_us.to_le_bytes());
        w += crate::replicable::copy_into(buf, w, &self.min_cycle_us.to_le_bytes());
        w += crate::replicable::copy_into(buf, w, &self.deadline_violations.to_le_bytes());
        w += crate::replicable::copy_into(buf, w, &self.consecutive_violations.to_le_bytes());
        w += crate::replicable::copy_into(buf, w, &self.total_cycles.to_le_bytes());
        w
    }
}

/// Why the active terminal control law engaged. Replicated so a
/// hot-spare channel inherits not just that the terminal is active
/// but whether it is allowed to release: command-loss descents are
/// recoverable per LLR-FLT-209, a commanded land is not.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum TerminalCause {
    /// No terminal law active (or terminal is Backup, which only
    /// ground_reset releases).
    #[default]
    None = 0,
    /// Descend terminal engaged by command/datalink staleness —
    /// releases when command recency is restored (LLR-FLT-209).
    CommandLoss = 1,
    /// Descend terminal engaged by an explicit land request — latched
    /// for the remainder of the armed flight.
    Commanded = 2,
    /// Descend terminal engaged by command/datalink staleness after
    /// an Alternate degradation was already active (or latched during
    /// the descent) — releasing recency restores `Alternate` instead
    /// of `Primary` so monotonicity holds (spec §21 invariant 5).
    CommandLossFromAlternate = 3,
}

impl crate::replicable::Replicable for TerminalCause {
    const ENCODED_LEN: usize = 1;
    fn encode_canonical(&self, buf: &mut [u8]) -> usize {
        crate::replicable::copy_into(buf, 0, &[*self as u8])
    }
}

/// Per-cycle timing information
#[derive(Copy, Clone, Debug)]
pub struct CycleTiming {
    pub cycle_start_us: u32,
    pub cycle_end_us: u32,
    pub duration_us: u32,
    pub deadline_met: bool,
}

impl Default for CycleTiming {
    fn default() -> Self {
        Self {
            cycle_start_us: 0,
            cycle_end_us: 0,
            duration_us: 0,
            deadline_met: true,
        }
    }
}

// --- Spec §13: Envelope Margin ---

/// Remaining margin before limit breach (positive = margin remaining)
#[derive(Copy, Clone, Debug, Default)]
pub struct EnvelopeMargin {
    pub roll_rad: Radians,
    pub pitch_rad: Radians,
    pub yaw_rate_rad_s: RadiansPerSecond,
    pub altitude_m: Meters,
    pub airspeed_mps: MetersPerSecond,
    pub load_factor: f32,
}

// --- Spec §14: Degradation ---

#[derive(Copy, Clone, Debug)]
pub struct DegradationEvent {
    pub from: ControlLawV1,
    pub to: ControlLawV1,
    pub reason: DegradationReason,
    pub timestamp: Timestamp,
}

// --- Spec §4.4: Configuration Transition ---

/// Configuration transition state for morphing aircraft
#[derive(Clone, Debug)]
pub enum ConfigTransitionState {
    /// Stable in a configuration mode
    Stable(ConfigMode),
    /// Actively transitioning between modes
    Switching {
        from: ConfigMode,
        to: ConfigMode,
        progress: f32,
    },
    /// Transition failed
    Failed {
        intended: ConfigMode,
        actual: ConfigMode,
        reason: TransitionFailure,
    },
}

impl Default for ConfigTransitionState {
    fn default() -> Self {
        Self::Stable(ConfigMode::Hover)
    }
}

// --- Spec §16: Channel Status ---

/// Full per-cycle status from kernel
#[derive(Clone, Debug)]
pub struct ChannelStatus {
    /// Mode actually driving the cascade this cycle — the
    /// estimator-validity-gated mode (see `mode_entry`), not
    /// necessarily what was requested. Reporting the raw request here
    /// even when the gate refused it would be a silent lie about what
    /// the vehicle is actually doing.
    pub mode: ControlMode,
    pub config_mode: ConfigMode,
    pub transition_state: ConfigTransitionState,
    pub law: ControlLawV1,
    pub health: ChannelHealthV1,
    pub faults: FaultFlags,
    pub confidence: EstimateQuality,
    pub envelope_margin: EnvelopeMargin,
    pub sequence: u32,
    pub protection: ProtectionStatus,
    pub sanitize_report: SanitizeReport,
    /// Mode-entry gate outcome for this cycle. This value identifies an
    /// estimator-validity fallback or an unsupported controller mode.
    pub mode_entry: ModeEntryDecision,
}

impl Default for ChannelStatus {
    fn default() -> Self {
        Self {
            mode: ControlMode::Rate,
            config_mode: ConfigMode::Hover,
            transition_state: ConfigTransitionState::default(),
            law: ControlLawV1::Primary,
            health: ChannelHealthV1::Operative,
            faults: FaultFlags::empty(),
            confidence: EstimateQuality::Good,
            envelope_margin: EnvelopeMargin::default(),
            sequence: 0,
            protection: ProtectionStatus::default(),
            sanitize_report: SanitizeReport::default(),
            mode_entry: ModeEntryDecision::Granted(ControlMode::Rate),
        }
    }
}

// --- Spec §20: Core Interface ---

/// Full result from kernel update() - spec §20
#[derive(Clone, Debug)]
pub struct UpdateResult {
    /// Exact command that reached the active controller, or the safe
    /// fallback command when the controller did not run.
    pub effective_command: crate::control::Command,
    /// Controller-only diagnostic output for this cycle.
    pub controller_observation: crate::control::ControllerStepObservation,
    pub actuator: ActuatorCmd,
    pub status: ChannelStatus,
    pub estimate: StateEstimate,
    pub timing: CycleTiming,
    pub degradation: Option<DegradationEvent>,
}

/// Lightweight health snapshot - spec §20
#[derive(Clone, Debug)]
pub struct HealthReport {
    pub init_state: InitState,
    pub control_law: ControlLawV1,
    pub config_mode: ConfigMode,
    pub transition_state: ConfigTransitionState,
    pub faults: FaultFlags,
    pub channel_health: ChannelHealthV1,
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
#[allow(clippy::assertions_on_constants)] // bounds tests pin constants by design
mod throttle_low_tests {
    use super::THROTTLE_LOW_MAX_COLLECTIVE;
    use crate::control::law_invariants::DISARMED_COLLECTIVE_THRESHOLD;

    #[test]
    fn throttle_low_gate_sits_inside_the_disarmed_gate() {
        // Lower bound: a zero threshold would let arming proceed at
        // ANY commanded collective. Upper bound: arming must only be
        // possible while the cascade's on-ground gate still silences
        // axis torque, so the throttle-low ceiling stays strictly
        // below the disarmed-collective threshold.
        assert!(THROTTLE_LOW_MAX_COLLECTIVE.0 > 0.0);
        assert!(THROTTLE_LOW_MAX_COLLECTIVE.0 < DISARMED_COLLECTIVE_THRESHOLD);
    }
}
