//! Armed-state transitions: the guarded entry to and exit from flight.
//!
//! Split from `kernel_logic.rs` to keep each file under the 500-line
//! cap. Grouped by what they decide rather than by call order: `arm`,
//! `disarm`, and `terminate` are the three ways the armed state
//! changes, and they share the precondition vocabulary and the
//! flight-period teardown.

use crate::checks::PreArmFlags;
use crate::control::{ConfigMode, ControlLawV1, VehicleController};
use crate::ekf::Estimator;
use crate::kernel::{AviateKernelImpl, InitState};
use crate::kernel_types::{ArmError, DisarmError, TerminalCause};
use crate::mixer::{ActuatorFallbackState, ActuatorSanitizer, ActuatorState, Mixer};
use crate::state::EstimateQuality;

impl<E: Estimator, V: VehicleController, M: Mixer, S: ActuatorSanitizer>
    AviateKernelImpl<E, V, M, S>
{
    pub fn is_ready(&self) -> bool {
        self.state.init_state == InitState::Ready
    }

    /// Return `true` while the kernel is in [`InitState::Armed`].
    pub fn is_armed(&self) -> bool {
        self.state.init_state == InitState::Armed
    }

    /// Check all live preconditions required to arm without mutating state.
    pub fn check_arm_preconditions(&self) -> Result<(), ArmError> {
        if self.state.init_state == InitState::Armed {
            return Err(ArmError::AlreadyArmed);
        }
        // Faults first: a latched fault also holds the init state short
        // of Ready (pre-arm NO_FAULTS), and `NotReady` would hide that
        // only a ground reset can clear it.
        //
        // A vehicle whose pre-arm set tolerates a missing position fix
        // (a fixed wing) is held back by every other fault.
        let required = self.state.checks.pre_arm.required;
        let fix_tolerant = required.contains(PreArmFlags::NO_FAULTS_BUT_FIX)
            && !required.contains(PreArmFlags::NO_FAULTS);
        let blocking = if fix_tolerant {
            self.state.faults - crate::kernel_types::POSITION_FIX_FAULTS
        } else {
            self.state.faults
        };
        if !blocking.is_empty() {
            return Err(ArmError::Faulted);
        }
        if self.state.init_state == InitState::Fault {
            return Err(ArmError::InFaultState);
        }
        if self.state.init_state != InitState::Ready {
            return Err(ArmError::NotReady);
        }

        // Verify live non-fault pre-arm conditions at the moment of arming,
        // even if `init_step` did not run after reaching `Ready`.
        let non_fault_required =
            required - (PreArmFlags::NO_FAULTS | PreArmFlags::NO_FAULTS_BUT_FIX);
        if !self
            .state
            .checks
            .pre_arm
            .current
            .contains(non_fault_required)
        {
            return Err(ArmError::NotReady);
        }
        if required.contains(PreArmFlags::EKF_CONVERGED) {
            let quality = self
                .pipeline
                .estimator
                .estimate(&self.state.estimator)
                .quality;
            if matches!(quality, EstimateQuality::Unusable) {
                return Err(ArmError::NotReady);
            }
        }
        Ok(())
    }

    pub fn arm(&mut self) -> Result<(), ArmError> {
        if let Err(err) = self.check_arm_preconditions() {
            if err == ArmError::NotReady && self.state.init_state == InitState::Ready {
                self.state.init_state = InitState::PreArm;
            }
            return Err(err);
        }

        // Capture the datum this flight period's height is measured
        // against. Read through the same trait surface the rest of the
        // kernel uses, so the airborne determination sees exactly the
        // estimate the control loop does.
        let estimate = self.pipeline.estimator.estimate(&self.state.estimator);
        self.state.flight_phase.begin_flight_period(&estimate);

        // Start every flight period from a clean transient baseline.
        self.state.actuator_state = ActuatorState::default();
        self.state.fallback = ActuatorFallbackState::default();
        self.state.timing_stats.consecutive_violations = 0;
        self.state.checks.transition.reset();
        self.state.mode = ConfigMode::Hover;

        // Backup is the law of the disarmed state, not a degradation of
        // the next flight: a degradation that must outlive the flight
        // period is a latched fault, which refused this arm above.
        self.state.control_law = ControlLawV1::Primary;
        self.state.terminal_cause = TerminalCause::None;
        self.state.init_state = InitState::Armed;
        Ok(())
    }

    /// Ordinary disarm: end the flight period and cut to the safe
    /// actuator pattern.
    ///
    /// Refused with [`DisarmError::Airborne`] while the vehicle is
    /// holding itself up. The refusal leaves every piece of state
    /// untouched, so a refused disarm is observably a no-op rather than
    /// a partial transition. [`Self::terminate`] is the path that cuts
    /// outputs regardless of phase.
    pub fn disarm(&mut self) -> Result<(), DisarmError> {
        if self.state.flight_phase.is_airborne() {
            return Err(DisarmError::Airborne);
        }
        self.end_flight_period();
        Ok(())
    }

    /// Emergency terminate: cut outputs immediately, in any phase.
    ///
    /// This is the deliberate motor cut, for the cases where cutting
    /// power *is* the correct action — fly-away, imminent injury. It is
    /// separate from ordinary disarm at the command level precisely so
    /// that an ordinary control can never become a kill: reaching it
    /// requires a distinct command, not a differently-timed press of the
    /// same one.
    ///
    /// Infallible by design. A terminate that could be refused would be
    /// useless in the situations it exists for.
    pub fn terminate(&mut self) {
        self.end_flight_period();
    }

    /// Shared tail of both paths: leave `Armed`, drop to the backup law,
    /// and invalidate everything accumulated during the flight period.
    /// Never bypasses `InitState::Fault` or early power-on init stages.
    fn end_flight_period(&mut self) {
        if matches!(
            self.state.init_state,
            InitState::Armed | InitState::Ready | InitState::PreArm | InitState::Disarmed
        ) {
            self.state.init_state = InitState::Disarmed;
        }
        self.state.control_law = ControlLawV1::Backup; // Was Frozen, now Backup
        self.state.terminal_cause = TerminalCause::None;
        self.state.checks.in_flight.reset();
        self.state.checks.transition.reset();
        self.state.flight_phase.reset();
        self.state.actuator_state = ActuatorState::default();
        self.state.fallback = ActuatorFallbackState::default();
        self.state.timing_stats.consecutive_violations = 0;
        self.state.mode = ConfigMode::Hover;
        // Reset controller persistent runtime state — disarm
        // invalidates accumulated integrators / anti-windup / mode
        // latches the same way ground_reset does (LLR-CTL-101).
        self.pipeline.controller.reset(&mut self.state.controller);
    }
}
