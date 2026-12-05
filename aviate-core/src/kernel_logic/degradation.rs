//! Degradation escalation and recoverable terminal transitions on `AviateKernelImpl`.
//!
//! Split from `kernel_logic.rs` to keep each file under the 500-line cap.

use crate::checks::{DegradationReason, InFlightFlags};
use crate::control::{ControlLawV1, VehicleController};
use crate::ekf::Estimator;
use crate::kernel::AviateKernelImpl;
use crate::kernel_types::{DegradationEvent, TerminalCause, TIMING_VIOLATION_THRESHOLD};
use crate::mixer::{ActuatorSanitizer, Mixer};
use crate::time::Timestamp;

fn target_law(reason: DegradationReason) -> ControlLawV1 {
    match reason {
        // Total loss of attitude: no stable frame to descend in, so
        // motors go to the safe pattern (last-ditch, LLR-FLT-202).
        DegradationReason::AttitudeLost => ControlLawV1::Backup,
        // Terminal failsafes that keep a stabilizable frame ride the
        // vehicle down under the Descend/Land terminal (`Direct`)
        // rather than cutting thrust.
        DegradationReason::LandRequested | DegradationReason::CommandTimeout => {
            ControlLawV1::Direct
        }
        DegradationReason::ImuDegraded
        | DegradationReason::PositionLost
        | DegradationReason::VelocityLost
        | DegradationReason::EnvelopeViolation
        | DegradationReason::BaroDegraded
        | DegradationReason::RcLost
        | DegradationReason::TimingViolation => ControlLawV1::Alternate,
    }
}

impl<E: Estimator, V: VehicleController, M: Mixer, S: ActuatorSanitizer>
    AviateKernelImpl<E, V, M, S>
{
    /// Handle degradation based on in-flight check trigger
    ///
    /// Updates control law based on the degradation reason.
    /// Public for DO-178C MC/DC testing of all degradation paths.
    pub fn handle_degradation(
        &mut self,
        reason: DegradationReason,
        timestamp: Timestamp,
    ) -> Option<DegradationEvent> {
        if let Some(fault) = reason.latched_fault() {
            self.state.faults.insert(fault);
        }
        let from = self.state.control_law;
        let to = target_law(reason);

        // Escalate strictly in severity, preserving prior Alternate degradation
        // across recoverable CommandLoss and latching LandRequested if it arrives
        // during a recoverable CommandLoss descent.
        if to.severity() > from.severity() {
            self.state.control_law = to;
            self.state.terminal_cause = match (to, reason) {
                (ControlLawV1::Direct, DegradationReason::CommandTimeout) => {
                    if from == ControlLawV1::Alternate {
                        TerminalCause::CommandLossFromAlternate
                    } else {
                        TerminalCause::CommandLoss
                    }
                }
                (ControlLawV1::Direct, _) => TerminalCause::Commanded,
                _ => TerminalCause::None,
            };
            if to == ControlLawV1::Backup || to == ControlLawV1::Direct {
                self.pipeline.controller.reset(&mut self.state.controller);
            }
            Some(DegradationEvent {
                from,
                to,
                reason,
                timestamp,
            })
        } else if from == ControlLawV1::Direct {
            if reason == DegradationReason::LandRequested
                && self.state.terminal_cause != TerminalCause::Commanded
            {
                self.state.terminal_cause = TerminalCause::Commanded;
                self.pipeline.controller.reset(&mut self.state.controller);
                Some(DegradationEvent {
                    from,
                    to: ControlLawV1::Direct,
                    reason,
                    timestamp,
                })
            } else {
                if to == ControlLawV1::Alternate
                    && self.state.terminal_cause == TerminalCause::CommandLoss
                {
                    self.state.terminal_cause = TerminalCause::CommandLossFromAlternate;
                }
                None
            }
        } else {
            None
        }
    }

    /// Release a recoverable `CommandLoss` descent when command recency returns
    /// (LLR-FLT-209), restoring `Alternate` if an Alternate fault was already
    /// latched during the flight period (spec §21 invariant 5).
    pub(crate) fn release_recoverable_terminal(&mut self) {
        if self.state.control_law == ControlLawV1::Direct
            && matches!(
                self.state.terminal_cause,
                TerminalCause::CommandLoss | TerminalCause::CommandLossFromAlternate
            )
            && self
                .state
                .checks
                .in_flight
                .current
                .contains(InFlightFlags::COMMAND_RECENT)
        {
            self.state.control_law =
                if self.state.terminal_cause == TerminalCause::CommandLossFromAlternate {
                    ControlLawV1::Alternate
                } else {
                    ControlLawV1::Primary
                };
            self.state.terminal_cause = TerminalCause::None;
            // Restored authority means restored control objective; the
            // terminal's accumulated integrators must not leak into the
            // resumed law (LLR-CTL-101).
            self.pipeline.controller.reset(&mut self.state.controller);
        }
    }

    /// Evaluate all active in-flight and timing degradations in severity order so
    /// persistent `Alternate` triggers never mask `Direct` or `Backup`.
    pub(crate) fn evaluate_in_flight_degradations(
        &mut self,
        timestamp: Timestamp,
    ) -> Option<DegradationEvent> {
        let timing_due =
            self.state.timing_stats.consecutive_violations >= TIMING_VIOLATION_THRESHOLD;
        let triggers = self.state.checks.in_flight.active_degradation_triggers();

        let mut primary_event = None;
        let mut timing_handled = !timing_due;

        for reason in triggers.into_iter().flatten() {
            if !timing_handled
                && target_law(reason).severity() <= ControlLawV1::Alternate.severity()
            {
                let timing_event =
                    self.handle_degradation(DegradationReason::TimingViolation, timestamp);
                if primary_event.is_none() {
                    primary_event = timing_event;
                }
                timing_handled = true;
            }
            let event = self.handle_degradation(reason, timestamp);
            if primary_event.is_none() {
                primary_event = event;
            }
        }

        if !timing_handled {
            let timing_event =
                self.handle_degradation(DegradationReason::TimingViolation, timestamp);
            if primary_event.is_none() {
                primary_event = timing_event;
            }
        }

        primary_event
    }
}
