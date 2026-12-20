------------------------- MODULE AviateRuntimeIngress -------------------------
EXTENDS Integers

CONSTANT Mode \* "BUGGY" or "FIXED"

MaxTick == 6
LinkTimeout == 3

VARIABLES
    \* RunnerHealth
    ever_received,
    now_tick,
    last_cmd_tick,
    link_ok,
    \* CommandIngress
    retained_setpoint,   \* "None", "Current", "StalePrevFlight"
    \* Armed triad synchronization
    kernel_state,        \* "PreArm", "Ready", "Armed", "Disarmed", "Fault"
    hal_armed,
    transport_armed,
    mav_state,           \* "Boot", "Standby", "Active", "Critical"
    \* SitlIO discrete command buffer
    queued_cmd,          \* "None", "Arm", "Disarm", "EmergencyTerminate"
    terminate_overwritten,
    \* FakeSensor dropout via BoardHal::data_ready()
    dropout_rem,
    dropout_stuck_steps,
    \* XPlaneSession lifecycle
    session_state,       \* "Converging", "Ready", "Resetting", "Stopped"
    bridge_reset_pending

vars == <<
    ever_received, now_tick, last_cmd_tick, link_ok,
    retained_setpoint,
    kernel_state, hal_armed, transport_armed, mav_state,
    queued_cmd, terminate_overwritten,
    dropout_rem, dropout_stuck_steps,
    session_state, bridge_reset_pending
>>

TypeOK ==
    /\ ever_received \in BOOLEAN
    /\ now_tick \in 0..MaxTick
    /\ last_cmd_tick \in 0..MaxTick
    /\ link_ok \in BOOLEAN
    /\ retained_setpoint \in {"None", "Current", "StalePrevFlight"}
    /\ kernel_state \in {"PreArm", "Ready", "Armed", "Disarmed", "Fault"}
    /\ hal_armed \in BOOLEAN
    /\ transport_armed \in BOOLEAN
    /\ mav_state \in {"Boot", "Standby", "Active", "Critical"}
    /\ queued_cmd \in {"None", "Arm", "Disarm", "EmergencyTerminate"}
    /\ terminate_overwritten \in BOOLEAN
    /\ dropout_rem \in 0..2
    /\ dropout_stuck_steps \in 0..4
    /\ session_state \in {"Converging", "Ready", "Resetting", "Stopped"}
    /\ bridge_reset_pending \in BOOLEAN

Init ==
    /\ ever_received = FALSE
    /\ now_tick = 0
    /\ last_cmd_tick = 0
    /\ link_ok = FALSE
    /\ retained_setpoint = "None"
    /\ kernel_state = "Ready"
    /\ hal_armed = FALSE
    /\ transport_armed = FALSE
    /\ mav_state = "Standby"
    /\ queued_cmd = "None"
    /\ terminate_overwritten = FALSE
    /\ dropout_rem = 2
    /\ dropout_stuck_steps = 0
    /\ session_state = "Converging"
    /\ bridge_reset_pending = FALSE

\* 1. RunnerHealth::update_link_status() + AdvanceTime
UpdateLinkTick ==
    /\ now_tick' = IF now_tick < MaxTick THEN now_tick + 1 ELSE MaxTick
    /\ IF Mode = "BUGGY" THEN
           link_ok' = ((now_tick - last_cmd_tick) < LinkTimeout)
       ELSE
           link_ok' = (ever_received /\ ((now_tick - last_cmd_tick) < LinkTimeout))
    /\ UNCHANGED <<
        ever_received, last_cmd_tick, retained_setpoint,
        kernel_state, hal_armed, transport_armed, mav_state,
        queued_cmd, terminate_overwritten,
        dropout_rem, dropout_stuck_steps,
        session_state, bridge_reset_pending
                            >>

\* 2. Receive a valid setpoint (updates RunnerHealth and CommandIngress)
ReceiveSetpoint ==
    /\ ever_received' = TRUE
    /\ last_cmd_tick' = now_tick
    /\ link_ok' = TRUE
    /\ retained_setpoint' = "Current"
    /\ UNCHANGED <<
        now_tick, kernel_state, hal_armed, transport_armed, mav_state,
        queued_cmd, terminate_overwritten,
        dropout_rem, dropout_stuck_steps,
        session_state, bridge_reset_pending
                            >>

\* 3. SitlIO::handle_command_long queuing discrete command
EnqueueDiscrete(cmd) ==
    /\ cmd \in {"Arm", "Disarm", "EmergencyTerminate"}
    /\ IF Mode = "BUGGY" THEN
           /\ terminate_overwritten' = (
                  terminate_overwritten
                  \/ (queued_cmd = "EmergencyTerminate" /\ cmd /= "EmergencyTerminate")
                            )
           /\ queued_cmd' = cmd
       ELSE
           /\ IF queued_cmd = "EmergencyTerminate" /\ cmd /= "EmergencyTerminate" THEN
                  UNCHANGED <<queued_cmd, terminate_overwritten>>
              ELSE
                  /\ queued_cmd' = cmd
                  /\ UNCHANGED terminate_overwritten
    /\ UNCHANGED <<
        ever_received, now_tick, last_cmd_tick, link_ok,
        retained_setpoint, kernel_state, hal_armed, transport_armed, mav_state,
        dropout_rem, dropout_stuck_steps,
        session_state, bridge_reset_pending
                            >>

\* 4. Arm / Disarm / Terminate execution (maintaining triad & CommandIngress)
ExecuteArm ==
    /\ kernel_state = "Ready"
    /\ queued_cmd = "Arm"
    /\ kernel_state' = "Armed"
    /\ hal_armed' = TRUE
    /\ transport_armed' = TRUE
    /\ mav_state' = IF Mode = "BUGGY" THEN mav_state ELSE "Active"
    /\ queued_cmd' = "None"
    /\ UNCHANGED <<
        ever_received, now_tick, last_cmd_tick, link_ok,
        retained_setpoint, terminate_overwritten,
        dropout_rem, dropout_stuck_steps,
        session_state, bridge_reset_pending
                            >>

ExecuteDisarmOrTerminate(cmd) ==
    /\ cmd \in {"Disarm", "EmergencyTerminate"}
    /\ kernel_state = "Armed"
    /\ queued_cmd = cmd
    /\ kernel_state' = "Disarmed"
    /\ hal_armed' = FALSE
    /\ transport_armed' = FALSE
    /\ mav_state' = IF Mode = "BUGGY" THEN mav_state ELSE "Standby"
    /\ queued_cmd' = "None"
    /\ IF Mode = "BUGGY" THEN
           retained_setpoint' = IF retained_setpoint /= "None" THEN "StalePrevFlight" ELSE "None"
       ELSE
           retained_setpoint' = "None"
    /\ UNCHANGED <<
        ever_received, now_tick, last_cmd_tick, link_ok,
        terminate_overwritten, dropout_rem, dropout_stuck_steps,
        session_state, bridge_reset_pending
                            >>

\* Re-enter Ready after Disarmed flight period (preserving StalePrevFlight in BUGGY)
RearmReady ==
    /\ kernel_state = "Disarmed"
    /\ kernel_state' = "Ready"
    /\ UNCHANGED <<
        ever_received, now_tick, last_cmd_tick, link_ok,
        retained_setpoint, hal_armed, transport_armed, mav_state,
        queued_cmd, terminate_overwritten,
        dropout_rem, dropout_stuck_steps,
        session_state, bridge_reset_pending
                            >>

\* 5. Kernel::update() enters Fault while Armed
KernelUpdateCriticalFault ==
    /\ kernel_state = "Armed"
    /\ kernel_state' = "Fault"
    /\ IF Mode = "BUGGY" THEN
           UNCHANGED <<hal_armed, transport_armed, mav_state>>
       ELSE
           /\ hal_armed' = FALSE
           /\ transport_armed' = FALSE
           /\ mav_state' = "Critical"
    /\ UNCHANGED <<
        ever_received, now_tick, last_cmd_tick, link_ok,
        retained_setpoint, queued_cmd, terminate_overwritten,
        dropout_rem, dropout_stuck_steps,
        session_state, bridge_reset_pending
                            >>

\* 6. FakeSensor::data_ready() polled by BoardHal::read_*
PollSensorDropout ==
    /\ dropout_rem > 0
    /\ IF Mode = "BUGGY" THEN
           \* BUGGY: data_ready() returns false without decrementing dropout_rem!
           /\ UNCHANGED dropout_rem
           /\ dropout_stuck_steps' = IF dropout_stuck_steps < 4 THEN dropout_stuck_steps + 1 ELSE 4
       ELSE
           /\ dropout_rem' = dropout_rem - 1
           /\ dropout_stuck_steps' = 0
    /\ UNCHANGED <<
        ever_received, now_tick, last_cmd_tick, link_ok,
        retained_setpoint, kernel_state, hal_armed, transport_armed, mav_state,
        queued_cmd, terminate_overwritten, session_state, bridge_reset_pending
                            >>

\* 7. XPlaneBoard::begin_reset() with possible backend I/O failure
BeginResetSuccess ==
    /\ session_state /= "Resetting"
    /\ session_state' = "Resetting"
    /\ bridge_reset_pending' = TRUE
    /\ UNCHANGED <<
        ever_received, now_tick, last_cmd_tick, link_ok,
        retained_setpoint, kernel_state, hal_armed, transport_armed, mav_state,
        queued_cmd, terminate_overwritten, dropout_rem, dropout_stuck_steps
                            >>

BeginResetFail ==
    /\ session_state /= "Resetting"
    /\ IF Mode = "BUGGY" THEN
           \* BUGGY: mutated session_state to Resetting BEFORE fallible request_reset() failed
           /\ session_state' = "Resetting"
           /\ bridge_reset_pending' = FALSE
       ELSE
           \* FIXED: fail before mutating session_state
           /\ UNCHANGED <<session_state, bridge_reset_pending>>
    /\ UNCHANGED <<
        ever_received, now_tick, last_cmd_tick, link_ok,
        retained_setpoint, kernel_state, hal_armed, transport_armed, mav_state,
        queued_cmd, terminate_overwritten, dropout_rem, dropout_stuck_steps
                            >>

AckReset ==
    /\ session_state = "Resetting"
    /\ bridge_reset_pending = TRUE
    /\ session_state' = "Converging"
    /\ bridge_reset_pending' = FALSE
    /\ UNCHANGED <<
        ever_received, now_tick, last_cmd_tick, link_ok,
        retained_setpoint, kernel_state, hal_armed, transport_armed, mav_state,
        queued_cmd, terminate_overwritten, dropout_rem, dropout_stuck_steps
                            >>

Next ==
    \/ UpdateLinkTick
    \/ ReceiveSetpoint
    \/ \E c \in {"Arm", "Disarm", "EmergencyTerminate"} : EnqueueDiscrete(c)
    \/ ExecuteArm
    \/ \E c \in {"Disarm", "EmergencyTerminate"} : ExecuteDisarmOrTerminate(c)
    \/ RearmReady
    \/ KernelUpdateCriticalFault
    \/ PollSensorDropout
    \/ BeginResetSuccess
    \/ BeginResetFail
    \/ AckReset

Spec == Init /\ [][Next]_vars

\* --- Safety Invariants ---
InvNoSpuriousBootLinkOk == (~ever_received) => (~link_ok)
InvArmedTriadSynced == ((kernel_state = "Armed") <=> hal_armed) /\ (hal_armed <=> transport_armed)
InvMavStateSynced == (kernel_state = "Fault" => mav_state = "Critical") /\ (kernel_state = "Armed" => mav_state = "Active")
InvNoStaleSetpointAcrossFlights == ~(kernel_state = "Armed" /\ retained_setpoint = "StalePrevFlight")
InvEmergencyTerminatePreserved == ~terminate_overwritten
InvResetNeverWedged == (session_state = "Resetting") => bridge_reset_pending
InvDropoutProgresses == dropout_stuck_steps < 3

================================================================================
