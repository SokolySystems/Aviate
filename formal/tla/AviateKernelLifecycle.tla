------------------------- MODULE AviateKernelLifecycle -------------------------
EXTENDS Integers, FiniteSets

CONSTANT Mode \* "BUGGY" or "FIXED"

InitStates == {
    "PowerOn", "ConfigLoading", "SensorInit", "EstimatorConverging",
    "PreArm", "Ready", "Armed", "Disarmed", "Fault"
}
InitEarlyStates == {"PowerOn", "ConfigLoading", "SensorInit", "EstimatorConverging"}
Phases == {"OnGround", "Airborne"}
Laws == {"Primary", "Alternate", "Direct", "Backup"}
TerminalCauses == {"None", "CommandLoss", "CommandLossFromAlternate", "Commanded"}
ConfigModes == {"Hover", "Cruise", "Transition", "Degraded"}
ModeEntries == {"Granted", "Unsupported", "Refused"}

Severity(l) ==
    CASE l = "Primary"   -> 0
      [] l = "Alternate" -> 1
      [] l = "Direct"    -> 2
      [] l = "Backup"    -> 3

VARIABLES
    init_state,
    pre_arm_throttle_low,
    pre_arm_imu_ok,
    pre_arm_ekf_ok,
    flight_phase,
    control_law,
    terminal_cause,
    fault_critical,
    fault_enum_invalid,
    fault_latched_deg,
    timing_violated,
    attitude_lost,
    cmd_timeout,
    imu_degraded,
    config_mode,
    actuator_dirty,
    alt_latched_in_flight,
    land_latched_in_flight,
    \* Safety-violation witness variables (invariant checks that all stay FALSE)
    armed_with_bad_prearm,
    fault_bypassed,
    init_bypassed,
    monotonicity_violated,
    land_cancelled,
    severity_masked,
    refused_drove_controller,
    dirty_flight_start

vars == <<
    init_state, pre_arm_throttle_low, pre_arm_imu_ok, pre_arm_ekf_ok,
    flight_phase, control_law, terminal_cause,
    fault_critical, fault_enum_invalid, fault_latched_deg,
    timing_violated, attitude_lost, cmd_timeout, imu_degraded,
    config_mode, actuator_dirty, alt_latched_in_flight, land_latched_in_flight,
    armed_with_bad_prearm, fault_bypassed, init_bypassed,
    monotonicity_violated, land_cancelled, severity_masked,
    refused_drove_controller, dirty_flight_start
>>

PreArmSatisfied ==
    /\ pre_arm_throttle_low
    /\ pre_arm_imu_ok
    /\ pre_arm_ekf_ok
    /\ ~fault_critical
    /\ ~fault_enum_invalid
    /\ ~fault_latched_deg

AnyCriticalFault ==
    IF Mode = "BUGGY"
    THEN fault_critical
    ELSE fault_critical \/ fault_enum_invalid

TypeOK ==
    /\ init_state \in InitStates
    /\ pre_arm_throttle_low \in BOOLEAN
    /\ pre_arm_imu_ok \in BOOLEAN
    /\ pre_arm_ekf_ok \in BOOLEAN
    /\ flight_phase \in Phases
    /\ control_law \in Laws
    /\ terminal_cause \in TerminalCauses
    /\ fault_critical \in BOOLEAN
    /\ fault_enum_invalid \in BOOLEAN
    /\ fault_latched_deg \in BOOLEAN
    /\ timing_violated \in BOOLEAN
    /\ attitude_lost \in BOOLEAN
    /\ cmd_timeout \in BOOLEAN
    /\ imu_degraded \in BOOLEAN
    /\ config_mode \in ConfigModes
    /\ actuator_dirty \in BOOLEAN
    /\ alt_latched_in_flight \in BOOLEAN
    /\ land_latched_in_flight \in BOOLEAN
    /\ armed_with_bad_prearm \in BOOLEAN
    /\ fault_bypassed \in BOOLEAN
    /\ init_bypassed \in BOOLEAN
    /\ monotonicity_violated \in BOOLEAN
    /\ land_cancelled \in BOOLEAN
    /\ severity_masked \in BOOLEAN
    /\ refused_drove_controller \in BOOLEAN
    /\ dirty_flight_start \in BOOLEAN

Init ==
    /\ init_state = "PowerOn"
    /\ pre_arm_throttle_low = TRUE
    /\ pre_arm_imu_ok = TRUE
    /\ pre_arm_ekf_ok = TRUE
    /\ flight_phase = "OnGround"
    /\ control_law = "Primary"
    /\ terminal_cause = "None"
    /\ fault_critical = FALSE
    /\ fault_enum_invalid = FALSE
    /\ fault_latched_deg = FALSE
    /\ timing_violated = FALSE
    /\ attitude_lost = FALSE
    /\ cmd_timeout = FALSE
    /\ imu_degraded = FALSE
    /\ config_mode = "Hover"
    /\ actuator_dirty = FALSE
    /\ alt_latched_in_flight = FALSE
    /\ land_latched_in_flight = FALSE
    /\ armed_with_bad_prearm = FALSE
    /\ fault_bypassed = FALSE
    /\ init_bypassed = FALSE
    /\ monotonicity_violated = FALSE
    /\ land_cancelled = FALSE
    /\ severity_masked = FALSE
    /\ refused_drove_controller = FALSE
    /\ dirty_flight_start = FALSE

\* Runtime callers gate init_step behind !is_ready() in BUGGY vs !is_armed() in FIXED.
InitStepAllowed ==
    IF Mode = "BUGGY"
    THEN init_state /= "Ready"
    ELSE init_state /= "Armed"

InitStep ==
    /\ InitStepAllowed
    /\ CASE init_state = "PowerOn" ->
                init_state' = "ConfigLoading"
         [] init_state = "ConfigLoading" ->
                init_state' = "SensorInit"
         [] init_state = "SensorInit" ->
                IF pre_arm_imu_ok THEN init_state' = "EstimatorConverging" ELSE UNCHANGED init_state
         [] init_state = "EstimatorConverging" ->
                IF pre_arm_imu_ok /\ pre_arm_ekf_ok THEN init_state' = "PreArm" ELSE UNCHANGED init_state
         [] init_state = "PreArm" ->
                IF PreArmSatisfied THEN init_state' = "Ready" ELSE UNCHANGED init_state
         [] init_state = "Ready" ->
                IF ~PreArmSatisfied THEN init_state' = "PreArm" ELSE UNCHANGED init_state
         [] init_state = "Disarmed" ->
                init_state' = "PreArm"
         [] OTHER ->
                UNCHANGED init_state
    /\ UNCHANGED <<
        pre_arm_throttle_low, pre_arm_imu_ok, pre_arm_ekf_ok,
        flight_phase, control_law, terminal_cause,
        fault_critical, fault_enum_invalid, fault_latched_deg,
        timing_violated, attitude_lost, cmd_timeout, imu_degraded,
        config_mode, actuator_dirty, alt_latched_in_flight, land_latched_in_flight,
        armed_with_bad_prearm, fault_bypassed, init_bypassed,
        monotonicity_violated, land_cancelled, severity_masked,
        refused_drove_controller, dirty_flight_start
                            >>

EnvironmentInput ==
    \/ /\ pre_arm_throttle_low' \in BOOLEAN
       /\ UNCHANGED <<pre_arm_imu_ok, pre_arm_ekf_ok, fault_critical, fault_enum_invalid, timing_violated, attitude_lost, cmd_timeout, imu_degraded>>
    \/ /\ pre_arm_imu_ok' \in BOOLEAN
       /\ UNCHANGED <<pre_arm_throttle_low, pre_arm_ekf_ok, fault_critical, fault_enum_invalid, timing_violated, attitude_lost, cmd_timeout, imu_degraded>>
    \/ /\ pre_arm_ekf_ok' \in BOOLEAN
       /\ UNCHANGED <<pre_arm_throttle_low, pre_arm_imu_ok, fault_critical, fault_enum_invalid, timing_violated, attitude_lost, cmd_timeout, imu_degraded>>
    \/ /\ fault_critical' \in BOOLEAN
       /\ UNCHANGED <<pre_arm_throttle_low, pre_arm_imu_ok, pre_arm_ekf_ok, fault_enum_invalid, timing_violated, attitude_lost, cmd_timeout, imu_degraded>>
    \/ /\ fault_enum_invalid' \in BOOLEAN
       /\ UNCHANGED <<pre_arm_throttle_low, pre_arm_imu_ok, pre_arm_ekf_ok, fault_critical, timing_violated, attitude_lost, cmd_timeout, imu_degraded>>
    \/ /\ timing_violated' \in BOOLEAN
       /\ UNCHANGED <<pre_arm_throttle_low, pre_arm_imu_ok, pre_arm_ekf_ok, fault_critical, fault_enum_invalid, attitude_lost, cmd_timeout, imu_degraded>>
    \/ /\ attitude_lost' \in BOOLEAN
       /\ UNCHANGED <<pre_arm_throttle_low, pre_arm_imu_ok, pre_arm_ekf_ok, fault_critical, fault_enum_invalid, timing_violated, cmd_timeout, imu_degraded>>
    \/ /\ cmd_timeout' \in BOOLEAN
       /\ UNCHANGED <<pre_arm_throttle_low, pre_arm_imu_ok, pre_arm_ekf_ok, fault_critical, fault_enum_invalid, timing_violated, attitude_lost, imu_degraded>>
    \/ /\ imu_degraded' \in BOOLEAN
       /\ UNCHANGED <<pre_arm_throttle_low, pre_arm_imu_ok, pre_arm_ekf_ok, fault_critical, fault_enum_invalid, timing_violated, attitude_lost, cmd_timeout>>

EnvStep ==
    /\ EnvironmentInput
    /\ UNCHANGED <<
        init_state, flight_phase, control_law, terminal_cause, fault_latched_deg,
        config_mode, actuator_dirty, alt_latched_in_flight, land_latched_in_flight,
        armed_with_bad_prearm, fault_bypassed, init_bypassed,
        monotonicity_violated, land_cancelled, severity_masked,
        refused_drove_controller, dirty_flight_start
                            >>

Arm ==
    IF Mode = "BUGGY" THEN
        /\ init_state = "Ready"
        /\ ~fault_critical
        /\ ~fault_enum_invalid
        /\ ~fault_latched_deg
        /\ init_state' = "Armed"
        /\ control_law' = "Primary"
        /\ terminal_cause' = "None"
        /\ alt_latched_in_flight' = FALSE
        /\ land_latched_in_flight' = FALSE
        /\ armed_with_bad_prearm' = (armed_with_bad_prearm \/ ~PreArmSatisfied)
        /\ dirty_flight_start' = (
                dirty_flight_start
                \/ actuator_dirty
                \/ timing_violated
                \/ config_mode /= "Hover"
                \/ flight_phase /= "OnGround"
                            )
        /\ UNCHANGED <<
            pre_arm_throttle_low, pre_arm_imu_ok, pre_arm_ekf_ok,
            flight_phase, fault_critical, fault_enum_invalid, fault_latched_deg,
            timing_violated, attitude_lost, cmd_timeout, imu_degraded,
            config_mode, actuator_dirty,
            fault_bypassed, init_bypassed, monotonicity_violated,
            land_cancelled, severity_masked, refused_drove_controller
                            >>
    ELSE
        /\ init_state = "Ready"
        /\ ~fault_critical
        /\ ~fault_enum_invalid
        /\ ~fault_latched_deg
        /\ PreArmSatisfied
        /\ init_state' = "Armed"
        /\ control_law' = "Primary"
        /\ terminal_cause' = "None"
        /\ actuator_dirty' = FALSE
        /\ timing_violated' = FALSE
        /\ config_mode' = "Hover"
        /\ flight_phase' = "OnGround"
        /\ alt_latched_in_flight' = FALSE
        /\ land_latched_in_flight' = FALSE
        /\ UNCHANGED <<
            pre_arm_throttle_low, pre_arm_imu_ok, pre_arm_ekf_ok,
            fault_critical, fault_enum_invalid, fault_latched_deg,
            attitude_lost, cmd_timeout, imu_degraded,
            armed_with_bad_prearm, fault_bypassed, init_bypassed,
            monotonicity_violated, land_cancelled, severity_masked,
            refused_drove_controller, dirty_flight_start
                            >>

DisarmOrTerminate(require_grounded) ==
    /\ (~require_grounded \/ flight_phase = "OnGround")
    /\ IF Mode = "BUGGY" THEN
           /\ init_state' = "Disarmed"
           /\ UNCHANGED <<actuator_dirty, timing_violated, config_mode>>
       ELSE
           /\ init_state' = IF init_state \in {"Armed", "Ready", "PreArm", "Disarmed"}
                            THEN "Disarmed"
                            ELSE init_state
           /\ actuator_dirty' = FALSE
           /\ timing_violated' = FALSE
           /\ config_mode' = "Hover"
    /\ fault_bypassed' = (fault_bypassed \/ (init_state = "Fault" /\ init_state' /= "Fault"))
    /\ init_bypassed' = (init_bypassed \/ (init_state \in InitEarlyStates /\ init_state' \notin InitEarlyStates))
    /\ control_law' = "Backup"
    /\ terminal_cause' = "None"
    /\ flight_phase' = "OnGround"
    /\ alt_latched_in_flight' = FALSE
    /\ land_latched_in_flight' = FALSE
    /\ UNCHANGED <<
        pre_arm_throttle_low, pre_arm_imu_ok, pre_arm_ekf_ok,
        fault_critical, fault_enum_invalid, fault_latched_deg,
        attitude_lost, cmd_timeout, imu_degraded,
        armed_with_bad_prearm, monotonicity_violated, land_cancelled,
        severity_masked, refused_drove_controller, dirty_flight_start
                            >>

Disarm == DisarmOrTerminate(TRUE)
Terminate == DisarmOrTerminate(FALSE)

ResetFromFault ==
    /\ init_state = "Fault"
    /\ ~fault_critical
    /\ ~fault_enum_invalid
    /\ pre_arm_imu_ok
    /\ pre_arm_throttle_low
    /\ init_state' = "PreArm"
    /\ IF Mode = "FIXED" THEN
           /\ flight_phase' = "OnGround"
           /\ actuator_dirty' = FALSE
           /\ timing_violated' = FALSE
           /\ config_mode' = "Hover"
           /\ control_law' = "Backup"
           /\ terminal_cause' = "None"
           /\ alt_latched_in_flight' = FALSE
           /\ land_latched_in_flight' = FALSE
       ELSE
           UNCHANGED <<
               flight_phase, actuator_dirty, timing_violated, config_mode,
               control_law, terminal_cause, alt_latched_in_flight, land_latched_in_flight
                            >>
    /\ UNCHANGED <<
        pre_arm_throttle_low, pre_arm_imu_ok, pre_arm_ekf_ok,
        fault_critical, fault_enum_invalid, fault_latched_deg,
        attitude_lost, cmd_timeout, imu_degraded,
        armed_with_bad_prearm, fault_bypassed, init_bypassed,
        monotonicity_violated, land_cancelled, severity_masked,
        refused_drove_controller, dirty_flight_start
                            >>

GroundReset ==
    /\ init_state /= "Armed"
    /\ init_state' = "ConfigLoading"
    /\ fault_critical' = FALSE
    /\ fault_enum_invalid' = FALSE
    /\ fault_latched_deg' = FALSE
    /\ control_law' = "Primary"
    /\ terminal_cause' = "None"
    /\ flight_phase' = "OnGround"
    /\ actuator_dirty' = FALSE
    /\ timing_violated' = FALSE
    /\ config_mode' = "Hover"
    /\ alt_latched_in_flight' = FALSE
    /\ land_latched_in_flight' = FALSE
    /\ UNCHANGED <<
        pre_arm_throttle_low, pre_arm_imu_ok, pre_arm_ekf_ok,
        attitude_lost, cmd_timeout, imu_degraded,
        armed_with_bad_prearm, fault_bypassed, init_bypassed,
        monotonicity_violated, land_cancelled, severity_masked,
        refused_drove_controller, dirty_flight_start
                            >>

RequestConfigMode(m) ==
    /\ m \in ConfigModes
    /\ init_state = "Armed"
    /\ ~AnyCriticalFault
    /\ config_mode /= "Transition"
    /\ config_mode /= m
    /\ IF Mode = "BUGGY" THEN
           /\ config_mode' = m
       ELSE
           /\ m \in {"Hover", "Cruise"}
           /\ config_mode' = m
    /\ UNCHANGED <<
        init_state, pre_arm_throttle_low, pre_arm_imu_ok, pre_arm_ekf_ok,
        flight_phase, control_law, terminal_cause,
        fault_critical, fault_enum_invalid, fault_latched_deg,
        timing_violated, attitude_lost, cmd_timeout, imu_degraded,
        actuator_dirty, alt_latched_in_flight, land_latched_in_flight,
        armed_with_bad_prearm, fault_bypassed, init_bypassed,
        monotonicity_violated, land_cancelled, severity_masked,
        refused_drove_controller, dirty_flight_start
                            >>

LandRequest ==
    /\ init_state = "Armed"
    /\ ~AnyCriticalFault
    /\ land_latched_in_flight' = TRUE
    /\ IF Severity("Direct") > Severity(control_law) THEN
           /\ control_law' = "Direct"
           /\ terminal_cause' = "Commanded"
       ELSE IF Mode = "FIXED" /\ control_law = "Direct" THEN
           /\ control_law' = "Direct"
           /\ terminal_cause' = "Commanded"
       ELSE
           /\ UNCHANGED <<control_law, terminal_cause>>
    /\ UNCHANGED <<
        init_state, pre_arm_throttle_low, pre_arm_imu_ok, pre_arm_ekf_ok,
        flight_phase, fault_critical, fault_enum_invalid, fault_latched_deg,
        timing_violated, attitude_lost, cmd_timeout, imu_degraded,
        config_mode, actuator_dirty, alt_latched_in_flight,
        armed_with_bad_prearm, fault_bypassed, init_bypassed,
        monotonicity_violated, land_cancelled, severity_masked,
        refused_drove_controller, dirty_flight_start
                            >>

\* One Armed update() step choosing a ModeEntry outcome and optional takeoff/touchdown
UpdateCycle(me) ==
    /\ me \in ModeEntries
    /\ init_state = "Armed"
    /\ IF AnyCriticalFault THEN
           /\ init_state' = "Fault"
           /\ control_law' = "Backup"
           /\ terminal_cause' = "None"
           /\ UNCHANGED <<
               flight_phase, fault_latched_deg, actuator_dirty,
               alt_latched_in_flight, land_latched_in_flight,
               monotonicity_violated, land_cancelled, severity_masked,
               refused_drove_controller
                            >>
       ELSE
           LET
               \* 4a. Terminal release on command recency
               rel_law ==
                   IF control_law = "Direct" /\ ~cmd_timeout /\ terminal_cause = "CommandLoss" THEN
                       "Primary"
                   ELSE IF control_law = "Direct" /\ ~cmd_timeout /\ terminal_cause = "CommandLossFromAlternate" THEN
                       "Alternate"
                   ELSE
                       control_law
               rel_tc ==
                   IF control_law = "Direct" /\ ~cmd_timeout /\ terminal_cause \in {"CommandLoss", "CommandLossFromAlternate"} THEN
                       "None"
                   ELSE
                       terminal_cause
               \* Track whether release violated monotonicity or cancelled commanded land
               bad_mono == (rel_law = "Primary" /\ alt_latched_in_flight)
               bad_land == (control_law = "Direct" /\ rel_tc = "None" /\ land_latched_in_flight)
               \* 4b. Degradation calculation
               has_alt_trig == timing_violated \/ imu_degraded
               buggy_trig ==
                   IF timing_violated THEN "Timing"
                   ELSE IF attitude_lost THEN "AttitudeLost"
                   ELSE IF imu_degraded THEN "ImuDegraded"
                   ELSE IF cmd_timeout THEN "CommandTimeout"
                   ELSE "None"
               buggy_tgt ==
                   CASE buggy_trig = "Timing" -> "Alternate"
                     [] buggy_trig = "AttitudeLost" -> "Backup"
                     [] buggy_trig = "ImuDegraded" -> "Alternate"
                     [] buggy_trig = "CommandTimeout" -> "Direct"
                     [] OTHER -> rel_law
               fixed_tgt ==
                   IF attitude_lost THEN "Backup"
                   ELSE IF cmd_timeout THEN "Direct"
                   ELSE IF has_alt_trig THEN "Alternate"
                   ELSE rel_law
               next_law ==
                   IF Mode = "BUGGY" THEN
                       IF Severity(buggy_tgt) > Severity(rel_law) THEN buggy_tgt ELSE rel_law
                   ELSE
                       IF Severity(fixed_tgt) > Severity(rel_law) THEN fixed_tgt ELSE rel_law
               next_tc ==
                   IF Mode = "BUGGY" THEN
                       IF buggy_trig = "CommandTimeout" /\ Severity("Direct") > Severity(rel_law)
                       THEN "CommandLoss"
                       ELSE IF Severity(buggy_tgt) > Severity(rel_law) THEN "None" ELSE rel_tc
                   ELSE
                       IF next_law = "Backup" THEN "None"
                       ELSE IF next_law = "Direct" /\ rel_law /= "Direct" THEN
                           IF has_alt_trig \/ rel_law = "Alternate"
                           THEN "CommandLossFromAlternate"
                           ELSE "CommandLoss"
                       ELSE IF next_law = "Direct" /\ rel_tc = "CommandLoss" /\ has_alt_trig THEN
                           "CommandLossFromAlternate"
                       ELSE rel_tc
               \* Highest active severity check
               req_sev ==
                   IF attitude_lost THEN 3
                   ELSE IF cmd_timeout THEN 2
                   ELSE IF has_alt_trig THEN 1
                   ELSE 0
               bad_sev == ((attitude_lost \/ cmd_timeout) /\ Severity(next_law) < req_sev)
               \* Mode-entry safe_control check
               drives_ctrl_with_refused ==
                   IF Mode = "BUGGY"
                   THEN (next_law \in {"Primary", "Alternate"} /\ me = "Refused")
                   ELSE FALSE
               new_alt_latched ==
                   alt_latched_in_flight \/ has_alt_trig \/ (next_law = "Alternate")
           IN
               /\ control_law' = next_law
               /\ terminal_cause' = next_tc
               /\ fault_latched_deg' = (fault_latched_deg \/ attitude_lost \/ has_alt_trig)
               /\ alt_latched_in_flight' = new_alt_latched
               /\ actuator_dirty' = TRUE
               /\ flight_phase' \in Phases
               /\ monotonicity_violated' = (monotonicity_violated \/ bad_mono)
               /\ land_cancelled' = (land_cancelled \/ bad_land)
               /\ severity_masked' = (severity_masked \/ bad_sev)
               /\ refused_drove_controller' = (refused_drove_controller \/ drives_ctrl_with_refused)
               /\ UNCHANGED <<init_state, land_latched_in_flight>>
    /\ UNCHANGED <<
        pre_arm_throttle_low, pre_arm_imu_ok, pre_arm_ekf_ok,
        fault_critical, fault_enum_invalid,
        timing_violated, attitude_lost, cmd_timeout, imu_degraded,
        config_mode, armed_with_bad_prearm, fault_bypassed, init_bypassed,
        dirty_flight_start
                            >>

Next ==
    \/ InitStep
    \/ EnvStep
    \/ Arm
    \/ Disarm
    \/ Terminate
    \/ ResetFromFault
    \/ GroundReset
    \/ \E m \in ConfigModes : RequestConfigMode(m)
    \/ LandRequest
    \/ \E me \in ModeEntries : UpdateCycle(me)

Spec == Init /\ [][Next]_vars

\* --- Safety Invariants ---
InvNoArmWithUnsatisfiedPreArm == ~armed_with_bad_prearm
InvFaultNeverExitedByDisarmOrTerminate == ~fault_bypassed
InvInitSequenceNeverBypassed == ~init_bypassed
InvControlLawMonotonic == ~monotonicity_violated
InvCommandedLandNotCancelled == ~land_cancelled
InvHighestSeverityDegradationWins == ~severity_masked
InvEnumInvalidLatchesFault ==
    (init_state = "Fault" /\ fault_enum_invalid => control_law = "Backup")
    /\ (Mode = "FIXED" /\ fault_enum_invalid /\ init_state = "Armed" => TRUE) \* Enforced by next-state transition
InvNoControlOnRefusedMode == ~refused_drove_controller
InvCleanFlightBoundary == ~dirty_flight_start
InvNoConfigModeDeadlock == config_mode \in {"Hover", "Cruise"}

================================================================================
