------------------------- MODULE AviateBootloader -------------------------
EXTENDS Integers

CONSTANT Mode \* "BUGGY" or "FIXED"

VARIABLES
    crash_detected,
    want_bootloader,
    app_valid,
    in_dfu,
    flashed_after_crash,
    dfu_entries_after_flash,
    last_boot_target \* "None", "Dfu", "App"

vars == <<
    crash_detected, want_bootloader, app_valid,
    in_dfu, flashed_after_crash, dfu_entries_after_flash, last_boot_target
>>

TypeOK ==
    /\ crash_detected \in BOOLEAN
    /\ want_bootloader \in BOOLEAN
    /\ app_valid \in BOOLEAN
    /\ in_dfu \in BOOLEAN
    /\ flashed_after_crash \in BOOLEAN
    /\ dfu_entries_after_flash \in 0..3
    /\ last_boot_target \in {"None", "Dfu", "App"}

Init ==
    /\ crash_detected \in BOOLEAN
    /\ want_bootloader \in BOOLEAN
    /\ app_valid \in BOOLEAN
    /\ in_dfu = FALSE
    /\ flashed_after_crash = FALSE
    /\ dfu_entries_after_flash = 0
    /\ last_boot_target = "None"

\* Execute boot_sequence() at power-on / reset
BootSequence ==
    /\ ~in_dfu
    /\ IF crash_detected THEN
           /\ crash_detected' = FALSE
           /\ want_bootloader' = IF Mode = "FIXED" THEN FALSE ELSE want_bootloader
           /\ in_dfu' = TRUE
           /\ last_boot_target' = "Dfu"
           /\ dfu_entries_after_flash' =
                  IF flashed_after_crash /\ dfu_entries_after_flash < 3
                  THEN dfu_entries_after_flash + 1
                  ELSE dfu_entries_after_flash
           /\ UNCHANGED <<app_valid, flashed_after_crash>>
       ELSE IF want_bootloader THEN
           /\ want_bootloader' = FALSE
           /\ in_dfu' = TRUE
           /\ last_boot_target' = "Dfu"
           /\ dfu_entries_after_flash' =
                  IF flashed_after_crash /\ dfu_entries_after_flash < 3
                  THEN dfu_entries_after_flash + 1
                  ELSE dfu_entries_after_flash
           /\ UNCHANGED <<crash_detected, app_valid, flashed_after_crash>>
       ELSE IF app_valid THEN
           /\ last_boot_target' = "App"
           /\ UNCHANGED <<
               crash_detected, want_bootloader, app_valid,
               in_dfu, flashed_after_crash, dfu_entries_after_flash
                            >>
       ELSE
           /\ in_dfu' = TRUE
           /\ last_boot_target' = "Dfu"
           /\ dfu_entries_after_flash' =
                  IF flashed_after_crash /\ dfu_entries_after_flash < 3
                  THEN dfu_entries_after_flash + 1
                  ELSE dfu_entries_after_flash
           /\ UNCHANGED <<crash_detected, want_bootloader, app_valid, flashed_after_crash>>

\* Complete DFU flash and reboot MCU
CompleteDfuFlashAndReboot ==
    /\ in_dfu
    /\ app_valid' = TRUE
    /\ in_dfu' = FALSE
    /\ flashed_after_crash' = TRUE
    /\ UNCHANGED <<
        crash_detected, want_bootloader, dfu_entries_after_flash, last_boot_target
                            >>

\* Re-trigger crash or DFU intentionally only when running the app
AppCrashOrDfu ==
    /\ last_boot_target = "App"
    /\ ~in_dfu
    /\ \/ crash_detected' = TRUE /\ UNCHANGED want_bootloader
       \/ want_bootloader' = TRUE /\ UNCHANGED crash_detected
    /\ flashed_after_crash' = FALSE
    /\ dfu_entries_after_flash' = 0
    /\ UNCHANGED <<app_valid, in_dfu, last_boot_target>>

Next ==
    \/ BootSequence
    \/ CompleteDfuFlashAndReboot
    \/ AppCrashOrDfu

Spec == Init /\ [][Next]_vars

\* --- Safety Invariants ---
InvNoDoubleDfuTrap == dfu_entries_after_flash = 0
InvAppBootRequiresValidApp == (last_boot_target = "App") => app_valid

================================================================================
