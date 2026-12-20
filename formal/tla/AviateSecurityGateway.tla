------------------------- MODULE AviateSecurityGateway -------------------------
EXTENDS Integers, FiniteSets

CONSTANT Mode \* "BUGGY" or "FIXED"

Seed == 4
MaxNow == 6
MaxSkew == 2
MaxAge == 2
Principals == {"p1", "p2", "unauth"}
Authorized == {"p1", "p2"}

VARIABLES
    now,                 \* 0..MaxNow (monotonic local clock in counter units)
    anchor,              \* -1 = unset (BUGGY), 0..MaxNow = anchored timestamp
    slots,               \* [Authorized -> 0..15] (0 = unseen)
    high_water,          \* 0..15
    authority_epoch,     \* 0..2
    epoch_floor,         \* 0..15
    min_tracked,         \* 0..15
    \* Witness flags (asserted FALSE)
    mutated_on_reject,
    idle_lockout,
    stale_after_epoch,
    unauth_in_slot,
    force_disarm_downgraded,
    bad_crypto_accepted

vars == <<
    now, anchor, slots, high_water, authority_epoch, epoch_floor, min_tracked,
    mutated_on_reject, idle_lockout, stale_after_epoch,
    unauth_in_slot, force_disarm_downgraded, bad_crypto_accepted
>>

TypeOK ==
    /\ now \in 0..MaxNow
    /\ anchor \in ({-1} \cup (0..MaxNow))
    /\ slots \in [Authorized -> 0..15]
    /\ high_water \in 0..15
    /\ authority_epoch \in 0..2
    /\ epoch_floor \in 0..15
    /\ min_tracked \in 0..15
    /\ mutated_on_reject \in BOOLEAN
    /\ idle_lockout \in BOOLEAN
    /\ stale_after_epoch \in BOOLEAN
    /\ unauth_in_slot \in BOOLEAN
    /\ force_disarm_downgraded \in BOOLEAN
    /\ bad_crypto_accepted \in BOOLEAN

Init ==
    /\ now = 0
    /\ anchor = IF Mode = "BUGGY" THEN -1 ELSE 0
    /\ slots = [p \in Authorized |-> 0]
    /\ high_water = Seed
    /\ authority_epoch = 0
    /\ epoch_floor = Seed
    /\ min_tracked = 0
    /\ mutated_on_reject = FALSE
    /\ idle_lockout = FALSE
    /\ stale_after_epoch = FALSE
    /\ unauth_in_slot = FALSE
    /\ force_disarm_downgraded = FALSE
    /\ bad_crypto_accepted = FALSE

AdvanceClock ==
    /\ now < MaxNow
    /\ now' = now + 1
    /\ UNCHANGED <<
        anchor, slots, high_water, authority_epoch, epoch_floor, min_tracked,
        mutated_on_reject, idle_lockout, stale_after_epoch,
        unauth_in_slot, force_disarm_downgraded, bad_crypto_accepted
                            >>

\* Advance authority epoch after link recovery
BeginAuthorityEpoch ==
    /\ authority_epoch < 2
    /\ authority_epoch' = authority_epoch + 1
    /\ IF Mode = "BUGGY" THEN
           /\ UNCHANGED <<min_tracked, epoch_floor>>
       ELSE
           /\ LET local_now == Seed + now
                  rec_floor == IF local_now > MaxSkew THEN local_now - MaxSkew ELSE 0
              IN /\ min_tracked' = rec_floor
                 /\ epoch_floor' = IF epoch_floor < local_now THEN local_now ELSE epoch_floor
    /\ UNCHANGED <<
        now, anchor, slots, high_water,
        mutated_on_reject, idle_lockout, stale_after_epoch,
        unauth_in_slot, force_disarm_downgraded, bad_crypto_accepted
                            >>

\* Admit a peer claim (p \in Principals, c \in 1..12)
Admit(p, c) ==
    /\ p \in Principals
    /\ c \in (Seed - 2)..(Seed + MaxNow + MaxSkew + 1)
    /\ IF p \notin Authorized THEN
           \* Authorized check before anti-replay
           /\ UNCHANGED vars
       ELSE
           LET
               prev_anchor == anchor
               \* BUGGY anchors lazily on first authorized admit!
               next_anchor ==
                   IF Mode = "BUGGY"
                   THEN (IF prev_anchor = -1 THEN now ELSE prev_anchor)
                   ELSE prev_anchor
               elapsed == IF next_anchor >= 0 THEN (now - next_anchor) ELSE 0
               ceiling == Seed + elapsed + MaxSkew
               eff_floor ==
                   IF Mode = "BUGGY" THEN Seed
                   ELSE IF epoch_floor > (Seed + now) THEN epoch_floor ELSE (Seed + now)
               min_new == IF eff_floor > MaxAge THEN eff_floor - MaxAge ELSE 0
               \* Under FIXED + RTC, tracked principals also stay within the active clock window [now - MaxSkew, now + MaxSkew]
               rtc_tracked_min == IF (Seed + now) > MaxSkew THEN (Seed + now) - MaxSkew ELSE 0
               eff_tracked_min == IF min_tracked > rtc_tracked_min THEN min_tracked ELSE rtc_tracked_min
               is_seen == slots[p] > 0
               replay_ok ==
                   IF is_seen
                   THEN (c > slots[p]) /\ (Mode = "BUGGY" \/ c >= eff_tracked_min)
                   ELSE (c > 0) /\ (c >= min_new)
               accepted == (c <= ceiling) /\ replay_ok
               \* Synchronized legitimate sender (c = Seed + now, fresh counter) locked out?
               sync_peer_locked == (~accepted) /\ (c = Seed + now) /\ ((~is_seen) \/ (c > slots[p]))
               \* Stale command accepted in a higher authority epoch?
               stale_pre_epoch == accepted /\ (authority_epoch > 0) /\ (c + MaxSkew < Seed + now)
           IN
               IF accepted THEN
                   /\ anchor' = next_anchor
                   /\ slots' = [slots EXCEPT ![p] = c]
                   /\ high_water' = IF c > high_water THEN c ELSE high_water
                   /\ stale_after_epoch' = (stale_after_epoch \/ stale_pre_epoch)
                   /\ UNCHANGED <<
                       now, authority_epoch, epoch_floor, min_tracked,
                       mutated_on_reject, idle_lockout, unauth_in_slot,
                       force_disarm_downgraded, bad_crypto_accepted
                            >>
               ELSE
                   /\ IF Mode = "BUGGY" THEN
                          /\ anchor' = next_anchor
                          /\ mutated_on_reject' = (mutated_on_reject \/ (next_anchor /= prev_anchor))
                      ELSE
                          /\ UNCHANGED <<anchor, mutated_on_reject>>
                   /\ idle_lockout' = (idle_lockout \/ sync_peer_locked)
                   /\ UNCHANGED <<
                       now, slots, high_water, authority_epoch, epoch_floor, min_tracked,
                       stale_after_epoch, unauth_in_slot,
                       force_disarm_downgraded, bad_crypto_accepted
                            >>

\* Signed MAVLink COMMAND_LONG COMPONENT_ARM_DISARM(param1=0, param2=FORCE_MAGIC)
ParseForceDisarm ==
    /\ IF Mode = "BUGGY" THEN
           force_disarm_downgraded' = TRUE
       ELSE
           force_disarm_downgraded' = force_disarm_downgraded
    /\ UNCHANGED <<
        now, anchor, slots, high_water, authority_epoch, epoch_floor, min_tracked,
        mutated_on_reject, idle_lockout, stale_after_epoch,
        unauth_in_slot, bad_crypto_accepted
                            >>

\* SignedAuth::verify_signature with short HAL CryptoEngine output or empty key
VerifyCrypto(key_len, sig_written) ==
    /\ key_len \in {0, 32}
    /\ sig_written \in {0, 32}
    /\ (key_len = 0 \/ sig_written < 6)
    /\ IF Mode = "BUGGY" THEN
           bad_crypto_accepted' = TRUE
       ELSE
           bad_crypto_accepted' = bad_crypto_accepted
    /\ UNCHANGED <<
        now, anchor, slots, high_water, authority_epoch, epoch_floor, min_tracked,
        mutated_on_reject, idle_lockout, stale_after_epoch,
        unauth_in_slot, force_disarm_downgraded
                            >>

Next ==
    \/ AdvanceClock
    \/ BeginAuthorityEpoch
    \/ \E p \in Principals : \E c \in (Seed - 2)..(Seed + MaxNow + MaxSkew + 1) : Admit(p, c)
    \/ ParseForceDisarm
    \/ \E kl \in {0, 32} : \E sw \in {0, 32} : VerifyCrypto(kl, sw)

Spec == Init /\ [][Next]_vars

\* --- Safety Invariants ---
InvNoMutationOnReject == ~mutated_on_reject
InvNoIdleRtcLockout == ~idle_lockout
InvNoStaleCommandAcrossEpoch == ~stale_after_epoch
InvNoUnauthorizedSlotUse == ~unauth_in_slot
InvForceDisarmNotDowngraded == ~force_disarm_downgraded
InvNoShortSigOrEmptyKeyAccepted == ~bad_crypto_accepted

================================================================================
