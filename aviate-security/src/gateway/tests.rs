//! Behavioral tests for the scheme-neutral admission boundary.
//!
//! These drive [`CommandGateway::admit`] with sealed claims built directly
//! (no crypto), so they exercise authorization, anti-replay, and receipt
//! stamping independently of any scheme. The MAVLink adapter's end-to-end
//! behavior against real signed frames is covered in
//! `tests/mavlink_interop.rs`.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use super::*;
use crate::anti_replay::NEW_STREAM_MAX_AGE_10US;
use crate::errors::{AuthError, GatewayError};
use crate::principal::Principal;
use aviate_hal_io::SystemCommand;

const FRESHNESS: FreshnessConfig = FreshnessConfig {
    initial_trusted_counter: TrustedCounter::NoTrustedTimeSource,
    new_stream_max_age: crate::NEW_STREAM_MAX_AGE_10US,
    counter_tick_us: 10,
    max_skew: NEW_STREAM_MAX_AGE_10US,
};

/// A gateway that authorizes one GCS principal: MAVLink key slot 5,
/// identity (1, 1) → GcsDatalink.
fn gateway() -> CommandGateway {
    let mut policy = SourcePolicy::new();
    policy
        .bind(Principal::mavlink(1, 1, 5), CommandSource::GcsDatalink)
        .expect("bind");
    CommandGateway::new(policy, FRESHNESS)
}

/// Seal a claim as an admission adapter would (crate-internal test access).
fn claim(principal: Principal, counter: u64, command: SystemCommand) -> AuthenticatedCommand {
    AuthenticatedCommand::seal(principal, counter, command)
}

fn mav(system_id: u8, component_id: u8, link_id: u8) -> Principal {
    Principal::mavlink(system_id, component_id, link_id)
}

#[test]
fn admit_mints_binding_source_and_freshness_from_the_claim() {
    let mut gw = gateway();
    let verified = gw
        .admit(claim(mav(1, 1, 5), 7000, SystemCommand::Arm), 42_000)
        .expect("an authenticated command from a bound principal is admitted");
    let r = verified.receipt();
    // Source comes from the authorization policy, not the claim.
    assert_eq!(r.source(), CommandSource::GcsDatalink);
    // Freshness sequence is the claim's authenticated counter.
    assert_eq!(r.sequence(), 7000);
    assert_eq!(r.authority_epoch(), 0);
    // Trusted receive time is the gateway's `now_us`.
    assert_eq!(r.received_at_us(), 42_000);
    assert!(matches!(verified.command(), SystemCommand::Arm));
}

#[test]
fn unbound_principal_is_unauthorized() {
    let mut gw = gateway();
    assert!(matches!(
        gw.admit(claim(mav(9, 9, 9), 7000, SystemCommand::Arm), 1_000),
        Err(GatewayError::Auth(AuthError::UnauthorizedSource))
    ));
}

/// Admission order is authorize → commit: an authenticated principal that
/// is not authorized must NOT occupy a replay slot. If replay committed
/// before authorization, the flood below would exhaust the bounded table
/// and lock out the legitimate principal.
#[test]
fn unauthorized_principals_cannot_exhaust_replay_slots() {
    let mut gw = gateway();

    for sys in 0..(crate::anti_replay::MAX_SIGNING_PEERS as u8 + 4) {
        let p = mav(sys.wrapping_add(2), 7, 5);
        assert!(matches!(
            gw.admit(claim(p, 9000, SystemCommand::Arm), 1_000),
            Err(GatewayError::Auth(AuthError::UnauthorizedSource))
        ));
    }

    // The legitimate bound principal still admits: no slot was consumed.
    assert!(
        gw.admit(claim(mav(1, 1, 5), 9001, SystemCommand::Arm), 2_000)
            .is_ok(),
        "unauthorized claims consumed replay capacity"
    );
}

/// The credential on slot 5 names identity (1, 1); the same key slot under
/// any other header identity is a different principal and is unauthorized.
#[test]
fn key_possession_cannot_impersonate_another_identity() {
    let mut gw = gateway();
    assert!(matches!(
        gw.admit(claim(mav(1, 2, 5), 7000, SystemCommand::Arm), 1_000),
        Err(GatewayError::Auth(AuthError::UnauthorizedSource))
    ));
}

#[test]
fn replayed_counter_is_rejected() {
    let mut gw = gateway();
    gw.admit(claim(mav(1, 1, 5), 5000, SystemCommand::Arm), 1_000)
        .unwrap();
    // Same principal, same (non-increasing) counter → replay.
    assert!(matches!(
        gw.admit(claim(mav(1, 1, 5), 5000, SystemCommand::Disarm), 2_000),
        Err(GatewayError::Auth(AuthError::ReplayAttack))
    ));
    // A strictly newer counter from the same principal is accepted.
    assert!(gw
        .admit(claim(mav(1, 1, 5), 5001, SystemCommand::Arm), 3_000)
        .is_ok());
}

#[test]
fn stale_new_stream_rejected_after_reboot() {
    // Gateway rebooted with a trusted counter ahead of captured traffic.
    let mut policy = SourcePolicy::new();
    policy
        .bind(Principal::mavlink(1, 1, 5), CommandSource::GcsDatalink)
        .unwrap();
    let mut gw = CommandGateway::new(
        policy,
        FreshnessConfig {
            initial_trusted_counter: TrustedCounter::Rtc(100_000_000),
            new_stream_max_age: crate::NEW_STREAM_MAX_AGE_10US,
            counter_tick_us: 10,
            max_skew: NEW_STREAM_MAX_AGE_10US,
        },
    );
    assert!(matches!(
        gw.admit(claim(mav(1, 1, 5), 1000, SystemCommand::Arm), 1_000),
        Err(GatewayError::Auth(AuthError::StaleNewStream { .. }))
    ));
}

#[test]
fn authority_epoch_advances_and_stamps_new_commands() {
    let mut gw = gateway();
    assert_eq!(gw.authority_epoch(), 0);
    gw.begin_authority_epoch();
    assert_eq!(gw.authority_epoch(), 1);
    let v = gw
        .admit(claim(mav(1, 1, 5), 100, SystemCommand::Arm), 100)
        .unwrap();
    assert_eq!(v.receipt().authority_epoch(), 1);
}

#[test]
fn into_command_erases_the_proof_exactly_once() {
    let mut gw = gateway();
    let v = gw
        .admit(claim(mav(1, 1, 5), 100, SystemCommand::Arm), 100)
        .unwrap();
    let bare: SystemCommand = v.into_command();
    assert!(matches!(bare, SystemCommand::Arm));
    // `v` is moved out; it cannot be reused (enforced by the compiler).
}

/// The failsafe capability is a process-wide singleton: the first take
/// succeeds, every later one fails. This is the ONLY caller of
/// `FailsafeAuthority::take()` in the suite — a second would race it.
#[test]
fn failsafe_authority_is_taken_exactly_once() {
    let authority = FailsafeAuthority::take().expect("first take yields the capability");
    let internal = TrustedInternalCommand::mint(SystemCommand::Disarm, &authority);
    assert!(matches!(internal.command(), SystemCommand::Disarm));
    assert!(FailsafeAuthority::take().is_none());
}

/// A gateway seeded from a realistic persisted high-water mark, with two
/// authorized principals.
fn two_peer_gateway(seed: u64) -> CommandGateway {
    let mut policy = SourcePolicy::new();
    policy
        .bind(Principal::mavlink(1, 1, 5), CommandSource::GcsDatalink)
        .expect("bind gcs");
    policy
        .bind(Principal::mavlink(1, 2, 6), CommandSource::Rc)
        .expect("bind rc");
    CommandGateway::new(
        policy,
        FreshnessConfig {
            initial_trusted_counter: TrustedCounter::Rtc(seed),
            new_stream_max_age: NEW_STREAM_MAX_AGE_10US,
            counter_tick_us: 10,
            max_skew: NEW_STREAM_MAX_AGE_10US,
        },
    )
}

#[test]
fn a_peer_whose_clock_reads_years_ahead_is_refused() {
    // MAVLink signing counters are 10 us ticks, so a decade is ~3e13.
    let seed = 1_000_000_000u64;
    let mut gw = two_peer_gateway(seed);
    let a_decade_ahead = seed + 31_536_000_000_000;

    let refused = gw.admit(claim(mav(1, 1, 5), a_decade_ahead, SystemCommand::Arm), 0);
    assert!(
        matches!(
            refused,
            Err(GatewayError::Auth(
                AuthError::CounterImplausiblyAhead { .. }
            ))
        ),
        "a counter local time cannot justify must be refused, got {refused:?}"
    );
}

#[test]
fn one_peers_bad_clock_cannot_lock_out_another_peer() {
    // The failure this guards: the trusted counter is a high-water mark
    // over peer-supplied values and is persisted, so one sender with a
    // wrong clock used to raise the first-frame floor for everyone else --
    // and the lockout survived the next reboot.
    let seed = 1_000_000_000u64;
    let mut gw = two_peer_gateway(seed);

    let _ = gw.admit(
        claim(mav(1, 1, 5), seed + 31_536_000_000_000, SystemCommand::Arm),
        0,
    );

    // A second principal presenting a perfectly current counter must still
    // be admitted.
    let ok = gw.admit(
        claim(mav(1, 2, 6), seed + 1000, SystemCommand::Disarm),
        1000,
    );
    assert!(ok.is_ok(), "second peer locked out: {ok:?}");

    // And the persisted floor must not have absorbed the bad value, or the
    // lockout would reappear on the next boot.
    assert!(
        gw.local_freshness_counter() < seed + 31_536_000_000_000,
        "the poisoned counter reached the persisted floor"
    );
}

#[test]
fn the_ceiling_grows_with_local_elapsed_time() {
    // A long-running session must keep accepting current counters: the
    // ceiling tracks the receiver's own clock rather than staying pinned
    // at the seed.
    let seed = 1_000_000_000u64;
    let mut gw = two_peer_gateway(seed);

    // Establish the local anchor with a current command at boot.
    gw.admit(claim(mav(1, 1, 5), seed + 1, SystemCommand::Arm), 0)
        .expect("first command at boot");

    // An hour later the peer's counter has advanced by an hour too. The
    // ceiling must have moved with local time, or a long-running session
    // would start refusing perfectly current commands.
    let an_hour_us = 3_600_000_000u64;
    let an_hour_counts = an_hour_us / 10;
    let ok = gw.admit(
        claim(mav(1, 1, 5), seed + an_hour_counts, SystemCommand::Disarm),
        an_hour_us,
    );
    assert!(
        ok.is_ok(),
        "an hour of uptime must justify an hour of counter: {ok:?}"
    );
}

#[test]
fn a_reboot_longer_than_the_skew_window_does_not_lock_out_the_operator() {
    // The hazard: `initial_trusted_counter` may be a persisted high-water
    // mark rather than an RTC reading, and then it is a lower bound on
    // "now" with unknown lag — however long power was off. A ceiling
    // measured from it treats that lag as clock error.
    //
    // Battery swap: the FC is off for two minutes, boots with the counter
    // it persisted, and the operator reconnects. Their counter is two
    // minutes ahead of the seed because two minutes really did pass.
    let seed = 1_000_000_000u64;
    let outage_counts = 120 * 100_000; // 120 s in 10 us ticks
    let mut policy = SourcePolicy::new();
    policy
        .bind(Principal::mavlink(1, 1, 5), CommandSource::GcsDatalink)
        .expect("bind gcs");
    let mut gw = CommandGateway::new(
        policy,
        FreshnessConfig {
            initial_trusted_counter: TrustedCounter::PersistedHighWater(seed),
            new_stream_max_age: NEW_STREAM_MAX_AGE_10US,
            counter_tick_us: 10,
            max_skew: NEW_STREAM_MAX_AGE_10US,
        },
    );

    let first = gw.admit(
        claim(mav(1, 1, 5), seed + outage_counts, SystemCommand::Arm),
        0,
    );
    assert!(
        first.is_ok(),
        "the operator's first command after a 2-minute outage must be \
         accepted, not read as a wrong clock: {first:?}"
    );
}

#[test]
fn idle_time_before_first_command_does_not_lock_out_synchronized_rtc_peer() {
    let seed = 1_000_000_000u64;
    let mut gw = two_peer_gateway(seed);

    // An unauthorized/rejected first frame must not mutate gateway state.
    assert!(matches!(
        gw.admit(claim(mav(9, 9, 9), seed + 1, SystemCommand::Arm), 0),
        Err(GatewayError::Auth(AuthError::UnauthorizedSource))
    ));
    // Replayed/implausibly-ahead frame must not lock in a bad anchor either.
    assert!(matches!(
        gw.admit(
            claim(mav(1, 1, 5), seed + 100_000_000, SystemCommand::Arm),
            65_000_000
        ),
        Err(GatewayError::Auth(
            AuthError::CounterImplausiblyAhead { .. }
        ))
    ));

    // Synchronized operator sends first command 65s (> max_skew = 60s) after boot.
    let idle_us = 65_000_000u64;
    let synced_counter = seed + idle_us / 10;
    let ok = gw.admit(
        claim(mav(1, 1, 5), synced_counter, SystemCommand::Arm),
        idle_us,
    );
    assert!(
        ok.is_ok(),
        "synchronized peer must not be locked out after idle boot: {ok:?}"
    );
}

#[test]
fn stale_tracked_command_from_before_epoch_recovery_is_rejected() {
    let seed = 1_000_000_000u64;
    let mut gw = two_peer_gateway(seed);

    // Accept one command at t = 0.
    gw.admit(claim(mav(1, 1, 5), seed + 1, SystemCommand::Arm), 0)
        .expect("initial arm admits");

    // Link lost for 120s, then recovery advances epoch at t = 120s.
    let recover_us = 120_000_000u64;
    gw.begin_authority_epoch_at(recover_us);

    // Old captured pre-recovery command (counter = seed + 2) arrives after recovery.
    let stale = gw.admit(
        claim(mav(1, 1, 5), seed + 2, SystemCommand::Disarm),
        recover_us,
    );
    assert!(
        matches!(
            stale,
            Err(GatewayError::Auth(AuthError::StaleNewStream { .. }))
        ),
        "stale pre-recovery command must not revive lapsed authority: {stale:?}"
    );
}
