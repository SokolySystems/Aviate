use super::*;
use crate::mavlink::protocol::serialize_mavlink;

// COMMAND_LONG, command=400 (COMPONENT_ARM_DISARM), param1=1.0,
// unsigned. Golden frame produced by pymavlink 2.4.41
// (pymavlink.dialects.v20.common, srcSystem=1, srcComponent=1).
const PYMAVLINK_ARM: &[u8] = &[
    0xFD, 0x1E, 0x00, 0x00, 0x07, 0x01, 0x01, 0x4C, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3F, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x90, 0x01, 0xCA, 0xEA,
];

// HEARTBEAT (msgid 0), unsigned — parses fine but has no
// system-command mapping. Same pymavlink provenance.
const PYMAVLINK_HEARTBEAT: &[u8] = &[
    0xFD, 0x09, 0x00, 0x00, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00,
    0x00, 0x04, 0x03, 0x96, 0x44,
];

#[test]
fn arm_frame_decodes_to_arm_command() {
    let parsed = match parse_system_command(
        PYMAVLINK_ARM,
        LocalAddress {
            system_id: 1,
            component_id: 1,
        },
    ) {
        Ok(p) => p,
        Err(e) => unreachable!("golden ARM frame must parse: {e:?}"),
    };
    assert!(matches!(parsed.command, SystemCommand::Arm));
    assert!(parsed.signature.is_none());
}

#[test]
fn disarm_maps_from_param1_zero() {
    let msg = MavMessage::CommandLong(CommandLong {
        param1: 0.0,
        param2: 0.0,
        param3: 0.0,
        param4: 0.0,
        param5: 0.0,
        param6: 0.0,
        param7: 0.0,
        command: mav_cmd::COMPONENT_ARM_DISARM,
        target_system: 1,
        target_component: 1,
        confirmation: 0,
    });
    let mut buf = [0u8; 64];
    let len = serialize_mavlink(&msg, 3, 1, 1, &mut buf).unwrap_or(0);
    assert!(len > 0);
    assert!(matches!(
        parse_system_command(
            &buf[..len],
            LocalAddress {
                system_id: 1,
                component_id: 1
            }
        )
        .map(|p| p.command),
        Ok(SystemCommand::Disarm)
    ));
}

#[test]
fn force_disarm_magic_maps_to_emergency_terminate() {
    let msg = MavMessage::CommandLong(CommandLong {
        param1: 0.0,
        param2: FORCE_ARM_DISARM_MAGIC,
        param3: 0.0,
        param4: 0.0,
        param5: 0.0,
        param6: 0.0,
        param7: 0.0,
        command: mav_cmd::COMPONENT_ARM_DISARM,
        target_system: 1,
        target_component: 1,
        confirmation: 0,
    });
    let mut buf = [0u8; 64];
    let len = serialize_mavlink(&msg, 4, 1, 1, &mut buf).unwrap_or(0);
    assert!(len > 0);
    assert!(matches!(
        parse_system_command(
            &buf[..len],
            LocalAddress {
                system_id: 1,
                component_id: 1
            }
        )
        .map(|p| p.command),
        Ok(SystemCommand::EmergencyTerminate)
    ));
}

/// Bytes past the parsed frame sit outside any signature coverage, so
/// a buffer that is not exactly one frame is rejected.
#[test]
fn trailing_bytes_are_rejected() {
    let mut buf = [0u8; 64];
    let n = PYMAVLINK_ARM.len();
    buf[..n].copy_from_slice(PYMAVLINK_ARM);
    buf[n] = 0xAA;
    assert!(matches!(
        parse_system_command(&buf[..n + 1], LocalAddress { system_id: 1, component_id: 1 }),
        Err(LinkError::FrameLengthMismatch {
            frame_len,
            consumed,
        }) if frame_len == n + 1 && consumed == n
    ));
}

#[test]
fn unmapped_message_is_rejected() {
    assert!(matches!(
        parse_system_command(
            PYMAVLINK_HEARTBEAT,
            LocalAddress {
                system_id: 1,
                component_id: 1
            }
        ),
        Err(LinkError::UnsupportedMsg)
    ));
}

struct DummyRx;
impl aviate_hal_io::transport::FrameRx for DummyRx {
    fn try_recv(
        &mut self,
        _buf: &mut [u8],
    ) -> Result<usize, aviate_hal_io::transport::TransportError> {
        Ok(0)
    }
}

#[test]
fn legacy_map_command_long_rejects_nan_and_malformed_param1() {
    for bogus in [f32::NAN, 0.5, -1.0, 2.0] {
        let cmd = CommandLong {
            param1: bogus,
            param2: 0.0,
            param3: 0.0,
            param4: 0.0,
            param5: 0.0,
            param6: 0.0,
            param7: 0.0,
            command: mav_cmd::COMPONENT_ARM_DISARM,
            target_system: 1,
            target_component: 1,
            confirmation: 0,
        };
        assert!(MavlinkCommandLink::<DummyRx>::map_command_long_for_test(&cmd).is_none());
    }
}

mod addressing_tests {
    use super::*;
    use crate::mavlink::protocol::{serialize_mavlink, CommandLong, MavMessage};

    const US: LocalAddress = LocalAddress {
        system_id: 1,
        component_id: 1,
    };

    /// An arm/disarm COMMAND_LONG aimed at `(target_system, target_component)`.
    fn addressed(target_system: u8, target_component: u8, param1: f32) -> ([u8; 280], usize) {
        let msg = MavMessage::CommandLong(CommandLong {
            target_system,
            target_component,
            command: mav_cmd::COMPONENT_ARM_DISARM,
            confirmation: 0,
            param1,
            param2: 0.0,
            param3: 0.0,
            param4: 0.0,
            param5: 0.0,
            param6: 0.0,
            param7: 0.0,
        });
        let mut buf = [0u8; 280];
        let n = serialize_mavlink(&msg, 0, 255, 190, &mut buf).unwrap_or(0);
        assert!(n > 0, "serialize failed");
        (buf, n)
    }

    #[test]
    fn a_command_for_this_vehicle_is_accepted() {
        let (buf, n) = addressed(1, 1, 1.0);
        let parsed = parse_system_command(&buf[..n], US);
        assert!(
            matches!(
                parsed,
                Ok(ParsedSystemCommand {
                    command: SystemCommand::Arm,
                    ..
                })
            ),
            "a command addressed to us must be accepted: {parsed:?}"
        );
    }

    #[test]
    fn a_broadcast_command_is_accepted() {
        let (buf, n) = addressed(0, 0, 1.0);
        assert!(parse_system_command(&buf[..n], US).is_ok());
    }

    #[test]
    fn a_command_for_another_vehicle_is_refused() {
        let (buf, n) = addressed(2, 1, 0.0);
        assert!(
            matches!(
                parse_system_command(&buf[..n], US),
                Err(LinkError::WrongAddressee {
                    target_system: 2,
                    ..
                })
            ),
            "a disarm aimed at another vehicle must not be honoured here"
        );
    }

    #[test]
    fn a_command_for_another_component_is_refused() {
        let (buf, n) = addressed(1, 42, 0.0);
        assert!(matches!(
            parse_system_command(&buf[..n], US),
            Err(LinkError::WrongAddressee {
                target_component: 42,
                ..
            })
        ));
    }

    #[test]
    fn a_malformed_arm_parameter_is_refused_rather_than_read_as_disarm() {
        for bogus in [f32::NAN, 0.5, -1.0, 7.0] {
            let (buf, n) = addressed(1, 1, bogus);
            assert!(
                matches!(
                    parse_system_command(&buf[..n], US),
                    Err(LinkError::UnsupportedMsg)
                ),
                "param1={bogus} must be refused, not decoded"
            );
        }
    }
}
