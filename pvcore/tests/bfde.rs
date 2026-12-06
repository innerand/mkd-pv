use pvcore::crc16;
use pvcore::packet;

#[test]
fn real_captured_open_frame() {
    let full = [
        0xC0, 0x12, 0x00, 0x05, 0xDD, 0xFF, 0xFF, 0xEF, 0x5F, 0x86, 0x06, 0x21, 0x01, 0x02, 0x00,
        0xEF, 0x5F, 0x52, 0x55, 0x00, 0xB6, 0x7D,
    ];
    assert!(crc16::check([0xBF, 0xDE], &full));
    let d = packet::decode(&full).expect("decode");
    assert_eq!(d.source, 0xEF5F);
    assert_eq!(d.groups, &[1, 2]);
    assert_eq!(d.command, packet::Command::Open);
    assert_eq!(d.rc1, 0xDD);
    assert_eq!(d.rc2, 0x21);
}

#[test]
fn real_captured_stop_frame() {
    let full = [
        0xC0, 0x12, 0x00, 0x05, 0xE0, 0xFF, 0xFF, 0xEF, 0x5F, 0x86, 0x06, 0x24, 0x01, 0x02, 0x00,
        0xEF, 0x5F, 0x52, 0x53, 0x00, 0x2E, 0xAA,
    ];
    assert!(crc16::check([0xBF, 0xDE], &full));
    let d = packet::decode(&full).expect("decode");
    assert_eq!(d.command, packet::Command::Stop);
    assert_eq!(d.groups, &[1, 2]);
}

// Regression tests for hostile / truncated input: `decode()` must
// reject any frame shorter than the fixed-offset reads it performs
// (a CRC-valid 5-byte noise or crafted frame must not panic).
#[test]
fn decode_rejects_truncated_frames() {
    // CRC-valid-looking but far too short (len byte 0x01, 5 bytes).
    let short = [0xC0, 0x01, 0x00, 0x05, 0xAA];
    assert!(packet::looks_valid(&short));
    assert!(packet::decode(&short).is_none());

    // len == 7: slice length 11 (7+4) still short of pkt[11].
    let seven = [0xC0u8, 0x07, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    assert!(packet::decode(&seven).is_none());

    // Empty / header-only.
    assert!(packet::decode(&[]).is_none());
    let header_only = [0xC0, 0x00];
    assert!(packet::decode(&header_only).is_none());
}

// `over_packet` clamps a hostile length byte instead of slicing OOB.
#[test]
fn over_packet_clamps_hostile_len() {
    // len byte 0xFF with a 4-byte buffer: must not panic.
    let hostile = [0xC0u8, 0xFF, 0x01, 0x02];
    let _ = crc16::over_packet([0xBF, 0xDE], &hostile);
}
