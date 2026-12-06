use pvcore::packet::{self, Command};

// Reference worked examples (kds1729/cigar-box-blinds-hub docs/protocol.md),
// net 1234, remote abcd, group 01, blind 5678. CRC over rfID + frame.
fn check_frame(rfid: [u8; 2], frame: &[u8], expect_hex: &str) {
    let want: Vec<u8> = expect_hex
        .split_whitespace()
        .map(|b| u8::from_str_radix(b, 16).unwrap())
        .collect();
    assert_eq!(
        frame,
        &want[..],
        "mismatch:\n got {:02x?}\nwant {:02x?}",
        frame,
        want
    );
    assert!(pvcore::crc16::check(rfid, frame));
}

#[test]
fn groups_position_query_example() {
    // "Position query, group 1": 1234c0 13 00 05 49 ff ff ab cd 86 06 4f 01 00 ab cd 3f 5a 02 3f 50 94 f1
    let mut out = [0u8; 33];
    let tail = [0x3Fu8, 0x5A, 0x02, 0x3F, 0x50];
    let n =
        packet::build_groups_frame_raw(&mut out, [0x12, 0x34], 0xABCD, &[0x01], &tail, 0x49, 0x4F)
            .unwrap();
    check_frame(
        [0x12, 0x34],
        &out[..n],
        "c0 13 00 05 49 ff ff ab cd 86 06 4f 01 00 ab cd 3f 5a 02 3f 50 94 f1",
    );
}

#[test]
fn hub_set_position_example() {
    // "Set position 0x7fff, as the hub, to blind 5678":
    // 1234c0 15 00 05 48 ff ff 00 00 86 05 48 56 78 00 00 3f 5a 04 40 50 ff 7f 34 7c
    let mut out = [0u8; 33];
    let n = packet::build_unicast_frame(
        &mut out,
        [0x12, 0x34],
        0x5678,
        &packet::set_position_tail(0x7FFF),
        0x48,
    )
    .unwrap();
    check_frame(
        [0x12, 0x34],
        &out[..n],
        "c0 15 00 05 48 ff ff 00 00 86 05 48 56 78 00 00 3f 5a 04 40 50 ff 7f 34 7c",
    );
}

#[test]
fn position_report_decode() {
    // "Blind 5678 reporting 0x7fda to the remote":
    // 1234c0 15 10 05 50 ff ff 56 78 86 05 62 ab cd 56 78 21 5a 04 21 50 da 7f c8 99
    let frame: Vec<u8> = "15 10 05 50 ff ff 56 78 86 05 62 ab cd 56 78 21 5a 04 21 50 da 7f"
        .split(' ')
        .map(|b| u8::from_str_radix(b, 16).unwrap())
        .collect();
    let mut pkt = vec![0xC0];
    pkt.extend(frame);
    let d = packet::decode(&pkt).unwrap();
    assert_eq!(d.source, 0x5678, "blind id is the source");
    assert_eq!(d.addr_type, packet::ADDR_UNICAST);
    assert_eq!(d.destination, 0xABCD, "addressed to the remote");
    assert_eq!(d.command, Command::PositionReport);
    assert_eq!(packet::parse_position_report(d.body), Some(0x7FDA));
    let pct = (0x7FDAu32 * 100 + 0xFFFF / 2) / 0xFFFF;
    assert_eq!(pct, 50, "0x7fda rounds to 50%");
}
