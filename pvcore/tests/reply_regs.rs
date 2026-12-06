// Reply worked example from cigar-box docs — check what our decode() accepts.
use pvcore::packet;

#[test]
fn reply_frame_decodes() {
    let pkt: Vec<u8> = "c0 15 10 05 50 ff ff 56 78 86 05 62 ab cd 56 78 21 5a 04 21 50 da 7f c8 99"
        .split(' ')
        .map(|b| u8::from_str_radix(b, 16).unwrap())
        .collect();
    assert!(pvcore::crc16::check([0x12, 0x34], &pkt), "CRC must pass");
    let d = packet::decode(&pkt).expect("decode must accept the reply frame");
    assert_eq!(d.source, 0x5678);
    assert_eq!(d.command, packet::Command::PositionReport);
}
