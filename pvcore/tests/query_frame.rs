// Verify the TX query frame matches the cigar-box worked example shape:
// same layout as `c0 13 00 05 49 ff ff ab cd 86 06 4f 01 00 ab cd 3f 5a 02 3f 50 94 f1`
use pvcore::packet;

#[test]
fn query_frame_layout() {
    let mut out = [0u8; 33];
    let n = packet::build_groups_frame_raw(
        &mut out,
        [0x12, 0x34],
        0xABCD,
        &[0x01],
        &packet::POS_QUERY,
        0x49,
        0x4F,
    )
    .unwrap();
    let want: Vec<u8> = "c0 13 00 05 49 ff ff ab cd 86 06 4f 01 00 ab cd 3f 5a 02 3f 50 94 f1"
        .split(' ')
        .map(|b| u8::from_str_radix(b, 16).unwrap())
        .collect();
    assert_eq!(&out[..n], &want[..]);
}
