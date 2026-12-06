//! PowerView packet layout, parsing, and burst dedupe.
//!
//! Ground truth: RFPowerView `rf_PacketParser.cpp` / `PacketTypes.h`,
//! lmorchard protocol notes.
//!
//! Buffer layout (`pkt[0] == HEADER`, `pkt[1] == len`):
//! ```text
//! [0]      0xC0 header
//! [1]      len: bytes after this one, excluding the 2 CRC bytes (<= 28)
//! [2]      0x00 on TX (0x10 seen on RX copies)
//! [3]      0x05
//! [4]      rc1 (rolling counter, one byte per remote press)
//! [5..6]   0xFFFF
//! [7..8]   physical source (remote address, e.g. 0x1D84 → [7]=1D, [8]=84)
//! [9]      0x86
//! [10]     addr type: 0x04 broadcast, 0x05 unicast, 0x06 groups
//! [11]     rc2 (rolling counter, second byte; also increments per press)
//! ```
//! Then per addr type:
//! * broadcast: `[12..13]` = source, dataOffset = 14
//! * unicast:   `[12..13]` = destination, `[14..15]` = source, dataOffset = 16
//! * groups:    `[12..]` = group bytes until a 0x00 terminator, then
//!   2 source bytes, dataOffset = terminator_index + 3
//!
//! Commands at dataOffset (each +1 trailing 0x00, size 0x11 total):
//! `52 53` stop, `52 44` close, `52 55` open, `52 4C` close-slow,
//! `52 52` open-slow, `52 48` favorite.
//! Field frames: `21 5A` field report, `3F 5A` field command.

pub const HEADER: u8 = 0xC0;
/// Protocol maximum for the length byte. Note the firmware's 32-byte
/// DMA window (rfID + header must fit before the payload) makes the
/// *effectively decodable* maximum ≈ 25-26 — real PowerView frames
/// observed so far are ≤ ~21 bytes, so this constant only bounds the
/// sanity checks, not what actually decodes on air.
pub const MAX_LEN: usize = 28;

/// addr type byte at `pkt[10]`
pub const ADDR_BROADCAST: u8 = 0x04;
pub const ADDR_UNICAST: u8 = 0x05;
pub const ADDR_GROUPS: u8 = 0x06;

/// Known-good header/len sanity check (same as reference parser).
pub fn looks_valid(pkt: &[u8]) -> bool {
    !pkt.is_empty() && pkt[0] == HEADER && (pkt[1] as usize) <= MAX_LEN
}

/// Raw command / field bytes starting at dataOffset (after `21 5A` or `3F 5A`,
/// the two command bytes themselves are *not* included in the return).
///
/// Returns None if the frame doesn't start with a known field-frame prefix.
#[allow(dead_code)] // currently unused by the firmware; kept for host-side tools
pub fn command_bytes(pkt: &[u8], data_offset: usize) -> Option<&[u8]> {
    let len = *pkt.get(1)? as usize;
    let end = len + 2; // last data byte index + 1 (CRC starts here)
    if end > pkt.len() {
        return None;
    }
    if data_offset + 2 > end {
        return None;
    }
    match &pkt[data_offset..data_offset + 2] {
        [0x21, 0x5A] | [0x3F, 0x5A] => Some(&pkt[data_offset + 2..end]),
        _ => None,
    }
}

/// A decoded command frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    Stop,
    Close,
    Open,
    CloseSlow,
    OpenSlow,
    Favorite,
    /// `21 5A` field report — a blind's position report.
    PositionReport,
    /// `3F 5A` field command — position query (FETCH) / set (SET).
    #[allow(clippy::enum_variant_names)]
    PositionCommand,
    Unknown(u8, u8),
}

impl Command {
    pub fn parse(cmd: &[u8]) -> Self {
        match cmd {
            [0x52, 0x53, ..] => Command::Stop,
            [0x52, 0x44, ..] => Command::Close,
            [0x52, 0x55, ..] => Command::Open,
            [0x52, 0x4C, ..] => Command::CloseSlow,
            [0x52, 0x52, ..] => Command::OpenSlow,
            [0x52, 0x48, ..] => Command::Favorite,
            [0x21, 0x5A, ..] => Command::PositionReport,
            [0x3F, 0x5A, ..] => Command::PositionCommand,
            [a, b, ..] => Command::Unknown(*a, *b),
            _ => Command::Unknown(0, 0),
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Command::Stop => "stop",
            Command::Close => "close",
            Command::Open => "open",
            Command::CloseSlow => "close-slow",
            Command::OpenSlow => "open-slow",
            Command::Favorite => "favorite",
            Command::PositionReport => "pos-report",
            Command::PositionCommand => "pos-cmd",
            Command::Unknown(..) => "unknown",
        }
    }

    /// The 3-byte air tail for the six motion commands (`52 xx 00`).
    pub fn tail(self) -> [u8; 3] {
        match self {
            Command::Stop => [0x52, 0x53, 0x00],
            Command::Close => [0x52, 0x44, 0x00],
            Command::Open => [0x52, 0x55, 0x00],
            Command::CloseSlow => [0x52, 0x4C, 0x00],
            Command::OpenSlow => [0x52, 0x52, 0x00],
            Command::Favorite => [0x52, 0x48, 0x00],
            _ => [0x52, 0x53, 0x00],
        }
    }
}

/// One parsed field from a `21 5A` / `3F 5A` field frame.
///
/// Field layout from offset 18 in the reference parser: lenByte, type
/// (0x40 SET / 0x3F FETCH / 0x21 VALUE), identifier, optional value bytes
/// (1-2 bytes, 16-bit little-endian: low byte first).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(dead_code)] // currently unused by the firmware; kept for host-side tools
pub struct Field {
    pub ftype: u8,
    pub identifier: u8,
    pub value: u16,
}

/// Iterate fields of a field frame body (`command_bytes` output slice).
/// Skips malformed trailing bytes (advances at least 1 byte per field).
#[allow(dead_code)] // currently unused by the firmware; kept for host-side tools
pub fn fields(body: &[u8]) -> impl Iterator<Item = Field> + '_ {
    let mut i = 0usize;
    core::iter::from_fn(move || {
        if i + 2 > body.len() {
            return None;
        }
        if i >= body.len() {
            return None;
        }
        let flen = body[i] as usize;
        // `i + 1 + flen > body.len()` alone lets a field END exactly
        // at the buffer edge and still read `body[i + 4]` OOB for
        // flen == 3 (value's low byte at i+3, high at i+4). Require
        // the full value to be inside.
        if flen == 0 || flen > 4 || i + 1 + flen > body.len() {
            i += 1; // skip garbage byte
            return None;
        }
        if flen >= 3 && i + 5 > body.len() {
            return None;
        }
        let ftype = body[i + 1];
        let identifier = body[i + 2];
        let value = if flen >= 3 {
            // 16-bit little-endian
            body[i + 3] as u16 | ((body[i + 4] as u16) << 8)
        } else {
            0
        };
        i += 1 + flen;
        Some(Field {
            ftype,
            identifier,
            value,
        })
    })
}

/// Decode result of a full frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Decoded<'a> {
    pub rc1: u8,
    pub rc2: u8,
    pub source: u16, // remote that sent the frame
    pub addr_type: u8,
    /// Unicast destination (ADDR_UNICAST only); for a blind's position
    /// report this is the blind's own ID.
    pub destination: u16,
    pub groups: &'a [u8],
    pub command: Command,
    pub body: &'a [u8], // raw bytes at dataOffset
    pub data_offset: usize,
}

/// Parse one valid (`looks_valid`) frame.
///
/// `looks_valid()` alone is not enough for hostile input: it only
/// checks the header and length byte, so a CRC-valid-but-short frame
/// (RF noise, a crafted packet) would panic on the fixed-offset reads
/// below. `decode` is only ever called on CRC-validated data, but the
/// CRC is an integrity check, not an authenticator — require the
/// minimum length a real frame can have (16 covers the unicast
/// dataOffset path).
pub fn decode(pkt: &[u8]) -> Option<Decoded<'_>> {
    if !looks_valid(pkt) || pkt.len() < 16 {
        return None;
    }
    let rc1 = pkt[4];
    let rc2 = pkt[11];
    let addr_type = pkt[10];
    let (source, destination, data_offset) = match addr_type {
        ADDR_BROADCAST => {
            if pkt.len() < 14 {
                return None;
            }
            (((pkt[12] as u16) << 8) | pkt[13] as u16, 0, 14)
        }
        ADDR_UNICAST => {
            if pkt.len() < 16 {
                return None;
            }
            (
                ((pkt[14] as u16) << 8) | pkt[15] as u16,
                ((pkt[12] as u16) << 8) | pkt[13] as u16,
                16,
            )
        }
        ADDR_GROUPS => {
            // group bytes from 12 until 0x00 terminator; source follows.
            let mut i = 12;
            while i < pkt.len() && pkt[i] != 0x00 {
                i += 1;
            }
            if i + 2 >= pkt.len() {
                return None;
            }
            let src = ((pkt[i + 1] as u16) << 8) | pkt[i + 2] as u16;
            (src, 0, i + 3)
        }
        _ => return None,
    };
    // Groups slice for groups frames (bounded by terminator).
    let groups: &[u8] = if addr_type == ADDR_GROUPS {
        let mut i = 12;
        while i < pkt.len() && pkt[i] != 0x00 {
            i += 1;
        }
        &pkt[12..i.min(pkt.len())]
    } else {
        &[]
    };
    let len = pkt[1] as usize;
    let body = pkt.get(data_offset..len + 2)?;
    let command = Command::parse(body);
    Some(Decoded {
        rc1,
        rc2,
        source,
        addr_type,
        destination,
        groups,
        command,
        body,
        data_offset,
    })
}

/// Burst dedupe: remote sends ~645 identical copies per press (rc unchanged
/// within a press). We keep the last N frames and compare full raw bytes;
/// identical `pkt[0..len+4]` seen before = duplicate.
pub struct Dedupe {
    /// ring of last frame digests
    seen: [u32; 4],
    idx: usize,
}

impl Default for Dedupe {
    fn default() -> Self {
        Self::new()
    }
}

impl Dedupe {
    pub const fn new() -> Self {
        Dedupe {
            seen: [0; 4],
            idx: 0,
        }
    }

    /// FNV-1a over the CRC-covered bytes (cheap digest).
    fn digest(pkt: &[u8]) -> u32 {
        let len = pkt[1] as usize + 4;
        let end = len.min(pkt.len());
        let mut h: u32 = 0x811C9DC5;
        for &b in &pkt[..end] {
            h ^= b as u32;
            h = h.wrapping_mul(0x01000193);
        }
        h
    }

    /// Returns true if this exact frame was already seen (duplicate burst copy).
    /// Feeds the frame into the ring either way.
    pub fn is_duplicate(&mut self, pkt: &[u8]) -> bool {
        let d = Self::digest(pkt);
        let dup = self.seen.contains(&d);
        if !dup {
            self.seen[self.idx] = d;
            self.idx = (self.idx + 1) & 3;
        }
        dup
    }
}

/// Parse a `21 5A 04 21 50 lo hi` position report: `body` is the
/// `Decoded::body` of a PositionReport frame, starting at the `21 5A`
/// prefix. Returns the raw 16-bit position (0x0000 = closed, 0xFFFF = open).
pub fn parse_position_report(body: &[u8]) -> Option<u16> {
    // body = `21 5A` + field `04 21 50 lo hi`
    // (field: len 4, type 0x21 VALUE, id 0x50 position, value little-endian).
    if body.len() < 7 || body[0] != 0x21 || body[1] != 0x5A {
        return None;
    }
    if body[2] != 0x04 || body[3] != 0x21 || body[4] != 0x50 {
        return None;
    }
    Some(body[5] as u16 | ((body[6] as u16) << 8))
}

/// Like [`build_groups_frame`] but with an arbitrary command tail
/// (`tail.len() <= 12`), for field commands such as the position query
/// `3F 5A 02 3F 50` (see [`POS_QUERY`]).
pub fn build_groups_frame_raw(
    out: &mut [u8; 33],
    rfid: [u8; 2],
    source: u16,
    groups: &[u8],
    tail: &[u8],
    rc1: u8,
    rc2: u8,
) -> Option<usize> {
    const FIXED_LEN: usize = 13; // C0 len 00 05 rc1 ff ff src 86 06 rc2 +
    // 00 terminator + source(2) = 13 without groups/tail
    if groups.is_empty() || groups.len() > 6 {
        return None;
    }
    if tail.is_empty() || tail.len() > 12 {
        return None;
    }
    let len = (FIXED_LEN + groups.len() + tail.len()) as u8;
    let total = len as usize + 4;
    if total > out.len() {
        return None;
    }
    out[0] = HEADER;
    out[1] = len;
    out[2] = 0x00;
    out[3] = 0x05;
    out[4] = rc1;
    out[5] = 0xFF;
    out[6] = 0xFF;
    out[7] = (source >> 8) as u8;
    out[8] = source as u8;
    out[9] = 0x86;
    out[10] = ADDR_GROUPS;
    out[11] = rc2;
    out[12..12 + groups.len()].copy_from_slice(groups);
    let after_groups = 12 + groups.len();
    out[after_groups] = 0x00;
    out[after_groups + 1] = (source >> 8) as u8;
    out[after_groups + 2] = source as u8;
    out[after_groups + 3..after_groups + 3 + tail.len()].copy_from_slice(tail);
    let crc = crate::crc16::over_packet(rfid, &out[..len as usize + 2]);
    out[len as usize + 2] = (crc >> 8) as u8;
    out[len as usize + 3] = crc as u8;
    Some(total)
}

/// Build one groups-addressed command frame (mirror of RFPowerView's
/// BufferFiller for `GroupsHeader` packets — the format our Pebble remote
/// actually uses on air).
///
/// Layout (verified against real captures, e.g.
/// `c0 12 00 05 <rc1> ff ff ef5f 86 06 <rc2> 01 02 00 ef5f 5255 00 <crc>`):
/// `[0]=C0 [1]=len [2]=00 [3]=05 [4]=rc1 [5..7]=FF FF [7..9]=source (BE)
/// [9]=86 [10]=06 [11]=rc2 [12..]=groups, 00-terminated, then source (BE),
/// then the 3 command bytes, then CRC16 (big-endian) over rfID + frame`.
/// Returns the total frame length (`len + 4`) or `None` if it doesn't fit.
pub fn build_groups_frame(
    out: &mut [u8; 33], // pkt[0]=C0 + up to 32
    rfid: [u8; 2],
    source: u16,
    groups: &[u8],
    command: Command,
    rc1: u8,
    rc2: u8,
) -> Option<usize> {
    const FIXED_LEN: usize = 16; // C0 len 00 05 rc1 ff ff src 86 06 rc2 = 12,
    // + 3 command bytes + 1 trailing 00 = 16 without groups
    if groups.is_empty() || groups.len() > 6 {
        return None; // protocol limit: len byte is u8 but keep frames tiny
    }
    // groups bytes + terminator + source(2) + command(3)
    let len = (FIXED_LEN + groups.len()) as u8; // payload length after [1]
    let total = len as usize + 4; // + C0 + len byte + CRC16
    if total > out.len() {
        return None;
    }
    out[0] = HEADER;
    out[1] = len;
    out[2] = 0x00; // constant when sending (0x10 seen on received frames)
    out[3] = 0x05;
    out[4] = rc1;
    out[5] = 0xFF;
    out[6] = 0xFF;
    out[7] = (source >> 8) as u8; // physical source (BE)
    out[8] = source as u8;
    out[9] = 0x86; // constant
    out[10] = ADDR_GROUPS;
    out[11] = rc2;
    out[12..12 + groups.len()].copy_from_slice(groups);
    let after_groups = 12 + groups.len();
    out[after_groups] = 0x00; // groups terminator
    out[after_groups + 1] = (source >> 8) as u8; // logical source (BE)
    out[after_groups + 2] = source as u8;
    let data_offset = after_groups + 3;
    let cmd = command.tail();
    out[data_offset..data_offset + 3].copy_from_slice(&cmd);
    // CRC16 (big-endian) over rfID + frame[..len+2], stored at the end.
    let crc = crate::crc16::over_packet(rfid, &out[..len as usize + 2]);
    out[len as usize + 2] = (crc >> 8) as u8;
    out[len as usize + 3] = crc as u8;
    Some(total)
}

/// Build one hub-unicast frame: sent as the PowerView hub's ID `0x0000`,
/// addressed straight to one blind's own ID (ADDR_UNICAST). This is the
/// only form the blinds accept set-position in (cigar-box
/// docs/protocol.md); the position query also works as a groups frame.
///
/// Layout (cigar-box `controller.py:_hub_unicast_payload`, verified
/// against their worked example `1234c0 15 00 05 48 ff ff 00 00 86 05 48
/// 56 78 00 00 3f 5a 04 40 50 ff 7f 34 7c`):
/// `[0]=C0 [1]=len [2]=00 [3]=05 [4]=rc1 [5..7]=FF FF [7..9]=0x0000 (BE)
/// [9]=86 [10]=05 (unicast) [11]=rc2 [12..13]=blind_id (BE destination)
/// [14..15]=0x0000 (logical source) [16..]=command bytes, CRC16 at end`.
/// The hub uses a single rolling counter (rc1 == rc2, separate from the
/// remote's pair).
pub fn build_unicast_frame(
    out: &mut [u8; 33],
    rfid: [u8; 2],
    blind_id: u16,
    command: &[u8],
    rc: u8,
) -> Option<usize> {
    if command.is_empty() || command.len() > 12 {
        return None; // protocol limit: keep frames tiny (len <= 28)
    }
    // len = body without the C0/len bytes and without the 2 CRC bytes.
    // Worked example: `c0 15 00 05 48 ff ff 00 00 86 05 48 56 78 00 00
    // 3f 5a 04 40 50 ff 7f 34 7c` — 14 fixed body bytes + 7 tail = 0x15.
    let len = (14 + command.len()) as u8;
    let total = len as usize + 4;
    if total > out.len() {
        return None;
    }
    out[0] = HEADER;
    out[1] = len;
    out[2] = 0x00;
    out[3] = 0x05;
    out[4] = rc;
    out[5] = 0xFF;
    out[6] = 0xFF;
    out[7] = 0x00; // hub physical source 0x0000 (BE)
    out[8] = 0x00;
    out[9] = 0x86;
    out[10] = ADDR_UNICAST;
    out[11] = rc;
    out[12] = (blind_id >> 8) as u8; // destination (BE)
    out[13] = blind_id as u8;
    out[14] = 0x00; // hub logical source 0x0000 (BE)
    out[15] = 0x00;
    out[16..16 + command.len()].copy_from_slice(command);
    let crc = crate::crc16::over_packet(rfid, &out[..len as usize + 2]);
    out[len as usize + 2] = (crc >> 8) as u8;
    out[len as usize + 3] = crc as u8;
    Some(total)
}

/**
 * Encode up to 6 group numbers (1..=6) into a protocol bitmask (bit 0 =
 * group 1). Returns None on an out-of-range group or an empty set.
 */
pub fn groups_to_mask(groups: &[u8]) -> Option<u8> {
    if groups.is_empty() || groups.len() > 6 {
        return None;
    }
    let mut mask = 0u8;
    for &g in groups {
        if !(1..=6).contains(&g) {
            return None;
        }
        mask |= 1 << (g - 1);
    }
    Some(mask)
}

/**
 * Decode a protocol group bitmask back into group numbers (1..=6).
 * Invalid bits (>= 6) are dropped, like the remote does on air.
 */
pub fn mask_to_groups(mask: u8) -> [u8; 6] {
    let mut out = [0u8; 6];
    let mut n = 0;
    for g in 1u8..=6 {
        if mask & (1 << (g - 1)) != 0 {
            out[n] = g;
            n += 1;
        }
    }
    out
}

/// The position-query command tail: `3F 5A 02 3F 50` (FETCH of field
/// 0x50 = position). Send as a groups frame (works from the remote's ID)
/// or as a hub unicast.
pub const POS_QUERY: [u8; 5] = [0x3F, 0x5A, 0x02, 0x3F, 0x50];

/// The set-position command tail: `3F 5A 04 40 50 lo hi` (SET of field
/// 0x50 to a 16-bit raw position, low byte first; 0xFFFF = fully open).
/// Build with [`set_position_tail`].
pub fn set_position_tail(raw: u16) -> [u8; 7] {
    [
        0x3F,
        0x5A,
        0x04,
        0x40,
        0x50,
        (raw & 0xFF) as u8,
        (raw >> 8) as u8,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn command_parse() {
        assert_eq!(Command::parse(&[0x52, 0x55, 0x00]), Command::Open);
        assert_eq!(Command::parse(&[0x52, 0x48, 0x00]), Command::Favorite);
    }

    #[test]
    fn groups_offset() {
        // groups frame: group 1, terminator at 13, source at 14-15
        let mut pkt = [0u8; 20];
        pkt[0] = HEADER;
        pkt[1] = 0x11;
        pkt[10] = ADDR_GROUPS;
        pkt[12] = 0x01;
        pkt[13] = 0x00;
        pkt[14] = 0x1D;
        pkt[15] = 0x84;
        let d = decode(&pkt).unwrap();
        assert_eq!(d.groups, &[0x01]);
        assert_eq!(d.source, 0x1D84);
        assert_eq!(d.data_offset, 16);
    }

    #[test]
    fn dedupe_ring() {
        let mut dd = Dedupe::new();
        let mut pkt = [0u8; 20];
        pkt[0] = HEADER;
        pkt[1] = 0x11;
        assert!(!dd.is_duplicate(&pkt));
        assert!(dd.is_duplicate(&pkt));
        pkt[4] = 1; // rc1 bump = new press
        assert!(!dd.is_duplicate(&pkt));
        assert!(dd.is_duplicate(&pkt));
    }
}
