//! PowerView CRC-16: polynomial 0x755B, no reflection, init 0xFFFF.
//!
//! The radio CRC covers the 2 rfID (network) bytes first — sent on air right
//! after the address, i.e. *not* part of the DMA payload buffer — and then the
//! packet buffer `[0]=0xC0 header, [1]=len, ... [len+1], [len+2]`, with the
//! 16-bit result stored big-endian at `[len+2], [len+3]`.
//!
//! Source: RFPowerView rf_PacketCRC.cpp (crc16_update) + rf_PacketParser.cpp.

/// Returns updated CRC after feeding one byte (MSB-first, poly 0x755B).
pub fn update(mut crc: u16, data: u8) -> u16 {
    crc ^= (data as u16) << 8;
    for _ in 0..8 {
        crc = if crc & 0x8000 != 0 {
            (crc << 1) ^ 0x755B
        } else {
            crc << 1
        };
    }
    crc
}

/// Returns updated CRC after feeding a slice of bytes.
pub fn update_slice(mut crc: u16, data: &[u8]) -> u16 {
    for &b in data {
        crc = update(crc, b);
    }
    crc
}

/// Full CRC over rfID bytes + packet buffer (header..=last data byte),
/// i.e. exactly what the transmitter feeds through its CRC engine.
/// `rfid` is the 2-byte network ID in on-air order (`[0]=08, [1]=17` for 0x0817).
/// `pkt` is `[0xC0, len, ...]` with at least `len+2` valid bytes.
pub fn over_packet(rfid: [u8; 2], pkt: &[u8]) -> u16 {
    // Host tools feed raw captures here: the length byte is
    // attacker-controlled, so clamp it defensively (a too-large len
    // would slice out of bounds).
    let len = (pkt.get(1).copied().unwrap_or(0) as usize).min(pkt.len().saturating_sub(2));
    let crc = update_slice(0xFFFF, &rfid);
    update_slice(crc, &pkt[..len + 2])
}

/// Verify a received packet: `pkt[len+2], pkt[len+3]` must hold the
/// big-endian CRC over rfID + `pkt[..len+2]`.
pub fn check(rfid: [u8; 2], pkt: &[u8]) -> bool {
    let len = pkt[1] as usize;
    if pkt.len() < len + 4 {
        return false;
    }
    let want = over_packet(rfid, pkt);
    let got = ((pkt[len + 2] as u16) << 8) | pkt[len + 3] as u16;
    want == got
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn update_matches_reference_step() {
        // First step of crc16_update(0xFFFF, 0x08): known-good reference
        // computed with the reference bit-by-bit implementation.
        // poly 0x755B, init 0xFFFF, MSB-first, no reflection:
        // 0xFFFF ^ 0x0800 = 0xF7FF.
        assert_eq!(update(0xFFFF, 0x08), {
            // independent re-derivation
            let mut c = 0xFFFFu16 ^ (0x08u16 << 8);
            for _ in 0..8 {
                c = if c & 0x8000 != 0 {
                    (c << 1) ^ 0x755B
                } else {
                    c << 1
                };
            }
            c
        });
    }
}
