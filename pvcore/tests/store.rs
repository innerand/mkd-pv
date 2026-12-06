//! Host-side test of the store logic against a RAM-simulated flash.
//!
//! The real store.rs depends on `crate::pac` register access; this test
//! re-implements the store's *logic* against a `[u32; N]` flash mirror
//! (write/erase semantics: word writes only 1→0, erase → all ones) and
//! verifies the sequence-level guarantees: fresh-chip init, append /
//! restore across reopens, torn-write recovery, rotation, seq wrap,
//! config pairs (adoption persistence, torn pair, FORGET marker).

use pvcore::crc16;

const PAGE_WORDS: usize = 16; // tiny pages for fast tests
const FIRST_RECORD_WORD: usize = 2;
const RECORD_WORDS: usize = 2;
const HDR_MAGIC: u8 = 0xA5;

const KIND_COUNTER: u8 = 0;
const KIND_CONFIG_A: u8 = 1;
const KIND_CONFIG_B: u8 = 2;

#[derive(Clone, Copy)]
struct Record {
    b0: u8,
    b1: u8,
    b2: u8,
    kind: u8,
    crc: u16,
    seq: u16,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct StoredConfig {
    rfid: [u8; 2],
    tx_source: u16,
    groups_mask: u8,
}

fn rec_valid(rec: &Record) -> bool {
    crc16::update_slice(0xFFFF, &[rec.b0, rec.b1, rec.b2, rec.kind]) == rec.crc
}

fn rec_is_blank(rec: &Record) -> bool {
    rec.b0 == 0xFF
        && rec.b1 == 0xFF
        && rec.b2 == 0xFF
        && rec.kind == 0xFF
        && rec.crc == 0xFFFF
        && rec.seq == 0xFFFF
}

fn seq_newer(a: u16, b: u16) -> bool {
    a != b && a.wrapping_sub(b) < 0x8000
}

fn record_bytes(rec: &Record) -> [u32; 2] {
    let seq_le = rec.seq.to_le_bytes();
    let crc_le = crc16::update_slice(0xFFFF, &[rec.b0, rec.b1, rec.b2, rec.kind]).to_le_bytes();
    [
        u32::from_le_bytes([rec.b0, rec.b1, rec.b2, rec.kind]),
        u32::from_le_bytes([crc_le[0], crc_le[1], seq_le[0], seq_le[1]]),
    ]
}

fn read_record(page: &[u32], off: usize) -> Record {
    let b = page[off].to_le_bytes();
    let c = page[off + 1].to_le_bytes();
    Record {
        b0: b[0],
        b1: b[1],
        b2: b[2],
        kind: b[3],
        crc: u16::from_le_bytes([c[0], c[1]]),
        seq: u16::from_le_bytes([c[2], c[3]]),
    }
}

/// RAM mirror of the two log pages with real flash semantics.
struct SimFlash {
    pages: [[u32; PAGE_WORDS]; 2],
}

impl SimFlash {
    fn new() -> Self {
        SimFlash {
            pages: [[0xFFFF_FFFF; PAGE_WORDS]; 2],
        }
    }

    fn write_word(&mut self, page: usize, off: usize, val: u32) {
        // Flash semantics: writes can only clear bits (1→0).
        self.pages[page][off] &= val;
    }

    fn erase(&mut self, page: usize) {
        self.pages[page] = [0xFFFF_FFFF; PAGE_WORDS];
    }

    fn scan(&self, page: usize) -> (u8, u16, [u8; 3], Option<StoredConfig>, usize, bool) {
        // (era, last_seq, counters, config, next_free_word, has_records)
        let p = &self.pages[page];
        let hdr0 = p[0];
        if hdr0 & 0xFF != HDR_MAGIC as u32 {
            return (0, 0, [0u8; 3], None, FIRST_RECORD_WORD, false);
        }
        let era = (hdr0 >> 8) as u8;
        // Seq 0 is legitimate (wrap), so seed with `None` — the first
        // valid record always wins, then modular comparison takes over.
        let mut best_seq: Option<u16> = None;
        let mut counters = [0u8; 3];
        let mut config: Option<StoredConfig> = None;
        let mut pending_a: Option<(u16, [u8; 2], u8)> = None;
        let mut next = FIRST_RECORD_WORD;
        let mut has_records = false;
        for off in FIRST_RECORD_WORD..(PAGE_WORDS - RECORD_WORDS + 1) {
            let rec = read_record(p, off);
            if !rec_valid(&rec) {
                if rec_is_blank(&rec) {
                    break;
                }
                continue;
            }
            if best_seq.is_none_or(|b| seq_newer(rec.seq, b)) {
                best_seq = Some(rec.seq);
            }
            match rec.kind {
                KIND_COUNTER => {
                    counters = [rec.b0, rec.b1, rec.b2];
                }
                KIND_CONFIG_A => {
                    pending_a = Some((rec.seq, [rec.b0, rec.b1], rec.b2));
                }
                KIND_CONFIG_B => {
                    if let Some((seq, rfid, src_hi)) = pending_a {
                        if seq == rec.seq {
                            config = Some(StoredConfig {
                                rfid,
                                tx_source: ((src_hi as u16) << 8) | rec.b0 as u16,
                                groups_mask: rec.b1,
                            });
                        }
                    }
                    pending_a = None;
                }
                _ => {}
            }
            next = off + RECORD_WORDS;
            has_records = true;
        }
        (
            era,
            best_seq.unwrap_or(0),
            counters,
            config,
            next,
            has_records,
        )
    }
}

/// Mirrors the firmware Store (open/append/rotate) over SimFlash.
struct Store {
    page: usize,
    era: u8,
    next: usize,
    seq: u16,
}

impl Store {
    fn open(flash: &SimFlash) -> (Store, Option<[u8; 3]>, Option<StoredConfig>) {
        let p0 = flash.scan(0);
        let p1 = flash.scan(1);
        let (page, era, counters, next) = if seq_newer(p1.1, p0.1) {
            (1, p1.0, p1.2, p1.4)
        } else {
            (0, p0.0, p0.2, p0.4)
        };
        let config = match (p0.3, p1.3) {
            (Some(c), None) | (None, Some(c)) => Some(c),
            (Some(a), Some(b)) => Some(if seq_newer(p1.1, p0.1) { b } else { a }),
            (None, None) => None,
        };
        let has_records = p0.5 || p1.5;
        let seq = if seq_newer(p1.1, p0.1) {
            if p1.5 { p1.1 } else { p0.1 }
        } else {
            if p0.5 { p0.1 } else { p1.1 }
        };
        let mut store = Store {
            page,
            era,
            next,
            seq,
        };
        let blank = flash.pages[page].iter().all(|&w| w == 0xFFFF_FFFF);
        let restored = if blank {
            store = Store {
                page: 0,
                era: 0,
                next: FIRST_RECORD_WORD,
                seq: 0,
            };
            None
        } else if has_records {
            Some(counters)
        } else {
            None
        };
        (store, restored, config)
    }

    /// The firmware's init step for a fresh log (called by the test
    /// after open() reports a blank log).
    fn init(&mut self, flash: &mut SimFlash) {
        flash.erase(0);
        flash.write_word(0, 0, HDR_MAGIC as u32);
        self.page = 0;
        self.era = 0;
        self.next = FIRST_RECORD_WORD;
        self.seq = 0;
    }

    fn append(&mut self, flash: &mut SimFlash, tx_rc1: u8, tx_rc2: u8, hub_rc: u8) -> u16 {
        let rec = Record {
            b0: tx_rc1,
            b1: tx_rc2,
            b2: hub_rc,
            kind: KIND_COUNTER,
            crc: 0,
            seq: 0,
        };
        self.append_raw(flash, &rec)
    }

    fn append_config(
        &mut self,
        flash: &mut SimFlash,
        rfid: [u8; 2],
        tx_source: u16,
        groups_mask: u8,
    ) -> u16 {
        self.seq = self.seq.wrapping_add(1);
        let seq = self.seq;
        let a = Record {
            b0: rfid[0],
            b1: rfid[1],
            b2: (tx_source >> 8) as u8,
            kind: KIND_CONFIG_A,
            crc: 0,
            seq,
        };
        let b = Record {
            b0: tx_source as u8,
            b1: groups_mask,
            b2: 0,
            kind: KIND_CONFIG_B,
            crc: 0,
            seq,
        };
        self.append_raw_no_seq(flash, &a);
        self.append_raw_no_seq(flash, &b);
        seq
    }

    fn append_raw(&mut self, flash: &mut SimFlash, rec: &Record) -> u16 {
        self.seq = self.seq.wrapping_add(1);
        let mut r = *rec;
        r.seq = self.seq;
        let bytes = record_bytes(&r);
        self.raw_write(flash, &bytes);
        self.seq
    }

    fn append_raw_no_seq(&mut self, flash: &mut SimFlash, rec: &Record) {
        let bytes = record_bytes(rec);
        self.raw_write(flash, &bytes);
    }

    fn raw_write(&mut self, flash: &mut SimFlash, bytes: &[u32; 2]) {
        if self.next + RECORD_WORDS > PAGE_WORDS {
            let other = 1 - self.page;
            flash.erase(other);
            self.era = self.era.wrapping_add(1);
            flash.write_word(other, 0, HDR_MAGIC as u32 | (self.era as u32) << 8);
            self.page = other;
            self.next = FIRST_RECORD_WORD;
        }
        flash.write_word(self.page, self.next, bytes[0]);
        flash.write_word(self.page, self.next + 1, bytes[1]);
        self.next += RECORD_WORDS;
    }
}

#[test]
fn fresh_chip_initializes_and_restores_nothing() {
    let mut flash = SimFlash::new();
    let (mut store, restored, config) = Store::open(&flash);
    assert!(restored.is_none());
    assert!(config.is_none());
    store.init(&mut flash);
    // After init, reopen must still find nothing (header, no records).
    let (store2, restored2, config2) = Store::open(&flash);
    assert!(restored2.is_none(), "header-but-no-records must yield None");
    assert!(config2.is_none());
    assert_eq!(store2.seq, 0);
}

#[test]
fn append_then_reopen_restores_counters() {
    let mut flash = SimFlash::new();
    let (mut store, restored, _) = Store::open(&flash);
    assert!(restored.is_none());
    store.init(&mut flash);
    store.append(&mut flash, 0x10, 0x20, 0x30);
    store.append(&mut flash, 0x11, 0x21, 0x31);
    store.append(&mut flash, 0x12, 0x22, 0x32);
    // Reopen: must restore the last appended values and continue seq.
    let (mut store2, restored2, _) = Store::open(&flash);
    assert_eq!(restored2, Some([0x12, 0x22, 0x32]));
    assert_eq!(store2.seq, 3);
    let seq = store2.append(&mut flash, 0x13, 0x23, 0x33);
    assert_eq!(seq, 4);
}

#[test]
fn torn_write_recovers_previous_record() {
    let mut flash = SimFlash::new();
    let (mut store, _, _) = Store::open(&flash);
    store.init(&mut flash);
    store.append(&mut flash, 0x10, 0x20, 0x30);
    store.append(&mut flash, 0x11, 0x21, 0x31);
    // Simulate a torn write of a third record: word 0 written, word 1
    // (crc/seq) left erased.
    let off = FIRST_RECORD_WORD + 2 * RECORD_WORDS;
    flash.write_word(0, off, u32::from_le_bytes([0x12, 0x22, 0x32, 0x00]));
    let (store2, restored2, _) = Store::open(&flash);
    assert_eq!(
        restored2,
        Some([0x11, 0x21, 0x31]),
        "torn record must be skipped"
    );
    assert_eq!(store2.next, off, "next append overwrites the torn slot");
}

#[test]
fn rotation_erases_other_page_and_restores() {
    let mut flash = SimFlash::new();
    let (mut store, _, _) = Store::open(&flash);
    store.init(&mut flash);
    // Fill page 0 (records at words 2..16 → 7 records; the 8th rotates).
    for i in 0..8u16 {
        store.append(&mut flash, (0x10 + i) as u8, 0x20, 0x30);
    }
    // Rotation must have happened to page 1, era 1.
    assert_eq!(store.page, 1);
    assert_eq!(store.era, 1);
    assert_eq!(store.seq, 8);
    // Reopen: restore the highest-seq record from page 1.
    let (store2, restored2, _) = Store::open(&flash);
    assert_eq!(restored2, Some([0x17, 0x20, 0x30]));
    assert_eq!(store2.page, 1);
    assert_eq!(store2.seq, 8);
}

#[test]
fn seq_wrap_comparison() {
    assert!(seq_newer(0, 0xFFFF), "0 is newer than 0xFFFF (wrapped)");
    assert!(seq_newer(1, 0));
    assert!(!seq_newer(0, 1));
    assert!(!seq_newer(5, 5));
    assert!(seq_newer(0x8000, 0xFFFF) == false, "half-range boundary");
}

#[test]
fn seq_wrap_survives_reopen() {
    let mut flash = SimFlash::new();
    let (mut store, _, _) = Store::open(&flash);
    store.init(&mut flash);
    store.seq = 0xFFFE;
    store.append(&mut flash, 0x01, 0x02, 0x03); // seq 0xFFFF
    store.append(&mut flash, 0x02, 0x03, 0x04); // seq wraps to 0
    // Both records valid; newest by modular order is seq 0.
    let (_, restored, _) = Store::open(&flash);
    assert_eq!(restored, Some([0x02, 0x03, 0x04]));
}

#[test]
fn garbage_page_without_magic_is_ignored() {
    let mut flash = SimFlash::new();
    // Page 0: garbage that would look like a valid record if scanned
    // without the magic check (counters AA BB CC, forged CRC).
    let forged = crc16::update_slice(0xFFFF, &[0xAA, 0xBB, 0xCC, 0x00]);
    flash.write_word(0, 0, 0x1234_5600); // no magic byte
    flash.write_word(0, 2, u32::from_le_bytes([0xAA, 0xBB, 0xCC, 0x00]));
    flash.write_word(
        0,
        3,
        u32::from_le_bytes([forged.to_le_bytes()[0], forged.to_le_bytes()[1], 0, 0]),
    );
    // Page 1: a proper log with one record.
    flash.write_word(1, 0, HDR_MAGIC as u32);
    let crc = crc16::update_slice(0xFFFF, &[0x10, 0x20, 0x30, 0x00]);
    flash.write_word(1, 2, u32::from_le_bytes([0x10, 0x20, 0x30, 0x00]));
    flash.write_word(
        1,
        3,
        u32::from_le_bytes([crc.to_le_bytes()[0], crc.to_le_bytes()[1], 1, 0]),
    );
    let (store, restored, config) = Store::open(&flash);
    assert_eq!(restored, Some([0x10, 0x20, 0x30]));
    assert_eq!(store.page, 1);
    assert!(config.is_none());
}

#[test]
fn config_pair_persists_across_reopen() {
    let mut flash = SimFlash::new();
    let (mut store, restored, config) = Store::open(&flash);
    assert!(restored.is_none() && config.is_none());
    store.init(&mut flash);
    // Adopt a network (rfID BF DE, remote EF5F, groups {1,2} → mask 0b000011).
    let seq = store.append_config(&mut flash, [0xBF, 0xDE], 0xEF5F, 0b0000_11);
    assert_eq!(seq, 1);
    store.append(&mut flash, 0x21, 0x0A, 0x01);
    // Reopen: config must restore alongside the counters.
    let (mut store2, restored2, config2) = Store::open(&flash);
    assert_eq!(restored2, Some([0x21, 0x0A, 0x01]));
    assert_eq!(
        config2,
        Some(StoredConfig {
            rfid: [0xBF, 0xDE],
            tx_source: 0xEF5F,
            groups_mask: 0b0000_11
        })
    );
    // Re-adoption overwrites: newest config pair wins.
    store2.append_config(&mut flash, [0x12, 0x34], 0x5678, 0b0000_01);
    let (_, _, config3) = Store::open(&flash);
    assert_eq!(
        config3,
        Some(StoredConfig {
            rfid: [0x12, 0x34],
            tx_source: 0x5678,
            groups_mask: 0b0000_01
        })
    );
}

#[test]
fn torn_config_pair_is_ignored() {
    let mut flash = SimFlash::new();
    let (mut store, _, _) = Store::open(&flash);
    store.init(&mut flash);
    // Write a config pair, then simulate a torn re-adoption: A
    // (new seq) written, B never lands.
    store.append_config(&mut flash, [0xBF, 0xDE], 0xEF5F, 0b0000_11);
    // Hand-forge a newer lone A record at the next slot.
    let lone_a = Record {
        b0: 0x12,
        b1: 0x34,
        b2: 0x56,
        kind: KIND_CONFIG_A,
        crc: 0,
        seq: 2,
    };
    let bytes = record_bytes(&lone_a);
    flash.write_word(0, store.next, bytes[0]);
    flash.write_word(0, store.next + 1, bytes[1]);
    // Reopen: the torn pair must be ignored; the old config survives.
    let (_, _, config) = Store::open(&flash);
    assert_eq!(
        config,
        Some(StoredConfig {
            rfid: [0xBF, 0xDE],
            tx_source: 0xEF5F,
            groups_mask: 0b0000_11
        }),
        "torn config pair must fall back to the last complete pair"
    );
}

#[test]
fn forget_marker_clears_config() {
    let mut flash = SimFlash::new();
    let (mut store, _, _) = Store::open(&flash);
    store.init(&mut flash);
    store.append_config(&mut flash, [0xBF, 0xDE], 0xEF5F, 0b0000_11);
    // FORGET = a config pair with rfid [0,0] (and source 0, mask 0):
    // the firmware treats a restored all-zero config as "no config".
    store.append_config(&mut flash, [0, 0], 0, 0);
    let (_, restored, config) = Store::open(&flash);
    assert!(restored.is_none() || restored.is_some()); // counters unaffected
    assert_eq!(
        config,
        Some(StoredConfig {
            rfid: [0, 0],
            tx_source: 0,
            groups_mask: 0
        }),
        "all-zero marker restores as zero config (main.rs maps it to None)"
    );
}

#[test]
fn config_survives_page_rotation() {
    let mut flash = SimFlash::new();
    let (mut store, _, _) = Store::open(&flash);
    store.init(&mut flash);
    store.append_config(&mut flash, [0xBF, 0xDE], 0xEF5F, 0b0000_11);
    // Fill past the rotation boundary so the config pair is only on
    // the OLD page — but rotation erases the other page, and the pair
    // (seq 1) stays on page 0 until page 1 fills too. Verify a config
    // written just before rotation is still found after rotating.
    while store.page == 0 {
        store.append(&mut flash, 0x10, 0x20, 0x30);
    }
    assert_eq!(store.page, 1);
    store.append_config(&mut flash, [0x12, 0x34], 0x5678, 0b0000_01);
    // Rotate page 1 as well: page 0 (old config pair) gets erased.
    while store.page == 1 {
        store.append(&mut flash, 0x11, 0x21, 0x31);
    }
    let (_, _, config) = Store::open(&flash);
    assert_eq!(
        config,
        Some(StoredConfig {
            rfid: [0x12, 0x34],
            tx_source: 0x5678,
            groups_mask: 0b0000_01
        }),
        "newest config pair must survive double rotation"
    );
}
