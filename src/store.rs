//! Persistent rolling-counter store — two-page append log in internal flash.
//!
//! `tx_rc1`/`tx_rc2` (the rolling codes we use when impersonating the
//! remote) and `hub_rc` (the hub-unicast counter) must survive reboots:
//! the blinds reject packets whose counter is behind the last one they
//! saw from that sender, so losing the counters would leave TX dead
//! until the next real remote press re-syncs us.
//!
//! Design:
//! * Region: the last two 4 KB flash pages below the bootloader
//!   (0xF2000..0xF4000). `memory.x` shrinks FLASH accordingly, so the
//!   linker guarantees the app never grows into the log.
//! * Layout per page: `[0]=magic, [1]=era, [2..8]=reserved, then 8-byte
//!   records to the end` — 511 records per page.
//! * Record kinds (byte 3, `rsv` in the original counter layout):
//!   - KIND_COUNTER = 0: rolling counters after a TX
//!     (`tx_rc1, tx_rc2, hub_rc`).
//!   - KIND_CONFIG = 1: network configuration discovered via `SCAN`
//!     (`rfid0, rfid1, tx_source_hi, tx_source_lo, groups_mask`, kind
//!     byte = 1).
//!
//!   The kind byte participates in the record CRC, so a kind-1 record
//!   can never validate as a kind-0 record from an older firmware
//!   (which wrote 0 there) — the layouts stay distinguishable even
//!   after a mid-log upgrade.
//! * Record: `b0, b1, b2, kind, crc16 LE (2 bytes), seq LE
//!   (2 bytes)`. `seq` makes the record self-validating even when the
//!   payload bytes and a stale record happen to collide.
//! * Write-ahead: every TX *first* appends its fresh counters to the
//!   log, then bursts. A word write is ~40 µs — safe even against the
//!   USB-unplug ride-through window, and a cut write just leaves a
//!   half-record that the boot scan rejects.
//! * Boot: scan both pages for the valid record with the highest seq,
//!   restore the newest counter record AND the newest config record.
//!   Start appending after the newest record.
//! * Rotation: when a page fills, erase the *other* page (the older
//!   era), bump the era, and continue there. Two pages mean one is
//!   always fully erased ahead of time — the power-fail window never
//!   needs an erase (~88 ms, unsafe). With ~8-byte records the erase
//!   load is trivial: 511 records per page.
//!
//! NVMC notes (nRF52840 PS): CONFIG.WEN must be `Wen` for writes and
//! `Een` for erases; flash is word-writable only (4-byte aligned, and
//! a word can only transition 1→0 bits without an erase); reads of
//! flash *stall the CPU* while a write/erase is in progress, so USB
//! and radio interrupts still run but the main loop waits on READY.

use crate::pac;
use crate::pac::nvmc::vals::Wen;

/// First log page (also the base of the region). Both pages are 4 KB.
pub const PAGE0: *mut u32 = 0xF2000 as *mut u32;
/// Second log page.
pub const PAGE1: *mut u32 = 0xF3000 as *mut u32;
/// Page size in bytes (nRF52840 code region pages are 4 KB).
pub const PAGE_WORDS: usize = 0x1000 / 4;

/// Page header word 0: magic byte 0 (A5), byte 1: era (wraps at 255 —
/// comparison is by seq, not era; era only tells which page is newer
/// when both carry valid data).
const HDR_MAGIC: u8 = 0xA5;
/// Word offset of the first record slot (after the 8-byte header).
const FIRST_RECORD_WORD: usize = 2;

/// One persisted record. `kind` selects the payload layout:
/// KIND_COUNTER (b0..2 = counters), KIND_CONFIG_A / KIND_CONFIG_B
/// (a two-record pair carrying the network configuration).
#[repr(C)]
#[derive(Clone, Copy)]
struct Record {
    b0: u8,
    b1: u8,
    b2: u8,
    kind: u8,
    /// CRC-16 (poly 0x755B, init 0xFFFF) over bytes 0..4, little-endian.
    crc: u16,
    /// Monotonic record sequence number, little-endian. Wraps after
    /// 4 G records; comparison uses saturating subtraction.
    seq: u16,
}

/// Rolling counters after a TX (`tx_rc1, tx_rc2, hub_rc`).
const KIND_COUNTER: u8 = 0;
/// Config pair, record A: rfID (b0, b1, on-air order) + tx_source
/// high byte (b2). Record B (same seq): tx_source low byte (b0) +
/// group mask (b1, bit 0 = group 1). Two records because one record
/// carries only 3 payload bytes. The pair shares one seq; a torn
/// pair (A without B) is ignored — the config just re-saves on the
/// next change.
const KIND_CONFIG_A: u8 = 1;
const KIND_CONFIG_B: u8 = 2;

/// A restored network configuration record.
#[derive(Debug, Clone, Copy)]
pub struct StoredConfig {
    /// Network rfID in on-air (big-endian) byte order.
    pub rfid: [u8; 2],
    /// The remote's source ID we impersonate for TX (big-endian).
    pub tx_source: u16,
    /// Group bitmask (bit 0 = group 1) from the remote's last press.
    pub groups_mask: u8,
}

const RECORD_WORDS: usize = core::mem::size_of::<Record>() / 4;

/// Runtime state of the store: current page, current era, next write
/// slot, and the highest-seq record restored at boot.
pub struct Store {
    page: *mut u32,
    /// Era byte of the current page header (0x00..0xFF, wrap-around).
    era: u8,
    /// Word offset of the next free record slot in `page`.
    next: usize,
    /// Seq of the last restored/appended record (used to validate and
    /// to order records across pages).
    seq: u16,
}

// The store only touches fixed flash addresses via volatile ops.
unsafe impl Send for Store {}

impl Store {
    /// Scan both pages, restore the newest valid counters and config,
    /// and return the store positioned to append. Returns the restored
    /// counters (None if the log has no valid counter record — caller
    /// falls back to defaults and writes the first record).
    pub fn open() -> (Store, Option<[u8; 3]>, Option<StoredConfig>) {
        let scan = |base: *mut u32| -> (u8, u16, [u8; 3], Option<StoredConfig>, usize, bool) {
            // (era, last_seq, counters, config, next_free_word, has_records).
            // Header: word0 = magic|era<<8, word1 reserved.
            let hdr0 = unsafe { read_word(base, 0) };
            // A page without our magic is not a log page: don't trust
            // anything in it (fresh flash reads 0xFFFFFFFF — erased
            // pages have no magic either, handled by the record scan).
            if hdr0 & 0xFF != HDR_MAGIC as u32 {
                return (0, 0, [0u8; 3], None, FIRST_RECORD_WORD, false);
            }
            let era = (hdr0 >> 8) as u8;
            // Seq 0 is legitimate (the sequence wraps), so the scan
            // seeds with `None`: the first valid record always wins,
            // then modular comparison takes over.
            let mut best_seq: Option<u16> = None;
            let mut counters = [0u8; 3];
            let mut config: Option<StoredConfig> = None;
            let mut pending_a: Option<(u16, [u8; 2], u8)> = None;
            let mut next = FIRST_RECORD_WORD;
            let mut has_records = false;
            for off in FIRST_RECORD_WORD..(PAGE_WORDS - RECORD_WORDS + 1) {
                let rec = unsafe { read_record(base, off) };
                if !rec_valid(&rec) {
                    if rec_is_blank(&rec) {
                        break; // end of written data
                    }
                    continue; // torn/corrupt record: skip
                }
                if best_seq.is_none_or(|b| seq_newer(rec.seq, b)) {
                    best_seq = Some(rec.seq);
                }
                match rec.kind {
                    KIND_COUNTER => {
                        counters = [rec.b0, rec.b1, rec.b2];
                    }
                    KIND_CONFIG_A => {
                        // First half; the matching B record follows
                        // (same seq). Stash and complete on B.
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
                    _ => {} // unknown kind from a future firmware: ignore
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
        };

        let p0 = scan(PAGE0);
        let p1 = scan(PAGE1);

        // A blank / records-less page must not win the "newer"
        // comparison at wrap: with no records its seq is a bare header
        // 0 (or a stale header), and `seq_newer(0, big)` is true once
        // the real seq has passed 0x8000. Only a page with actual
        // records can be newer; between two records-less pages the
        // choice doesn't matter (both are blank/header-only).
        let p0_wins = if p0.5 && !p1.5 {
            true
        } else if p1.5 && !p0.5 {
            false
        } else {
            !seq_newer(p1.1, p0.1)
        };
        let (page, era, counters, next) = if p0_wins {
            (PAGE0, p0.0, p0.2, p0.4)
        } else {
            (PAGE1, p1.0, p1.2, p1.4)
        };
        // Config: the newest pair across both pages (seq decides).
        let config = match (p0.3, p1.3) {
            (Some(c), None) | (None, Some(c)) => Some(c),
            (Some(a), Some(b)) => Some(if p0_wins { a } else { b }),
            (None, None) => None,
        };
        // Any valid records in either page (seq alone can't tell: a
        // wrapped sequence legitimately reaches 0).
        let has_records = p0.5 || p1.5;
        // The seq to continue from: whichever page won carries the
        // newest record; if it has none, fall back to the other page's
        // seq so a header-only rotation page doesn't rewind us.
        let seq = if p0_wins {
            if p0.5 { p0.1 } else { p1.1 }
        } else {
            if p1.5 { p1.1 } else { p0.1 }
        };

        // Fresh/blank log: no valid header anywhere → initialize the
        // chosen blank page (erasing PAGE0 here could wipe the *live*
        // page when PAGE1 is the blank one — e.g. after a rotation cut
        // by power loss). Header-but-no-records: keep boot defaults,
        // the store is already positioned to append at the first slot.
        let mut store = Store {
            page,
            era,
            next,
            seq,
        };
        let restored = if store.page_is_blank() {
            let blank = store.page;
            store.erase_page(blank);
            store.init_header(blank, 0x00);
            store.next = FIRST_RECORD_WORD;
            None
        } else if has_records {
            Some(counters)
        } else {
            None
        };
        (store, restored, config)
    }

    fn page_is_blank(&self) -> bool {
        unsafe {
            for off in 0..PAGE_WORDS {
                if read_word(self.page, off) != 0xFFFF_FFFF {
                    return false;
                }
            }
        }
        true
    }

    /// Append one record (fresh counters for the *next* TX) and return
    /// the seq assigned. `next` advances by RECORD_WORDS; on page-full,
    /// rotates to the other page: erase it (older era), bump the era,
    /// write its header, continue at the first slot. ~40 µs per write;
    /// the rotation erase (~88 ms) only happens with flash already
    /// erased-in-advance semantics (other page is old data).
    pub fn append(&mut self, tx_rc1: u8, tx_rc2: u8, hub_rc: u8) -> u16 {
        let rec = Record {
            b0: tx_rc1,
            b1: tx_rc2,
            b2: hub_rc,
            kind: KIND_COUNTER,
            crc: 0,
            seq: 0,
        };
        self.append_raw(&rec)
    }

    /// Append the network configuration as a two-record pair (rfID +
    /// tx_source high byte, then tx_source low byte + group mask). Both
    /// records share one seq so a torn pair is detectable at boot.
    /// Returns the pair's seq.
    pub fn append_config(&mut self, rfid: [u8; 2], tx_source: u16, groups_mask: u8) -> u16 {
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
        self.append_raw_no_seq(&a);
        self.append_raw_no_seq(&b);
        seq
    }

    /// Shared append path: assign the next seq, write one record.
    fn append_raw(&mut self, rec: &Record) -> u16 {
        self.seq = self.seq.wrapping_add(1);
        let seq = self.seq;
        let mut r = *rec;
        r.seq = seq;
        self.append_raw_no_seq(&r);
        seq
    }

    /// Write one pre-seq'd record at the current slot (handles page-full
    /// rotation first). Kind byte rides in `rec.kind` and is covered by
    /// the record CRC (record_bytes covers bytes 0..4).
    fn append_raw_no_seq(&mut self, rec: &Record) {
        // Rotate before writing if the page is full.
        if self.next + RECORD_WORDS > PAGE_WORDS {
            let other = if core::ptr::eq(self.page, PAGE0) {
                PAGE1
            } else {
                PAGE0
            };
            // The other page holds the older era (or is blank): safe to
            // erase now — the current page still carries all live data.
            self.erase_page(other);
            let era = self.era.wrapping_add(1);
            self.init_header(other, era);
            self.page = other;
            self.era = era;
            self.next = FIRST_RECORD_WORD;
        }
        let bytes = record_bytes(rec);
        let nvmc = pac::NVMC;
        unsafe {
            // One record = two words. Keep WEN enabled only around the
            // write; flash reads stall while NVMC is busy, so this
            // critical section is kept minimal.
            while !nvmc.ready().read().ready() {}
            nvmc.config().write(|w| w.set_wen(Wen::Wen));
            write_words(self.page, self.next, &bytes);
            nvmc.config().write(|w| w.set_wen(Wen::Ren));
        }
        self.next += RECORD_WORDS;
    }

    /// Current record sequence number (diagnostic: `RC?` serial
    /// command).
    pub fn seq(&self) -> u16 {
        self.seq
    }

    // -- raw NVMC ops ------------------------------------------------

    /// Erase one page (blocking, ~88 ms). Must not target the page the
    /// store is currently appending to.
    fn erase_page(&mut self, page: *mut u32) {
        // NVMC register accesses are safe (nrf-pac volatile wrappers);
        // they're only touched here (single-threaded radio task owns
        // the store).
        let nvmc = pac::NVMC;
        // Wait for any previous op, switch to erase mode, trigger,
        // wait for READY, back to read-only.
        while !nvmc.ready().read().ready() {}
        nvmc.config().write(|w| w.set_wen(Wen::Een));
        nvmc.erasepage().write_value(page as u32);
        while !nvmc.ready().read().ready() {}
        nvmc.config().write(|w| w.set_wen(Wen::Ren));
    }

    /// Write the page header (magic + era) into a freshly erased page.
    fn init_header(&mut self, page: *mut u32, era: u8) {
        let hdr0 = HDR_MAGIC as u32 | (era as u32) << 8;
        let nvmc = pac::NVMC;
        unsafe {
            while !nvmc.ready().read().ready() {}
            nvmc.config().write(|w| w.set_wen(Wen::Wen));
            write_word(page, 0, hdr0);
            while !nvmc.ready().read().ready() {}
            nvmc.config().write(|w| w.set_wen(Wen::Ren));
        }
    }
}

// -- raw helpers (volatile, unsafe fns) ------------------------------

/// Read word at `base + off*4`.
unsafe fn read_word(base: *mut u32, off: usize) -> u32 {
    unsafe { base.add(off).read_volatile() }
}

/// Read the record starting at word offset `off`.
unsafe fn read_record(base: *mut u32, off: usize) -> Record {
    let w0 = unsafe { read_word(base, off) };
    let w1 = unsafe { read_word(base, off + 1) };
    let b = w0.to_le_bytes();
    let c = w1.to_le_bytes();
    Record {
        b0: b[0],
        b1: b[1],
        b2: b[2],
        kind: b[3],
        crc: u16::from_le_bytes([c[0], c[1]]),
        seq: u16::from_le_bytes([c[2], c[3]]),
    }
}

/// Record bytes with the CRC over bytes 0..4 filled in.
fn record_bytes(rec: &Record) -> [u32; 2] {
    let seq_le = rec.seq.to_le_bytes();
    let crc_le =
        crate::crc16::update_slice(0xFFFF, &[rec.b0, rec.b1, rec.b2, rec.kind]).to_le_bytes();
    [
        u32::from_le_bytes([rec.b0, rec.b1, rec.b2, rec.kind]),
        u32::from_le_bytes([crc_le[0], crc_le[1], seq_le[0], seq_le[1]]),
    ]
}

/// Validate a record's CRC against its payload bytes.
fn rec_valid(rec: &Record) -> bool {
    let want = crate::crc16::update_slice(0xFFFF, &[rec.b0, rec.b1, rec.b2, rec.kind]);
    want == rec.crc
}

/// A blank (erased) record slot — all-ones word 0.
fn rec_is_blank(rec: &Record) -> bool {
    rec.b0 == 0xFF
        && rec.b1 == 0xFF
        && rec.b2 == 0xFF
        && rec.kind == 0xFF
        && rec.crc == 0xFFFF
        && rec.seq == 0xFFFF
}

/// seq comparison robust to wrap-around: is `a` newer than `b`?
fn seq_newer(a: u16, b: u16) -> bool {
    a != b && a.wrapping_sub(b) < 0x8000
}

/// Write one word to flash (WEN already = Wen; waits for READY after).
unsafe fn write_word(addr: *mut u32, off: usize, val: u32) {
    unsafe {
        addr.add(off).write_volatile(val);
        let nvmc = pac::NVMC;
        while !nvmc.ready().read().ready() {}
    }
}

/// Write `words` starting at `base + off*4` (WEN already = Wen; waits
/// for READY after each).
unsafe fn write_words(base: *mut u32, off: usize, words: &[u32]) {
    unsafe {
        for (i, &w) in words.iter().enumerate() {
            write_word(base, off + i, w);
        }
    }
}
