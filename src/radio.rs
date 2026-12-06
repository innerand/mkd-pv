//! nRF52840 RADIO in proprietary (nRF24-compatible) mode — RX + TX.
//!
//! The PowerView network looks like nRF24 ShockBurst:
//! * 1 Mbps GFSK, channel 7 (2407 MHz), no hardware CRC
//! * on-air: <alternating preamble> | rfID `BF DE` | frame `C0 len ...`
//!   (everything MSB-first per byte; ENDIAN=Big; verified from captures)
//!
//! RX (see module docs on Radio): sync on the preamble pattern (AA AA AA)
//! and locate the frame in firmware — the 2-byte rfID can't be a hardware
//! address (BALEN >= 2 base + mandatory 1-byte prefix + auto preamble
//! phase rule).
//!
//! TX (see Radio::tx_burst): transmit to a FAKE 5-byte all-AA address
//! (on air: a long alternating-preamble run) with the real frame
//! (`BF DE C0 len ... CRC`, AA-padded) in the payload — the recipe that
//! actually moves the blinds (kds1729/cigar-box-blinds-hub). Sending to
//! the real 3-byte address (all variants that kept the rfID in the
//! address) was never received by the blinds: their correlator wants a
//! long AA run to sync on, and finds the frame in the payload.

use embassy_nrf::pac;

/// Channel 7 → 2407 MHz (2400 + FREQUENCY).
const CHANNEL: u8 = 7;

/// Set the RF channel (2400 + freq MHz). Public for the channel scanner.
/// Requires the radio to be Disabled (called between STARTs).
use pac::radio::vals::Txpower;

fn frame_is_query(frame: &[u8]) -> bool {
    // Query frames carry the FETCH tail (3f 5a 02 3f 50) after the
    // command bytes; plain motion frames end right after the command.
    frame
        .windows(5)
        .any(|w| w == [0x3f, 0x5a, 0x02, 0x3f, 0x50])
}

pub fn set_channel(ch: u8) {
    let r = pac::RADIO;
    r.frequency().write(|w| {
        w.set_frequency(ch);
        w.set_map(pac::radio::vals::Map::Default)
    });
}

/// Receiver address registers (raw BASE0 + PREFIX0.AP0 values): the
/// pure-alternating preamble sync (see RX design above).
const ADDR_BASE: u32 = 0xAAAA0000;
const ADDR_PREFIX: u8 = 0xAA;

pub struct Radio {
    buf: [u8; 32],
    /// Snapshot of the last frame caught by listen_frames (the DMA
    /// buffer is overwritten by the next re-arm, so callers read this).
    pub last_frame: [u8; 32],
    /// TX power in dBm, settable at runtime via the serial `POWER`
    /// command. Valid on the nRF52840: -40, -20, -16, -12, -8, -4,
    /// 0, +2, +3, +4, +5, +6, +7, +8.
    pub tx_power: Txpower,
}

impl Radio {
    pub fn new() -> Self {
        Radio {
            buf: [0; 32],
            last_frame: [0; 32],
            tx_power: Txpower::_0dBm,
        }
    }
    /// Parse a serial `POWER` argument into a TX power value.
    /// Accepts any of the 14 valid nRF52840 dBm steps.
    pub fn set_tx_power(&mut self, dbm: i8) -> Result<(), ()> {
        let v = match dbm {
            -40 => Txpower::Neg40dBm,
            -20 => Txpower::Neg20dBm,
            -16 => Txpower::Neg16dBm,
            -12 => Txpower::Neg12dBm,
            -8 => Txpower::Neg8dBm,
            -4 => Txpower::Neg4dBm,
            0 => Txpower::_0dBm,
            2 => Txpower::Pos2dBm,
            3 => Txpower::Pos3dBm,
            4 => Txpower::Pos4dBm,
            5 => Txpower::Pos5dBm,
            6 => Txpower::Pos6dBm,
            7 => Txpower::Pos7dBm,
            8 => Txpower::Pos8dBm,
            _ => return Err(()),
        };
        self.tx_power = v;
        Ok(())
    }

    /// Current TX power in dBm (for the `POWER?` query).
    pub fn tx_power_dbm(&self) -> i8 {
        match self.tx_power {
            Txpower::Neg40dBm => -40,
            Txpower::Neg20dBm => -20,
            Txpower::Neg16dBm => -16,
            Txpower::Neg12dBm => -12,
            Txpower::Neg8dBm => -8,
            Txpower::Neg4dBm => -4,
            Txpower::_0dBm => 0,
            Txpower::Pos2dBm => 2,
            Txpower::Pos3dBm => 3,
            Txpower::Pos4dBm => 4,
            Txpower::Pos5dBm => 5,
            Txpower::Pos6dBm => 6,
            Txpower::Pos7dBm => 7,
            Txpower::Pos8dBm => 8,
            _ => 8, // unreachable: only constructed from the list above
        }
    }

    /// Configure and start continuous RX. Panics on bad state (bring-up bug).
    ///
    /// The DMA buffer starts right after the matched `AA AA AA` address,
    /// i.e. at a variable position inside the remote's preamble run. The
    /// real frame (`bf de c0 ...`) appears at a variable byte offset in
    /// the buffer — the caller locates it by scanning.
    pub fn start_rx(&mut self) {
        let r = pac::RADIO;
        r.tasks_disable().write_value(1);
        while r.state().read().state() != pac::radio::vals::State::Disabled {}

        // MODE = 1 Mbps proprietary
        r.mode()
            .write(|w| w.set_mode(pac::radio::vals::Mode::Nrf1mbit));
        // 2407 MHz, default (global) 0 dBm map — TX power irrelevant for RX.
        set_channel(CHANNEL);

        // No hardware CRC (PowerView has its own CRC-16 in the payload).
        r.crccnf()
            .write(|w| w.set_len(pac::radio::vals::Len::Disabled));

        // Packet config — matches nrf_to_nrf / nrf_esb proprietary mode:
        // S0LEN=0, LFLEN=0 (fixed length via STATLEN), S1LEN=0,
        // 8-bit preamble (auto 0x55/0xAA), Big endian payload,
        // no whitening, no terms.
        r.pcnf0().write(|w| {
            w.set_lflen(0);
            w.set_s0len(false);
            w.set_s1incl(pac::radio::vals::S1incl::Automatic);
            w.set_s1len(0);
            w.set_plen(pac::radio::vals::Plen::_8bit)
        });
        r.pcnf1().write(|w| {
            w.set_maxlen(32);
            w.set_balen(2);
            w.set_endian(pac::radio::vals::Endian::Big);
            w.set_whiteen(false);
            w.set_statlen(32)
        });

        // Address: pure-alternating sync on the remote's long preamble
        // (see module docs — the 2-byte rfID can't be a hardware address).
        r.base0().write_value(ADDR_BASE);
        r.prefix0().write(|w| w.set_ap0(ADDR_PREFIX));
        // Listen on logical address 0 only.
        r.rxaddresses().write(|w| {
            w.set_addr0(true);
            w.set_addr1(false);
            w.set_addr2(false);
            w.set_addr3(false);
            w.set_addr4(false);
            w.set_addr5(false);
            w.set_addr6(false);
            w.set_addr7(false)
        });

        // DMA buffer
        r.packetptr().write_value(self.buf.as_ptr() as u32);

        // Clear stale events from the disable above (EVENTS_DISABLED would
        // otherwise make recv() return None immediately).
        r.events_ready().write_value(0);
        r.events_address().write_value(0);
        r.events_end().write_value(0);
        r.events_disabled().write_value(0);
    }

    /// Switch the RX hardware address without reconfiguring the rest:
    /// sync on the full 3-byte frame start (`<rfid> C0` = net ID +
    /// header) instead of the preamble. Used for the position-query
    /// reply window — a blind's reply has a normal short preamble, so
    /// the AA-address filter never locks; with this address the DMA
    /// buffer starts at the reply's length byte (cigar-box: "syncs on
    /// the 3-byte dest instead").
    ///
    /// The reply's first on-air bytes are unknown — it could be
    /// addressed to the net (rfid), the query sender (the remote we
    /// impersonate), broadcast (FF FF), or a hub (00 00). The nRF52840
    /// has only TWO base-address registers, so only two candidates
    /// can be armed: logical 0 = `<rfid> C0` (net) and logical 4 =
    /// `<tx_source> C0` (the remote we impersonate — `TX query`
    /// replies are addressed to the query sender, per the worked
    /// examples in pvcore tests). Broadcast and hub candidates are
    /// NOT armed: a third base register doesn't exist, and arming
    /// logical 5/6 would just alias onto BASE1 again.
    pub fn set_rx_frame_addr(&mut self, rfid: [u8; 2], tx_source: u16) {
        let r = pac::RADIO;
        // BASE0 = rfid 00 00 (prefix supplies C0): addr0 = rfid C0.
        let base0 = ((rfid[0] as u32) << 24) | ((rfid[1] as u32) << 16);
        r.base0().write_value(base0);
        r.base1().write_value((tx_source as u32) << 16);
        r.prefix0().write(|w| {
            w.set_ap0(0xC0);
            w.set_ap1(0xC0);
            w.set_ap2(0xC0);
            w.set_ap3(0xC0)
        });
        r.prefix1().write(|w| {
            w.set_ap4(0xC0);
            w.set_ap5(0xC0);
            w.set_ap6(0xC0);
            w.set_ap7(0xC0)
        });
        // base1 only covers logical 4-7; arm logical 0 (net) and 4
        // (remote). Bits 5/6 (broadcast/hub) stay off — see the doc
        // comment: a third base register doesn't exist.
        r.rxaddresses().write(|w| {
            w.set_addr0(true);
            w.set_addr1(false);
            w.set_addr2(false);
            w.set_addr3(false);
            w.set_addr4(true);
            w.set_addr5(false);
            w.set_addr6(false);
            w.set_addr7(false)
        });
        // PCNF stays as start_rx() left it: fixed 32-byte payloads —
        // matching the reference (nRF24-style proprietary mode has no
        // length field on air; a blind's reply is a full 32-byte RF
        // payload: frame + padding). The reply window and the LISTEN
        // diagnostic both use this.
    }

    /// Restore the preamble-sync address (start_rx's default).
    #[allow(dead_code)] // start_rx() re-writes the address registers; kept
    // for symmetry / potential future callers
    pub fn set_rx_preamble_addr(&mut self) {
        let r = pac::RADIO;
        r.base0().write_value(ADDR_BASE);
        r.prefix0().write(|w| w.set_ap0(ADDR_PREFIX));
    }

    /// Diagnostic: listen with the frame-start sync (`BF DE C0`)
    /// for `secs` seconds, dumping every frame raw. Proves whether
    /// the frame-address RX path works at all — a remote press
    /// also starts with `BF DE C0` on air, so it must show up here.
    /// Returns the number of frames that hit EVENTS_END; each is
    /// left in `self.buf` for the caller to copy out per iteration
    /// via `recv_reply`-style polling — but as a self-contained
    /// diagnostic it just counts and logs over serial from the caller
    /// using `recv_frame_timeout` per frame.
    pub async fn listen_frames(&mut self, secs: u64, rfid: [u8; 2], tx_source: u16) -> u32 {
        let r = pac::RADIO;
        // Clean Disabled start.
        r.tasks_disable().write_value(1);
        while r.state().read().state() != pac::radio::vals::State::Disabled {
            embassy_futures::yield_now().await;
        }
        r.events_ready().write_value(0);
        r.events_address().write_value(0);
        r.events_end().write_value(0);
        r.events_disabled().write_value(0);
        self.set_rx_frame_addr(rfid, tx_source);
        r.packetptr().write_value(self.buf.as_ptr() as u32);
        r.tasks_rxen().write_value(1);
        while r.events_ready().read() != 1 {
            embassy_futures::yield_now().await;
        }
        r.events_ready().write_value(0);
        r.tasks_start().write_value(1);
        let mut hits = 0u32;
        let until = embassy_time::Instant::now() + embassy_time::Duration::from_secs(secs);
        while embassy_time::Instant::now() < until {
            if r.events_end().read() == 1 {
                r.events_end().write_value(0);
                hits += 1;
                self.last_frame = self.buf; // snapshot before re-arm
                r.tasks_start().write_value(1); // re-arm for the next frame
            }
            embassy_futures::yield_now().await;
        }
        r.tasks_disable().write_value(1);
        while r.state().read().state() != pac::radio::vals::State::Disabled {
            embassy_futures::yield_now().await;
        }
        hits
    }

    /// Transmit `frame` (a full `C0 len ... CRC` buffer) as one continuous
    /// ~1.5 s burst of identical packets, then leave the radio Disabled.
    ///
    /// The recipe (verified moving both blinds; from
    /// kds1729/cigar-box-blinds-hub, same Gen-2 protocol): transmit to a
    /// FAKE 5-byte all-AA address — on air a long alternating-preamble
    /// run — with the real frame (rfID + `C0 len ... CRC`, AA-padded) in
    /// the payload. The blind's receiver is a correlator: it syncs on the
    /// AA run and finds the frame in the payload. Sending to the real
    /// 3-byte address was never received by the blinds.
    ///
    /// `rfid` is the target network's 2-byte ID in on-air order — it
    /// prefixes the frame in the payload.
    pub fn tx_burst(&mut self, rfid: [u8; 2], frame: &[u8]) {
        let r = pac::RADIO;
        if frame.len() < 4 || frame.len() > 30 {
            return; // reject malformed frames before touching DMA
        }

        // Clean Disabled state (abort any RX in flight).
        r.tasks_disable().write_value(1);
        while r.state().read().state() != pac::radio::vals::State::Disabled {
            cortex_m::asm::nop();
        }

        // Common config (same proprietary 1 Mbps mode as RX).
        r.mode()
            .write(|w| w.set_mode(pac::radio::vals::Mode::Nrf1mbit));
        set_channel(CHANNEL);
        // Default TX power 0 dBm (settable via serial `POWER`): verified
        // with ~20 dB margin to the farthest blind; +8 dBm is available
        // for larger installations.
        r.txpower().write(|w| w.set_txpower(self.tx_power));
        r.crccnf()
            .write(|w| w.set_len(pac::radio::vals::Len::Disabled));
        r.pcnf0().write(|w| {
            w.set_lflen(0);
            w.set_s0len(false);
            w.set_s1incl(pac::radio::vals::S1incl::Automatic);
            w.set_s1len(0);
            w.set_plen(pac::radio::vals::Plen::_8bit)
        });
        // TX length: LFLEN=0 + STATLEN sets the fixed payload length.
        // Payload = rfID + full frame + AA filler; the fake AA address
        // is extra preamble for the blind's receiver. The filler is
        // clamped so long frames (e.g. `TX query all`, 28 bytes) still
        // fit the 32-byte DMA buffer — cigar-box does the same
        // (`min(6, MAX_PAYLOAD - len)`).
        let flen = frame.len();
        let filler = (self.buf.len() - 2 - flen).min(6);
        let payload_len = 2 + flen + filler;
        debug_assert!(payload_len <= self.buf.len());
        self.buf[0] = rfid[0];
        self.buf[1] = rfid[1];
        self.buf[2..2 + flen].copy_from_slice(frame);
        // AA filler after the CRC (up to 6 bytes, like cigar-box).
        for b in &mut self.buf[2 + flen..payload_len] {
            *b = 0xAA;
        }
        // TX address: fake 5-byte AA address (4-byte base + 1-byte
        // prefix) — on air a long alternating preamble run; the real
        // frame (BF DE C0 ...) rides in the payload.
        let (base, prefix, balen) = (0xAAAAAAAAu32, 0xAAu8, 4u8);
        r.pcnf1().write(|w| {
            w.set_maxlen(payload_len as u8);
            w.set_balen(balen);
            w.set_endian(pac::radio::vals::Endian::Big);
            w.set_whiteen(false);
            w.set_statlen(payload_len as u8)
        });
        r.base0().write_value(base);
        r.prefix0().write(|w| w.set_ap0(prefix));
        // Transmit on logical address 0.
        r.txaddress().write(|w| w.set_txaddress(0));

        r.packetptr().write_value(self.buf.as_ptr() as u32);

        // Clear events, arm the END→START shortcut for the free-running
        // burst, then ramp up TX.
        r.events_ready().write_value(0);
        r.events_end().write_value(0);
        r.events_disabled().write_value(0);
        r.shorts().write(|w| {
            w.set_ready_start(false);
            w.set_end_start(true)
        });
        r.tasks_txen().write_value(1);
        // TXEN only parks in TXIDLE — the first packet needs an explicit
        // START (END→START covers every subsequent copy; same trap as RX).
        while r.events_ready().read() != 1 {
            cortex_m::asm::nop();
        }
        r.events_ready().write_value(0);
        r.tasks_start().write_value(1);

        // cigar-box timing: ~1.5 s of even, back-to-back copies (their
        // 300 ms bursts failed; writeFast()-style gaps dropped to ~15%).
        // Position queries use a shorter burst so the reply window can
        // open sooner — the blinds decode the FETCH during the burst
        // (LEDs flash mid-burst), and a fast reply would land inside a
        // long burst while our radio is still in TX.
        let burst_ms = if frame_is_query(frame) { 300 } else { 1500 };
        // The red TX flash is hardware-driven (crate::leds: TIMER0+PPI+
        // GPIOTE toggle), armed by the caller before this blocking
        // loop — no CPU work needed here.
        let until = embassy_time::Instant::now() + embassy_time::Duration::from_millis(burst_ms);
        while embassy_time::Instant::now() < until {
            if r.events_end().read() == 1 {
                r.events_end().write_value(0);
            }
            cortex_m::asm::nop();
        }

        // Tear down: disable the shortcut FIRST so END doesn't re-fire
        // START, then disable the radio.
        r.shorts().write(|w| {
            w.set_ready_start(false);
            w.set_end_start(false)
        });
        r.tasks_disable().write_value(1);
        while r.state().read().state() != pac::radio::vals::State::Disabled {
            cortex_m::asm::nop();
        }
        // Clear the one END the shortcut may have left pending.
        r.events_end().write_value(0);
    }

    /// Receive one packet. Returns the raw payload (DMA buffer) on END,
    /// None on DISABLED. Buffer contains original pkt[1..] (len byte first);
    /// pkt[0]=0xC0 must be re-prepended by the caller.
    ///
    /// Full cycle per call for robustness: DISABLE → RXEN (→ RXIDLE) →
    /// START (→ RX) → wait END/DISABLED. Ramp-up ~130 µs; a burst has
    /// ~645 copies ~1 ms apart, so we can't miss a whole burst.
    pub async fn recv(&mut self) -> Option<&[u8]> {
        let r = pac::RADIO;

        // Force a clean Disabled state (no-op if already disabled).
        r.tasks_disable().write_value(1);
        while r.state().read().state() != pac::radio::vals::State::Disabled {
            embassy_futures::yield_now().await;
        }
        r.events_ready().write_value(0);
        r.events_address().write_value(0);
        r.events_end().write_value(0);
        r.events_disabled().write_value(0);

        // Ramp up: Disabled → RXRU → RXIDLE (fast mode ~130 µs).
        r.tasks_rxen().write_value(1);
        while r.events_ready().read() != 1 {
            embassy_futures::yield_now().await;
        }
        r.events_ready().write_value(0);

        // Actually enter RX: RXIDLE → RX.
        r.tasks_start().write_value(1);

        // Wait for END (full payload received) or DISABLED.
        // Yield to the executor so the heartbeat/USB tasks keep running —
        // this loop hogs the thread otherwise (single-threaded executor).
        loop {
            if r.events_end().read() == 1 {
                r.events_end().write_value(0);
                return Some(&self.buf[..32]);
            }
            if r.events_disabled().read() == 1 {
                r.events_disabled().write_value(0);
                return None;
            }
            embassy_futures::yield_now().await;
        }
    }

    /// One shot of the reply window: ramp up, wait up to `timeout_ms`
    /// for a single frame's EVENTS_END, and return the DMA buffer on a
    /// hit, or None if nothing arrived in time. Used by the query reply
    /// window; simpler and more honest than re-polling recv() (which
    /// forces a Disabled→RXIDLE→RX cycle between frames and would miss
    /// a fast reply). The caller reads the frame's own length byte
    /// (buffer[0]) — the pac does not expose the radio LENGTH register.
    pub async fn recv_reply(&mut self, timeout_ms: u64) -> Option<&[u8]> {
        let r = pac::RADIO;
        // Clean Disabled start, clear all events.
        r.tasks_disable().write_value(1);
        while r.state().read().state() != pac::radio::vals::State::Disabled {
            embassy_futures::yield_now().await;
        }
        r.events_ready().write_value(0);
        r.events_address().write_value(0);
        r.events_end().write_value(0);
        r.events_disabled().write_value(0);
        // Ramp up and enter RX.
        r.tasks_rxen().write_value(1);
        while r.events_ready().read() != 1 {
            embassy_futures::yield_now().await;
        }
        r.events_ready().write_value(0);
        r.tasks_start().write_value(1);
        // Bounded wait for one frame.
        let until = embassy_time::Instant::now() + embassy_time::Duration::from_millis(timeout_ms);
        while embassy_time::Instant::now() < until {
            if r.events_end().read() == 1 {
                r.events_end().write_value(0);
                r.tasks_disable().write_value(1);
                return Some(&self.buf);
            }
            embassy_futures::yield_now().await;
        }
        r.tasks_disable().write_value(1);
        None
    }
}
