//! mdk-pv — standalone PowerView Gen 2 controller (nRF52840 dongle).
//!
//! Listens on the PowerView network (nRF24-style proprietary mode), decodes
//! remote presses, dedupes bursts, and prints `NET=.. REMOTE=.. GROUP=.. RC1=.. RC2=.. CMD=..`
//! lines over USB CDC.
//
// Early bring-up code (echo, heartbeat) is folded into the sniffer loop.

#![no_std]
#![no_main]

mod leds;
mod radio;
mod store;
// Protocol core comes from the shared in-repo pvcore crate (path
// dependency): the host-side tests in pvcore/tests exercise the same
// files the firmware compiles — no drifting copies.
use pvcore::crc16;
use pvcore::packet;

use core::fmt::Write;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_nrf::gpio::{Level, Output, OutputDrive};
use embassy_nrf::usb::Driver;
use embassy_nrf::usb::vbus_detect::{HardwareVbusDetect, VbusDetect};
use embassy_nrf::{bind_interrupts, pac, peripherals, usb};
use embassy_time::Timer;

use embassy_usb::class::cdc_acm::{CdcAcmClass, CdcAcmError, Sender, State};
use embassy_usb::{Builder, Config};
use static_cell::StaticCell;

/// Runtime network configuration: the discovered/provisioned identity
/// the dongle uses for TX (which net, which remote to impersonate,
/// which groups). `None` = unprovisioned — sniff-only.
struct NetCfg {
    /// Network rfID in on-air (big-endian) order (CRC seed + TX prefix).
    rfid: [u8; 2],
    /// The remote's source ID we impersonate for TX.
    tx_source: u16,
    /// Group bitmask (bit 0 = group 1) — the remote's current selection.
    groups_mask: u8,
}

bind_interrupts!(struct Irqs {
    USBD => usb::InterruptHandler<peripherals::USBD>;
    CLOCK_POWER => usb::vbus_detect::InterruptHandler;
});

#[panic_handler]
fn panic(_info: &::core::panic::PanicInfo) -> ! {
    // PANIC_MODE_LED: freeze with the red LED on (bench-friendly:
    // instantly visible, no debugger needed).
    // PANIC_MODE_REBOOT (default, production): blink the red LED fast
    // for ~1 s so the failure is visible, then soft-reset the MCU so
    // an unattended dongle self-recovers.
    match PANIC_MODE {
        PanicMode::Led => {
            // The pin is owned by GPIOTE (leds::init bound it to a task
            // channel), so GPIO PIN_CNF/OUTSET/OUTCLR writes are
            // ignored. Drive it through the GPIOTE task interface
            // instead: fast blink for ~1 s via OUT (toggle) tasks, then
            // solid red and park (bkpt loop).
            for _ in 0..10 {
                pac::GPIOTE.tasks_out(1).write_value(1); // toggle red
                cortex_m::asm::delay(500_000);
            }
            // Solid red: SET task drives the pin low (active low).
            pac::GPIOTE.tasks_clr(1).write_value(1);
            loop {
                cortex_m::asm::bkpt();
            }
        }
        PanicMode::Reboot => {
            // Same GPIOTE path as above (PIN_CNF writes would be
            // ignored — leds::init owns the pin through GPIOTE).
            for _ in 0..10 {
                pac::GPIOTE.tasks_out(1).write_value(1); // toggle red
                cortex_m::asm::delay(500_000);
            }
            cortex_m::peripheral::SCB::sys_reset();
        }
    }
}

/// How a panic manifests. `Reboot` for production (unattended dongle
/// self-recovers); flip to `Led` for development tasks to get the old
/// freeze-with-red-LED behavior.
#[allow(dead_code)]
const PANIC_MODE: PanicMode = PanicMode::Reboot;
#[allow(dead_code)]
enum PanicMode {
    Led,
    Reboot,
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    // Both internal DC/DC stages are populated on the dongle (schematic
    // V1.1: DCCH→L2 15nH→VDD with C26 4.7µF for REG0, DCC→L3 10µH→DEC4
    // with C28 4.7µF for REG1), so run them instead of the default LDOs.
    // The dongle is an always-on RX sniffer: the digital core sits at
    // ~5.5 mA continuously, so the LDO→DC/DC switch saves roughly
    // (VDD−VDD_core)×I of pure resistive loss — order 10–15 mW idle,
    // ~0.1 kWh/year, plus reduced dongle heating.
    let mut config = embassy_nrf::config::Config::default();
    config.dcdc.reg0 = true; // high-voltage stage (VDDH → VDD)
    config.dcdc.reg1 = true; // core stage (VDD → DEC4)
    let p = embassy_nrf::init(config);

    // USB needs the external HFXO (64 MHz) running.
    pac::CLOCK.tasks_hfclkstart().write_value(1);
    while pac::CLOCK.events_hfclkstarted().read() != 1 {}

    // Green heartbeat pin, active low (software-driven on purpose —
    // a wedged task freezing the green LED is the wedge signal).
    // Blue (RX) and red (TX) flashes are hardware-driven (TIMER0+PPI+
    // GPIOTE); their pins are acquired by GPIOTE, not embassy Outputs.
    let mut led_g = Output::new(p.P0_22, Level::High, OutputDrive::Standard);
    leds::init();
    leds::watchdog_init();
    let driver = Driver::new(p.USBD, Irqs, HardwareVbusDetect::new(Irqs));

    // Activity-LED signaling, shared between the radio loop (RX/TX
    // flashes) and the blink task (heartbeat). Green fast-flash = RX
    // frame decoded; red fast-flash = TX burst; blue slow-blink 1 Hz =
    // heartbeat. The radio loop only *requests* flashes (expiry-checked,
    // non-blocking) — actual pin toggles happen in the blink task, so
    // ownership of the Output stays in one place.

    let mut config = Config::new(0x1915, 0x528f);
    config.manufacturer = Some("mdk-pv");
    config.product = Some("mdk-pv");
    // Unique USB serial from the factory-programmed chip ID (FICR.DEVICEID):
    // two dongles on one host would otherwise share the same
    // /dev/serial/by-id path.
    static SERIAL: StaticCell<[u8; 17]> = StaticCell::new();
    let sn_buf = SERIAL.init([0u8; 17]);
    let mut written = 0usize;
    let dev_id = pac::FICR.deviceid(0).read();
    for b in b"mdk-pv-" {
        sn_buf[written] = *b;
        written += 1;
    }
    for shift in (0..32).rev().step_by(4) {
        sn_buf[written] = hex_digit((dev_id >> shift) & 0xF) as u8;
        written += 1;
    }
    config.serial_number = core::str::from_utf8(&sn_buf[..written]).ok();
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static MSOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static STATE: StaticCell<State<'static>> = StaticCell::new();

    let mut builder = Builder::new(
        driver,
        config,
        CONFIG_DESC.init([0; 256]),
        BOS_DESC.init([0; 256]),
        MSOS_DESC.init([0; 256]),
        CONTROL_BUF.init([0; 64]),
    );

    let class = CdcAcmClass::new(&mut builder, STATE.init(State::new()), 64);
    let mut usb = builder.build();

    // Split the CDC class into async Sender/Receiver halves.
    let (mut tx, rx) = class.split();
    // Buffered CDC RX: byte-granular reads for newline-framed commands.
    static RXBUF: StaticCell<[u8; 64]> = StaticCell::new();
    let mut rx = rx.into_buffered(RXBUF.init([0; 64]));

    let usb_fut = usb.run();
    let sniffer_fut = async {
        tx.wait_connection().await;
        let _ = writeln!(
            CdcSender { tx: &mut tx },
            "mdk-pv {} ready",
            env!("MDK_PV_VERSION")
        );
        let _ = sniff(&mut tx, &mut rx).await;
    };

    let blink_fut = async {
        // Green heartbeat: 100 ms on, 900 ms off, phase computed from
        // absolute time (a starved tick converges back; a wedge freezes
        // the LED — that is the signal). Also drains the hardware
        // flash deadlines (stops the PPI toggles when their time is up).
        // Kicks the watchdog too: this loop is the liveness authority —
        // it parks 50 ms at a time, so a 60 s WDT needs a genuine wedge
        // (not a busy radio window) to fire.
        let mut step = 0u32;
        loop {
            leds::watchdog_kick();
            let now = (embassy_time::Instant::now().as_millis() / 50) as u32;
            step += 1;
            BLINK_TICKS.store(step, ::portable_atomic::Ordering::Relaxed);
            if leds::dark() {
                // Full dark mode: heartbeat off too (the `blink=` serial
                // counter still reports liveness while a host is
                // connected).
                led_g.set_high();
            } else {
                // SCAN armed: fast green blink (100 ms on / 100 ms off)
                // — clearly different from the calm 1 Hz heartbeat.
                let armed_ms = SCAN_ARMED_MS.load(::portable_atomic::Ordering::Relaxed);
                let now_boot = embassy_time::Instant::now().as_millis() as u32;
                // Armed while the deadline is still ahead of us:
                // deadline - now is a small positive wrap-safe value.
                let armed = armed_ms != 0 && armed_ms.wrapping_sub(now_boot) < 0x8000_0000;
                if armed {
                    if now.is_multiple_of(2) {
                        led_g.set_low();
                    } else {
                        led_g.set_high();
                    }
                } else if now.is_multiple_of(20) || now % 20 == 1 {
                    led_g.set_low(); // 100 ms on
                } else {
                    led_g.set_high(); // 900 ms off
                }
            }
            leds::poll();
            Timer::after_millis(50).await;
        }
    };

    join(usb_fut, async { join(sniffer_fut, blink_fut).await }).await;
}

/// `core::fmt::Write` adapter over the CDC sender (blocking-ish: awaits via
/// wfi between packets; the USB stack pumps on interrupts).
struct CdcSender<'a, 'd, V: VbusDetect + 'd> {
    tx: &'a mut Sender<'d, Driver<'d, V>>,
}

impl<V: VbusDetect> core::fmt::Write for CdcSender<'_, '_, V> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        // DTR-gated writes: `dtr()` is a synchronous flag the USB stack
        // maintains from control transfers — true once a host has the
        // port open, false otherwise. Skipping writes when no host is
        // attached avoids parking on a full endpoint FIFO forever
        // (observed wedge: heartbeat frozen while USB unplugged).
        // With a host attached, `block_on` around `tx.write` is safe —
        // the USB stack progresses from interrupts, and the host drains
        // the FIFO far faster than we produce bytes.
        if !self.tx.dtr() {
            return Err(core::fmt::Error);
        }
        use embedded_io_async::Write as _;
        let mut bytes = s.as_bytes();
        while !bytes.is_empty() {
            let n = core::cmp::min(bytes.len(), 64);
            let chunk = &bytes[..n];
            let mut wrote = None;
            embassy_futures::block_on(async {
                wrote = Some(self.tx.write(chunk).await);
            });
            match wrote {
                Some(Ok(w)) if w > 0 => bytes = &bytes[w..],
                _ => return Err(core::fmt::Error), // disconnected mid-write: drop
            }
        }
        Ok(())
    }
}

/// Blink-task tick counter (50 ms per tick) — printed on the `alive`
/// line so an executor wedge is visible in serial logs.
static BLINK_TICKS: portable_atomic::AtomicU32 = portable_atomic::AtomicU32::new(0);
/// SCAN-armed deadline (ms since boot, wrapping). 0 = idle. The blink
/// task reads it to switch the green heartbeat to a fast blink while a
/// scan window is open (distinct from the calm 1 Hz heartbeat).
static SCAN_ARMED_MS: portable_atomic::AtomicU32 = portable_atomic::AtomicU32::new(0);

/// Radio task: continuous sniffer + serial command dispatch.
///
/// Sniffer: lock on the alternating preamble (AA AA AA address), locate the
/// frame inside the DMA buffer, CRC-validate, decode, dedupe, print. The
/// remote sends ~645 copies per press, so plenty of locks land with the
/// full frame inside the 32-byte window.
///
/// Commands (newline-framed text from the host):
/// * `TX <cmd> [group...]` — transmit a groups-addressed command frame as
///   a ~1.5 s burst, impersonating our remote (source 0xEF5F, fresh rolling
///   codes). Groups: `1`..`6` digits and/or `all` (= 1..6); no group
///   argument = the remote's current selection {1, 2}. Suspend RX around
///   the burst, print `TX ok` after.
async fn sniff<'d, V: VbusDetect + 'd>(
    tx: &mut Sender<'d, Driver<'d, V>>,
    rx: &mut embassy_usb::class::cdc_acm::BufferedReceiver<'d, Driver<'d, V>>,
) -> Result<(), CdcAcmError> {
    use embedded_io_async::Read as _;

    let mut rad = radio::Radio::new();
    // Fresh rolling codes for TX — kept in sync with the real remote:
    // every decoded remote press updates them, every TX bumps them +1
    // (blinds ignore packets whose counter is well below the last one
    // they saw from that sender — cigar-box docs/protocol.md).
    let mut tx_rc1: u8 = 0x01;
    let mut tx_rc2: u8 = 0x01;
    // Separate rolling counter for packets sent as the hub (ID 0x0000):
    // blinds track counters per sender ID, and set-position is only
    // accepted from the hub — so the hub's counter is independent of the
    // remote's pair (cigar-box `hub_rc`, seeded at 0x15 there; we start at
    // 1 and let the first POS/SETPOS establish the sequence).
    let mut hub_rc: u8 = 0x01;

    // Restore persisted rolling counters and network config (append
    // log in the last two flash pages — store.rs). Write-ahead: every
    // TX appends its fresh counters to the log *before* bursting, so
    // power loss can never leave us behind the blinds' last-seen
    // values.
    let (mut store, restored, stored_cfg) = store::Store::open();
    if let Some([r1, r2, h]) = restored {
        tx_rc1 = r1;
        tx_rc2 = r2;
        hub_rc = h;
    }

    // Runtime network configuration. Provisioned (Some) = the dongle
    // has adopted a network via `SCAN` (or restored one from flash);
    // unprovisioned (None) = generic sniffing only — no TX, no rfID
    // filter, every frame printed with its own net ID so a `SCAN`
    // window can discover candidates.
    //
    // Provisioning is a deliberate act (SCAN finds the strongest
    // frame and adopts that net), NOT automatic: an unattended dongle
    // must not silently adopt a neighbor's PowerView network.
    let mut cfg: Option<NetCfg> = stored_cfg.and_then(|c| {
        // A restored all-zero config is the FORGET marker (rfID 00 00
        // is not a valid PowerView net): treat it as unprovisioned.
        if c.rfid == [0, 0] {
            None
        } else {
            Some(NetCfg {
                rfid: c.rfid,
                tx_source: c.tx_source,
                groups_mask: c.groups_mask,
            })
        }
    });
    if let Some(c) = &cfg {
        let _ = writeln!(
            CdcSender { tx },
            "cfg: net={:02x}{:02x} remote={:04x} groups={}",
            c.rfid[0],
            c.rfid[1],
            c.tx_source,
            group_str(&packet::mask_to_groups(c.groups_mask))
        );
    } else {
        let _ = writeln!(CdcSender { tx }, "cfg: none (run SCAN)");
    }

    radio::set_channel(7);
    rad.start_rx();
    let _ = writeln!(CdcSender { tx }, "radio rx ch7, preamble sync");
    let mut dedupe = packet::Dedupe::new(); // sniffer-loop burst dedupe
    // Reply-window frames can evict sniffer frames from the shared
    // 4-slot ring above; a separate ring keeps the two paths
    // independent (a query burst shouldn't weaken sniffer dedupe).
    let mut reply_dedupe = packet::Dedupe::new();
    // SCAN window deadline (Instant far in the past when idle).
    let mut scan_until = embassy_time::Instant::now() - embassy_time::Duration::from_secs(1);
    let mut full = [0u8; 33]; // 0xBF 0xDE + 0xC0 + up to 30 frame bytes
    let mut last_tick = embassy_time::Instant::now();
    let mut scan_noticed = true; // suppress the timeout signal at boot
    let mut rx_count: u32 = 0;
    // One serial line at a time (commands are short).
    let mut line = [0u8; 48];
    let mut line_len = 0usize;
    // Boot grace: bytes arriving in the first 300 ms are the banner's
    // own bytes looping back through the CDC layer during enumeration
    // (observed as "err: unknown command: 70 6f 77 ..."). Drop them.
    let boot_grace_until = embassy_time::Instant::now() + embassy_time::Duration::from_millis(300);
    let mut cmd_buf = [0u8; 33];
    loop {
        // Watchdog: every 5 s, prove the loop is alive and how many frames
        // passed the preamble address filter.
        if last_tick.elapsed() > embassy_time::Duration::from_secs(5) {
            let _ = writeln!(
                CdcSender { tx },
                "alive: rx={rx_count} blink={}",
                BLINK_TICKS.load(::portable_atomic::Ordering::Relaxed)
            );
            last_tick = embassy_time::Instant::now();
        }
        // SCAN window expiry (no press in time): clear the armed
        // signal so the green heartbeat reverts to its calm blink.
        // Fire a distinct timeout signal ONCE: three short red blinks
        // (a longer single flash could be mistaken for TX). Current
        // settings are untouched — adoption is the only writer of the
        // config; a failed scan just leaves the window closed.
        if scan_until < embassy_time::Instant::now() && !scan_noticed {
            scan_noticed = true;
            SCAN_ARMED_MS.store(0, ::portable_atomic::Ordering::Relaxed);
            // 3 blinks × (300 ms on / 300 ms off), hardware-driven.
            for _ in 0..3 {
                leds::flash_tx(300);
                embassy_time::Timer::after_millis(600).await;
            }
            let _ = writeln!(CdcSender { tx }, "scan: timed out — config unchanged");
        }
        // Poll the serial input with a timeout so RX stays live between
        // bytes (single-task design: radio and CDC alternate).
        let mut dma_copy = [0u8; 32];
        let got_dma =
            match embassy_time::with_timeout(embassy_time::Duration::from_millis(20), rad.recv())
                .await
            {
                Ok(Some(b)) => {
                    dma_copy.copy_from_slice(b); // release the radio borrow
                    true
                }
                Ok(None) => {
                    // Radio disabled unexpectedly — recover.
                    rad.start_rx();
                    false
                }
                Err(_) => false, // timeout — fall through to CDC below
            };
        // Drain any pending serial input (non-blocking best effort).
        // CDC ACM reads whole 64-byte packets; `into_buffered` wraps the
        // endpoint with a byte-granular buffer so partial-line reads work.
        // Guard with a timeout: an idle `read` parks forever waiting for
        // the next OUT packet, which would starve RX (single-task loop).
        let deadline = embassy_time::Instant::now() + embassy_time::Duration::from_millis(5);
        while embassy_time::Instant::now() < deadline {
            let n = match embassy_time::with_timeout(
                embassy_time::Duration::from_millis(5),
                rx.read(&mut line[line_len..]),
            )
            .await
            {
                Ok(Ok(n)) => n,
                _ => break,
            };
            if n == 0 {
                break;
            }
            // Consume the batch positionally: bytes live at
            // line[L..L+n] where L was the cursor *before* this read;
            // `line_len` is the line-assembly cursor and resets when a
            // complete line was dispatched. Reading at `line_len`
            // instead would resurrect already-consumed bytes whenever
            // one USB write contains multiple lines.
            let base = line_len;
            for i in 0..n {
                let b = line[base + i];
                line_len += 1;
                if b == b'\n' || line_len == line.len() {
                    // Process one complete line.
                    let cmd_line = core::str::from_utf8(&line[..line_len])
                        .ok()
                        .map(|s| s.trim());
                    line_len = 0;
                    let Some(cmd_line) = cmd_line else { continue };
                    // Drop banner-echo garbage during the boot grace
                    // (first 300 ms: the USB stack can replay stale
                    // bytes here). Reply nothing for real commands too —
                    // a client can detect the silence and retry; docs
                    // recommend a 300 ms connect delay anyway.
                    if embassy_time::Instant::now() < boot_grace_until {
                        continue;
                    }
                    // Command dispatch: `TX <cmd> [group...]` (groups
                    // frame as the remote), `POS <blind_id> <pct>`
                    // (hub-unicast position query), `SETPOS <blind_id>
                    // <0-100>` (hub-unicast set-position), `LISTEN
                    // <secs>` (frame-sync diagnostic dump).
                    if let Some(rest) = cmd_line.strip_prefix("LEDS ").or(if cmd_line == "LEDS" {
                        Some("")
                    } else {
                        None
                    }) {
                        // `LEDS on` / `LEDS off` (dark mode) / `LEDS`
                        // = query. Dark mode is not persistent — LEDs
                        // are back on after boot; clients re-enable it
                        // on connect.
                        let arg = rest.trim();
                        match arg {
                            "on" => {
                                leds::set_dark(false);
                                let _ = writeln!(CdcSender { tx }, "leds: on");
                            }
                            "off" => {
                                leds::set_dark(true);
                                let _ = writeln!(CdcSender { tx }, "leds: off");
                            }
                            "" | "?" => {
                                let _ = writeln!(
                                    CdcSender { tx },
                                    "leds: {}",
                                    if leds::dark() { "off" } else { "on" }
                                );
                            }
                            _ => {
                                let _ = writeln!(CdcSender { tx }, "err: usage: LEDS [on|off]");
                            }
                        }
                        continue;
                    }
                    // Exact-match commands: a bare `strip_prefix`
                    // would dispatch `VERIFY`, `FORGET-ME-NOT` etc.
                    if cmd_line == "VER" {
                        // Firmware version from the build: the last
                        // semver tag reachable from HEAD (build.rs via
                        // `git describe`), else the crate version.
                        let _ = writeln!(CdcSender { tx }, "ver: {}", env!("MDK_PV_VERSION"));
                        continue;
                    }
                    if cmd_line == "RC?" {
                        // Rolling-counter query: current TX values and
                        // the store's position (for persistence checks).
                        let _ = writeln!(
                            CdcSender { tx },
                            "rc: tx={:02x},{:02x} hub={:02x} seq={}",
                            tx_rc1,
                            tx_rc2,
                            hub_rc,
                            store.seq()
                        );
                        continue;
                    }
                    if let Some(rest) = cmd_line.strip_prefix("SCAN ").or(if cmd_line == "SCAN" {
                        Some("30")
                    } else {
                        None
                    }) {
                        // `SCAN [secs]` — adopt a network. While armed,
                        // the first decoded groups-addressed frame (a
                        // remote press) is adopted: its rfID + source
                        // become our TX identity, groups learned from
                        // later presses. Deliberate act only — never
                        // automatic.
                        let secs: u64 = rest
                            .trim()
                            .split_ascii_whitespace()
                            .next()
                            .and_then(|s| s.parse().ok())
                            .unwrap_or(30);
                        let _ = writeln!(
                            CdcSender { tx },
                            "scan: armed for {secs}s — press a remote button now"
                        );
                        scan_until =
                            embassy_time::Instant::now() + embassy_time::Duration::from_secs(secs);
                        scan_noticed = false;
                        // Publish the deadline for the blink task
                        // (fast green blink while armed). Zeroing on
                        // adopt/timeout restores the calm heartbeat.
                        SCAN_ARMED_MS.store(
                            scan_until.as_millis() as u32,
                            ::portable_atomic::Ordering::Relaxed,
                        );
                        continue;
                    }
                    if cmd_line == "CFG?" {
                        match &cfg {
                            Some(c) => {
                                let _ = writeln!(
                                    CdcSender { tx },
                                    "cfg: net={:02x}{:02x} remote={:04x} groups={}",
                                    c.rfid[0],
                                    c.rfid[1],
                                    c.tx_source,
                                    group_str(&packet::mask_to_groups(c.groups_mask))
                                );
                            }
                            None => {
                                let _ = writeln!(CdcSender { tx }, "cfg: none (run SCAN)");
                            }
                        }
                        continue;
                    }
                    if cmd_line == "FORGET" {
                        // `FORGET` — un-provision: drop the adopted
                        // identity (TX gates off; sniffer stays generic).
                        // Persists a cleared config so a power cut
                        // doesn't resurrect the old one.
                        cfg = None;
                        store.append_config([0, 0], 0, 0);
                        let _ = writeln!(CdcSender { tx }, "cfg: forgotten");
                        continue;
                    }
                    if let Some(rest) = cmd_line.strip_prefix("POWER") {
                        // `POWER` / `POWER?` = query current; `POWER <dbm>`
                        // = set TX power (valid: -40 -20 -16 -12 -8 -4
                        // 0 2 3 4 5 6 7 8).
                        let arg = rest.trim();
                        if arg.is_empty() || arg == "?" {
                            let _ = writeln!(CdcSender { tx }, "power: {} dBm", rad.tx_power_dbm());
                            continue;
                        }
                        match arg.parse::<i8>() {
                            Ok(dbm) => match rad.set_tx_power(dbm) {
                                Ok(()) => {
                                    let _ = writeln!(
                                        CdcSender { tx },
                                        "power: {} dBm",
                                        rad.tx_power_dbm()
                                    );
                                }
                                Err(()) => {
                                    let _ = writeln!(
                                        CdcSender { tx },
                                        "err: power must be one of: -40 -20 -16 -12 -8 -4 0 2 3 4 5 6 7 8"
                                    );
                                }
                            },
                            Err(_) => {
                                let _ = writeln!(CdcSender { tx }, "err: bad power: {arg}");
                            }
                        }
                        continue;
                    }
                    if let Some(rest) =
                        cmd_line
                            .strip_prefix("LISTEN ")
                            .or(if cmd_line == "LISTEN" {
                                Some("10")
                            } else {
                                None
                            })
                    {
                        let Some(cfg) = &cfg else {
                            let _ = writeln!(CdcSender { tx }, "err: not provisioned (run SCAN)");
                            continue;
                        };
                        let (rfid, tx_source) = (cfg.rfid, cfg.tx_source);
                        let secs: u64 = rest
                            .trim()
                            .split_ascii_whitespace()
                            .next()
                            .and_then(|s| s.parse().ok())
                            .unwrap_or(10);
                        let hits = rad.listen_frames(secs, rfid, tx_source).await;
                        let f = rad.last_frame;
                        let _ = writeln!(CdcSender { tx }, "LF: {}", hex(&f),);
                        let _ = writeln!(CdcSender { tx }, "listen done: {hits} frame(s)",);
                        rad.start_rx();
                        continue;
                    }
                    // `SETPOS <blind_id> <0-100>` — same as `POS` with
                    // an explicit pct (top-level: must NOT be nested
                    // inside the `TX ` branch, where it can never
                    // match because `TX ` already claimed the line).
                    if let Some(rest) = cmd_line
                        .strip_prefix("SETPOS ")
                        .or(cmd_line.strip_prefix("SETPOS"))
                    {
                        let Some(cfg) = &cfg else {
                            let _ = writeln!(CdcSender { tx }, "err: not provisioned (run SCAN)");
                            continue;
                        };
                        let rfid = cfg.rfid;
                        let mut it = rest.trim().split_ascii_whitespace();
                        let (Some(id_word), Some(pct_word)) = (it.next(), it.next()) else {
                            let _ = writeln!(CdcSender { tx }, "err: SETPOS <blind_id> <0-100>");
                            continue;
                        };
                        let Ok(blind_id) =
                            u16::from_str_radix(id_word.trim_start_matches("0x"), 16)
                        else {
                            let _ = writeln!(CdcSender { tx }, "err: bad blind id");
                            continue;
                        };
                        let Ok(pct) = pct_word.parse::<u16>() else {
                            let _ = writeln!(CdcSender { tx }, "err: bad pct");
                            continue;
                        };
                        if pct > 100 {
                            let _ = writeln!(CdcSender { tx }, "err: bad pct");
                            continue;
                        }
                        let raw = ((pct as u32 * 0xFFFF) / 100) as u16;
                        let Some(frame_len) = packet::build_unicast_frame(
                            &mut cmd_buf,
                            rfid,
                            blind_id,
                            &packet::set_position_tail(raw),
                            hub_rc,
                        ) else {
                            let _ = writeln!(CdcSender { tx }, "err: frame too long");
                            continue;
                        };
                        let _ = writeln!(
                            CdcSender { tx },
                            "TX arm: setpos blind={blind_id:04x} raw={raw:04x} rc={hub_rc:02x}"
                        );
                        store.append(tx_rc1, tx_rc2, hub_rc);
                        rad.tx_burst(rfid, &cmd_buf[..frame_len]);
                        hub_rc = hub_rc.wrapping_add(1);
                        // Keep the hub counter persistently fresh too.
                        store.append(tx_rc1, tx_rc2, hub_rc);
                        rad.start_rx();
                        let _ = writeln!(CdcSender { tx }, "TX ok: setpos (blind {blind_id:04x})");
                        continue;
                    }

                    if let Some(rest) = cmd_line
                        .strip_prefix("POS ")
                        .or(cmd_line.strip_prefix("POS"))
                    {
                        let Some(cfg) = &cfg else {
                            let _ = writeln!(CdcSender { tx }, "err: not provisioned (run SCAN)");
                            continue;
                        };
                        let (rfid, tx_source) = (cfg.rfid, cfg.tx_source);
                        let mut it = rest.trim().split_ascii_whitespace();
                        let (Some(id_word), pct_word) = (it.next(), it.next()) else {
                            let _ = writeln!(CdcSender { tx }, "err: POS <blind_id> <pct>");
                            continue;
                        };
                        let Ok(blind_id) =
                            u16::from_str_radix(id_word.trim_start_matches("0x"), 16)
                        else {
                            let _ = writeln!(CdcSender { tx }, "err: bad blind id");
                            continue;
                        };
                        // Optional explicit pct (for SETPOS); POS itself is a query.
                        let pct = match pct_word.map(|p| p.parse::<u16>()) {
                            Some(Ok(p)) if p <= 100 => Some(p),
                            None => None,
                            _ => {
                                let _ = writeln!(CdcSender { tx }, "err: bad pct");
                                continue;
                            }
                        };
                        let frame_len = if let Some(pct) = pct {
                            // SETPOS: SET of field 0x50 to raw position.
                            let raw = ((pct as u32 * 0xFFFF) / 100) as u16;
                            packet::build_unicast_frame(
                                &mut cmd_buf,
                                rfid,
                                blind_id,
                                &packet::set_position_tail(raw),
                                hub_rc,
                            )
                        } else {
                            // POS: FETCH of field 0x50 (position query).
                            packet::build_unicast_frame(
                                &mut cmd_buf,
                                rfid,
                                blind_id,
                                &packet::POS_QUERY,
                                hub_rc,
                            )
                        };
                        let Some(frame_len) = frame_len else {
                            let _ = writeln!(CdcSender { tx }, "err: frame too long");
                            continue;
                        };
                        let _ = writeln!(
                            CdcSender { tx },
                            "TX arm: pos blind={blind_id:04x} rc={hub_rc:02x}"
                        );
                        store.append(tx_rc1, tx_rc2, hub_rc);
                        rad.tx_burst(rfid, &cmd_buf[..frame_len]);
                        hub_rc = hub_rc.wrapping_add(1);
                        // Keep the hub counter persistently fresh too.
                        store.append(tx_rc1, tx_rc2, hub_rc);
                        // Reply window (query or SETPOS): blinds answer
                        // up to ~1.5 s after the burst ends. A reply has
                        // a normal short preamble, so the AA-sync
                        // address never locks — switch RX to sync on the
                        // frame start (`rfid C0`) for the window,
                        // regardless of whether this was a query. A
                        // position report after SETPOS prints as
                        // POS=<id>:<pct> exactly like a query reply.
                        rad.set_rx_frame_addr(rfid, tx_source);
                        let until = embassy_time::Instant::now()
                            + embassy_time::Duration::from_millis(1500);
                        let mut reports = 0u32;
                        while embassy_time::Instant::now() < until {
                            match rad.recv_reply(1500).await {
                                Some(dma) => {
                                    if decode_reply(tx, rfid, dma, &mut reply_dedupe).await {
                                        reports += 1;
                                    }
                                }
                                None => break,
                            }
                        }
                        if pct.is_some() {
                            let _ = writeln!(CdcSender { tx }, "setpos ack: {reports} report(s)");
                        } else {
                            let _ = writeln!(CdcSender { tx }, "query done: {reports} report(s)");
                        }
                        rad.start_rx(); // restores the preamble-sync address
                        continue;
                    }
                    let Some(rest) = cmd_line.strip_prefix("TX ") else {
                        if !cmd_line.is_empty() {
                            let _ = writeln!(
                                CdcSender { tx },
                                "err: unknown command: {}",
                                hex(cmd_line.as_bytes())
                            );
                        }
                        continue;
                    };
                    // `TX <cmd> [group...]` — command word first, then an
                    // optional group list (`1`..`6`, `all` = 1..6).
                    // No groups = the remote's current selection {1, 2}.
                    // `TX <cmd> [group...]` — command word first, then an
                    // optional group list (`1`..`6`, `all` = 1..6).
                    // No groups = the remote's current selection.
                    let Some(cfg) = &cfg else {
                        let _ = writeln!(CdcSender { tx }, "err: not provisioned (run SCAN)");
                        continue;
                    };
                    let (rfid, tx_source, default_groups) = (
                        cfg.rfid,
                        cfg.tx_source,
                        packet::mask_to_groups(cfg.groups_mask),
                    );
                    // Trim trailing zero padding from mask_to_groups.
                    let default_len = default_groups
                        .iter()
                        .position(|&g| g == 0)
                        .unwrap_or(default_groups.len());
                    let default_groups = &default_groups[..default_len];
                    let mut words = rest.trim().split_ascii_whitespace();
                    let Some(cmd_word) = words.next() else {
                        let _ = writeln!(CdcSender { tx }, "err: missing command");
                        continue;
                    };
                    let command = match cmd_word {
                        "open" => Some((packet::Command::Open, None)),
                        "close" => Some((packet::Command::Close, None)),
                        "stop" => Some((packet::Command::Stop, None)),
                        "open-slow" => Some((packet::Command::OpenSlow, None)),
                        "close-slow" => Some((packet::Command::CloseSlow, None)),
                        "favorite" => Some((packet::Command::Favorite, None)),
                        // Position query as a groups frame (works from the
                        // remote's ID): replies arrive as unicast position
                        // reports, printed by the sniffer loop below.
                        "query" => Some((packet::Command::Stop, Some(&packet::POS_QUERY[..]))),
                        _ => None,
                    };
                    let Some((command, cmd_tail)) = command else {
                        let _ = writeln!(CdcSender { tx }, "err: bad command");
                        continue;
                    };
                    // Parse the group list; empty = remote's {1, 2}.
                    let mut groups_buf = [0u8; 6];
                    let mut groups_len = 0usize;
                    let mut groups_bad = false;
                    if words.clone().next().is_some() {
                        for word in words {
                            if groups_len >= groups_buf.len() {
                                let _ = writeln!(CdcSender { tx }, "err: too many groups (max 6)");
                                groups_bad = true;
                                break;
                            }
                            if word == "all" {
                                for g in 1..=6u8 {
                                    groups_buf[groups_len] = g;
                                    groups_len += 1;
                                }
                                continue;
                            }
                            match word.parse::<u8>() {
                                Ok(g) if (1..=6).contains(&g) => {
                                    groups_buf[groups_len] = g;
                                    groups_len += 1;
                                }
                                _ => {
                                    let _ = writeln!(CdcSender { tx }, "err: bad group: {}", word);
                                    groups_bad = true;
                                    continue;
                                }
                            }
                        }
                    }
                    if groups_bad {
                        // Refuse to transmit with a rejected group list —
                        // a partial parse is a user error, not a guess.
                        continue;
                    }
                    let groups = if groups_len == 0 {
                        default_groups
                    } else {
                        &groups_buf[..groups_len]
                    };
                    // Build the frame (mirror of the remote's own packets).
                    // `query` overrides the command tail with the position
                    // FETCH bytes (3F 5A 02 3F 50).
                    let frame = if let Some(tail) = cmd_tail {
                        packet::build_groups_frame_raw(
                            &mut cmd_buf,
                            rfid,
                            tx_source,
                            groups,
                            tail,
                            tx_rc1,
                            tx_rc2,
                        )
                    } else {
                        packet::build_groups_frame(
                            &mut cmd_buf,
                            rfid,
                            tx_source,
                            groups,
                            command,
                            tx_rc1,
                            tx_rc2,
                        )
                    };
                    let Some(frame_len) = frame else {
                        let _ = writeln!(CdcSender { tx }, "err: frame too long");
                        continue;
                    };
                    // TX burst — blocking, RX suspended by design (the
                    // radio is in hardware control for the ~1.5 s burst).
                    // Red fast-flash during the burst (hardware-driven,
                    // keeps flashing even inside the blocking loop).
                    leds::flash_tx(if cmd_tail.is_some() { 400 } else { 1600 });
                    let _ = writeln!(
                        CdcSender { tx },
                        "TX arm: {} groups={} rc1={:02x} rc2={:02x}",
                        if cmd_tail.is_some() {
                            "query"
                        } else {
                            command.name()
                        },
                        group_str(groups),
                        tx_rc1,
                        tx_rc2
                    );
                    store.append(tx_rc1, tx_rc2, hub_rc);
                    rad.tx_burst(rfid, &cmd_buf[..frame_len]);
                    let _ = writeln!(CdcSender { tx }, "TX done: {}", command.name());
                    // Fresh rolling codes for the next command.
                    tx_rc1 = tx_rc1.wrapping_add(1);
                    tx_rc2 = tx_rc2.wrapping_add(1);
                    store.append(tx_rc1, tx_rc2, hub_rc);
                    // Resume listening.
                    rad.start_rx();
                    let _ = writeln!(
                        CdcSender { tx },
                        "TX ok: {} (rc1={:02x} rc2={:02x})",
                        if cmd_tail.is_some() {
                            "query"
                        } else {
                            command.name()
                        },
                        tx_rc1.wrapping_sub(1),
                        tx_rc2.wrapping_sub(1)
                    );
                    if cmd_tail.is_some() {
                        // Reply window: blinds answer a position query up to
                        // ~1.5 s after the burst ends (cigar-box listens
                        // 1500 ms). A reply has a normal short preamble,
                        // so switch RX to sync on the frame start
                        // (`rfid C0`) — the DMA buffer then starts at the
                        // reply's len byte.
                        rad.start_rx();
                        rad.set_rx_frame_addr(rfid, tx_source);
                        let until = embassy_time::Instant::now()
                            + embassy_time::Duration::from_millis(1500);
                        let mut reports = 0u32;
                        while embassy_time::Instant::now() < until {
                            match rad.recv_reply(1500).await {
                                Some(dma) => {
                                    if decode_reply(tx, rfid, dma, &mut reply_dedupe).await {
                                        reports += 1;
                                    }
                                }
                                None => break,
                            }
                        }
                        let _ = writeln!(CdcSender { tx }, "query done: {reports} report(s)");
                        rad.start_rx(); // restores the preamble-sync address
                    }
                }
            }
        }
        if !got_dma {
            continue;
        }
        let dma = &dma_copy[..];
        rx_count += 1;
        // Scan the DMA window for the frame start: `<rfid> C0` (net ID
        // + header). Provisioned: lock onto our rfID only.
        // Unprovisioned (scan mode): accept any net — the 2 bytes
        // before the C0 are the frame's rfID (they follow the on-air
        // address), so a candidate frame carries its own net ID;
        // CRC-check against it and report.
        // The frame needs len+4 bytes after C0; the scan offset must
        // leave room for it (dma has 32 bytes total).
        let mut found = false;
        for off in 2..dma.len().saturating_sub(3) {
            if dma[off] != packet::HEADER {
                continue;
            }
            // rfID = the 2 bytes right before the C0 (they follow the
            // on-air address). Provisioned: must match our net; scan
            // mode: any net (the frame carries its own rfID).
            let rfid = [dma[off - 2], dma[off - 1]];
            if let Some(c) = &cfg {
                if c.rfid != rfid {
                    continue;
                }
            }
            // Frame = rfID bytes + pkt (C0 len ...). Reconstruct with
            // the rfID prefix restored (crc16::check expects rfID +
            // pkt).
            let avail = dma.len() - (off + 1); // bytes after the C0
            full[0] = rfid[0];
            full[1] = rfid[1];
            full[2] = packet::HEADER;
            let n = avail.min(30);
            full[3..3 + n].copy_from_slice(&dma[off + 1..off + 1 + n]);
            // Length sanity from the reconstructed buffer (pkt[1] = len).
            let len = full[3] as usize;
            if len == 0 || len > packet::MAX_LEN {
                continue;
            }
            // Need len+4 bytes after the C0 (len payload + 2 CRC).
            if n < len + 4 {
                continue; // frame cut off at the window edge — wait for a
                // better lock (another copy is ~1 ms away)
            }
            // Frame CRC: rfID bytes + pkt[0..len+2] → pkt[len+2],[len+3].
            if !crc16::check(rfid, &full[2..len + 6]) {
                continue;
            }
            if dedupe.is_duplicate(&full[2..len + 6]) {
                found = true; // valid frame, duplicate — don't print
                break;
            }
            found = true;
            let pkt = &full[2..len + 6];
            if let Some(d) = packet::decode(pkt) {
                // Blue fast-flash on every decoded RX frame
                // (hardware-driven: TIMER0+PPI+GPIOTE toggle).
                leds::flash_rx(700);
                // SCAN adoption: the first decoded groups-addressed
                // frame (a remote press) in the scan window is our
                // network. Adopt its rfID + source as TX identity.
                if embassy_time::Instant::now() < scan_until && d.addr_type == packet::ADDR_GROUPS {
                    let mask = packet::groups_to_mask(d.groups).unwrap_or(0);
                    cfg = Some(NetCfg {
                        rfid,
                        tx_source: d.source,
                        groups_mask: mask,
                    });
                    store.append_config(rfid, d.source, mask);
                    scan_until = embassy_time::Instant::now();
                    scan_noticed = true;
                    SCAN_ARMED_MS.store(0, ::portable_atomic::Ordering::Relaxed);
                    // Visual success: both activity LEDs together, for
                    // a full 3 s (hardware-driven, non-blocking). Red
                    // starts 1.5 s LATER than blue so the phases read
                    // as "two distinct colors" instead of red drowning
                    // out the dimmer blue for the whole signal.
                    leds::flash_rx(3000);
                    embassy_time::Timer::after_millis(1500).await;
                    leds::flash_tx(1500);
                    let net = ((rfid[0] as u16) << 8) | rfid[1] as u16;
                    let _ = writeln!(
                        CdcSender { tx },
                        "cfg: adopted net={net:04x} remote={:04x} groups={}",
                        d.source,
                        group_str(d.groups)
                    );
                }
                // Track the remote's rolling codes so TX stays ahead of
                // them (blinds ignore stale counters). Set unconditionally
                // (not max) and only for frames from OUR adopted remote:
                // a second remote on the same net has its own counter
                // sequence — resyncing to it would march our counters
                // backwards and TX would go stale-ignored until the
                // adopted remote is pressed again. Our own self-
                // sniffed TX frames carry the same +1 values, so a
                // self-sync is harmless.
                let is_ours = cfg.as_ref().is_some_and(|c| c.tx_source == d.source);
                if is_ours || cfg.is_none() {
                    tx_rc1 = d.rc1.wrapping_add(1);
                    tx_rc2 = d.rc2.wrapping_add(1);
                    // Persist the re-synced counters: a power cut after this
                    // press must not revert us to pre-press values (the
                    // remote's counter moved on).
                    store.append(tx_rc1, tx_rc2, hub_rc);
                }
                // Group learning: a groups-addressed frame from OUR
                // remote updates the impersonated selection (the
                // remote's group buttons change what `TX` with no
                // explicit groups sends). Persist with the config so a
                // power cut doesn't revert the selection.
                if d.addr_type == packet::ADDR_GROUPS {
                    if let Some(c) = &mut cfg {
                        if c.tx_source == d.source {
                            if let Some(mask) = packet::groups_to_mask(d.groups) {
                                if c.groups_mask != mask {
                                    c.groups_mask = mask;
                                    store.append_config(c.rfid, c.tx_source, mask);
                                    let _ = writeln!(
                                        CdcSender { tx },
                                        "cfg: groups now {}",
                                        group_str(&packet::mask_to_groups(mask))
                                    );
                                }
                            }
                        }
                    }
                }
                // Position report (unicast `21 5A 04 21 50 lo hi` from a
                // blind): the reply to `TX query` / `POS`. The blind's own
                // ID is the frame's source. `POS=<id>:<pct>` is the
                // daemon-facing line (pct = raw/0xFFFF rounded
                // half-up, 0 = closed — same rounding as the reply
                // window below).
                if d.command == packet::Command::PositionReport {
                    if let Some(raw) = packet::parse_position_report(d.body) {
                        let pct = (raw as u32 * 100 + 0xFFFF / 2) / 0xFFFF;
                        let _ = writeln!(CdcSender { tx }, "POS={:04x}:{}", d.source, pct);
                    } else {
                        let _ = writeln!(CdcSender { tx }, "  bad-pos: {}", hex(d.body));
                    }
                } else {
                    let net = ((rfid[0] as u16) << 8) | rfid[1] as u16;
                    let _ = writeln!(
                        CdcSender { tx },
                        "NET={net:04x} REMOTE={:04x} GROUP={} RC1={:02x} RC2={:02x} CMD={}",
                        d.source,
                        group_str(d.groups),
                        d.rc1,
                        d.rc2,
                        d.command.name()
                    );
                }
                // Other field frames: dump raw body for the daemon step.
                if d.command == packet::Command::Unknown(0x21, 0x5A)
                    || d.command == packet::Command::Unknown(0x3F, 0x5A)
                {
                    let _ = writeln!(CdcSender { tx }, "  fields: {}", hex(d.body));
                }
            } else {
                let _ = writeln!(CdcSender { tx }, "undecodable: {}", hex(pkt));
            }
            break;
        }
        let _ = found; // (silences nothing; `found` kept for future stats)
    }
}

/// Decode one reply-window DMA buffer (frame-address sync: starts at the
/// reply's len byte). Reconstructs `C0 + dma`, CRC-checks, dedupes, and
/// prints `POS=<blind_id>:<pct>` for a valid position report. Returns
/// true if a valid reply frame was printed (used for the report count).
async fn decode_reply<'d, V: VbusDetect + 'd>(
    tx: &mut Sender<'d, Driver<'d, V>>,
    rfid: [u8; 2],
    dma: &[u8],
    dedupe: &mut packet::Dedupe,
) -> bool {
    // Raw evidence first: dump every frame the reply window sees.
    let _ = writeln!(CdcSender { tx }, "RRAW: {}", hex(dma));
    if dma.is_empty() || dma[0] as usize > packet::MAX_LEN {
        return false;
    }
    let len = dma[0] as usize;
    if len + 3 > dma.len() {
        return false; // cut off — wait for another copy
    }
    // Reconstruct the packet: C0 + dma[..len+3] (len payload + 2 CRC).
    let mut pkt = [0u8; 33];
    pkt[0] = packet::HEADER;
    pkt[1..1 + len + 3].copy_from_slice(&dma[..len + 3]);
    if !crc16::check(rfid, &pkt[..len + 4]) {
        return false;
    }
    if dedupe.is_duplicate(&pkt[..len + 4]) {
        return true; // valid frame, duplicate — counts as seen but don't print
    }
    let Some(d) = packet::decode(&pkt[..len + 4]) else {
        return false;
    };
    if d.command == packet::Command::PositionReport
        && let Some(raw) = packet::parse_position_report(d.body)
    {
        let pct = (raw as u32 * 100 + 0xFFFF / 2) / 0xFFFF;
        let _ = writeln!(CdcSender { tx }, "POS={:04x}:{}", d.source, pct);
        return true;
    }
    let _ = writeln!(
        CdcSender { tx },
        "REPLY={:04x} CMD={} body={}",
        d.source,
        d.command.name(),
        hex(d.body)
    );
    true
}

/// Single lowercase hex digit (0-9a-f).
fn hex_digit(v: u32) -> char {
    if v < 10 {
        (b'0' + v as u8) as char
    } else {
        (b'a' + (v - 10) as u8) as char
    }
}

/// Comma-separated group list for display. `mask_to_groups` returns a
/// zero-padded `[u8; 6]`; the padding would print as `1,2,0,0,0,0`, so
/// trim it here (trailing zeros only — real groups are 1..=6).
fn group_str(groups: &[u8]) -> impl core::fmt::Display + '_ {
    struct G<'a>(&'a [u8]);
    impl core::fmt::Display for G<'_> {
        fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
            let end = self.0.iter().position(|&g| g == 0).unwrap_or(self.0.len());
            let groups = &self.0[..end];
            for (i, g) in groups.iter().enumerate() {
                if i > 0 {
                    write!(f, ",")?;
                }
                write!(f, "{}", g)?;
            }
            Ok(())
        }
    }
    G(groups)
}

fn hex(b: &[u8]) -> impl core::fmt::Display + '_ {
    struct H<'a>(&'a [u8]);
    impl core::fmt::Display for H<'_> {
        fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
            for (i, x) in self.0.iter().enumerate() {
                if i > 0 {
                    write!(f, " ")?;
                }
                write!(f, "{x:02x}")?;
            }
            Ok(())
        }
    }
    H(b)
}
