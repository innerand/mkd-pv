//! Hardware-driven activity LEDs (blue = RX, red = TX).
//!
//! Flashing runs entirely in silicon: TIMER0 is a free-running square
//! wave (shortcut COMPARE0→CLEAR, 1 MHz tick, 150 ms period), PPI
//! channels route its compare event to GPIOTE toggle tasks on the LED
//! pins. The CPU only arms/disarms a PPI channel — the flashing itself
//! never touches the CPU, so it works even inside blocking loops
//! (e.g. the radio TX burst) or an executor wedge.
//!
//! Green stays software-driven on purpose: it is the system heartbeat,
//! and a wedged task freezing the green LED *is* the signal.

use embassy_nrf::pac::{self, WDT};
use embassy_nrf::pac::{GPIOTE, PPI, TIMER0, gpiote, timer};

/// GPIOTE channel for the blue LED (RX flash), P0.24.
const CH_BLUE: usize = 0;
/// GPIOTE channel for the red LED (TX flash), P0.23.
const CH_RED: usize = 1;
/// PPI channel for the blue flash.
const PPI_BLUE: usize = 0;
/// PPI channel for the red flash.
const PPI_RED: usize = 1;

/// LED pins, active low.
const PIN_BLUE: u8 = 24;
const PIN_RED: u8 = 23;

/// Flash half-period in µs (1 MHz timer tick): 60 ms ≈ 8 Hz flash.
const HALF_PERIOD_US: u32 = 60_000;

/// Configure TIMER0 (free-running square wave) and the GPIOTE channels.
/// Must run once at boot, before any `flash_rx` / `flash_tx` call. Safe
/// to call multiple times.
pub fn init() {
    // TIMER0: 16 MHz / 2^4 prescaler = 1 MHz; 32-bit; timer mode.
    TIMER0.prescaler().write(|w| w.set_prescaler(4));
    TIMER0
        .bitmode()
        .write(|w| w.set_bitmode(timer::vals::Bitmode::_32bit));
    TIMER0
        .mode()
        .write(|w| w.set_mode(timer::vals::Mode::Timer));
    // Short: on COMPARE[0] hit, clear the counter — square wave.
    TIMER0.shorts().write(|w| w.set_compare_clear(0, true));
    TIMER0.cc(0).write_value(HALF_PERIOD_US);
    // From a clean state (counter at 0, events cleared).
    TIMER0.tasks_clear().write_value(1);
    TIMER0.events_compare(0).write_value(0);
    TIMER0.tasks_start().write_value(1);

    // GPIOTE channels: task mode, toggle on every OUT task, initial
    // state High (LEDs are active low — off until flashing starts).
    GPIOTE.config(CH_BLUE).write(|w| {
        w.set_mode(gpiote::vals::Mode::Task);
        w.set_psel(PIN_BLUE);
        w.set_port(false);
        w.set_polarity(gpiote::vals::Polarity::Toggle);
        w.set_outinit(gpiote::vals::Outinit::High)
    });
    GPIOTE.config(CH_RED).write(|w| {
        w.set_mode(gpiote::vals::Mode::Task);
        w.set_psel(PIN_RED);
        w.set_port(false);
        w.set_polarity(gpiote::vals::Polarity::Toggle);
        w.set_outinit(gpiote::vals::Outinit::High)
    });

    // PPI: TIMER0 COMPARE[0] → GPIOTE OUT toggle, one channel per LED.
    PPI.ch(PPI_BLUE)
        .eep()
        .write_value(TIMER0.events_compare(0).as_ptr() as u32);
    PPI.ch(PPI_BLUE)
        .tep()
        .write_value(GPIOTE.tasks_out(CH_BLUE).as_ptr() as u32);
    PPI.ch(PPI_RED)
        .eep()
        .write_value(TIMER0.events_compare(0).as_ptr() as u32);
    PPI.ch(PPI_RED)
        .tep()
        .write_value(GPIOTE.tasks_out(CH_RED).as_ptr() as u32);
}

/// Arm the blue (RX) flash for `ms` milliseconds. Cheap (two register
/// writes); call from the decode path on every frame.
pub fn flash_rx(ms: u32) {
    arm(PPI_BLUE, ms);
}

/// Arm the red (TX) flash for `ms` milliseconds.
pub fn flash_tx(ms: u32) {
    arm(PPI_RED, ms);
}

/// Dark mode: no RX/TX flashing at all (the green heartbeat keeps
/// running — it is the firmware's health signal). Not persistent: LEDs
/// are back on after boot; a client that wants dark mode enables it
/// each time it connects.
pub fn set_dark(mode: bool) {
    DARK.store(mode, ::portable_atomic::Ordering::Relaxed);
    if mode {
        // Cancel any flash in flight: disarm PPI, drive pins off.
        for ch in [PPI_BLUE, PPI_RED] {
            DEADLINES[ch].store(0, ::portable_atomic::Ordering::Relaxed);
            PPI.chenclr().write(|w| w.set_ch(ch, true));
        }
        GPIOTE.tasks_set(CH_BLUE).write_value(1);
        GPIOTE.tasks_set(CH_RED).write_value(1);
    }
}

/// Current dark-mode state.
pub fn dark() -> bool {
    DARK.load(::portable_atomic::Ordering::Relaxed)
}

/// Shared arm: enable the PPI channel (hardware toggles from now on)
/// and remember a deadline so `poll` can stop it. In dark mode the
/// channel is never armed, so nothing flashes.
fn arm(ch: usize, ms: u32) {
    if DARK.load(::portable_atomic::Ordering::Relaxed) {
        return;
    }
    DEADLINES[ch].store(
        now_ms().wrapping_add(ms),
        ::portable_atomic::Ordering::Relaxed,
    );
    PPI.chenset().write(|w| w.set_ch(ch, true));
}

/// Stop an armed flash once its deadline passed. Call occasionally from
/// the main loop (cheap: reads the clock + two atomics).
pub fn poll() {
    let now = now_ms();
    for ch in [PPI_BLUE, PPI_RED] {
        let deadline = DEADLINES[ch].load(::portable_atomic::Ordering::Relaxed);
        if deadline != 0 && now.wrapping_sub(deadline) < 0x8000_0000 {
            // Deadline passed (unsigned wrap-around compare).
            DEADLINES[ch].store(0, ::portable_atomic::Ordering::Relaxed);
            PPI.chenclr().write(|w| w.set_ch(ch, true));
            // Drive the pin High (off) — the toggle may have left it on.
            if ch == PPI_BLUE {
                GPIOTE.tasks_set(CH_BLUE).write_value(1);
            } else {
                GPIOTE.tasks_set(CH_RED).write_value(1);
            }
        }
    }
}

/// Milliseconds since boot (wrapping 32-bit, same source as embassy's
/// clock but read directly — works even if the executor is wedged).
fn now_ms() -> u32 {
    embassy_time::Instant::now().as_millis() as u32
}

static DEADLINES: [portable_atomic::AtomicU32; 2] = [
    portable_atomic::AtomicU32::new(0),
    portable_atomic::AtomicU32::new(0),
];

/// Dark mode (LEDs off): default false, reset at boot.
static DARK: portable_atomic::AtomicBool = portable_atomic::AtomicBool::new(false);

/// Configure and start the hardware watchdog (WDT): channel 0,
/// ~60 s timeout, RUNNING while the CPU sleeps (embassy parks in wfi
/// between ticks — a wedge usually IS a permanent wfi, so pausing
/// there would defeat the point) and paused only under a debugger.
/// `kick()` must be called regularly — the blink task does it every
/// 50 ms tick. This converts any non-panic hang (HFXO/NVMC busy
/// loops, a wedged executor) into a clean reboot instead of a silent
/// dark dongle. Once started the WDT cannot be stopped except by
/// reset.
pub fn watchdog_init() {
    let wdt = WDT;
    // CRV: timeout in 32.768 kHz LFCLK ticks: 60 s ≈ 1_966_080.
    wdt.crv().write_value(60 * 32768);
    wdt.rren().write(|w| w.set_rr(0, true)); // enable RR[0]
    wdt.config().write(|w| {
        w.set_sleep(pac::wdt::vals::Sleep::Run); // keep counting in wfi
        w.set_halt(pac::wdt::vals::Halt::Pause) // paused under debugger
    });
    wdt.tasks_start().write_value(1);
}

/// Reload the watchdog (feed RR[0] with the magic value).
pub fn watchdog_kick() {
    pac::WDT
        .rr(0)
        .write(|w| w.set_rr(pac::wdt::vals::Rr::Reload));
}
