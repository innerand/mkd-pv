# Architecture

`mdk-pv` is a `no_std` Rust firmware for the nRF52840 on the makerdiary
MDK USB Dongle. It sniffs, decodes, and transmits Hunter Douglas
PowerView Gen 2 radio traffic, and exposes a line-based ASCII protocol
over USB CDC.

```
                ┌────────────────────────── nRF52840 ──────────────────────────┐
                │                                                                │
 2.4 GHz ──── RADIO ── DMA buffer ──┐                                          │
 (ch 7, 1 Mbps)                     │                                          │
                                   ▼                                          │
                      ┌─────────────────────┐      ┌──────────────┐           │
                      │  radio.rs           │      │  pvcore      │           │
                      │  RX sniff + TX burst│◄────►│  crc16       │           │
                      └────────┬────────────┘      │  packet      │           │
                               │                   └──────┬───────┘           │
                               │ decode / adopt           │ (shared crate,   │
                               ▼                          │  host-tested)    │
                      ┌─────────────────────┐           │                    │
                      │  main.rs            │           │                    │
                      │  sniff loop +       │           │                    │
                      │  command dispatch   │           │                    │
                      └──────┬───────┬──────┘           │                    │
                             │       │                  │                    │
              append/resume  │       │ line I/O         │                    │
                             ▼       ▼                  │                    │
                      ┌──────────┐ ┌───────────────────┴──────────┐         │
                      │ store.rs │ │ USB CDC (embassy-usb)        │         │
                      │ flash   │ │ 115200, DTR-gated writes     │◄────────┼── host
                      └──────────┘ └──────────────────────────────┘         │
                │      flash pages 0xF2000/0xF3000                          │
                └────────────────────────────────────────────────────────────┘
```

## Modules

| Module | Responsibility |
|---|---|
| `pvcore` (crate) | Pure protocol logic, shared with host tests: CRC-16 (poly 0x755B), frame decode/build, group masks, position reports. No hardware deps. |
| `src/radio.rs` | The nRF52 RADIO peripheral in proprietary 1 Mbps mode: continuous RX with preamble address matching, the 1.5 s hardware-run TX burst, TX power control. |
| `src/store.rs` | Flash persistence: two-page append log for rolling counters and the adopted network config, torn-write-safe via per-record CRC. |
| `src/leds.rs` | Hardware-driven activity LEDs (TIMER0 + PPI + GPIOTE): blue = RX, red = TX, plus the software-driven green heartbeat. |
| `src/main.rs` | Wiring: the async sniffer/serial loop, `SCAN` adoption, command dispatch, rolling-counter management. |

## Concurrency model

Single-core, single-threaded [Embassy](https://github.com/embassy-rs/embassy)
async executor with two plain futures joined in `main` (no extra
spawns, no interrupts beyond the drivers' own):

- **Sniffer loop** (in `main`'s future) — `Radio::recv()` (async,
  yields while polling radio events) → scan DMA buffer for the `C0`
  header → CRC-check in `pvcore` → decode → dedupe → update rolling
  counters / config → print. Also processes serial input lines as
  they arrive between radio events.
- **Blink future** — 50 ms periodic timer; drives the green
  heartbeat, polls LED flash expiries (`leds::poll()`), and reads the
  `SCAN`-armed atomic for the fast scan blink.
- The only cross-future state is a static `AtomicU32` (scan deadline)
  and the LED module's atomics; the radio and its DMA buffer are owned
  entirely by the sniffer loop.
- Blocking radio waits (TX burst loop, address setup) use short `nop`
  spin loops — safe because they are bounded (state transitions,
  1.5 s burst) and the radio events they wait on fire from hardware.
  Async radio waits (`recv`) yield via `embassy_futures::yield_now()`.
  Never `block_on` inside a future (that once wedged the executor);
  serial writes are DTR-gated for the same reason.

## Radio design

- **RX**: the radio is configured with the address `AA AA AA` — the
  PowerView preamble pattern. Any frame whose preamble run matches
  lands in the DMA buffer at a variable offset; the sniffer scans for
  the `C0` header byte, treats the two preceding bytes as the rfID,
  and CRC-validates. This is why provisioning needs no brute force:
  the rfID falls out of the buffer.
- **TX** (`tx_burst`): send to a *fake* 5-byte all-`AA` address with
  `rfID + frame` in the payload — on air one long preamble run the
  blinds' correlator locks onto. A ~1.5 s burst (END→START hardware
  shortcut, no CPU per packet) makes reception near-certain. Sending
  to the real 3-byte address is ignored by the blinds (verified
  extensively).
- **Rolling codes**: every remote press resyncs the firmware's
  counters (`remote rc + 1`, unconditional, including echoes of our
  own TX) and appends them to the store; every TX bumps them. This
  keeps the dongle and the remote from desyncing after power loss or
  heavy remote use.

## Flash store

Two pages (`0xF2000`, `0xF3000`) as an alternating append log:
8-byte records `{b0, b1, b2, kind, crc16, seq}`, written linearly into
the active page, rotating to the erased one. `kind` distinguishes
counter records from config record pairs (`A` = rfID + source-high,
`B` = source-low + group mask, sharing one seq — a torn pair is
detected and ignored). `Store::open()` replays both pages and returns
the newest intact record of each kind. A `[0,0]` rfID config record is
the `FORGET` marker.

## Provisioning

`SCAN [secs]` arms a window (published to the blink future via an
`AtomicU32` deadline). The next decoded *groups-addressed* frame is
adopted: its rfID + source ID become the dongle's TX identity. The
config is appended to the store (double record, torn-safe) and
survives power cycles. TX before provisioning is gated with
`err: not provisioned (run SCAN)`.

**Group semantics.** The group selection on the remote at the moment
of adoption is stored as a *default*: it is the target of `TX`
commands sent without explicit groups. Groups named explicitly
(`TX close 1 2`) always work regardless of the stored default — each
blind receives every group frame and reacts only if it is a member
of a named group. The default is re-learned on every decoded press
of the adopted remote (selection changed on the remote → the next
press updates the stored mask and appends a config record). Select
*all* channels on the remote before the provisioning press if you
want bare `TX` commands to move everything. The blinds themselves
do not need to "pair" with the dongle — anything on the right rfID
with valid rolling codes is accepted.

## Serial protocol

Line-based ASCII at 115200 baud (see README for the command table).
Two invariants worth knowing:

- **Writes are DTR-gated**: if no host has the port open, output is
  dropped instead of blocking — a wedged `block_on` write was a real
  bug class in single-threaded async.
- **Input is cooperative**: commands are parsed between radio events
  in the same future; a 1.5 s TX burst blocks the command loop for its
  duration (accepted trade-off — the burst is the reliability
  mechanism).

## Version

`build.rs` embeds the last semver git tag reachable from HEAD
(`git describe --tags --match 'v[0-9]*'`) as `MDK_PV_VERSION`,
surfaced in the boot banner and the `VER` command. Falls back to the
crate version when building without tags (e.g. from a tarball).

## What is deliberately NOT here

- No RTIC, no preemption, no interrupt-driven command handling — one
  async future owns the radio; the protocol is slow (bursts, seconds)
  and the simplicity is the feature.
- No hub emulation beyond what motion commands need: position
  query/reply exists (`POS`/`SETPOS` + `TX query`) but our blinds
  never answered.
- Gen 3 / BLE / encryption: out of scope.
