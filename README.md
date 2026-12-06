# mdk-pv

Make your **Hunter Douglas PowerView Gen 2** motorized blinds (also
sold under the **Luxaflex** brand in e.g. Europe) controllable from a
home-automation system like Home Assistant.

The dongle impersonates your hand-held **Pebble** remote over the
air: it listens to the installation's 2.4 GHz proprietary traffic,
learns the network from a single remote press, and then transmits
the same commands (`open`, `close`, `stop`, `open-slow`,
`close-slow`, `favorite`) to any group of blinds — from USB serial,
so any home-automation host that can talk to a serial port can drive
your blinds. It runs on a makerdiary nRF52840 MDK USB Dongle.

*Not affiliated with, endorsed by, or supported by Hunter Douglas.
PowerView® is a trademark of Hunter Douglas Inc.; Luxaflex® is a
trademark of Hunter Douglas Industries B.V.*

*This project was in large parts generated with the help of an LLM
(powered by [pi](https://github.com/earendil-works/pi-coding-agent)).*

How the firmware is put together (modules, concurrency model, radio
and flash-store design) is documented in
[ARCHITECTURE.md](ARCHITECTURE.md).

## Hardware

The firmware is built for the **makerdiary nRF52840 MDK USB Dongle**
([makerdiary wiki](https://wiki.makerdiary.com/nrf52840-mdk-usb-dongle/),
[GitHub](https://github.com/makerdiary/nrf52840-mdk-usb-dongle)) — a
small USB-stick board with an nRF52840, UF2 bootloader (volume
`MDK-DONGLE`) and three onboard LEDs (green, blue, red).

You also need a **PowerView Gen 2 Pebble remote** (the hand remote
shipped with the blinds) — exactly once, to provision the dongle.
These are the remotes sold as "Pebble" / "Surface Remote" by Hunter
Douglas, or as "Pebble" / "R10" remotes by Luxaflex.

## Provisioning (SCAN)

Run once — the dongle learns the network from a single press of your
Pebble remote:

1. Flash the dongle (see below), plug it into any USB port. The green
   LED blinks slowly (1 Hz, the firmware is alive).
2. Open the serial port (115200 baud) and send `SCAN`.
   The green LED switches to a fast blink (~5 Hz) for the scan window
   (default 30 s).
3. Press any button on your Pebble remote (the "move" gesture wakes
   sleeping remotes first). The blue LED flashes, then blue + red
   together for ~3 s: the dongle adopted the network and the remote
   (`cfg: adopted net=.. remote=.. groups=..`).
4. Done. Config and rolling counters live in flash and survive power
   cycles. On timeout the red LED blinks 3× and the previous config
   stays.

`FORGET` wipes the adopted config; `CFG?` shows it.

The adopted group selection is only the default target for `TX`
commands without explicit groups; how groups are learned and used is
detailed in [ARCHITECTURE.md](ARCHITECTURE.md#provisioning).

## Protocol

PowerView Gen 2 runs a **2.407 GHz (channel 7), 1 Mbps proprietary
nRF24-style** protocol — the nRF52840 radio is on-air compatible with
the nRF24L family the blinds use. Each packet on air:

```
AA AA ... BF DE C0 <len> <frame...> <CRC16>
└ preamble ┘└ rfID ┘└hdr┘└ payload ┘└ check ┘
```

- **rfID** — 2-byte per-installation network ID; also seeds the CRC.
- **Frame** — header `C0`, length, address type (broadcast / unicast /
  group), sender source ID, up to 6 group numbers, a 3-byte command
  word (`52 55` open, `52 44` close, `52 53` stop, `52 4C`/`52 52`
  slow variants, `52 48` favorite, `3F 5A 02 3F 50` position query),
  and two rolling-counter bytes that increment per transmission.
- **CRC-16** — polynomial 0x755B, init 0xFFFF, no reflection, over
  rfID + frame, big-endian trailer. 

Sending to the network's real address is *not received* by the
blinds. What works, found by the
[cigar-box-blinds-hub](https://github.com/kds1729/cigar-box-blinds-hub)
project, is transmitting to a **fake all-`AA` 5-byte address** with
the real frame in the payload: on air this is one long preamble run
the blind's correlator syncs on. The firmware bursts it for ~1.5 s
(END→START hardware shortcut, zero CPU per packet) a single `TX`
command moves the blinds on the first try. The full RX/TX design and
rolling-code sync rules are in [ARCHITECTURE.md](ARCHITECTURE.md).

Protocol ground truth came from
[lmorchard/kitchen-blinds-controller](https://github.com/lmorchard/kitchen-blinds-controller),
[cigar-box-blinds-hub](https://github.com/kds1729/cigar-box-blinds-hub),
[RFPowerView](https://github.com/mattyway/RFPowerView) and the
[Arduino forum nRF24 thread](https://forum.arduino.cc/t/nrf24l01-hack-on-hunter-douglas-shades/676940).

## Serial interface

115200 baud over USB CDC. Lines are ASCII, newline-terminated.

| Command | Meaning |
|---|---|
| `VER` | firmware version |
| `SCAN [secs]` | arm provisioning window (default 30 s) |
| `TX <cmd> [group...]` | transmit: `open` `close` `stop` `open-slow` `close-slow` `favorite` `query`, groups `1`–`6` or `all`; no groups = the remote's current selection |
| `CFG?` | print adopted config |
| `FORGET` | wipe config |
| `RC?` | rolling counters + store seq |
| `LEDS on\|off` | dark mode (activity LEDs off; heartbeat stays) |
| `POWER [<dBm>]` | query/set TX power (−40 … +8) |
| `LISTEN [secs]` | raw frame dump (diagnostics) |

### TX power

`POWER` sets the radio output power of the TX burst; the default is
**0 dBm (1 mW)** — verified with ~20 dB margin to the farthest blind
of a two-blind installation, and deliberately conservative: the
Pebble remote is similarly short-range. Raise it (`POWER 8`) if
blinds at the far end of the installation respond unreliably
(multiple rooms away, through floors); +8 dBm is the nRF52840's
maximum.

Decrease it (`POWER -12`, `POWER -20`, …) if:
- the dongle is a single hop from the blinds and even close-range
  presses work at low power, or
- you share a wall/floor with another PowerView installation (row
  houses, apartments) and want to be a polite neighbor.

Measured on the reference installation (dongle one room away):
reliable at −16 dBm, marginal at −20 dBm, silent at −40 dBm.

Valid steps are the nRF52840's: `-40 -20 -16 -12 -8 -4 0 2 3 4 5 6 7 8`.
RX sensitivity is unaffected — the setting only changes how loud
the dongle transmits, not how well it listens. The setting is not
persisted; it resets to 0 dBm on reboot.

Firmware-initiated lines (remote presses arrive asynchronously):

```
NET=<rfid> REMOTE=<src> GROUP=<g> RC1=.. RC2=.. CMD=<name>
ver: <version>
cfg: adopted net=<rfid> remote=<src> groups=<list>
cfg: groups now <list>
rc: tx=..,.. hub=.. seq=..
```

## LEDs

| LED | Meaning |
|---|---|
| green, slow 1 Hz blink | heartbeat |
| green, fast ~5 Hz | SCAN window armed |
| blue flash | radio frame decoded |
| red flash | TX burst |
| blue → blue+red (3 s) | network adopted |
| red ×3 | scan timed out |

## Building & flashing

Toolchain: Rust with the `thumbv7em-none-eabihf` target installed,
`arm-none-eabi-objcopy` (binutils), and Python 3 with
[Microsoft's `uf2conv.py`](https://github.com/microsoft/uf2)
(`utils/uf2conv.py`, the UF2 format's reference
converter; grab `uf2families.json` too if it's not bundled).

Build and convert:

```sh
cargo build --release --target thumbv7em-none-eabihf
arm-none-eabi-objcopy -O binary -j .vector_table -j .text -j .rodata -j .data \
    target/thumbv7em-none-eabihf/release/mdk-pv /tmp/mdk-pv.bin
python3 uf2conv.py -c -b 0x1000 -f 0xADA52840 /tmp/mdk-pv.bin -o /tmp/mdk-pv.uf2
```

Flash: double-press the dongle's reset button — a `MDK-DONGLE`
mass-storage drive appears. Copy the `.uf2` onto it (the drive
disappears mid-copy; that's the reboot). The green LED starts its
slow heartbeat blink once the new firmware runs.

On Linux the whole chain is one command if you keep a small wrapper
script (build, objcopy, `uf2conv.py`, `cp` to the mounted drive) and
set it as the cargo `runner` for the target. Otherwise run the three
steps above and copy the `.uf2` yourself — that's all a wrapper does.

Host-side protocol tests (no hardware needed):

```sh
cd pvcore && cargo test    # 22 tests: framing, CRC, store, builders
```

## Versioning

Releases are tagged `v<semver>` (e.g. `v0.0.1-beta.1`); `build.rs`
embeds the last `v*` tag reachable from HEAD and `VER` prints it.
Details in [ARCHITECTURE.md](ARCHITECTURE.md).

## Limitations / status

- Motion commands (open/close/stop/slow/favorite) verified live on two
  blinds. Position **query/reply** (the hub half) is implemented but
  available blinds never answered queries.
- Gen 2 only. Gen 3 (Bluetooth, encrypted) and Platinum-era remotes
  are out of scope.
