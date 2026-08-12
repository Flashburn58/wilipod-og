# wilipod-og — FreeWili 1 OG mesh chat

A standalone build of **WiliPod**, a flood-mesh text chat app for the
**FreeWili 1 OG** board (two RP2040s: display CPU + main CPU). Split out of
the [wiliOGbsp](https://github.com/freewili/wiliOGbsp) monorepo along with
just enough of its board-support package (`bsp/`) to build and flash this one
app on its own.

WiliPod turns a handful of FreeWili OG boards into a walkie-talkie-style text
chat network using nothing but one of the board's on-board CC1101 sub-GHz
radios — no LoRa hardware, no phone, no infrastructure. It's inspired by
[Meshtastic](https://meshtastic.org/)'s idea of a flood-mesh chat network, but
it is **not** Meshtastic and does not interoperate with it — see
["What this is (and isn't)"](#what-this-is-and-isnt) below.

## Features

- **Node discovery** — a live list of every peer heard recently, with RSSI,
  populated by a periodic presence beacon every node sends automatically.
- **Broadcast and direct messages** — pick "Broadcast" or a specific peer from
  the node list, then send canned messages or free text off an on-screen
  keyboard.
- **Delivery reliability** — direct messages use ack + bounded retry;
  broadcasts (which have no single recipient to ack) use spaced repeat sends
  instead. Hardware forward-error-correction (CC1101's rate-1/2 convolutional
  code) is enabled on top of both.
- **Adjustable frequency** — pick between the kit's three antenna bands
  (433 / 915 / 315 MHz) from the settings screen; retunes the radio live and
  steers the board's RF front-end antenna switch to match.
- **Per-sender message colors** and a green **NEW** indicator on the node
  list, so a busy Broadcast conversation stays readable and you can tell at a
  glance which conversations have unread messages.
- **Manual beacon** — YELLOW on the node list fires an immediate presence
  beacon instead of waiting for the periodic one, with a short on-screen
  confirmation flash.
- **Backlight auto-dim** — the LCD backlight dims after 20 seconds of no
  button activity and wakes instantly on any press, for battery life on a
  handheld device.
- **Red-hold power-off**, with a filling red LED countdown bar on the top
  WS2812 strip while you hold — built into the shared BSP, not this app, but
  this app turns the LEDs on so it's actually visible.

## What this is (and isn't)

Multi-hop message delivery over a flood-routed mesh: yes, within a bounded
hop count (TTL). LoRa-class range: no — this uses the CC1101's stock sub-GHz
FSK/GFSK link, not a LoRa radio, so realistic range is meters-to-tens-of-
meters depending on the band and antenna, not kilometers. There is also no
persistence: conversation history lives in RAM only and is lost on reboot,
and only one of the board's two CC1101 radios is driven (a deliberate
single-radio scaffold, not a hardware limitation).

## Quick start

Prerequisites: Pico SDK 2.3.0 and the arm-none-eabi toolchain under
`~/.pico-sdk` (the same layout the
[pico-sdk-tools](https://marketplace.visualstudio.com/items?itemName=raspberry-pi.raspberry-pi-pico)
VS Code extension provisions), plus Python 3.

### 1. Bootloader (once per board)

A fresh FreeWili OG needs its display serial bootloader in place before it
can load anything else. Two ways to get it there:

- **[FreeWili OG App Explorer](https://github.com/freewili/fwOGAppExplorer)**
  (recommended) — point it at the board and flash the bootloader from there.
  It handles BOOTSEL entry and CPU identification for you, which is exactly
  the part the command-line path below asks you to do by hand.
- **Command line**: `python tools/fw.py bootloader` — builds `apps/bl` and
  flashes it directly. Useful if App Explorer isn't set up yet, or you're
  iterating on the bootloader itself.

### 2. Build and flash the app

```bash
python tools/fw.py build wilipod_main
python tools/fw.py flash wilipod_main
```

The display firmware is embedded inside `wilipod_main`'s UF2 and arrives over
the inter-CPU link automatically — one file carries both CPUs. Once it's
built, `build/apps/wilipod/wilipod_main.uf2` can also be handed to App
Explorer instead of `fw flash`, same as any other app UF2 it loads.

If you're flashing by hand instead of through App Explorer, two rules worth
knowing before you plug anything in — App Explorer exists specifically so you
don't have to think about either of these:

- Put only **one** CPU in BOOTSEL at a time. Both present the same USB serial,
  so with two mounted neither the tools nor you can tell which is which.
- Never flash `wilipod_display` directly. It will not boot on its own and it
  takes the display CPU off USB — the one CPU with no BOOTSEL button. The
  display half rides along inside `wilipod_main`'s UF2.

## Button layout

```
Node list:    GRAY/RED=move   GREEN=open conversation
              BLUE=frequency settings   YELLOW=send a beacon now

Conversation: BLUE=compose   YELLOW=back

Preset list:  GRAY/RED=move   GREEN=send/select   YELLOW=back

Keyboard:     GRAY/RED/YELLOW/BLUE=move   GREEN=pick
              (last row: SPACE / BKSP / SEND / CANCEL)

Frequency:    GRAY/RED=move   GREEN=set   YELLOW=cancel
```

Red held 6 s powers the board off, with a red LED countdown (built into the
shared BSP, not this app).

## What's here, and what isn't

This repo carries `bsp/` (the full board-support package), `apps/wilipod/`
(this app's display + main CPU halves), and `apps/bl/` (the display serial
bootloader `fw bootloader` flashes — the one-time step a board needs before
it can run this or any other app UF2), plus the handful of `tools/*.py`
scripts CMake calls during the build (`gen_uf2_info.py`, `check_uf2_info.py`,
`genimage.py`) and `fw.py` for the build/flash convenience commands above.

**Not included:** every other app from the monorepo, and the host-side unit
test suite (`tests/`). If you want either, they're in the
[wiliOGbsp](https://github.com/freewili/wiliOGbsp) monorepo this was split
from.

## License

**Dual licensed** — see [LICENSE](./LICENSE) and [NOTICE](./NOTICE).

| What you're building                      | License                                                                                    |
| ----------------------------------------- | ------------------------------------------------------------------------------------------ |
| Firmware targeting **FreeWili hardware**  | FreeWili Hardware License — MIT text plus a field-of-use condition. Free, no registration. |
| Firmware targeting **any other hardware** | Commercial license required; contact [Intrepid Control Systems](https://intrepidcs.com/).  |

The free option is **not** the MIT License and **not** open source: it is MIT's
text with a hardware field-of-use condition added. Please don't describe it as
either.

Bundled third-party components keep their own more permissive licenses and
are **not** subject to the hardware condition — see
[THIRD-PARTY-NOTICES.md](./THIRD-PARTY-NOTICES.md).
