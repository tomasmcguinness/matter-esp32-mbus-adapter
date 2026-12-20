# Matter ESP32 M-Bus Adapter

> ⚠️ **Work in progress.** This project is under active development and is not
> finished. Nothing here should be considered stable or production-ready. Expect
> breaking changes, incomplete features and rough edges.

An ESP32-C6 adapter board for wired [M-Bus](https://en.wikipedia.org/wiki/Meter-Bus)
(EN 13757) meters, with firmware examples that expose meter readings to a
[Matter](https://csa-iot.org/all-solutions/matter/) fabric over Thread.

It is built around an **ESP32-C6** (native 802.15.4 radio) and a custom PCB that
provides the M-Bus master side: the ~36 V/~24 V bus supply, the mark/space
modulator and the receive comparator, so a meter can be connected directly to the
board's M+/M- terminals.

## Hardware notes

### External antenna required

The board uses an **ESP32-C6-MINI-1U** module (U1, Mouser `356-ESP32-C6MINI1UH4`).
The **U** suffix means the module has **no PCB antenna**: the RF output goes to a
**u.FL (IPEX) connector** on the module, and an external antenna must be plugged in.

- The antenna is **not in the BOM**: order a 2.4 GHz antenna with a u.FL/IPEX
  pigtail separately. Thread (802.15.4) and the BLE used for commissioning both run
  on 2.4 GHz.
- Suggested part: **Molex 204281-0100**, a flexible adhesive patch antenna
  (2.4/5 GHz, 3.3 dBi, 100 mm cable, U.FL / I-PEX MHF I). Only the 2.4 GHz band is
  used by the ESP32-C6. Avoid the `2042811xxx` variants: they use the smaller MHF4
  connector, which does not mate with the module. Stick it on a plastic wall of the
  enclosure, away from metal.
- Without an antenna the radio still transmits, but range drops to almost nothing:
  commissioning and joining the Thread network will fail or be unreliable. Fit the
  antenna before powering the board for any radio test.
- The schematic symbol's value reads `ESP32-C6-MINI-1`, but the footprint and the
  BOM part are the `-1U` variant: buy the **-1U**, not the PCB-antenna `-1`.

## Repository layout

| Path | Contents |
|---|---|
| `examples/` | Firmware examples, each a standalone ESP-IDF project — see the [examples README](examples/README.md) |
| `hardware/` | KiCad schematic, PCB layout and BOM (`MBus-ESP-Adapter.csv`, Mouser part numbers) |
| `tools/pcb-test/` | Standalone GPIO-only app for bringing up the M-Bus analogue circuit — see its own [README](tools/pcb-test/README.md) |
| `tools/kamstrup-403-sim/` | Raspberry Pi Pico sketch that simulates a Kamstrup MULTICAL 403 on the bus — see its own [README](tools/kamstrup-403-sim/README.md) |

## Examples

| Example | Device | Matter device type |
|---------|--------|--------------------|
| [KamstrupMultical403](examples/matter/KamstrupMultical403) | Kamstrup MULTICAL 403 heat meter | Custom Heat Meter cluster, with Flow Measurement |

Each example's README covers building, flashing, bring-up modes and the factory
reset gesture.
