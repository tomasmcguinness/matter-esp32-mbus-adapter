# ESPHome - Kamstrup MULTICAL 403 (simulator)

An [ESPHome](https://esphome.io/) config for the ESP32-C6 M-Bus adapter that
polls the [Kamstrup 403 simulator](../../tools/kamstrup-403-sim) over wired
M-Bus and publishes its readings to Home Assistant.

M-Bus support comes from the external component
[hn/esphome-mbus](https://github.com/hn/esphome-mbus). ESPHome itself has no
wired M-Bus component. The component handles the link layer (`SND_NKE`,
`REQ_UD2`, checksums, skipping the echo of our own request) and decodes the
EN 13757-3 records. This folder only holds YAML.

## Files

| File | Purpose |
|---|---|
| `kamstrup-403-sim.yaml` | The device config |
| `secrets.example.yaml` | Template for `secrets.yaml` (git-ignored) |

## Setup

| Setting | Value | Where it comes from |
|---|---|---|
| UART TX / RX | GPIO23 / GPIO22 | Same as the Matter firmware, `examples/matter/KamstrupMultical403/main/mbus.cpp` |
| Link | 2400 baud, 8E1 | M-Bus standard; the simulator uses the same |
| Primary address | 5 | Simulator default, `MBUS_ADDRESS_DEFAULT` in `tools/kamstrup-403-sim/mbusslave.h` |
| Poll interval | 30 s | `update_interval` in the `mbus:` block |

The address is a substitution at the top of the YAML. If your bus has only one
meter, you can also use `254`, which any meter answers.

## Build and flash

```sh
cd examples/esphome
cp secrets.example.yaml secrets.yaml   # then fill it in
pip install "esphome>=2026.12.0"
esphome run kamstrup-403-sim.yaml
```

The first flash goes over USB-C. After that, OTA works.

## Sensors

Each `sensor:` entry matches one data record of the simulator's telegram by
its DIF/VIF. The component publishes raw values, so each entry's `multiply:`
filter applies the VIF's scale:

| Sensor | DIF | VIF | Raw unit | Published as |
|---|---|---|---|---|
| Energy | 0x04 | 0x06 | kWh | kWh |
| Volume | 0x04 | 0x14 | 0.01 m³ | m³ |
| On time | 0x04 | 0x22 | h | h |
| Power | 0x04 | 0x2D | 0.1 kW | kW |
| Flow rate | 0x04 | 0x3B | l/h | m³/h |
| Flow temperature | 0x02 | 0x59 | 0.01 °C | °C |
| Return temperature | 0x02 | 0x5D | 0.01 °C | °C |
| Temperature difference | 0x02 | 0x61 | 0.01 K | K |

With the simulator's golden frame, these read 4200 kWh, 180.00 m³, 21500 h,
4.1 kW, 0.700 m³/h, 43.00 °C, 38.00 °C and 5.00 K.

The temperature difference sensor has no `device_class` on purpose. Home
Assistant treats a `temperature` in K as absolute, so it would show 5 K as
-268 °C.

## Checking it works

`dump_records: true` logs every record as a `Record:` line:

```sh
esphome logs kamstrup-403-sim.yaml
```

Compare these lines with the `tx:` lines on the simulator's console (USB,
115200 baud). Leave it running for a few minutes: energy and volume should rise
steadily. The **Read meter** button triggers a poll right away.

## A real MULTICAL 403

A real meter sends more records than the simulator, including historic values
(storage ≠ 0) and possibly different DIF/VIF codings, such as BCD or other
scales. Keep `dump_records: true`, then build the `sensor:` entries from the
meter's own `Record:` lines. The
[M-Bus YAML Builder](https://html-preview.github.io/?url=https://github.com/hn/esphome-mbus/blob/main/mbus-yaml-builder.html)
turns a pasted log into entries. Once the sensors work, set `dump_records: false`.
