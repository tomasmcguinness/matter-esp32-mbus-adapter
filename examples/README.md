# Examples

Firmware examples for the ESP32 M-Bus Adapter. Each one is standalone, so build it from its own folder.

## Matter

| Example | Device | Matter device type |
|---------|--------|--------------------|
| [KamstrupMultical403](matter/KamstrupMultical403) | Kamstrup MULTICAL 403 heat meter | Custom Heat Meter cluster, with Flow Measurement |

## ESPHome

| Example | Device | Notes |
|---------|--------|-------|
| [esphome](esphome) | Kamstrup MULTICAL 403 simulator | Uses the [hn/esphome-mbus](https://github.com/hn/esphome-mbus) external component |
