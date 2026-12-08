# Weather Station

A wireless weather station built from battery-powered sensor nodes that report to a central hub over ESP-NOW, using Petrel, a packet protocol I designed alongside it. It's designed to be a scalable network, so more sensor nodes can be added around the property later on.

## Architecture

```text
Sensor node ─┐
Sensor node ─┼─ ESP-NOW (Petrel) ─▶ Hub
Sensor node ─┘
```

The sensor nodes spend most of their time in deep sleep to keep current draw to a minimum, waking on a fixed schedule to take measurements and sending them to the hub in batches. The hub checks and decodes each packet, converts the readings into real units and keeps UTC time with an RTC synced to GNSS. Barometric pressure is measured indoors at the hub, to minimise fluctuations from environmental variables like wind.

## Hardware

Both node types run on an Unexpected Maker FeatherS3 [D] (ESP32-S3).

| Node        | Peripherals                                                                                    |
| ----------- | ---------------------------------------------------------------------------------------------- |
| Sensor node | TI TMP119 (temperature), Sensirion SHT45 (humidity and temperature)                            |
| Hub         | Bosch BMP581 (pressure), Micro Crystal RV-8803-C7 (RTC), u-blox MAX-M10S (GNSS, PPS on GPIO 5) |

All of them are driven directly over I2C from their datasheets rather than through third-party drivers.

## Sketches

| Sketch        | Purpose                                                                                                                                      |
| ------------- | -------------------------------------------------------------------------------------------------------------------------------------------- |
| `Sensor_node` | Measures temperature and humidity every 10 s, holds readings in RTC memory through deep sleep and sends them in batches of three every 30 s. |
| `Hub_node`    | Receives and decodes measurement packets, prints the readings in °C and %RH, and syncs the RTC to GNSS on a PPS edge every 6 hours           |
| `TMP119_diag` | Test sketch for the TMP119's conversion modes and data-ready interrupt                                                                       |
| `SHT45_diag`  | Test sketch for the SHT45's heater, comparing readings before and after a heater cycle to check the sensor recovers                          |

## Design notes

- Each node generates a random 64-bit session ID on startup/reset. Messages are identified by node ID, session and message ID, and records by node ID, session and measurement sequence, which lets lost or duplicated data be detected across restarts or power losses.
- Sensor nodes timestamp readings in milliseconds on their own clock and never need to know the time of day. Converting to UTC is the hub's job, using each packet's arrival and send times.
- Readings go over the air as raw measurements, as each sensor reports them, with a status byte per reading, and all unit conversion happens on the hub to keep the sensor nodes lightweight.
- Measurements are scheduled against fixed deadlines rather than fixed delays, so the interval doesn't drift with processing time.

## Configuration

Settings live in the `CONFIGURATION` section at the top of each sketch.

| Setting         | Sketch      | Notes                                                    |
| --------------- | ----------- | -------------------------------------------------------- |
| `nodeId`        | Both        | Unique to each node, with the hub as node 1              |
| `espNowChannel` | Both        | Must be the same on every node                           |
| `hubMac`        | Sensor node | The hub's Wi-Fi MAC address, which the hub prints at startup |

The development controls (`enableDeepSleep`, `waitForSerial`, `printTimekeeping` and `printPacketHex`) adjust sleep behaviour and serial output for use during testing.

## Building

Built with Arduino IDE 2 and the Espressif ESP32 Arduino core 4.x. `Sensor_node` and `Hub_node` depend on the Petrel library, which remains private as of 2026-12-08. The diagnostic sketches also need the Adafruit TMP119 and SHT4x libraries.

## Status

The sensor node and hub are working end to end, from measurement through to decoded readings printed on the hub.

Still to do:

- ACKs, NACKs, and retries, keeping each batch until it's acknowledged
- Duplicate detection on the hub
- UTC timestamps for each record
- Storing readings on the hub
- Buffering around 14 days of readings on the sensor node in case the hub is unreachable
- ESP-NOW encryption
- A display for the hub

## Licence

MIT, see [LICENSE](LICENSE).
