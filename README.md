# LoRa to MQTT Gateway

[![Build Firmware Artifact](https://github.com/GuvHas/loragateway/actions/workflows/build-artifact.yml/badge.svg)](https://github.com/GuvHas/loragateway/actions/workflows/build-artifact.yml)

An ESP32 (TTGO LoRa32) gateway that receives sensor readings (binary frame or JSON) over LoRa
and publishes them to MQTT with Home Assistant MQTT-discovery, so each node
shows up automatically as a device with its own sensors.

## Download Latest Firmware

Every push to `main` builds the firmware and publishes it to the
[**firmware-latest** release](https://github.com/GuvHas/loragateway/releases/tag/firmware-latest).
No GitHub account or local PlatformIO setup is needed. The badge above shows
whether the latest build succeeded.

| File | Use it for | Flash at |
| --- | --- | --- |
| [`firmware.bin`](https://github.com/GuvHas/loragateway/releases/download/firmware-latest/firmware.bin) | Updating a gateway that already runs this project, over USB or OTA | `0x10000` |
| [`firmware-full.bin`](https://github.com/GuvHas/loragateway/releases/download/firmware-latest/firmware-full.bin) | A blank or erased board, or after a partition table change: bootloader, partition table and app in one image | `0x0` |

```sh
# Update an existing gateway
esptool.py --chip esp32 write_flash 0x10000 firmware.bin

# Set up a new board
esptool.py --chip esp32 write_flash 0x0 firmware-full.bin
```

Without installing anything, Espressif's browser flasher
[esptool-js](https://espressif.github.io/esptool-js/) (Chrome or Edge) can
write either file: connect, pick the file and enter its offset. The release also has
`flash-offsets.txt`, listing what is inside the full image.

Each pull request builds the same files as a workflow artifact, on the run's
page under **Artifacts**, for testing a change before it is merged.
Artifacts need a GitHub sign-in to download; the release does not.

> **Upgrading from a build before the move to platform 8.0.0 (#27)?** The
> firmware now uses the `min_spiffs.csv` partition table (two 1.9 MB OTA
> slots), because Arduino core 3.x outgrew the default app partition. A
> partition table change can't be applied by OTA or by flashing
> `firmware.bin` alone, so flash `firmware-full.bin` at `0x0` over USB once
> (or run `pio run -e ttgo-lora32-v21 -t upload`). Later updates can use
> `firmware.bin` or OTA again.

## First setup

1. Flash `firmware-full.bin` over USB (see above).
2. On first boot, with no saved WiFi, the gateway opens a setup portal as the
   access point `LoRaGateway-Setup`. Connect to it and enter your WiFi and
   MQTT broker details.
3. The portal closes after 5 minutes (it stays open while a phone is
   connected), and the gateway keeps trying to join the saved network on its
   own. A gateway that boots during a power or network outage therefore comes
   back by itself once the router is up, without a power cycle.
4. Open `http://<gateway-ip>/devices` and approve your sensor nodes. They
   then appear in Home Assistant through MQTT discovery.
5. Optionally give each approved node a name on the same page (see
   "Naming nodes" below).

## Naming nodes

Nodes running current loratemp firmware identify themselves by their chip's
MAC address, as `n-` plus 6 hex digits (for example `n-a1b2c3`), so every
node can run the same firmware. To give one a readable name, type it in the
field next to the node under **Approved Devices** on
`http://<gateway-ip>/devices` and press **Save**.

- The name becomes the device name in Home Assistant, which shows it in
  front of each entity name ("Garage Temperature"). An empty name goes back
  to the id.
- MQTT topics, unique ids and the Home Assistant device id stay on the node
  id, so renaming keeps the node's entities and history. Entity ids that
  Home Assistant already created are not renamed.
- Names are stored on the gateway and survive restarts. Removing a node
  forgets its name.
- Up to 32 bytes; commas, `=` and control characters are dropped.

Nodes built with a fixed `NodeId` (for example `GarageTemp`) keep using it,
and can be named the same way.

## Supported packets

The gateway accepts two packet formats from the
[loratemp](https://github.com/GuvHas/loratemp) nodes and treats them the same:

- **Binary frame v1** (default on loratemp since #18): 24 bytes for a typical
  reading, about 206 ms on air at SF9.
- **JSON**, e.g.
  `{"id":"GarageTemp","t":21.5,"h":55.2,"v":3.90,"boot":7,"seq":4,"lb":0,"err":"none","sw":"fde884a"}`
  (about 83 bytes, 472 ms on air).

The first byte decides: `0xC1` is a binary frame, anything else is parsed as
JSON. Both formats stay supported, so nodes can be reflashed one at a time.
The byte layout is in [CLAUDE.md](CLAUDE.md#binary-frame-v1). Radio settings
must match the nodes: 868.1 MHz, spreading factor 9, 125 kHz bandwidth,
coding rate 4/5, 8-symbol preamble, sync word 0x12, CRC on (all in
`include/radio_profile.h`, matching loratemp's copy).

## Home Assistant entities

<!--
  SCREENSHOT PLACEHOLDER: insert a new screenshot of the Home Assistant
  device page for a node here, showing the sensors and the diagnostic
  entities (including SNR and Packet Loss, added in #30). Upload the image
  by dragging it into a GitHub comment or edit box, then replace the line
  below with the generated <img> tag or an ![...](...) link. The two older
  screenshots further down can be removed once this one is in.

  ![Home Assistant sensors for a LoRa node](docs/ha-node-sensors.png)
-->

### Sensors created (per node)
Battery (volts)
Battery Level (%, estimated from the voltage on a LiPo discharge curve)
Humidity
Low Battery
Signal
Temperature
<img width="317" height="247" alt="image" src="https://github.com/user-attachments/assets/c99c4131-62ed-4262-bf31-27611e99d715" />


Temperature is published to 0.1 °C and humidity in whole percent.

Temperature/Humidity go `unknown` in Home Assistant (rather than showing a
stale or garbage value) whenever the sensor node reports a failed DHT read.

A node's entities go `unavailable` when the gateway has not received a
packet from it for 3 report intervals plus 2 minutes (2 hours 5 minutes
while its battery is low, or before the gateway has seen two packets from
it, since a node on a critical battery sleeps 60 minutes), and come back
with its next packet. After the gateway restarts, nodes show unavailable
until their next packet.

### Diagnostic (per node)
Wake Count (wake-ups since the node last lost power; was "Boot Count")
Error
Sequence
SNR (dB, of the node's last packet)
Packet Loss (%, of the node's last 100 expected packets, from gaps in
`seq`; starts over when the node loses power or is reflashed)
Last Reset Reason, Watchdog Resets, Brownouts, Radio Init Failures (from
nodes with reset reporting; unknown until the node first reports them, and
after a gateway restart until its next report)

Temperature, Humidity, Battery, Signal and SNR are published with
`state_class: measurement`, so Home Assistant keeps long-term statistics
for them beyond the recorder's purge window.

<img width="315" height="248" alt="image" src="https://github.com/user-attachments/assets/a6368658-6185-417a-8bdc-0929e41ba333" />



### Gateway diagnostics
The gateway also publishes its own diagnostic device, covering:
- WiFi Signal
- Free Memory
- Packets Received
- Queue Depth — messages currently held because MQTT is unreachable (see
  "Resilience" below)
- Packets Dropped — messages permanently discarded because that queue
  filled up while still offline
- Uptime
- Radio RX Buffer Drops — packets lost because the receive buffer was full
- Radio CRC Errors — packets the radio heard but could not decode intact
  (interference, collisions, or a node at the edge of range)
- WiFi Reconnects — how many times WiFi has been recovered since boot
- WiFi Disconnect Reason — the ESP-IDF reason code of the last disconnect
- Last Reset Reason — why the gateway last restarted (`power_on`,
  `software`, `task_watchdog`, `brownout`, ...)
- Min Free Memory — the lowest free heap since boot, a steadier leak signal
  than Free Memory
- A **Restart** button

The counters are published with `state_class: total_increasing` and WiFi
Signal and both memory sensors with `measurement`, so Home Assistant keeps
long-term statistics for them.

The gateway publishes these every 60 seconds, and also within 5 seconds of
each received packet (at most once per 5 seconds), so the packet count in Home
Assistant follows the radio.

## Resilience

- **Store-and-forward MQTT queue.** If the MQTT broker is unreachable, LoRa
  readings (and Home Assistant discovery messages) are queued instead of
  dropped, then flushed once the broker is reachable again. The queue is
  bounded (40 messages); if it fills while still offline, the oldest entry
  is dropped to make room for the newest.
- **Non-blocking WiFi + MQTT reconnect.** Both connections are retried on
  their own backoff timers without blocking LoRa packet reception, so a
  dropped router/AP or broker doesn't stall the gateway. WiFi retries back
  off from 10 s to 60 s, every third attempt fully resets the WiFi radio, and
  after 10 minutes offline the gateway restarts itself. Nothing is published
  while WiFi is down, so a dead MQTT socket can't block long enough to trip
  the 30 s watchdog.
- **Setup portal timeout.** If the gateway boots without WiFi, the setup
  portal closes after 5 minutes and normal WiFi recovery takes over, so the
  gateway doesn't stay offline until someone power-cycles it.
- **Untrusted-input hardening.** LoRa has no authentication, so a node id
  is treated as attacker-controlled: it's sanitized before use in MQTT
  topics, escaped before rendering on the device-management web page, and
  restricted to Home Assistant's stricter discovery-topic character set
  before being used in a discovery topic/unique ID — with a stable,
  collision-resistant fallback for ids containing characters outside that
  set (e.g. from a rare over-the-air bit error).
- **Device management.** New nodes appear as "pending" at
  `http://<gateway-ip>/devices` until approved, so only known nodes get
  published and auto-discovered. Approved nodes can be given a friendly
  name there, and each shows when it was last heard with the RSSI, SNR and
  packet loss of its latest packet. Approve, Remove, Save and Clear are
  form posts that the gateway accepts only from its own page, so a link or
  another website opened on the LAN cannot trigger them.

## Serial logging

Build with `-D LOG_LEVEL=<n>` to make the serial console quieter: 0 prints
nothing, 1 only errors (radio init failed, OTA error, restart), 2 also WiFi
and settings status, 3 (the default) also every forwarded packet and
WiFiManager's own debug output.

## Architecture

The gateway's LoRa/MQTT/WiFi/allowlist logic is separated from the ESP32
hardware so it can be unit tested off-target:

- `include/payload_parser.h` / `src/payload_parser.cpp` — pure payload
  parsing, routing decisions, the node allowlist, and MQTT/HA message
  builders. No Arduino dependency.
- `include/hal.h` / `include/hal_esp32.h` / `src/hal_esp32.cpp` — hardware
  interfaces (LoRa, MQTT, WiFi, display, storage, clock) and their thin
  ESP32 implementations.
- `include/orchestrator.h` / `src/orchestrator.cpp` — `GatewayOrchestrator`,
  which drives LoRa ingestion, routing, publishing, the store-and-forward
  queue, and WiFi/MQTT reconnect via the HAL interfaces above.
- `src/main.cpp` — wires the concrete ESP32 adapters together; `loop()`
  mostly just feeds the watchdog and calls `orchestrator.tick()`.

## Building & testing

This is a [PlatformIO](https://platformio.org/) project. The ESP32 platform is
pinned to `espressif32 @ 8.0.0` (Arduino core 3.x, ESP-IDF 5), the same
version as loratemp.

```sh
# Native unit tests (no hardware required)
pio test -e native

# Build firmware for the TTGO LoRa32 v2.1
pio run -e ttgo-lora32-v21
```

CI runs both on every push and pull request. [CLAUDE.md](CLAUDE.md) has the
full payload contract, MQTT topic list and a troubleshooting checklist for a
node that doesn't show up in Home Assistant.

Sensor repo: https://github.com/GuvHas/loratemp
