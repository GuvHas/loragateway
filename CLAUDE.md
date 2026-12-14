# loragateway

ESP32 (TTGO LoRa32 v2.1) firmware that receives sensor readings (binary frame or
JSON) over LoRa
and publishes them to MQTT with Home Assistant discovery. The sensor nodes run
the companion firmware in [GuvHas/loratemp](https://github.com/GuvHas/loratemp).

## Commands

```sh
pio test -e native            # unit tests, no hardware needed
pio run -e ttgo-lora32-v21    # firmware build
```

CI runs both on every push and pull request. Run both before pushing.

Send `pio run` output to a log file and read the end of it. Piping it into
`head` closes the pipe early and the build hangs.

The ESP32 platform is pinned to 8.0.0 (Arduino core 3.x, ESP-IDF 5) in
`platformio.ini`; before that it was 7.1.3 (Arduino core 2.0.17). Core 3.x
changed the task watchdog API and starts the watchdog before `setup()`, so
`setupWatchdog()` in `main.cpp` reconfigures it rather than initialising it.
Core 3.x also outgrew the default 1.25 MB app partition, so the firmware uses
`min_spiffs.csv` (two 1.9 MB OTA slots, NVS unchanged, no filesystem in use).
A partition table change has to be flashed over USB.
A platform bump is its own change, and the owner tests it on the board.
`WiFiManager` is still taken from the head of its git repository.

## Layout

| Path | What it holds |
| --- | --- |
| `include/payload_parser.h`, `src/payload_parser.cpp` | Pure functions: payload parsing, allowlist, routing, sanitizers, MQTT and discovery message builders. No Arduino headers. |
| `include/hal.h` | Interfaces for WiFi, LoRa, MQTT, storage, display and clock. |
| `include/hal_esp32.h`, `src/hal_esp32.cpp` | Thin ESP32 implementations of those interfaces. |
| `include/orchestrator.h`, `src/orchestrator.cpp` | `GatewayOrchestrator`: packet ingestion, deduplication, discovery, the store-and-forward queue, reconnect logic. Uses only `hal.h`. |
| `src/main.cpp` | Wiring, config portal, web pages, OTA, watchdog. |
| `scripts/inject_git_version.py` | Injects the git short hash as `GATEWAY_FW_VERSION`. |
| `test/test_parser`, `test/test_orchestrator` | Unity tests. `fakes.h` has in-memory fakes for every `hal.h` interface. |

The `native` environment does not compile `main.cpp` or `hal_esp32.cpp`, so
logic that needs a test belongs in `payload_parser` or `orchestrator`.

## How changes are made

1. Branch from `main`.
2. Write or update the native test first, then implement.
3. Run both commands above.
4. Open a pull request against `main`.
5. Codex reviews every pull request automatically. Treat each finding as a bug
   report: check it against the code, fix it with a test, reply on the thread
   and resolve it.
6. The owner merges, or asks for the merge, once CI is green.

Behaviour that depends on real hardware, the broker or Home Assistant cannot be
verified from this repository. Say so in the pull request and leave it as a
manual check for the owner.

## Payload contract with loratemp

```json
{"id":"GarageTemp","t":21.5,"h":55.2,"v":3.90,"boot":7,"seq":4,"lb":0,"err":"none","sw":"fde884a"}
```

- `t`, `h` and `v` are numbers or `null`. `lb` is 0 or 1. `err` is a string.
- `id` is either a fixed `NodeId` or, by default on current loratemp, `n-`
  plus the last 3 bytes of the node's MAC in lowercase hex. The gateway
  treats both the same; a friendly name is set on `/devices`.
- `boot` counts wake-ups since the node last lost power. The node increments it
  before sending, so `boot` is 1 on the first packet after a flash or battery
  swap.
- `seq` counts transmissions.
- `sw` is the node's firmware version. The node sends it until one
  transmission carrying it succeeds, on its first 3 sends after power-up, and
  once a day (loratemp `shouldReportVersion()`). Repeats of an unchanged
  version are no-ops here.
- A field with the wrong type rejects the whole payload. Unknown fields are
  ignored.

### Binary frame v1

Nodes may send a compact binary frame instead of JSON (24 bytes instead of
~83 for a typical reading, about 206 ms instead of 472 ms on air at SF9).
`parseSensorPacket()` picks the format from the first byte: `0xC1` is a
binary frame, anything else goes to the JSON parser. Both decode into the
same `SensorReading`, so MQTT and Home Assistant see no difference. Both
formats stay accepted, because nodes are reflashed one at a time.

Little-endian. N is the id length.

| Offset | Size | Field | Encoding |
| --- | --- | --- | --- |
| 0 | 1 | Magic and version | `0xC1` |
| 1 | 1 | Flags | bit 0 `lb`, bit 1 sensor error (`err` `"dht"`), bit 2 `sw` present, bit 3 session id present (v2), bit 4 extension block present; bits 5 to 7 reserved, ignored |
| 2 | 1 | N | id length, at least 1 |
| 3 | N | `id` | ASCII, sanitized like the JSON id |
| 3+N | 3 | `boot` | uint24 |
| 6+N | 3 | `seq` | uint24 |
| 9+N | 2 | `t` | int16, 0.1 °C; `0x8000` is null |
| 11+N | 2 | `h` | uint16, 0.1 %; `0xFFFF` is null |
| 13+N | 1 | `v` | uint8, (mV − 2000) / 10 |
| 14+N | 1+M | `sw` | only with flag bit 2: length M (at least 1), then ASCII |
| then | 4 | session id | only with flag bit 3 (v2): uint32, non-zero, after `sw` if present |
| end | 1+E | extension block | only with flag bit 4: length E (at least 1), then entries; always last |

**v2 session id.** The node draws a non-zero random id once per cold boot
and keeps it through deep sleep, so a new id means it lost power whatever its
counters say. A frame with bit 3 is 4 bytes longer, so gateways before v2
reject it as `BadFrame`: the gateway ships first. Per node the gateway keeps
the current session and the last `kRetiredSessions` (4) retired ones, RAM
only:

- same session: ordered by `seq` alone, 24-bit with wrap (`boot` is not
  used); a duplicate or older `seq` is dropped;
- a retired session: dropped (a late packet from an earlier power cycle);
- a new session: accepted at once, `seq` tracking and the loss window
  restart, and `sess_chg` ("Observed Session Changes") goes up by one. The
  first session seen after a gateway restart is a baseline and is not
  counted, so the count is not a lifetime reset count.
- Once a node has sent a session id, its v1 packets (JSON or frames without
  bit 3) are dropped as sent before its reflash. Removing and re-approving
  the node on `/devices` clears its sessions: that is the downgrade path for
  a node reflashed back to v1.

**Extension block.** Entries of type (u8), length (u8), value, filling
exactly E bytes. Unknown types are skipped, so a node can add an entry
without a gateway change once this parser is deployed; a known type with
the wrong length, or an entry running past the block, is `BadFrame`.
Gateways before the block reject any frame with bit 4, so it too ships
gateway first. Types:

| Type | Len | Meaning |
| --- | --- | --- |
| `0x01` | 1 | `esp_reset_reason_t` of the node's last reset |
| `0x02` | 1 | Longest gap in minutes until the node's next packet (1 to 255); sent on every frame by send-on-change nodes |
| `0x03` | 3 | Fault counters: watchdog/panic resets, brownouts, radio-init failures (each saturating at 255, kept in the node's RTC_NOINIT memory) |

The gateway keeps the last reset reason and counters per node (RAM, cleared
by `removeNode()`) and publishes them on every state message as `rst`
(name from `resetReasonName()`), `wdt`, `bo` and `rif`, null until the node
first reports them. An announced `0x02` interval replaces the learned one
for that node's offline timeout (3 x interval + 2 min, still at least the
critical-sleep allowance while `lb` is set) and stops interval learning;
the next frame without it switches back.

v2 nodes keep `boot` (the HA wake counter). Its 4 bytes cost one LoRa
symbol block or none, depending on the frame length.

The length must match the header exactly, or the frame is rejected
(`ParseError::BadFrame`) and published on `<base>` as lowercase hex. The hex
vectors in `test/test_parser/test_parser.cpp` are the golden vectors that
loratemp's encoder must reproduce byte for byte; change them together.

Nodes have no WiFi and no OTA, so a node in the field runs old firmware until
someone reflashes it by hand. Contract changes must keep old nodes working, and
the gateway change ships first.

Radio settings must match on both sides. They live in
`include/radio_profile.h` (868.1 MHz, SF9, 125 kHz, CR 4/5, 8-symbol
preamble, sync word 0x12, CRC on), with a matching copy in loratemp, and
`test_radio_profile_matches_nodes` pins the values here as loratemp's test
does there. `setup()` applies every field. A change means flashing the
gateway and every node in one session.

## MQTT topics

`<base>` is the configured base topic, `lora/incoming` by default.

| Topic | Retained | Content |
| --- | --- | --- |
| `<base>/<node id, lowercased>` | yes | Node reading plus `rssi`, `snr` and `loss` (see below) |
| `<base>` | no | Raw bytes of a JSON packet that failed to parse, or lowercase hex of a bad binary frame |
| `<base>/<node id, lowercased>/availability` | yes | `online` or `offline` for that node, from LoRa receive times (see below) |
| `<base>/gateway/status` | yes | `online` (published after node availability on each connect) or `offline` (last will). Availability topic for every entity; node entities also need their node's topic (`avty_mode: all`). |
| `<base>/gateway/state` | yes | Gateway diagnostics JSON, every 60 s and at most 5 s after a received packet (`statusPublishDue()`, at most one per 5 s), including `rx_ring_drops` (packets lost because the receive ring was full, separate from `packets_dropped`, the MQTT queue evictions), `rx_crc_errors` (packets the radio received with a bad CRC), `reset_reason` (`esp_reset_reason()`, with its name in `reset_cause`), `min_free_heap` and `uptime_s` (64-bit timer, no 49.7-day wrap) |
| `<base>/gateway/command/restart` | no | `PRESS` restarts the gateway |
| `homeassistant/status` | (subscribed) | `online` from Home Assistant resends all discovery |
| `homeassistant/<component>/lora_<slug>_<suffix>/config` | yes | Node discovery, `kNodeDiscoveryEntityCount` (16) entities per node |
| `homeassistant/<component>/<gateway slug>_<suffix>/config` | yes | Gateway discovery |

### Precision in the node state

`t` is published rounded to 0.1 °C and `h` rounded to a whole percent
(`buildSensorStateMessage()`), whatever the node sent, and their discovery
configs set `sug_dsp_prc` to 1 and 0. `v` is rounded to 0.01 V (the
frame's 10 mV step) with `sug_dsp_prc` 2. The key must be Home Assistant's
abbreviation exactly: it ignores unknown keys, and the earlier
`sugg_dsp_prec` silently did nothing (voltage showed as "4 V"). The DHT22 is only accurate to about
±0.5 °C and ±2 to 5 % RH, so further decimals are noise. The binary frame
still carries `h` in 0.1 % steps; narrowing it would need a new frame version
to save one byte.

### Link quality in the node state

- `rssi` and `snr` come from the radio for the packet that produced the
  reading (`RawPacket`, captured in the receive interrupt).
- `loss` is the percentage of the node's last 100 expected packets that never
  arrived, worked out from gaps in `seq` (`PacketLossWindow`, one per node).
  It starts over whenever the deduplication watermark resets (first sighting,
  `boot == 1`, or a higher `boot` whose `seq` did not go up), because `seq`
  restarts with the node. loratemp increments `boot` on every deep-sleep
  wake, so a higher `boot` with a higher `seq` is the same session and keeps
  the window; resetting there made the loss read 0 % (fixed in 2026-12). It is
  `null` when the payload has no `seq`. Duplicates do not change it. A gap
  counts as at most 100 lost packets. RAM only, so it also starts over when
  the gateway restarts.
- `bat_pct` is the battery charge estimated from `v` on a single-cell LiPo
  curve (`lipoBatteryPercent()`, 4.20 V = 100 %, 3.27 V = 0 %), null when
  `v` is.
- `rst`, `wdt`, `bo` and `rif` are the node's last reported reset reason
  and fault counters (see "Extension block"), null until reported.
- `sess_chg` is the node's observed v2 session changes (see "v2 session
  id"), `null` for v1 nodes.
- The node increments `seq` once per wake, after its radio starts, and its
  retries reuse it. A wake whose radio fails to start is therefore not counted
  as lost; a wake whose sends all time out is.

### Node availability

- A node is `online` from its first fresh packet (approved, not a
  duplicate) and `offline` once it has been silent longer than
  `nodeOfflineAfterMs()`: 3 report intervals plus 2 min, or 2 x 60 min
  (loratemp's critical-battery sleep) plus 5 min while the interval is not
  known yet or the node's last packet had `lb` set.
- The interval is learned per `seq` step from two packets of one session, so
  a lost packet does not stretch it. A packet that arrives after the node was
  due offline teaches nothing, so an outage never becomes the interval; the
  last credible one is kept.
- Only a fresh LoRa packet refreshes a node. MQTT reconnects resend each
  node's current value, and availability is not put in the offline queue,
  so neither can make a silent node look alive.
- After a gateway restart every approved node is `offline` until a fresh
  packet arrives: the broker may still hold its old retained `online`.
- On every MQTT connect the nodes' availability goes out first, then the
  queue, then the gateway's own retained `online` (`sendGatewayOnline()`;
  `connect()` only sets the last will). Otherwise HA could briefly combine a
  dead node's stale `online` with the gateway's. Expiry is recomputed before
  that resend, and the gateway's `online` stays pending until every node's
  availability write has succeeded; a failed write is retried on the next
  tick.
- The gateway subscribes to its own `<base>/gateway/status`. When a stale
  `offline` lands there while it is connected (the last will of a previous
  connection the broker timed out after this one said `online`), it
  republishes `online`, still after the nodes' availability. The MQTT client
  id is the device name plus the last 3 MAC bytes, stable per board, so the
  broker normally replaces the old session at connect instead.
- RAM only. Removing a node clears its retained availability.

## Rules that exist because something broke

- **`/devices` actions are POST only and same-origin.** Approve, remove,
  rename and clear-discovered are registered with `HTTP_POST`, and
  `acceptDevicesPost()` refuses a browser request whose `Origin` is not the
  gateway's own (`isSameOriginRequest()`). As GET links, any page opened
  on the LAN could trigger them with a link or an `<img>`.
- **Node ids are untrusted.** LoRa has no authentication. Ids go through
  `sanitizeMqttTopicSegment()` before any topic, `haSafeSlug()` before any
  discovery topic or unique id, and `htmlEscape()` / `urlEncodeComponent()`
  before any web page.
- **ArduinoJson drops fields silently when a document is full.** Discovery
  documents use `kDiscoveryJsonCapacity` (1024). When a field is added, the test
  must deserialize the payload and assert on that field.
- **Leaving a key out does not clear it in Home Assistant.** Home Assistant
  merges device info across the configs that share a device id. Node discovery
  therefore sends `"sw": null` when the version is unknown.
- **Node state is retained.** Discovery and the first reading go out in one
  burst, and Home Assistant misses a non-retained reading that arrives before
  it has subscribed. `removeNode()` publishes an empty retained payload to
  clear it.
- **Deduplication resets on a higher `boot` whose `seq` did not go up, or on
  `boot == 1`.** A higher `boot` with a higher `seq` is the normal next wake
  of the same session (loratemp counts wakes in `boot`). The
  `(boot, seq)` watermark lives in RAM. A reflashed node restarts at 1, below
  the watermark, and was dropped until the gateway restarted. Do not widen the
  reset to any change in `boot`: that lets two old packets be replayed in
  turn indefinitely. If a node's `boot == 1` packet is missed (battery swap,
  brownout), its packets stay below the old watermark until `boot` passes it;
  removing and re-approving the node on `/devices` clears the watermark
  (case-insensitively). Automatic recovery needs a protocol change.
- **`sw` is captured before deduplication, and for pending nodes too.** A
  node sends it on only a few packets, often before it is approved. Approved
  nodes' versions are persisted under the `swver` Preferences key; a pending
  node's version stays in RAM (`pendingVersions_`) and is persisted by
  `approveNode()`, so unapproved ids never cause a flash write. `begin()`
  prunes stored versions of ids that are not approved.
- **Pending nodes are bounded** at `kMaxPendingNodes` (32). Further unknown
  ids are ignored until one is approved or the gateway restarts. The OLED
  shows a pending node only the first time it is heard.
- **Do not overwrite `pendingDiscoveryCount_` while a batch is queued.** A
  version change during a batch goes into `pendingRediscovery_` and is
  republished when the batch completes.
- **Discovery bookkeeping is RAM only.** After a restart every node is
  rediscovered on its next packet.
- **Nothing jumps the offline queue.** `enqueueOrPublish()` publishes
  directly only while the queue is empty. A newer retained reading sent ahead
  of an older queued one was overwritten when the queue drained, so the
  broker kept the older reading (seq 12 then 11) while the node looked online.
- **`tick()` must return in bounded time.** It drains at most 20 packets, and
  the offline queue holds at most 40 messages, dropping the oldest. 40 is
  enough for two nodes first seen during a broker outage (17 messages each:
  16 discovery configs and the reading). Adding node entities shrinks that.
- **No SPI in the DIO0 interrupt** (review A4). The LoRa library's own
  `onReceive()` reads the FIFO inside the ISR, and SPI transactions on
  arduino-esp32 take a FreeRTOS mutex, which is not ISR-safe. The
  `IRAM_ATTR` ISR only notifies the `lora_rx` task (priority 5, pinned to
  loop()'s core), which reads RegIrqFlags (counting CRC errors as
  `rx_crc_errors`), calls `LoRa.parsePacket()`, copies the packet into the
  ring and calls `LoRa.receive()` to return to continuous receive. Do not
  go back to `LoRa.onReceive()`. The ISR must not allocate, log or touch SPI.
- **The restart handler clears the retained command first,** and restarts
  only if that write succeeded. A retained `PRESS` would otherwise restart
  the gateway on every reconnect.
- **Gateway discovery counts as sent only when every config was written**
  (`publishAllRetained()`); otherwise `loop()` retries it on the next status
  interval.
- **Preferences key names are limited to 15 characters.** Keys in use:
  `allow` (allowlist), `swver` (node versions), `names` (node names), plus
  the settings `main.cpp` saves in the same `loraconf` namespace
  (`server`, `port`, `user`, `pass`, `topic`, `devname`). Pick a new key that
  does not collide.
- **Discovery `name` is the entity name alone** ("Temperature", "Uptime").
  Home Assistant puts the device name in front itself; sending
  "GarageTemp Temperature" gave "GarageTemp GarageTemp Temperature" and
  entity ids like `sensor.garagetemp_garagetemp_temperature`. Entity ids HA
  already created keep their old form after this change.
- **A friendly name never replaces the node id as a key.** `setNodeName()`
  changes only the discovery `name` and `dev.name`; topics, `uniq_id` and
  `dev.ids` stay on the id, so a rename keeps the entities in Home
  Assistant. Names go through `sanitizeNodeName()` (no `,` or `=`, which the
  CSV persistence uses, at most `kMaxNodeNameLength` bytes) and through
  `htmlEscape()` on the web page. A rename republishes discovery through
  `requestRediscovery()`, deferred while a batch is in flight.
- **Publish only when `online()`, never on `mqtt.connected()` alone.**
  PubSubClient keeps reporting connected over a dead socket after WiFi drops,
  and each write into it can block for 10 s, enough to trip the 30 s watchdog
  during an AP reboot. The orchestrator closes that session when WiFi drops.
- **The setup portal must time out.** WiFiManager switches the WiFi station
  off when its portal starts without a connection, and `WiFi.reconnect()`
  cannot switch it back on. With no timeout, a gateway that booted during a
  network outage could stay offline until power-cycled. While the portal is open
  WiFi recovery is paused; after it closes, recovery backs off from 10 s to
  60 s, makes every third attempt `IWifiRadio::hardReset()`, and requests a
  restart after 10 minutes offline.
- **A radio fault must not stop the gateway.** `setup()` used to spin in
  `while (1)` when `LoRa.begin()` failed, starving the watchdog into a boot
  loop before WiFi, MQTT or OTA came up. `serviceRadio()` now retries every
  `kRadioInitRetryMs` (30 s) from `loop()` and `radio_ok` in the status
  shows the state.
- **Boot-time WiFi connect must finish inside the watchdog.** WiFiManager's
  default connect timeout falls back to 60 s; it is set to 15 s.

## Logging

Serial output goes through `LOGF(level, ...)` in `main.cpp`, filtered by
`LOG_LEVEL` (`include/log_level.h`): 0 silent (Serial never started), 1
errors, 2 status, 3 every forwarded packet and WiFiManager debug output
(the default; `wm.setDebugOutput()` follows it). Use `LOGF`, not
`Serial` directly.

## When a node does not show up in Home Assistant

Check in this order:

1. `http://<gateway-ip>/devices`: is the node pending or approved? Pending
   nodes publish nothing.
2. `<base>/gateway/state`: does `packets_rx` rise when the node transmits? If
   not, the radio is not receiving it.
3. `<base>/<node id>`: is there a reading? If `packets_rx` rises and there is
   none, the packet was deduplicated, or failed to parse and went to `<base>`.
4. `<base>/gateway/status`: is it `online`?
5. `homeassistant/sensor/lora_<slug>_*/config`: are the discovery configs
   there, and does `stat_t` match the state topic?

## Known gaps

- `removeNode()` does not clear the node's retained discovery configs, so the
  device stays in Home Assistant.
- Nothing is sent from the gateway to a node. `gatewayCommandTopic()` reserves
  the topic shape for it.
