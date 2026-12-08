#pragma once

// Pure, hardware-free logic for the LoRa gateway: sensor payload parsing,
// the node allowlist, routing decisions, and the MQTT/HTML string
// sanitizers that close the topic-injection and stored-XSS gaps in the
// original inline implementation. No Arduino.h, no Arduino String, no
// direct calls into LoRa/PubSubClient/WiFi/Preferences/display — everything
// here is safe to compile and unit test off-target (see [env:native] in
// platformio.ini).

#include <cstdint>
#include <cstddef>
#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace gateway {

// ---------------------------------------------------------------------
// Sensor error code
// ---------------------------------------------------------------------

enum class SensorError {
    None,
    Dht,
    Unknown, // any non-empty value the parser doesn't recognize yet
};

SensorError parseSensorError(const std::string& raw);
std::string sensorErrorToString(SensorError err);

// ---------------------------------------------------------------------
// Parsed sensor reading
// ---------------------------------------------------------------------

// Node fault counters from the frame extension block (TLV 0x03). The node
// keeps them in RTC_NOINIT memory, so they survive watchdog resets and
// brownouts and start over only on a power loss. Each saturates at 255.
struct NodeFaultCounters {
    uint8_t watchdogResets = 0;     // task/interrupt watchdog and panic resets
    uint8_t brownouts = 0;
    uint8_t radioInitFailures = 0;  // wakes whose LoRa.begin() failed (nothing sent)
};

struct SensorReading {
    std::string id; // sanitized: safe to use as an MQTT topic segment
    std::optional<float> temperatureC;
    std::optional<float> humidityPct;
    std::optional<float> batteryVoltage;
    uint32_t bootCount = 0;
    uint32_t seq = 0;
    // False when the payload omitted "seq" entirely (bootCount/seq then just
    // default to 0, indistinguishable from a real seq-0 reading). Consumers
    // that key behavior off seq -- e.g. GatewayOrchestrator's retransmission
    // dedup -- must check this first, or a node that never sends "seq" would
    // look identical on every packet and get treated as an endless duplicate
    // after its first reading.
    bool hasSeq = false;
    bool lowBattery = false;
    SensorError err = SensorError::None;
    std::string rawErr = "none"; // preserved verbatim for forward-compat forwarding
    // Present only on a node's cold-boot packet (bootCount == 0 on the node's
    // own counter): battery-powered nodes have no OTA path, so re-sending a
    // static version string on every single transmission would waste airtime
    // and battery for no benefit -- the firmware can't have changed between
    // two packets from an already-running node. GatewayOrchestrator persists
    // whatever value last arrived here (see swVersionByNode_) and only acts
    // when it actually changes, so an absent "sw" on every later packet is
    // "nothing new to report", not "clear what you had".
    std::optional<std::string> swVersion;
    // v2 binary frames (flag bit 3): a non-zero id the node draws once per
    // cold boot and keeps through deep sleep. A new id means the node lost
    // power, whatever its counters say. Absent on v1 frames and JSON.
    std::optional<uint32_t> sessionId;
    // Frame extension block (flag bit 4), each present only when the frame
    // carried that entry:
    // esp_reset_reason_t of the node's last reset (TLV 0x01).
    std::optional<uint8_t> resetReason;
    // Longest gap in minutes until the node's next packet (TLV 0x02), sent
    // by nodes that skip unchanged readings (loratemp SEND_ON_CHANGE).
    std::optional<uint8_t> maxIntervalMin;
    std::optional<NodeFaultCounters> faults;  // TLV 0x03
};

enum class ParseError {
    None,
    InvalidJson,   // deserializeJson failed (malformed / truncated / empty)
    NotAnObject,   // valid JSON but not a top-level object
    MissingId,     // "id" key absent
    EmptyId,       // "id" present but blank, or blank after sanitization
    WrongType,     // a known field had a JSON type that doesn't fit its contract
    BadFrame,      // binary frame whose length doesn't match its own header
};

struct ParseResult {
    ParseError error = ParseError::None;
    SensorReading reading;

    bool ok() const { return error == ParseError::None; }
};

// Strictly validates types: t/h/v must be numeric or JSON null (never a
// string/bool/object); boot/seq must be non-negative integers; lb must be
// 0/1 or a JSON bool; err must be a string. Any mismatch is reported as
// ParseError::WrongType rather than silently coerced.
ParseResult parseSensorPayload(const char* json, size_t length);
ParseResult parseSensorPayload(const std::string& json);

// First byte of a version-1 binary sensor frame. Never '{', so one byte
// tells the two formats apart.
constexpr uint8_t kBinaryFrameV1Magic = 0xC1;

// Decodes a version-1 binary sensor frame (layout in CLAUDE.md, "Binary
// frame v1") into the same SensorReading the JSON parser produces, so
// everything downstream -- dedup, discovery, the MQTT state message -- is
// identical for both formats. The frame's length must match its header
// exactly (ParseError::BadFrame otherwise). Reserved flag bits are ignored.
ParseResult parseBinarySensorFrame(const uint8_t* data, size_t length);

// Entry point for a received LoRa packet: a binary frame if the first byte
// is kBinaryFrameV1Magic, otherwise the JSON payload. Nodes migrate one at a
// time, so both formats are accepted indefinitely.
ParseResult parseSensorPacket(const std::string& raw);

// What to publish on the base topic for a packet that failed to parse: the
// raw bytes for a JSON-looking packet (as before), lowercase hex for a
// binary frame, whose NUL and non-printable bytes an MQTT client would cut
// short or garble.
std::string unparsedPacketPayload(const std::string& raw);

// ---------------------------------------------------------------------
// String sanitizers (close the topic-injection / stored-XSS gaps)
// ---------------------------------------------------------------------

// Restricts a raw, attacker-controlled node id (from an unauthenticated LoRa
// packet) to a safe MQTT topic segment: strips '/', '+', '#', NUL and other
// control characters, trims whitespace, and caps the length. The result is
// safe to splice into an MQTT topic string.
std::string sanitizeMqttTopicSegment(const std::string& raw, size_t maxLen = 40);

// Escapes '&', '<', '>', '"' and '\'' for safe embedding in HTML text/attribute
// context. Used as defense-in-depth wherever a node id is rendered on the
// device-management web page, even though ids are already topic-sanitized.
std::string htmlEscape(const std::string& raw);

// Percent-encodes a string for safe use as a URL query-parameter value
// (RFC 3986 unreserved characters pass through unescaped; everything else
// becomes %XX). Needed in addition to htmlEscape() wherever a node id is
// placed inside an href's query string: HTML-entity-encoding alone (e.g.
// "&" -> "&amp;") is decoded back to "&" by the browser before the URL is
// parsed, so a raw "&" in a node id would still split the query string and
// let /approve or /remove act on the wrong id.
std::string urlEncodeComponent(const std::string& raw);

// Whether a state-changing /devices request may proceed: true when the
// browser sent no Origin header (curl, older browsers; these actions are
// POST only, so plain links and <img> tags cannot trigger them anyway), or
// when Origin is this gateway's own http(s)://<Host>, compared
// case-insensitively. A cross-site form POST carries the other site's
// Origin (or "null") and is refused.
bool isSameOriginRequest(const std::string& origin, const std::string& host);

// Restricts a string to the character set Home Assistant's MQTT discovery
// topic requires for its node_id/object_id segments: [a-z0-9_-] (lowercased
// first). This is *stricter* than sanitizeMqttTopicSegment(), which only
// guards against characters MQTT itself disallows ('/', '+', '#') — a
// perfectly valid MQTT topic character like '~' or '.' is still illegal in
// an HA discovery topic and gets silently rejected by HA (logged, not
// errored back to the gateway) if it isn't also stripped here. Disallowed
// characters are replaced with '_'; if any substitution happened, an 8-hex-
// character hash of the original bytes is appended so that two different
// ids which would otherwise collapse to the same slug (e.g. "a.b" and
// "a~b", or a malformed id colliding with an already-legal "a_b") stay
// distinguishable instead of one silently overwriting the other's discovery
// config/uniq_id/device-id in Home Assistant. An already-clean id is
// returned unchanged (no hash suffix), so existing HA entities for
// well-formed node names are unaffected. Used only for the discovery topic/
// uniq_id/device id — NOT for the sensor's actual state topic, which has no
// such restriction and must keep matching decideRoute()'s topic exactly.
std::string haSafeSlug(const std::string& raw);

// Longest friendly node name, in bytes, that sanitizeNodeName() keeps.
constexpr size_t kMaxNodeNameLength = 32;

// Cleans a friendly node name typed on the /devices page: drops control
// characters and the ',' and '=' that the gateway's own CSV persistence
// uses as separators, trims surrounding spaces, and cuts the result to
// kMaxNodeNameLength bytes without splitting a UTF-8 character. An empty
// result means "no name": the node id is used instead.
std::string sanitizeNodeName(const std::string& raw);

// ---------------------------------------------------------------------
// Allowlist (replaces the inline CSV string scanning in main.cpp)
// ---------------------------------------------------------------------

class AllowList {
public:
    AllowList() = default;
    explicit AllowList(const std::string& csv);

    bool isAllowed(const std::string& id) const;

    // Returns true if the allowlist actually changed.
    bool approve(const std::string& id);
    bool remove(const std::string& id);

    std::string toCsv() const;
    const std::vector<std::string>& entries() const { return entries_; }

private:
    std::vector<std::string> entries_;
};

// ---------------------------------------------------------------------
// Routing decision
// ---------------------------------------------------------------------

enum class RouteDecision {
    Pending,  // unknown node: not yet approved, should not be published
    Approved, // known node: safe to publish to `topic`
};

struct RoutingResult {
    RouteDecision decision = RouteDecision::Pending;
    std::string topic; // "<baseTopic>/<sanitized-lowercase-id>", set when Approved
};

// `nodeId` must already be sanitized (SensorReading::id is).
RoutingResult decideRoute(const std::string& nodeId,
                           const std::string& baseTopic,
                           const AllowList& allowList);

// ---------------------------------------------------------------------
// Outbound MQTT message builders
// ---------------------------------------------------------------------
// These build (topic, payload) pairs only; nothing here touches a network
// client. The caller (main.cpp / the Phase 2 orchestrator) is responsible
// for actually publishing.

struct MqttMessage {
    std::string topic;
    std::string payload;
};

struct GatewayIdentity {
    std::string deviceName; // human-readable, e.g. "LoRaGateway"
    std::string baseTopic;  // e.g. "lora/incoming"
};

struct GatewayStats {
    unsigned long uptimeSeconds = 0;
    uint32_t freeHeapBytes = 0;
    // Lowest free heap since boot (ESP.getMinFreeHeap()): a steadier leak
    // signal than the current free heap.
    uint32_t minFreeHeapBytes = 0;
    int32_t wifiRssi = 0;
    unsigned long packetsReceived = 0;
    std::string ipAddress;
    bool onlyKnownNodes = false;
    // Store-and-forward queue health (GatewayOrchestrator, Phase 2): how many
    // messages are currently held because MQTT was unreachable, and how many
    // have been permanently dropped because the queue filled up while still
    // offline (see GatewayOrchestrator::kMaxQueuedMessages).
    uint32_t queueDepth = 0;
    unsigned long packetsDropped = 0;
    // WiFi recovery diagnostics: reconnect attempts since boot (see
    // GatewayOrchestrator::wifiReconnectAttempts()) and the ESP-IDF reason
    // code of the most recent station disconnect (0 = none yet), so the
    // cause of the next drop-out is visible in Home Assistant afterwards.
    unsigned long wifiReconnects = 0;
    int wifiDisconnectReason = 0;
    // False while LoRa.begin() keeps failing (see radioInitDue()).
    bool radioReady = false;
    // LoRa packets lost because the receive ring was full when the radio
    // interrupt fired (Esp32LoRaReceiver::droppedByIsr()), separate from
    // packetsDropped (MQTT queue evictions).
    unsigned long rxRingDrops = 0;
    // Packets the radio received with a bad payload CRC (interference,
    // collisions, a node at the edge of range), counted by the receive task
    // from RegIrqFlags (Esp32LoRaReceiver::crcErrors()).
    unsigned long rxCrcErrors = 0;
    // esp_reset_reason_t of the current boot (e.g. 1 power-on, 6 task
    // watchdog, 9 brownout).
    int resetReason = 0;
};

// Size of each text field in the config portal and its Preferences copy
// (MQTT server, user, password, base topic, device name), NUL included.
// It was 40, which cut longer MQTT passwords and hostnames silently.
constexpr size_t kConfigFieldLength = 64;

// Name for an esp_reset_reason_t value ("power_on", "task_watchdog",
// "brownout", ...), "unknown" for anything else. Published as
// `reset_cause` next to the numeric `reset_reason`.
const char* resetReasonName(int reason);

// How often main.cpp retries a failed LoRa.begin() from loop(). Failing
// once must not stop setup(): WiFi, MQTT and OTA stay up for diagnosis.
constexpr uint32_t kRadioInitRetryMs = 30000;

// Whether main.cpp should (re)try radio init now. `attempted` is false
// before the first try; `lastAttemptMs`/`nowMs` are millis() values, so the
// unsigned subtraction survives the 49.7-day wrap.
bool radioInitDue(bool ready, bool attempted, uint32_t lastAttemptMs, uint32_t nowMs);

// The gateway status (<base>/gateway/state) goes out every
// kStatusPublishIntervalMs, and also soon after a LoRa packet so HA's
// "Packets Received" and friends follow the radio: when a packet arrived
// since the last publish (`rxSincePublish`), it is due once
// kStatusAfterRxMinGapMs have passed. A burst of packets therefore costs at
// most one status per gap. millis() values; survives the 49.7-day wrap.
constexpr uint32_t kStatusPublishIntervalMs = 60000;
constexpr uint32_t kStatusAfterRxMinGapMs = 5000;
bool statusPublishDue(uint32_t lastPublishMs, uint32_t nowMs, bool rxSincePublish);

// The gateway's own firmware version, embedded as "sw" in its HA discovery
// device block (see buildGatewayDiscoveryMessages() and
// buildGatewayCommandDiscoveryMessages() in payload_parser.cpp), is the
// GATEWAY_FW_VERSION preprocessor macro -- the current git short hash,
// injected at build time by scripts/inject_git_version.py (see
// platformio.ini), not a hand-maintained constant here. Per-node discovery
// deliberately has no "sw" field at all: a sensor node's own firmware
// version isn't part of the payload contract, and stamping the gateway's
// version there instead was actively misleading (two nodes running
// different firmware would both show the gateway's version).

// Payload the gateway's restart button (buildGatewayCommandDiscoveryMessages)
// publishes on press, and the only payload GatewayOrchestrator's restart
// command handler acts on -- kept as one shared constant so the discovery
// message and the handler can't silently drift apart.
constexpr const char* kRestartCommandPayload = "PRESS";

std::string availabilityTopic(const std::string& baseTopic);

// Charge in percent (0 to 100, rounded) for a single-cell LiPo at
// `volts`, by linear interpolation on a typical resting-voltage curve
// (4.20 V full, 3.27 V empty). An estimate: voltage under load and cell
// age shift it by a few percent. Published as "bat_pct" (review O5).
int lipoBatteryPercent(float volts);

// Per-node availability topic, "<baseTopic>/<lowercased id>/availability":
// retained "online" or "offline", published by the gateway from when it last
// received a fresh LoRa packet from the node (see GatewayOrchestrator).
std::string nodeAvailabilityTopic(const std::string& baseTopic, const std::string& nodeId);

// loratemp's CRITICAL_SLEEP_MINUTES: below its critical battery voltage a
// node sleeps this long between reports.
constexpr unsigned long kNodeCriticalSleepMs = 60UL * 60UL * 1000UL;

// How long a node may stay silent before the gateway reports it offline.
// With a known report interval: 3 missed reports plus 2 min. With none known
// yet (intervalMs 0), or while the node reports low battery (it may switch
// to its critical sleep at any wake), at least 2 critical sleeps plus 5 min.
unsigned long nodeOfflineAfterMs(unsigned long intervalMs, bool lowBattery);

// Command topic for a named gateway command, e.g.
// gatewayCommandTopic("lora/incoming", "restart") ->
// "lora/incoming/gateway/command/restart". Mirrors the existing
// "<baseTopic>/gateway/state" and availabilityTopic()'s "<baseTopic>/gateway/
// status" conventions. Intended for more than just restart: any future
// gateway-directed command (and eventually per-node LoRa downlinks) can use
// the same "<baseTopic>/gateway/command/<name>" shape.
std::string gatewayCommandTopic(const std::string& baseTopic, const std::string& commandName);

// How well one packet arrived: RSSI and SNR as the radio measured them,
// and the node's recent packet loss (see PacketLossWindow). Unknown SNR or
// loss is published as JSON null.
struct LinkQuality {
    int rssi = 0;
    std::optional<float> snr;
    std::optional<float> lossPct;
    // Session changes observed for a v2 node since this gateway started
    // ("sess_chg"); empty (null) for nodes that never sent a session id.
    std::optional<uint32_t> sessionChanges;
    // Last node health reported in a frame extension block (see
    // SensorReading); kept by the gateway between reports, null until then.
    std::optional<int> resetReason;
    std::optional<NodeFaultCounters> faults;
};

// Packet loss for one node over its last kWindow expected packets, from
// gaps in "seq". Only accepted (non-duplicate) packets are recorded, and the
// window is reset whenever the dedup watermark resets (a new boot session,
// where seq starts over).
class PacketLossWindow {
public:
    static constexpr size_t kWindow = 100;

    void reset();
    void received(uint32_t seq);
    // Lost / expected * 100, rounded to one decimal; empty when nothing has
    // been recorded since the last reset.
    std::optional<float> lossPercent() const;

private:
    std::deque<bool> slots_;  // true = received, false = missing
    bool hasLast_ = false;
    uint32_t lastSeq_ = 0;
};

// State message for a single sensor reading, published to
// "<baseTopic>/<sanitized-id>" (the RoutingResult::topic from decideRoute).
MqttMessage buildSensorStateMessage(const SensorReading& reading,
                                     const LinkQuality& link,
                                     const std::string& topic);

// Number of Home Assistant entities (discovery configs) per sensor node.
constexpr size_t kNodeDiscoveryEntityCount = 16;

// Home Assistant MQTT-discovery configs for one sensor node (temperature,
// humidity, battery voltage, signal, boot count, sequence, low-battery,
// error, SNR, packet loss), mirroring the entities the original sendAutoDiscovery() published.
// `swVersion` becomes the nested "dev" object's "sw" field when non-empty
// (the node's actual firmware version, as last reported on a cold-boot
// packet -- see SensorReading::swVersion and GatewayOrchestrator); an empty
// string (the default, and the only option before this node ever sends
// "sw") publishes an explicit JSON null instead of omitting the key, for the
// same HA device-registry-merge reason documented at buildEntityDiscovery()'s
// call site.
// `displayName`, when non-empty, replaces the node id as the device name and
// the entity-name prefix (a friendly name set on the /devices page). Topics,
// unique ids and the device id always stay on the node id, so renaming keeps
// the node's entities and history in Home Assistant.
std::vector<MqttMessage> buildAutoDiscoveryMessages(const std::string& nodeId,
                                                     const GatewayIdentity& gateway,
                                                     const std::string& swVersion = "",
                                                     const std::string& displayName = "");

// Home Assistant MQTT-discovery configs for the gateway's own diagnostic
// sensors (WiFi signal, free heap, packet count, store-and-forward queue
// depth, dropped-message count, uptime).
std::vector<MqttMessage> buildGatewayDiscoveryMessages(const GatewayIdentity& gateway);

// Home Assistant MQTT-discovery configs for the gateway's own command
// entities (currently just a "Restart" button, device_class: restart).
// Separate from buildGatewayDiscoveryMessages() because these are `button`
// (command-only, no state) entities rather than `sensor` ones -- a different
// HA discovery component, hence a different discovery topic shape.
std::vector<MqttMessage> buildGatewayCommandDiscoveryMessages(const GatewayIdentity& gateway);

// Gateway self-status state message published periodically.
MqttMessage buildGatewayStatusMessage(const GatewayIdentity& gateway, const GatewayStats& stats);

} // namespace gateway
