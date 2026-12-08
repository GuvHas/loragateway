#pragma once

// GatewayOrchestrator ties the Phase 1 pure functions (payload_parser.h)
// to the Phase 2 HAL interfaces (hal.h): it is the one place that knows
// "a LoRa packet came in, what do we do about it", and is driven entirely
// through interfaces so it can be unit tested natively with fakes (see
// test/test_orchestrator). It never touches Arduino, LoRa, PubSubClient,
// Preferences, WiFi, or a display directly.

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "hal.h"
#include "payload_parser.h"

namespace gateway {

struct QueuedMessage {
    std::string topic;
    std::string payload;
    bool retain = false;
    // Non-empty when this message is one of a node's auto-discovery configs;
    // used to track discovery completion (see pendingDiscoveryCount_) so a
    // node is only marked discovered once every one of its discovery
    // messages has actually reached MQTT, not merely been enqueued.
    std::string discoveryNodeId;
};

// Publishes every message retained, in order, stopping at the first failed
// write. Returns true only if all of them went out. Replaying a partial batch
// is safe for discovery configs: their topics and unique ids are stable.
bool publishAllRetained(IMqttClient& mqtt, const std::vector<MqttMessage>& messages);

class GatewayOrchestrator {
public:
    // Bound on the store-and-forward queue used while MQTT is unreachable.
    // Beyond this, the oldest queued message is dropped to make room for
    // the newest one (see enqueueOrPublish()), and droppedMessageCount()
    // increments. 40 holds two nodes first seen during a broker outage
    // (kNodeDiscoveryEntityCount configs plus the reading each, 34) with
    // some room; each queued discovery config is under 1 KB of heap.
    static constexpr size_t kMaxQueuedMessages = 40;

    // Bound on how many LoRa packets a single tick() will drain from the HAL
    // (see ingestLoRaPacket()). The LoRa link is unauthenticated (a node id
    // is treated as attacker-controlled elsewhere in this codebase, e.g.
    // sanitizeMqttTopicSegment()), and the HAL's own producer (an ISR on the
    // ESP32 build) can keep refilling its buffer for as long as packets keep
    // arriving -- so draining "until the buffer reports empty" has no
    // guaranteed termination if arrivals keep pace with draining. This fixed
    // budget guarantees tick() always returns in bounded time regardless of
    // concurrent arrivals, so WiFi/OTA housekeeping and the watchdog reset
    // (both once per outer loop() iteration) are never starved.
    static constexpr size_t kMaxPacketsPerTick = 20;

    // v2 session ids remembered per node besides the current one. A packet
    // from any of them is a late or replayed packet from an earlier power
    // cycle and is dropped.
    static constexpr size_t kRetiredSessions = 4;

    // Bound on unapproved node ids held for the /devices page. Ids beyond it
    // are ignored until one is approved or the gateway restarts, so a stream
    // of unknown ids (misconfigured nodes, bit errors that pass CRC) cannot
    // grow RAM without limit.
    static constexpr size_t kMaxPendingNodes = 32;

    static constexpr unsigned long kDefaultMqttReconnectBackoffMs = 5000;
    static constexpr unsigned long kDefaultWifiReconnectBackoffMs = 10000;

    // WiFi recovery escalation (see attemptWifiReconnect()). The backoff
    // starts at wifiReconnectBackoffMs and doubles per failed attempt up to
    // this cap, so a connect still waiting on DHCP from a router that is
    // itself rebooting isn't torn down every 10 s.
    static constexpr unsigned long kMaxWifiReconnectBackoffMs = 60000;
    // Every Nth attempt in one outage is IWifiRadio::hardReset() rather than
    // reconnect().
    static constexpr int kWifiHardResetEveryNAttempts = 3;
    // Last resort: request a reboot after WiFi has been down this long.
    static constexpr unsigned long kWifiOfflineRestartMs = 10UL * 60UL * 1000UL;

    // Invoked with (topic, payload) whenever a LoRa packet is successfully
    // parsed and routed to an approved node, regardless of whether MQTT is
    // currently reachable. A plain function pointer, like IDisplay's
    // ActivityCallback in hal_esp32.h, so the orchestrator stays free of any
    // Serial/logging dependency; main.cpp wires this to Serial.println() so
    // the full JSON payload is still visible over USB even though the OLED
    // (see buildForwardedSummary() in orchestrator.cpp) only shows a short,
    // human-readable summary.
    using PacketLogCallback = void (*)(const std::string& topic, const std::string& payload);

    GatewayOrchestrator(IWifiRadio& wifi, ILoRaReceiver& loRa, IMqttClient& mqtt, INodeStore& store,
                        IDisplay& display, IClock& clock, std::string deviceName,
                        std::string baseTopic,
                        unsigned long mqttReconnectBackoffMs = kDefaultMqttReconnectBackoffMs,
                        unsigned long wifiReconnectBackoffMs = kDefaultWifiReconnectBackoffMs,
                        PacketLogCallback onPacketForwarded = nullptr);

    // Loads the persisted allowlist from `store`. Call once during setup,
    // after the store itself is ready to be read from.
    void begin();

    // Drives one iteration: WiFi connection housekeeping (reconnect with
    // backoff when down), MQTT connection housekeeping (loop()/reconnect,
    // only attempted while WiFi is up), and LoRa packet ingestion (always,
    // so packets are captured — and queued — even while fully offline).
    void tick();

    // True only when both WiFi and MQTT are up. PubSubClient keeps reporting
    // connected() over a dead socket after WiFi drops, so the MQTT state
    // alone is not enough to decide whether publishing is safe.
    bool online() { return wifi_.connected() && mqtt_.connected(); }

    // Pauses WiFi recovery (reconnects, resets and the offline restart)
    // while WiFiManager's setup portal is open: the radio then belongs to
    // the person configuring it. Re-enabling restarts the offline timer.
    void setWifiRecoveryEnabled(bool enabled);

    // WiFi reconnect attempts (plain and hard reset) since boot.
    unsigned long wifiReconnectAttempts() const { return wifiReconnectAttemptsTotal_; }

    // True once after Home Assistant announces it (re)started ("online" on
    // homeassistant/status). Node discovery is already reset by then;
    // main.cpp uses this to resend the gateway's own discovery.
    bool takeHomeAssistantRestart();

    void setIdentity(const std::string& deviceName, const std::string& baseTopic);
    void clearDiscoveredNodes();

    // Returns true if the allowlist actually changed.
    bool approveNode(const std::string& id);
    bool removeNode(const std::string& id);

    // Sets the friendly name Home Assistant shows for an approved node (see
    // buildAutoDiscoveryMessages()'s displayName); an empty name goes back
    // to the node id. The name is cleaned with sanitizeNodeName(), persisted,
    // and the node's discovery is republished if it was already discovered.
    // Returns true if the stored name changed; false for an unknown id.
    bool setNodeName(const std::string& id, const std::string& name);

    // The node's friendly name, or "" if none is set.
    std::string nodeName(const std::string& id) const;

    const AllowList& allowList() const { return allowList_; }
    std::vector<std::string> pendingNodeIds() const;

    // For the /devices page (review O7): when an approved node was last
    // heard and that packet's link quality. Empty until the node's first
    // fresh packet since the gateway started (or since it was re-approved).
    // The id matches case-insensitively.
    struct NodeLinkSummary {
        unsigned long msSinceLastRx = 0;
        int rssi = 0;
        float snr = 0.0f;
        std::optional<float> lossPct;
        bool online = false;
    };
    std::optional<NodeLinkSummary> nodeLinkSummary(const std::string& id) const;

    unsigned long packetsReceived() const { return packetsReceived_; }
    size_t queuedMessageCount() const { return outboundQueue_.size(); }
    const std::deque<QueuedMessage>& pendingQueue() const { return outboundQueue_; }

    // Messages permanently discarded because the store-and-forward queue
    // was already at kMaxQueuedMessages when a new one needed to be queued.
    unsigned long droppedMessageCount() const { return droppedMessages_; }

    // True once a valid restart command has arrived on this gateway's
    // restart command topic (see gatewayCommandTopic() and
    // buildGatewayCommandDiscoveryMessages()'s restart button). The
    // orchestrator only sets the flag -- actually restarting the hardware is
    // main.cpp's job (ESP.restart()), since that's not something a
    // hardware-free, natively-tested class should do itself.
    bool restartRequested() const { return restartRequested_; }

    // Why restartRequested() is set, for the display and serial log.
    const std::string& restartReason() const { return restartReason_; }

private:
    void handleWifiDown();
    void attemptWifiReconnect();
    void requestRestart(const std::string& reason);
    // True when this call connected (and so already sent availability).
    bool attemptMqttReconnect();
    bool subscribeToCommands();
    void flushQueue();
    void ingestLoRaPacket();
    void ingestOnePacket(const RawPacket& packet);
    void enqueueOrPublish(const MqttMessage& msg, bool retain, const std::string& discoveryNodeId = "");
    void onMessagePublished(const std::string& discoveryNodeId);
    void onMessageDropped(const std::string& discoveryNodeId);
    // Publishes the node's full discovery set with its current sw version
    // and friendly name.
    void publishNodeDiscovery(const std::string& nodeId);
    // Per-node availability (see NodePresence below).
    // orderSeq is the packet's position in its session: seq for v1, and for
    // v2 seq unwrapped past 24 bits.
    void notePresence(const SensorReading& reading, bool sameSession, uint32_t orderSeq);
    void checkNodeAvailability();
    void markExpiredNodes();
    void setNodeAvailability(const std::string& nodeId, bool online);
    void sendNodeAvailability();
    // Publishes the gateway's retained "online" (its last will is "offline")
    // once per MQTT connection, after the nodes' availability.
    void sendGatewayOnline();
    bool gatewayOnlinePending_ = false;
    // Republishes discovery for an already-discovered node now, or after
    // its in-flight batch completes (see pendingRediscovery_). A node not
    // yet discovered picks up the change on its first discovery anyway.
    void requestRediscovery(const std::string& nodeId);
    GatewayIdentity identity() const;

    IWifiRadio& wifi_;
    ILoRaReceiver& loRa_;
    IMqttClient& mqtt_;
    INodeStore& store_;
    IDisplay& display_;
    IClock& clock_;

    std::string deviceName_;
    std::string baseTopic_;
    unsigned long mqttReconnectBackoffMs_;
    unsigned long wifiReconnectBackoffMs_;
    PacketLogCallback onPacketForwarded_;

    AllowList allowList_;
    std::set<std::string> pendingNodes_;
    // Last "sw" reported by each pending node. RAM only: it is persisted to
    // swVersionByNode_ when the node is approved, so an unapproved id never
    // causes a flash write.
    std::map<std::string, std::string> pendingVersions_;
    std::set<std::string> discoveredNodes_;
    // Node id -> number of its discovery messages not yet confirmed
    // published. Absent from both this map and discoveredNodes_ means
    // discovery has never been attempted (or was abandoned after an
    // eviction) and should be retried on the node's next packet.
    std::map<std::string, size_t> pendingDiscoveryCount_;

    // (bootCount, seq) of the highest reading actually accepted per node, so
    // a retransmission (there's no ack protocol, so a node can't tell
    // whether its last packet got through) can be dropped instead of
    // re-published/re-logged/re-displayed. See ingestLoRaPacket().
    struct LastSeen {
        uint32_t bootCount = 0;
        uint32_t seq = 0;
    };
    std::map<std::string, LastSeen> lastSeenByNode_;

    // v2 nodes (packets with a session id), keyed like lastSeenByNode_.
    // Kept apart from the v1 watermark: once a node has sent a session id,
    // its v1 packets are stale and dropped, until removeNode() clears this
    // (the deliberate downgrade path for a node reflashed to v1). Within a
    // session, order comes from seq alone (24-bit, wrapping); only a new
    // session resets it and the loss window. RAM only: after a gateway
    // restart the first session seen is a baseline, not a change.
    struct SessionState {
        uint32_t current = 0;
        std::deque<uint32_t> retired;  // newest first, at most kRetiredSessions
        uint32_t lastSeq = 0;          // raw 24-bit seq of the last accepted packet
        uint32_t orderSeq = 0;         // seq unwrapped within the session
        uint32_t changes = 0;          // "Observed Session Changes"
    };
    std::map<std::string, SessionState> sessionByNode_;

    // Node id -> sliding window of the node's last PacketLossWindow::kWindow
    // expected seq numbers, for the "loss" field of its state message.
    // Updated alongside lastSeenByNode_ and restarted whenever that
    // watermark restarts (first sighting, new boot session), because seq
    // restarts with the node's power cycle. RAM only.
    std::map<std::string, PacketLossWindow> lossByNode_;

    // Approved node id, lowercased (the allowlist matches ids
    // case-insensitively and the availability topic is lowercased) -> when
    // the gateway last received a fresh (not
    // duplicate) LoRa packet from it, which is all its availability is based
    // on: MQTT reconnects and queued messages never refresh it. The report
    // interval is learned per seq from two packets of one session, so a lost
    // packet in between does not stretch it. Nodes on the allowlist start
    // with lastRxMs = begin() time and an unknown interval, so one that is
    // never heard after a gateway restart still goes offline. RAM only.
    enum class Availability { Unknown, Online, Offline };
    struct NodePresence {
        unsigned long lastRxMs = 0;
        uint32_t lastSeq = 0;
        bool hasSeq = false;
        unsigned long intervalMs = 0;  // 0 = not known yet
        bool lowBattery = false;
        // Link quality of the last fresh packet, for nodeLinkSummary().
        bool heard = false;
        int lastRssi = 0;
        float lastSnr = 0.0f;

        // The node's own longest gap, from TLV 0x02 on its latest packet
        // (send-on-change nodes); 0 when that packet had none. Wins over
        // the learned interval, which such a node's irregular sends would
        // make too short.
        unsigned long announcedIntervalMs = 0;
        Availability state = Availability::Unknown;
        // Not yet delivered to MQTT. Availability is state, not an event, so
        // it is not put in the store-and-forward queue (where it would take
        // room from readings): the current value is sent once online, after
        // the queue, and again after every reconnect.
        bool needsSend = false;
    };
    std::map<std::string, NodePresence> presenceByNode_;
    // The interval the offline timeout is based on: announced, else learned.
    static unsigned long effectiveIntervalMs(const NodePresence& p);

    // Node id -> last "sw" value that node actually reported (see
    // SensorReading::swVersion). A node only sends "sw" on its cold-boot
    // packet to avoid wasting airtime/battery, so most packets carry no "sw"
    // at all -- that must leave whatever's here untouched, not erase it.
    // Absent from this map means "never reported", which discovery renders
    // as an explicit JSON null (see buildAutoDiscoveryMessages()). Persisted
    // via store_.save/loadNodeVersionsCsv() (Codex review on PR #23): purely
    // in-memory, a gateway restart would forget every version it had learned
    // and republish null for any node not due for another cold boot anytime
    // soon.
    std::map<std::string, std::string> swVersionByNode_;

    // Node id -> last health reported in a frame extension block (reset
    // reason, fault counters). Nodes send it only now and then, so packets
    // without it keep these. RAM only: unknown (null) after a gateway
    // restart until the node's next report. Cleared by removeNode().
    struct NodeHealth {
        std::optional<int> resetReason;
        std::optional<NodeFaultCounters> faults;
    };
    std::map<std::string, NodeHealth> healthByNode_;

    // Node id -> friendly name set on the /devices page. Persisted via
    // store_.save/loadNodeNamesCsv(). Absent means "use the node id".
    std::map<std::string, std::string> nameByNode_;

    // Node ids whose known "sw" changed while their previous discovery batch
    // was still draining out of pendingDiscoveryCount_/outboundQueue_ (see
    // ingestOnePacket()). Republishing immediately would desync that count
    // from messages already in flight from the old batch, so the fresh
    // republish is deferred until onMessagePublished() sees that batch
    // actually finish -- without this, a version that changes again before
    // the first batch completes would be silently and permanently lost,
    // since a later packet reporting the same already-stored value never
    // looks "changed" again (Codex review on PR #23).
    std::set<std::string> pendingRediscovery_;

    std::deque<QueuedMessage> outboundQueue_;

    unsigned long packetsReceived_ = 0;
    unsigned long droppedMessages_ = 0;

    bool hasAttemptedMqttReconnect_ = false;
    unsigned long lastMqttReconnectAttemptMs_ = 0;

    bool hasAttemptedWifiReconnect_ = false;
    unsigned long lastWifiReconnectAttemptMs_ = 0;
    // Attempts in the current outage; drives the backoff and the hard reset.
    int wifiAttemptsThisOutage_ = 0;
    unsigned long currentWifiBackoffMs_ = 0;
    // Set when an outage is first seen; cleared when WiFi returns.
    bool wifiOutageActive_ = false;
    unsigned long wifiOutageStartMs_ = 0;
    bool wifiRecoveryEnabled_ = true;
    unsigned long wifiReconnectAttemptsTotal_ = 0;

    bool homeAssistantRestarted_ = false;
    bool haStatusSubscribed_ = false;
    // Subscribed to our own <base>/gateway/status (see subscribeToCommands()).
    bool gatewayStatusSubscribed_ = false;

    bool restartRequested_ = false;
    std::string restartReason_;
    // Whether subscribeToCommands() has succeeded since the last connect();
    // reset to false on disconnect and retried every tick() while connected
    // until it succeeds (see tick()).
    bool commandsSubscribed_ = false;
};

} // namespace gateway
