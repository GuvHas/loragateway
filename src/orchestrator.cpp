#include "orchestrator.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>

namespace gateway {

namespace {

// Mirrors decideRoute()'s own lowercasing of a sanitized node id into its
// state topic segment (payload_parser.cpp keeps its own toLower() private to
// that translation unit), so removeNode() can reconstruct a node's exact
// state topic without a RawPacket/decideRoute() call.
std::string toLowerAscii(const std::string& s) {
    std::string out = s;
    for (char& c : out) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return out;
}

const char* const kHomeAssistantStatusTopic = "homeassistant/status";

std::string formatOneDecimal(float value) {
    char buf[16];
    snprintf(buf, sizeof(buf), "%.1f", static_cast<double>(value));
    return std::string(buf);
}

std::string formatWholeNumber(float value) {
    // lround, like the MQTT state message, so 44.5 shows as 45 on both
    // (printf's "%.0f" would round half to even and show 44).
    return std::to_string(std::lround(value));
}

// Builds a short, human-readable summary of a forwarded reading for the
// OLED (3 short lines instead of the raw JSON payload, which either wraps
// illegibly across the screen or gets truncated to something meaningless --
// see Esp32Display::showLines()). The full JSON is still available via
// PacketLogCallback / MQTT for anyone who needs every field.
std::vector<std::string> buildForwardedSummary(const SensorReading& reading, const std::string& topic) {
    std::string tempStr = reading.temperatureC.has_value() ? formatOneDecimal(*reading.temperatureC) + "C" : "--";
    std::string humidityStr =
        reading.humidityPct.has_value() ? formatWholeNumber(*reading.humidityPct) + "%" : "--";
    std::string voltageStr =
        reading.batteryVoltage.has_value() ? formatOneDecimal(*reading.batteryVoltage) + "V" : "--";

    std::string line3 = "V: " + voltageStr;
    if (reading.lowBattery) line3 += " LOW";
    if (reading.err != SensorError::None) line3 += " ERR:" + reading.rawErr;

    return {
        "Fwd: " + topic,
        "T: " + tempStr + " H: " + humidityStr,
        line3,
    };
}

// Serializes/parses swVersionByNode_ for INodeStore::save/loadNodeVersionsCsv(),
// and nameByNode_ for save/loadNodeNamesCsv() (sanitizeNodeName() strips ','
// and '=' from names for this reason; see parseNodeNames()).
// "id=version" pairs joined by ',', mirroring AllowList's own CSV format and
// its same pragmatic assumption that neither a (sanitized) node id nor a git
// short hash contains '=' or ',' -- this is gateway-internal persistence, not
// something an attacker controls independently of what's already trusted
// elsewhere (a node id reaching this point has already passed
// sanitizeMqttTopicSegment()).
std::string serializeNodeVersions(const std::map<std::string, std::string>& versions) {
    std::string out;
    for (const auto& entry : versions) {
        if (!out.empty()) out += ",";
        out += entry.first + "=" + entry.second;
    }
    return out;
}

std::map<std::string, std::string> parseNodeVersions(const std::string& csv) {
    std::map<std::string, std::string> out;
    size_t start = 0;
    while (start <= csv.size()) {
        size_t comma = csv.find(',', start);
        if (comma == std::string::npos) comma = csv.size();
        std::string entry = csv.substr(start, comma - start);
        size_t eq = entry.find('=');
        if (eq != std::string::npos) {
            std::string id = entry.substr(0, eq);
            std::string version = entry.substr(eq + 1);
            if (!id.empty() && !version.empty()) out[id] = version;
        }
        start = comma + 1;
    }
    return out;
}

// Parses nameByNode_'s "id=name" CSV. Splits each entry at its *last* '=':
// sanitizeNodeName() never lets a name contain '=', but a node id may
// (sanitizeMqttTopicSegment() allows it), so splitting at the first '=' would
// file "sensor=1=Garage" under "sensor" after a restart.
std::map<std::string, std::string> parseNodeNames(const std::string& csv) {
    std::map<std::string, std::string> out;
    size_t start = 0;
    while (start <= csv.size()) {
        size_t comma = csv.find(',', start);
        if (comma == std::string::npos) comma = csv.size();
        std::string entry = csv.substr(start, comma - start);
        size_t eq = entry.rfind('=');
        if (eq != std::string::npos) {
            std::string id = entry.substr(0, eq);
            std::string name = entry.substr(eq + 1);
            if (!id.empty() && !name.empty()) out[id] = name;
        }
        start = comma + 1;
    }
    return out;
}

} // namespace

GatewayOrchestrator::GatewayOrchestrator(IWifiRadio& wifi, ILoRaReceiver& loRa, IMqttClient& mqtt,
                                          INodeStore& store, IDisplay& display, IClock& clock,
                                          std::string deviceName, std::string baseTopic,
                                          unsigned long mqttReconnectBackoffMs,
                                          unsigned long wifiReconnectBackoffMs,
                                          PacketLogCallback onPacketForwarded)
    : wifi_(wifi),
      loRa_(loRa),
      mqtt_(mqtt),
      store_(store),
      display_(display),
      clock_(clock),
      deviceName_(std::move(deviceName)),
      baseTopic_(std::move(baseTopic)),
      mqttReconnectBackoffMs_(mqttReconnectBackoffMs),
      wifiReconnectBackoffMs_(wifiReconnectBackoffMs),
      onPacketForwarded_(onPacketForwarded) {}

void GatewayOrchestrator::begin() {
    allowList_ = AllowList(store_.loadAllowListCsv());
    swVersionByNode_ = parseNodeVersions(store_.loadNodeVersionsCsv());
    // Firmware before 2026-12 persisted versions of nodes that were never
    // approved. Drop those once; afterwards only approved nodes are stored.
    bool pruned = false;
    for (auto it = swVersionByNode_.begin(); it != swVersionByNode_.end();) {
        if (!allowList_.isAllowed(it->first)) {
            it = swVersionByNode_.erase(it);
            pruned = true;
        } else {
            ++it;
        }
    }
    if (pruned) store_.saveNodeVersionsCsv(serializeNodeVersions(swVersionByNode_));
    nameByNode_ = parseNodeNames(store_.loadNodeNamesCsv());
    unsigned long now = clock_.millis();
    for (const auto& id : allowList_.entries()) {
        // The broker may still hold this node's retained "online" from before
        // the restart. Report it offline until a fresh packet arrives; that
        // goes out before the gateway's own "online" (attemptMqttReconnect()).
        NodePresence& p = presenceByNode_[toLowerAscii(id)];
        p.lastRxMs = now;
        p.state = Availability::Offline;
        p.needsSend = true;
    }
}

void GatewayOrchestrator::setIdentity(const std::string& deviceName, const std::string& baseTopic) {
    deviceName_ = deviceName;
    baseTopic_ = baseTopic;
}

void GatewayOrchestrator::clearDiscoveredNodes() {
    discoveredNodes_.clear();
    pendingDiscoveryCount_.clear();
    // Any batch pendingRediscovery_ was waiting on just got wiped above, so
    // the next packet from these nodes will already take the isFirstDiscovery
    // path in ingestOnePacket() with whatever's current in swVersionByNode_ --
    // leaving a stale entry here would only cause a harmless but wasteful
    // duplicate republish once that fresh batch completes.
    pendingRediscovery_.clear();
}

bool GatewayOrchestrator::approveNode(const std::string& id) {
    if (!allowList_.approve(id)) return false;
    store_.saveAllowListCsv(allowList_.toCsv());
    // The allowlist matches ids case-insensitively, so a node heard as
    // "Kitchen" may be approved as "kitchen". Release every pending spelling
    // of the id, and persist the version the node announced while pending
    // (often only on its first packets) under the packet's spelling, which
    // is what ingestion and discovery look it up by.
    const std::string approvedId = toLowerAscii(id);
    bool versionsChanged = false;
    for (auto it = pendingNodes_.begin(); it != pendingNodes_.end();) {
        if (toLowerAscii(*it) != approvedId) {
            ++it;
            continue;
        }
        auto version = pendingVersions_.find(*it);
        if (version != pendingVersions_.end()) {
            auto known = swVersionByNode_.find(*it);
            if (known == swVersionByNode_.end() || known->second != version->second) {
                swVersionByNode_[*it] = version->second;
                versionsChanged = true;
            }
            pendingVersions_.erase(version);
        }
        it = pendingNodes_.erase(it);
    }
    if (versionsChanged) store_.saveNodeVersionsCsv(serializeNodeVersions(swVersionByNode_));
    presenceByNode_[toLowerAscii(id)].lastRxMs = clock_.millis();
    return true;
}

bool GatewayOrchestrator::removeNode(const std::string& id) {
    if (!allowList_.remove(id)) return false;
    store_.saveAllowListCsv(allowList_.toCsv());
    discoveredNodes_.erase(id);
    pendingDiscoveryCount_.erase(id);
    pendingRediscovery_.erase(id);
    // A removed id can later be re-approved for a physically different node
    // (a relabeled or replacement device); it should get a clean discovery
    // rather than inheriting whatever firmware version the old device last
    // reported under this id.
    swVersionByNode_.erase(id);
    // The dedup watermark and loss window are keyed by the packet's spelling
    // of the id, while the allowlist matches case-insensitively. Clearing
    // the watermark lets remove + re-approve recover a node whose counters
    // restarted without the gateway seeing its boot == 1 packet (a missed
    // first packet after a battery swap or brownout).
    const std::string removedId = toLowerAscii(id);
    auto eraseIdAnyCase = [&removedId](auto& byNode) {
        for (auto it = byNode.begin(); it != byNode.end();) {
            if (toLowerAscii(it->first) == removedId) {
                it = byNode.erase(it);
            } else {
                ++it;
            }
        }
    };
    eraseIdAnyCase(lastSeenByNode_);
    eraseIdAnyCase(lossByNode_);
    eraseIdAnyCase(healthByNode_);
    presenceByNode_.erase(toLowerAscii(id));
    // Forget the node's v2 sessions, so a node reflashed back to v1 is
    // heard again (its v1 packets are dropped while a session is known).
    // Case-insensitive, like the allowlist; the map uses the packet's
    // spelling of the id.
    for (auto it = sessionByNode_.begin(); it != sessionByNode_.end();) {
        if (toLowerAscii(it->first) == toLowerAscii(id)) {
            it = sessionByNode_.erase(it);
        } else {
            ++it;
        }
    }
    store_.saveNodeVersionsCsv(serializeNodeVersions(swVersionByNode_));
    if (nameByNode_.erase(id) > 0) store_.saveNodeNamesCsv(serializeNodeVersions(nameByNode_));

    // Clear this node's retained last-known reading (Codex review on PR
    // #25): now that state messages are retained -- to close a Home
    // Assistant discovery race, see ingestOnePacket() -- a removed node's
    // last reading would otherwise stay permanently served to any future
    // subscriber (including a re-approved node that reuses this exact id,
    // or Home Assistant simply reconnecting) looking exactly like live
    // current data. An empty retained payload on the same topic is the
    // standard MQTT idiom for asking the broker to delete a retained
    // message.
    enqueueOrPublish(MqttMessage{baseTopic_ + "/" + toLowerAscii(id), ""}, true);
    // Same for its availability, so HA does not keep a stale online/offline.
    enqueueOrPublish(MqttMessage{nodeAvailabilityTopic(baseTopic_, id), ""}, true);
    return true;
}

bool GatewayOrchestrator::setNodeName(const std::string& id, const std::string& name) {
    if (!allowList_.isAllowed(id)) return false;
    std::string clean = sanitizeNodeName(name);
    // A name equal to the id is the same as no name.
    if (clean == id) clean.clear();
    if (clean == nodeName(id)) return false;
    if (clean.empty()) {
        nameByNode_.erase(id);
    } else {
        nameByNode_[id] = clean;
    }
    store_.saveNodeNamesCsv(serializeNodeVersions(nameByNode_));
    requestRediscovery(id);
    return true;
}

std::string GatewayOrchestrator::nodeName(const std::string& id) const {
    auto it = nameByNode_.find(id);
    return it != nameByNode_.end() ? it->second : "";
}

std::vector<std::string> GatewayOrchestrator::pendingNodeIds() const {
    return std::vector<std::string>(pendingNodes_.begin(), pendingNodes_.end());
}

GatewayIdentity GatewayOrchestrator::identity() const {
    return GatewayIdentity{deviceName_, baseTopic_};
}

void GatewayOrchestrator::setWifiRecoveryEnabled(bool enabled) {
    if (enabled == wifiRecoveryEnabled_) return;
    wifiRecoveryEnabled_ = enabled;
    // Either way, the next outage tick starts a fresh outage: no restart
    // for time spent with the portal open, and an immediate first attempt
    // once it closes.
    wifiOutageActive_ = false;
}

bool GatewayOrchestrator::takeHomeAssistantRestart() {
    bool restarted = homeAssistantRestarted_;
    homeAssistantRestarted_ = false;
    return restarted;
}

void GatewayOrchestrator::requestRestart(const std::string& reason) {
    restartRequested_ = true;
    restartReason_ = reason;
}

void GatewayOrchestrator::tick() {
    bool reconnected = false;
    if (wifi_.connected()) {
        wifiOutageActive_ = false;
        if (mqtt_.connected()) {
            mqtt_.loop();
            // Retried every tick until it succeeds, not just once right
            // after connect(): the SUBSCRIBE packet write itself can fail
            // (e.g. a socket drop mid-write) without necessarily taking the
            // connection down, in which case connected() stays true but
            // commands would otherwise go unheard until some later,
            // unrelated disconnect/reconnect forced a retry.
            if (!commandsSubscribed_ || !haStatusSubscribed_ || !gatewayStatusSubscribed_) {
                subscribeToCommands();
            }
            flushQueue();
        } else {
            commandsSubscribed_ = false;
            haStatusSubscribed_ = false;
            gatewayStatusSubscribed_ = false;
            reconnected = attemptMqttReconnect();
        }
    } else {
        handleWifiDown();
    }
    ingestLoRaPacket();
    // A reconnect has just sent every node's availability. One attempt per
    // tick: a write that failed is retried on the next tick, not straight
    // into the same struggling socket, and the gateway's "online" waits.
    if (!reconnected) checkNodeAvailability();
}

void GatewayOrchestrator::handleWifiDown() {
    // PubSubClient doesn't notice that WiFi went away: its socket stays
    // "connected" and every write into it can block for ~10 s once the TCP
    // send buffer fills, enough to trip the task watchdog during an AP
    // reboot. Close the stale session now; it reconnects normally once WiFi
    // is back instead of waiting for a keepalive timeout.
    if (mqtt_.connected()) {
        mqtt_.disconnect();
    }
    commandsSubscribed_ = false;
    haStatusSubscribed_ = false;
    gatewayStatusSubscribed_ = false;

    if (!wifiRecoveryEnabled_) return;

    unsigned long now = clock_.millis();
    if (!wifiOutageActive_) {
        wifiOutageActive_ = true;
        wifiOutageStartMs_ = now;
        wifiAttemptsThisOutage_ = 0;
        hasAttemptedWifiReconnect_ = false;
        currentWifiBackoffMs_ = wifiReconnectBackoffMs_;
    }

    if (!restartRequested_ && (now - wifiOutageStartMs_) >= kWifiOfflineRestartMs) {
        requestRestart("WiFi offline 10 min");
        return;
    }

    attemptWifiReconnect();
}

void GatewayOrchestrator::attemptWifiReconnect() {
    unsigned long now = clock_.millis();
    if (hasAttemptedWifiReconnect_ && (now - lastWifiReconnectAttemptMs_) < currentWifiBackoffMs_) {
        return;
    }
    if (hasAttemptedWifiReconnect_) {
        // Double the gap after each failed attempt in this outage, capped.
        currentWifiBackoffMs_ = currentWifiBackoffMs_ >= kMaxWifiReconnectBackoffMs / 2
                                    ? kMaxWifiReconnectBackoffMs
                                    : currentWifiBackoffMs_ * 2;
    }
    hasAttemptedWifiReconnect_ = true;
    lastWifiReconnectAttemptMs_ = now;
    wifiAttemptsThisOutage_++;
    wifiReconnectAttemptsTotal_++;

    // non-blocking either way; connected() reflects the outcome on a later tick()
    if (wifiAttemptsThisOutage_ % kWifiHardResetEveryNAttempts == 0) {
        display_.showLines({"WiFi Reconnecting...", "(radio reset)"});
        wifi_.hardReset();
    } else {
        display_.showLines({"WiFi Reconnecting..."});
        wifi_.reconnect();
    }
}

bool GatewayOrchestrator::attemptMqttReconnect() {
    unsigned long now = clock_.millis();
    if (hasAttemptedMqttReconnect_ && (now - lastMqttReconnectAttemptMs_) < mqttReconnectBackoffMs_) {
        return false;
    }
    hasAttemptedMqttReconnect_ = true;
    lastMqttReconnectAttemptMs_ = now;

    display_.showLines({"MQTT Reconnecting..."});
    if (mqtt_.connect()) {
        display_.showLines({"MQTT Connected!"});
        // Also retried every tick while connected (see tick()) in case this
        // particular attempt fails without the connection itself dropping.
        subscribeToCommands();
        // Every node's current availability goes out first, then the queue,
        // and only then the gateway's own "online": with avty_mode all, Home
        // Assistant would otherwise briefly combine a node's stale retained
        // "online" with the gateway's. Availability is computed from receive
        // times, so a reconnect never makes a silent node look fresh. Expiry
        // is recomputed first, so a node that went silent while the broker
        // was away is not sent its cached "online".
        markExpiredNodes();
        for (auto& entry : presenceByNode_) {
            if (entry.second.state != Availability::Unknown) entry.second.needsSend = true;
        }
        sendNodeAvailability();
        flushQueue();
        gatewayOnlinePending_ = true;
        sendGatewayOnline();
        return true;
    }
    return false;
}

bool publishAllRetained(IMqttClient& mqtt, const std::vector<MqttMessage>& messages) {
    for (const auto& msg : messages) {
        if (!mqtt.publish(msg.topic, msg.payload, true)) return false;
    }
    return true;
}

bool GatewayOrchestrator::subscribeToCommands() {
    if (!commandsSubscribed_) {
        commandsSubscribed_ = mqtt_.subscribe(
            gatewayCommandTopic(baseTopic_, "restart"), [this](const std::string& topic, const std::string& payload) {
                if (payload != kRestartCommandPayload) return;
                // Clear any retained message on this topic before acting on it:
                // without this, a stale retained "PRESS" -- left by a manual
                // `mosquitto_pub -r`, a misconfigured automation, or even a
                // button whose own retain setting gets changed -- would be
                // redelivered by the broker on every future subscribe (i.e.
                // every MQTT reconnect), causing an infinite reboot loop that
                // only clearing the broker's retained message by hand could
                // break. A failed clear therefore skips the restart: the
                // gateway stays up and the operator can press again, rather
                // than risk a retained PRESS rebooting it on every
                // reconnect. A successful publish is only a local write, not
                // a broker acknowledgement.
                if (mqtt_.publish(topic, "", true)) {
                    requestRestart("MQTT command");
                }
            });
    }
    if (!haStatusSubscribed_) {
        // Home Assistant's birth message: "online" when it (re)starts. If the
        // broker lost its retained discovery configs meanwhile, HA would
        // otherwise never see this gateway's entities again until the
        // gateway itself rebooted. Node discovery is rebuilt on each node's
        // next packet; main.cpp resends the gateway's own discovery.
        haStatusSubscribed_ = mqtt_.subscribe(
            kHomeAssistantStatusTopic, [this](const std::string&, const std::string& payload) {
                if (payload != "online") return;
                clearDiscoveredNodes();
                homeAssistantRestarted_ = true;
            });
    }
    if (!gatewayStatusSubscribed_) {
        // Our own retained status. With a fresh connection the broker may
        // still hold the previous, dead connection open; when it times that
        // one out it publishes its last will "offline" here, after this
        // session already said "online". Every entity depends on this topic,
        // so a stale "offline" is corrected through sendGatewayOnline(),
        // which still waits for the nodes' availability.
        gatewayStatusSubscribed_ = mqtt_.subscribe(
            availabilityTopic(baseTopic_), [this](const std::string&, const std::string& payload) {
                if (payload == "offline") gatewayOnlinePending_ = true;
            });
    }
    return commandsSubscribed_ && haStatusSubscribed_ && gatewayStatusSubscribed_;
}

void GatewayOrchestrator::flushQueue() {
    while (!outboundQueue_.empty() && online()) {
        const QueuedMessage front = outboundQueue_.front();
        if (!mqtt_.publish(front.topic, front.payload, front.retain)) {
            break; // leave the rest queued, retry next tick
        }
        outboundQueue_.pop_front();
        onMessagePublished(front.discoveryNodeId);
    }
}

void GatewayOrchestrator::enqueueOrPublish(const MqttMessage& msg, bool retain,
                                            const std::string& discoveryNodeId) {
    // online(), not mqtt_.connected(): see online()'s comment. Never jump
    // the queue: a newer retained state published ahead of an older queued
    // one would be overwritten when the queue drains, leaving the broker
    // holding the older reading.
    if (outboundQueue_.empty() && online() && mqtt_.publish(msg.topic, msg.payload, retain)) {
        onMessagePublished(discoveryNodeId);
        return;
    }
    outboundQueue_.push_back(QueuedMessage{msg.topic, msg.payload, retain, discoveryNodeId});
    while (outboundQueue_.size() > kMaxQueuedMessages) {
        onMessageDropped(outboundQueue_.front().discoveryNodeId);
        outboundQueue_.pop_front(); // drop oldest to make room for the newest
        droppedMessages_++;
    }
}

void GatewayOrchestrator::onMessagePublished(const std::string& discoveryNodeId) {
    if (discoveryNodeId.empty()) return;
    auto it = pendingDiscoveryCount_.find(discoveryNodeId);
    if (it == pendingDiscoveryCount_.end()) return;
    if (--(it->second) == 0) {
        discoveredNodes_.insert(discoveryNodeId);
        pendingDiscoveryCount_.erase(it);

        // A newer "sw" arrived while this batch was still draining out (see
        // ingestOnePacket()) and was deferred rather than dropped; it's safe
        // to reuse pendingDiscoveryCount_[discoveryNodeId] again now that
        // this batch is fully accounted for, so republish immediately
        // instead of waiting for a cold boot that might not happen again.
        auto dirtyIt = pendingRediscovery_.find(discoveryNodeId);
        if (dirtyIt != pendingRediscovery_.end()) {
            pendingRediscovery_.erase(dirtyIt);
            publishNodeDiscovery(discoveryNodeId);
        }
    }
}

void GatewayOrchestrator::onMessageDropped(const std::string& discoveryNodeId) {
    if (discoveryNodeId.empty()) return;
    // Any one of a node's discovery messages being evicted means Home
    // Assistant will never see the complete set; abandon the attempt so the
    // node's next packet retries discovery from scratch instead of being
    // marked discovered without ever actually delivering all the configs.
    pendingDiscoveryCount_.erase(discoveryNodeId);
    // That next packet's isFirstDiscovery path (see ingestOnePacket()) will
    // already rebuild with whatever's current in swVersionByNode_, so a
    // leftover dirty flag here would only cause a redundant duplicate
    // republish once that fresh batch completes.
    pendingRediscovery_.erase(discoveryNodeId);
}

void GatewayOrchestrator::requestRediscovery(const std::string& nodeId) {
    if (pendingDiscoveryCount_.find(nodeId) != pendingDiscoveryCount_.end()) {
        pendingRediscovery_.insert(nodeId);
    } else if (discoveredNodes_.find(nodeId) != discoveredNodes_.end()) {
        publishNodeDiscovery(nodeId);
    }
}

void GatewayOrchestrator::publishNodeDiscovery(const std::string& nodeId) {
    auto swIt = swVersionByNode_.find(nodeId);
    std::string swVersion = swIt != swVersionByNode_.end() ? swIt->second : "";
    auto discoveryMsgs = buildAutoDiscoveryMessages(nodeId, identity(), swVersion, nodeName(nodeId));
    pendingDiscoveryCount_[nodeId] = discoveryMsgs.size();
    for (const auto& msg : discoveryMsgs) {
        enqueueOrPublish(msg, true, nodeId);
    }
}

void GatewayOrchestrator::ingestLoRaPacket() {
    // Drains up to kMaxPacketsPerTick packets currently buffered by the HAL
    // per call, not just one, so a burst that arrived while tick() was busy
    // elsewhere (e.g. blocked in MQTT I/O) doesn't trickle out one packet
    // per subsequent loop() iteration. Bounded by a fixed budget rather than
    // "keep going until receive() reports empty": the HAL's producer (an
    // ISR on the ESP32 build) can keep refilling its own buffer for as long
    // as packets keep arriving, so an unbounded loop has no guaranteed
    // termination if arrivals keep pace with draining -- see
    // kMaxPacketsPerTick's comment.
    RawPacket packet;
    for (size_t i = 0; i < kMaxPacketsPerTick && loRa_.receive(packet); ++i) {
        ingestOnePacket(packet);
    }
}

void GatewayOrchestrator::ingestOnePacket(const RawPacket& packet) {
    packetsReceived_++;

    ParseResult parsed = parseSensorPacket(packet.data);
    if (!parsed.ok()) {
        // Malformed/truncated JSON or binary frame, or a payload that failed
        // strict field validation: forward it to the base topic rather than
        // dropping the packet or crashing (still subject to store-and-forward).
        // A binary frame goes out as hex text; see unparsedPacketPayload().
        enqueueOrPublish(MqttMessage{baseTopic_, unparsedPacketPayload(packet.data)}, false);
        return;
    }

    const SensorReading& reading = parsed.reading;

    RoutingResult route = decideRoute(reading.id, baseTopic_, allowList_);

    if (route.decision == RouteDecision::Pending) {
        // A node's "sw" often arrives only on its first packets, before it
        // is approved, so it is kept here (RAM only, see pendingVersions_)
        // and persisted by approveNode(). Unknown ids beyond
        // kMaxPendingNodes are ignored, and the OLED is woken only the first
        // time an id is heard.
        const bool known = pendingNodes_.count(reading.id) != 0;
        if (!known && pendingNodes_.size() >= kMaxPendingNodes) return;
        pendingNodes_.insert(reading.id);
        if (reading.swVersion) pendingVersions_[reading.id] = *reading.swVersion;
        if (!known) display_.showLines({"New device: " + reading.id, "Approve via /devices"});
        return;
    }

    // Most packets carry no "sw" at all, and that must leave whatever's
    // already known untouched -- an absent optional here means "nothing new
    // to report", never "clear it". Only a value that's actually different
    // from what's stored (a real flash/battery-swap cold boot, not a
    // retransmitted cold-boot packet) is worth persisting and republishing
    // discovery over.
    auto swIt = swVersionByNode_.find(reading.id);
    std::string knownSw = swIt != swVersionByNode_.end() ? swIt->second : "";
    bool swChanged = reading.swVersion.has_value() && *reading.swVersion != knownSw;
    if (swChanged) {
        swVersionByNode_[reading.id] = *reading.swVersion;
        store_.saveNodeVersionsCsv(serializeNodeVersions(swVersionByNode_));
    }

    bool discoveryInFlight = pendingDiscoveryCount_.find(reading.id) != pendingDiscoveryCount_.end();
    bool isFirstDiscovery = discoveredNodes_.find(reading.id) == discoveredNodes_.end() && !discoveryInFlight;

    // Rebuild and (re-)publish this node's full discovery set on first
    // sight, or when its known "sw" just changed. A change while a previous
    // batch is still draining out of the queue can't republish immediately
    // -- overwriting pendingDiscoveryCount_[reading.id] mid-flight would
    // desync it from messages already counting down against the old value
    // -- so it's deferred instead (see pendingRediscovery_ and
    // onMessagePublished()).
    if (isFirstDiscovery) {
        publishNodeDiscovery(reading.id);
    } else if (swChanged) {
        requestRediscovery(reading.id);
    }

    // Deduplicate retransmissions: track the highest (bootCount, seq)
    // accepted per node and drop anything that isn't strictly newer. On
    // current loratemp bootCount counts wakes, so normally both counters go
    // up together and the loss window carries on. A higher bootCount with a
    // seq that did not go up means the node's counters restarted, which
    // resets the check -- its seq would otherwise look like an endless
    // stream of "already seen" values -- and so does a
    // bootCount of exactly 1, this codebase's established cold-boot signal
    // (RTC memory, and so bootCount, resets to 0 only on power loss -- a
    // flash or battery swap -- and the node increments it to 1 before ever
    // transmitting; see loratemp's isScheduledDisplayBoot()/runNode() and
    // SensorReading::swVersion's comment). Without that second case, a
    // reflash/battery-swap -- whose bootCount restarts from 1, possibly far
    // below whatever high-water mark this long-running gateway process
    // still remembers from before the reflash -- looked exactly like an
    // attacker replaying an old packet with a backwards bootCount, and was
    // silently dropped forever with no recovery short of also restarting
    // the gateway (a field report: a reflashed, already-approved node never
    // appeared in MQTT until the gateway was manually restarted).
    //
    // Deliberately narrower than "any bootCount change resets the check"
    // (Codex review on PR #24): that would let an attacker alternate
    // between two previously-accepted bootCounts to bypass dedup
    // indefinitely, each one looking like a fresh "different" session
    // relative to the other. Gating the lower-bootCount exception on
    // exactly 1 limits it to the one value a legitimate cold boot can
    // actually produce; a captured bootCount-1 packet can still be
    // replayed, but only as that one specific stale reading, not as an
    // arbitrary pivot between any two sessions an attacker has observed --
    // consistent with this link's existing threat model (no authentication,
    // but no amplification of what a single captured packet can do either).
    //
    // Skipped entirely when the payload has no "seq" (reading.hasSeq is
    // false): bootCount/seq then just default to 0 on every single packet
    // (see SensorReading::hasSeq), which would otherwise make every packet
    // after this node's first look like a duplicate of (0, 0) forever.
    bool isDuplicate = false;
    bool sameSession = false;
    uint32_t orderSeq = reading.seq;
    if (reading.sessionId.has_value()) {
        const uint32_t session = *reading.sessionId;
        auto restartLoss = [&](uint32_t seq) {
            PacketLossWindow& window = lossByNode_[reading.id];
            window.reset();
            window.received(seq);
        };
        auto it = sessionByNode_.find(reading.id);
        if (it == sessionByNode_.end()) {
            // First session seen since this gateway started: a baseline.
            SessionState& st = sessionByNode_[reading.id];
            st.current = session;
            st.lastSeq = reading.seq;
            st.orderSeq = reading.seq;
            restartLoss(reading.seq);
        } else if (it->second.current == session) {
            SessionState& st = it->second;
            const uint32_t delta = (reading.seq - st.lastSeq) & 0xFFFFFFu;
            if (delta == 0 || delta >= 0x800000u) {
                isDuplicate = true;  // retransmission or an older seq
            } else {
                sameSession = true;
                st.lastSeq = reading.seq;
                st.orderSeq += delta;
                orderSeq = st.orderSeq;
                lossByNode_[reading.id].received(st.orderSeq);
            }
        } else if (std::find(it->second.retired.begin(), it->second.retired.end(), session) !=
                   it->second.retired.end()) {
            isDuplicate = true;  // late packet from an earlier power cycle
        } else {
            SessionState& st = it->second;
            st.retired.push_front(st.current);
            while (st.retired.size() > kRetiredSessions) st.retired.pop_back();
            st.current = session;
            st.lastSeq = reading.seq;
            st.orderSeq = reading.seq;
            st.changes++;
            restartLoss(reading.seq);
        }
    } else if (sessionByNode_.count(reading.id) != 0) {
        // A v1 packet from a node that already speaks v2 was sent before its
        // reflash: it must not reset tracking or revive an old reading.
        isDuplicate = true;
    } else if (reading.hasSeq) {
        auto seenIt = lastSeenByNode_.find(reading.id);
        if (seenIt == lastSeenByNode_.end()) {
            lastSeenByNode_[reading.id] = LastSeen{reading.bootCount, reading.seq};
            PacketLossWindow& window = lossByNode_[reading.id];
            window.reset();
            window.received(reading.seq);
        } else if (reading.bootCount > seenIt->second.bootCount && reading.seq > seenIt->second.seq) {
            // The normal case: loratemp increments bootCount on every
            // deep-sleep wake, not only on a reset, so a newer packet in the
            // same session has both counters higher. Keep the loss window, so
            // a skipped seq in between counts as lost.
            sameSession = true;
            seenIt->second = LastSeen{reading.bootCount, reading.seq};
            lossByNode_[reading.id].received(reading.seq);
        } else if (reading.bootCount > seenIt->second.bootCount ||
                   (reading.bootCount == 1 && reading.bootCount != seenIt->second.bootCount)) {
            // A new session: bootCount went up but seq did not (the node's
            // counters restarted), or a cold boot (bootCount 1).
            seenIt->second = LastSeen{reading.bootCount, reading.seq};
            PacketLossWindow& window = lossByNode_[reading.id];
            window.reset();
            window.received(reading.seq);
        } else if (reading.bootCount == seenIt->second.bootCount && reading.seq > seenIt->second.seq) {
            sameSession = true;
            seenIt->second.seq = reading.seq;
            lossByNode_[reading.id].received(reading.seq);
        } else {
            // Same-or-earlier seq within the same boot (a retransmission),
            // or a bootCount that went backwards without looking like a
            // cold boot -- either way, already seen.
            isDuplicate = true;
        }
    }
    if (isDuplicate) return;
    notePresence(reading, sameSession, orderSeq);
    {
        NodePresence& p = presenceByNode_[toLowerAscii(reading.id)];
        p.heard = true;
        p.lastRssi = packet.rssi;
        p.lastSnr = packet.snr;
    }

    LinkQuality link;
    link.rssi = packet.rssi;
    link.snr = packet.snr;
    if (reading.hasSeq) {
        auto lossIt = lossByNode_.find(reading.id);
        if (lossIt != lossByNode_.end()) link.lossPct = lossIt->second.lossPercent();
    }
    auto sessionIt = sessionByNode_.find(reading.id);
    if (sessionIt != sessionByNode_.end()) link.sessionChanges = sessionIt->second.changes;
    NodeHealth& health = healthByNode_[reading.id];
    if (reading.resetReason.has_value()) health.resetReason = *reading.resetReason;
    if (reading.faults.has_value()) health.faults = *reading.faults;
    link.resetReason = health.resetReason;
    link.faults = health.faults;
    MqttMessage stateMsg = buildSensorStateMessage(reading, link, route.topic);
    if (onPacketForwarded_) onPacketForwarded_(stateMsg.topic, stateMsg.payload);
    // Retained, same convention as the gateway's own status message (see
    // main.cpp's publishGatewayStatus()): on a node's first sighting (or any
    // re-discovery after a gateway restart/reflash), this state message is
    // published immediately after that node's discovery configs, in the
    // same synchronous burst. Home Assistant needs to finish processing a
    // discovery config -- creating the entity and subscribing to its state
    // topic -- before it can receive anything published to that topic; a
    // *non*-retained state message that lands on the broker before that
    // subscription exists is gone forever, and the entity sits
    // unavailable/stale until the node's *next* transmission, minutes later
    // (a field report: Home Assistant only updated on a node's second
    // packet, never its first). A retained message doesn't have this race:
    // the broker hands it to a client immediately upon SUBSCRIBE regardless
    // of what was published in between.
    enqueueOrPublish(stateMsg, true);
    display_.showLines(buildForwardedSummary(reading, route.topic));
}

unsigned long GatewayOrchestrator::effectiveIntervalMs(const NodePresence& p) {
    return p.announcedIntervalMs != 0 ? p.announcedIntervalMs : p.intervalMs;
}

void GatewayOrchestrator::notePresence(const SensorReading& reading, bool sameSession,
                                       uint32_t orderSeq) {
    unsigned long now = clock_.millis();
    NodePresence& p = presenceByNode_[toLowerAscii(reading.id)];
    // Learn only from a packet that arrived while the node was still
    // considered online: the first packet back after an outage would
    // otherwise teach the outage as the interval (6 h silence -> 18 h
    // timeout). The last credible interval is kept instead.
    bool onTime = p.state == Availability::Online &&
                  now - p.lastRxMs <= nodeOfflineAfterMs(effectiveIntervalMs(p), p.lowBattery);
    // A node that announces its interval sends irregularly by design, so
    // its gaps teach nothing.
    const bool announcing = reading.maxIntervalMin.has_value();
    if (!announcing && p.announcedIntervalMs == 0 && onTime && sameSession && p.hasSeq &&
        orderSeq > p.lastSeq) {
        // Per seq step, so a lost packet in between does not stretch it.
        unsigned long interval = (now - p.lastRxMs) / (orderSeq - p.lastSeq);
        if (interval > 0) p.intervalMs = interval;
    }
    p.lastRxMs = now;
    p.lastSeq = orderSeq;
    p.hasSeq = reading.hasSeq;
    p.lowBattery = reading.lowBattery;
    p.announcedIntervalMs = announcing ? static_cast<unsigned long>(*reading.maxIntervalMin) * 60UL * 1000UL : 0;
    if (p.state != Availability::Online) setNodeAvailability(reading.id, true);
}

void GatewayOrchestrator::checkNodeAvailability() {
    markExpiredNodes();
    sendNodeAvailability();
    sendGatewayOnline();
}

void GatewayOrchestrator::markExpiredNodes() {
    unsigned long now = clock_.millis();
    for (auto& entry : presenceByNode_) {
        NodePresence& p = entry.second;
        if (p.state != Availability::Offline &&
            now - p.lastRxMs > nodeOfflineAfterMs(effectiveIntervalMs(p), p.lowBattery)) {
            setNodeAvailability(entry.first, false);
        }
    }
}

void GatewayOrchestrator::sendNodeAvailability() {
    for (auto& entry : presenceByNode_) {
        NodePresence& p = entry.second;
        if (!p.needsSend || !online()) continue;
        bool isOnline = p.state == Availability::Online;
        if (mqtt_.publish(nodeAvailabilityTopic(baseTopic_, entry.first), isOnline ? "online" : "offline",
                          true)) {
            p.needsSend = false;
        }
    }
}

void GatewayOrchestrator::sendGatewayOnline() {
    if (!gatewayOnlinePending_ || !online()) return;
    // Wait until every node's availability is out: a node whose write failed
    // may still hold a stale retained "online" on the broker.
    for (const auto& entry : presenceByNode_) {
        if (entry.second.needsSend) return;
    }
    if (mqtt_.publish(availabilityTopic(baseTopic_), "online", true)) gatewayOnlinePending_ = false;
}

void GatewayOrchestrator::setNodeAvailability(const std::string& nodeId, bool online) {
    NodePresence& p = presenceByNode_[toLowerAscii(nodeId)];
    p.state = online ? Availability::Online : Availability::Offline;
    p.needsSend = true;
}

std::optional<GatewayOrchestrator::NodeLinkSummary> GatewayOrchestrator::nodeLinkSummary(
    const std::string& id) const {
    auto it = presenceByNode_.find(toLowerAscii(id));
    if (it == presenceByNode_.end() || !it->second.heard) return std::nullopt;
    const NodePresence& p = it->second;
    NodeLinkSummary s;
    s.msSinceLastRx = clock_.millis() - p.lastRxMs;
    s.rssi = p.lastRssi;
    s.snr = p.lastSnr;
    s.online = p.state == Availability::Online;
    for (const auto& entry : lossByNode_) {
        if (toLowerAscii(entry.first) == it->first) {
            s.lossPct = entry.second.lossPercent();
            break;
        }
    }
    return s;
}

} // namespace gateway
