#pragma once

// In-memory fakes for the HAL interfaces (include/hal.h), used to drive
// GatewayOrchestrator in native unit tests without any real hardware.

#include <deque>
#include <map>
#include <string>
#include <vector>

#include "hal.h"

class FakeWifiRadio : public gateway::IWifiRadio {
public:
    bool connected() override { return connected_; }

    void reconnect() override {
        reconnectAttempts++;
        connected_ = reconnectShouldSucceed;
    }

    void hardReset() override {
        hardResetAttempts++;
        connected_ = reconnectShouldSucceed;
    }

    // Test controls
    bool connected_ = false;
    bool reconnectShouldSucceed = true;

    // Test observations
    int reconnectAttempts = 0;
    int hardResetAttempts = 0;
};

class FakeLoRa : public gateway::ILoRaReceiver {
public:
    void push(const std::string& data, int rssi = -60, float snr = 9.0f) {
        queue_.push_back(gateway::RawPacket{data, rssi, snr});
    }

    bool receive(gateway::RawPacket& out) override {
        if (queue_.empty()) return false;
        out = queue_.front();
        queue_.pop_front();
        return true;
    }

private:
    std::deque<gateway::RawPacket> queue_;
};

class FakeMqtt : public gateway::IMqttClient {
public:
    struct PublishedMessage {
        std::string topic;
        std::string payload;
        bool retain;
    };

    bool connected() override { return connected_; }

    bool connect() override {
        connectAttempts++;
        connected_ = connectShouldSucceed;
        return connected_;
    }

    void disconnect() override {
        disconnectCalls++;
        connected_ = false;
    }

    bool publish(const std::string& topic, const std::string& payload, bool retain) override {
        if (!connected_ || !publishShouldSucceed) return false;
        auto fail = failNextPublishes.find(topic);
        if (fail != failNextPublishes.end() && fail->second > 0) {
            fail->second--;
            return false;
        }
        // Everything below records a publish the broker accepted. A failed
        // publish returned above and changed nothing.
        publishLog.push_back(PublishedMessage{topic, payload, retain});
        // Availability ("<base>/<id>/availability") and the gateway's own
        // "<base>/gateway/status" are recorded on their own, so the many
        // tests that count readings and discovery messages in `published`
        // don't depend on them.
        auto endsWith = [&](const std::string& suffix) {
            return topic.size() > suffix.size() &&
                   topic.compare(topic.size() - suffix.size(), suffix.size(), suffix) == 0;
        };
        bool isAvailability = endsWith("/availability") || endsWith("/gateway/status");
        (isAvailability ? availability : published).push_back(PublishedMessage{topic, payload, retain});
        // What the broker holds for each retained topic. A successful empty
        // retained publish deletes the entry, as on a real broker.
        if (retain) {
            if (payload.empty()) retained.erase(topic);
            else retained[topic] = payload;
        }
        return true;
    }

    // Test helper: position in publishLog of the first successful publish of
    // `payload` on `topic` at or after `from`, or -1 if there is none.
    int logIndexOf(const std::string& topic, const std::string& payload, size_t from = 0) const {
        for (size_t i = from; i < publishLog.size(); ++i) {
            if (publishLog[i].topic == topic && publishLog[i].payload == payload) return static_cast<int>(i);
        }
        return -1;
    }

    // Test helper: the payload of the last availability message on `topic`,
    // or "" if none was published.
    std::string lastAvailability(const std::string& topic) const {
        for (auto it = availability.rbegin(); it != availability.rend(); ++it) {
            if (it->topic == topic) return it->payload;
        }
        return "";
    }

    bool subscribe(const std::string& topic, gateway::IMqttClient::MessageCallback callback) override {
        subscribeCalls.push_back(topic);
        if (!subscribeShouldSucceed) return false;
        subscriptions_[topic] = std::move(callback);
        return true;
    }

    void loop() override { loopCalls++; }

    // Test helper: fires a previously-registered subscribe() callback as if
    // a message had actually arrived on `topic`. A no-op (matching real
    // broker behavior) if nothing is subscribed to that exact topic.
    void simulateIncomingMessage(const std::string& topic, const std::string& payload) {
        auto it = subscriptions_.find(topic);
        if (it == subscriptions_.end()) return;
        it->second(topic, payload);
    }

    // Test controls
    bool connectShouldSucceed = true;
    bool publishShouldSucceed = true;
    // The next N publishes to a topic fail while the connection stays up.
    std::map<std::string, int> failNextPublishes;
    // Retained state on the broker, topic -> payload. Tests may seed it with
    // what a previous gateway session left behind.
    std::map<std::string, std::string> retained;
    // Every successful publish on any topic, in the order the broker got it.
    std::vector<PublishedMessage> publishLog;
    bool subscribeShouldSucceed = true;
    bool connected_ = false;

    // Test observations
    int connectAttempts = 0;
    int disconnectCalls = 0;
    int loopCalls = 0;
    std::vector<PublishedMessage> published;
    std::vector<PublishedMessage> availability;  // per-node availability only
    std::vector<std::string> subscribeCalls;

    // Test helper: how many subscribe() calls named exactly `topic`.
    size_t subscribeCallsFor(const std::string& topic) const {
        size_t n = 0;
        for (const auto& t : subscribeCalls) {
            if (t == topic) n++;
        }
        return n;
    }

private:
    std::map<std::string, gateway::IMqttClient::MessageCallback> subscriptions_;
};

class FakeStore : public gateway::INodeStore {
public:
    explicit FakeStore(std::string initialCsv = "", std::string initialNodeVersionsCsv = "")
        : csv_(std::move(initialCsv)), nodeVersionsCsv_(std::move(initialNodeVersionsCsv)) {}

    std::string loadAllowListCsv() override { return csv_; }

    void saveAllowListCsv(const std::string& csv) override {
        csv_ = csv;
        saveCount++;
    }

    std::string loadNodeVersionsCsv() override { return nodeVersionsCsv_; }

    void saveNodeVersionsCsv(const std::string& csv) override {
        nodeVersionsCsv_ = csv;
        nodeVersionsSaveCount++;
    }

    std::string loadNodeNamesCsv() override { return nodeNamesCsv_; }

    void saveNodeNamesCsv(const std::string& csv) override {
        nodeNamesCsv_ = csv;
        nodeNamesSaveCount++;
    }

    std::string csv_;
    int saveCount = 0;
    std::string nodeVersionsCsv_;
    int nodeVersionsSaveCount = 0;
    std::string nodeNamesCsv_;
    int nodeNamesSaveCount = 0;
};

class FakeDisplay : public gateway::IDisplay {
public:
    void showLines(const std::vector<std::string>& lines) override {
        lastLines = lines;
        showCount++;
    }

    std::vector<std::string> lastLines;
    int showCount = 0;
};

class FakeClock : public gateway::IClock {
public:
    unsigned long millis() override { return now_; }

    void advance(unsigned long ms) { now_ += ms; }
    void set(unsigned long ms) { now_ = ms; }

private:
    unsigned long now_ = 0;
};
