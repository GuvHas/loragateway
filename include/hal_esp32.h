#pragma once

// Concrete ESP32 implementations of the HAL interfaces (hal.h). These are
// deliberately thin: each method is a near-direct call into the underlying
// Arduino library, with no gateway business logic (that all lives in
// GatewayOrchestrator / payload_parser, which are tested natively). This
// header is excluded from the native test build (see [env:native] in
// platformio.ini) because it pulls in Arduino/LoRa/PubSubClient/Preferences.

#include <LoRa.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include "SSD1306.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <map>

#include "hal.h"

namespace gateway {

// Wraps the ESP32 Arduino core's WiFi station state/reconnect.
class Esp32WifiRadio : public IWifiRadio {
public:
    bool connected() override;
    void reconnect() override;
    void hardReset() override;
};

// Wraps the global `LoRa` singleton (sandeepmistry/LoRa), receiving packets
// on the SX1276's DIO0 interrupt instead of polling LoRa.parsePacket() from
// loop(). Polling only checks once per loop() iteration, so a packet that
// arrived while loop() was stuck in blocking network I/O (e.g.
// PubSubClient::connect() against an unreachable broker) was missed: the
// SX1276's FIFO doesn't keep a second packet on top of an undrained one.
//
// Review A4: the interrupt itself does no SPI. The library's own
// onReceive() handler reads the FIFO inside the ISR, and SPI transactions
// on arduino-esp32 take a FreeRTOS mutex, which is not ISR-safe. Here the
// DIO0 ISR only notifies a small receive task (higher priority than
// loop(), same core), which reads the IRQ flags, drains the FIFO into a
// fixed-size ring buffer and puts the radio back into continuous receive.
// receive() (called from GatewayOrchestrator::tick()) drains that ring.
class Esp32LoRaReceiver : public ILoRaReceiver {
public:
    Esp32LoRaReceiver();

    // Starts the receive task, attaches the DIO0 interrupt and puts the
    // radio into continuous-receive mode. Call once from setup()/loop()
    // after LoRa.begin() and the radio settings; ssPin is the radio's chip
    // select (for reading RegIrqFlags), dio0Pin its DIO0 line.
    void begin(int ssPin, int dio0Pin);

    bool receive(RawPacket& out) override;

    // Packets the receive task had to drop because the ring buffer was
    // still full (receive() wasn't drained fast enough). Stays 0 in normal
    // operation, since the buffer is drained every orchestrator tick().
    uint32_t droppedByIsr() const { return droppedByIsr_.load(std::memory_order_relaxed); }
    // Packets received with a bad payload CRC (dropped by the radio).
    uint32_t crcErrors() const { return crcErrors_.load(std::memory_order_relaxed); }

private:
    // Sized well above what a single orchestrator tick() could plausibly
    // need to absorb (a LoRa packet's airtime alone is tens of
    // milliseconds, so packets can't physically arrive faster than that) --
    // this is headroom for a slow tick() (e.g. a blocked MQTT call), not a
    // steady-state queue depth.
    static constexpr size_t kRingCapacity = 8;
    static constexpr size_t kMaxPacketBytes = 255; // LoRa's max payload size

    struct RxSlot {
        uint8_t data[kMaxPacketBytes];
        size_t length = 0;
        int rssi = 0;
        float snr = 0.0f;
    };

    // DIO0 interrupt: wakes the receive task, nothing else. No SPI, no
    // allocation, no logging.
    static void IRAM_ATTR onDio0Isr();
    static void taskEntry(void* self);
    void taskLoop();
    // Handles one DIO0 event in task context.
    void handleRxDone();
    uint8_t readIrqFlags();

    // One receiver per firmware (see main.cpp's globals), so the ISR finds
    // it through a static pointer.
    static Esp32LoRaReceiver* instance_;
    TaskHandle_t task_ = nullptr;
    int ssPin_ = -1;

    RxSlot ring_[kRingCapacity];
    // Single-producer (the receive task)/single-consumer (receive(), called
    // from loop() via GatewayOrchestrator::tick()) index pair: only the
    // task writes head_, only receive() writes tail_, and each side only
    // *reads* the other's index -- so no lock is needed, just the
    // acquire/release ordering used in the .cpp to make sure a slot's data
    // is fully written before its index becomes visible to the other side.
    std::atomic<size_t> head_{0};
    std::atomic<size_t> tail_{0};
    std::atomic<uint32_t> droppedByIsr_{0};
    std::atomic<uint32_t> crcErrors_{0};
};

// Wraps a PubSubClient. `configure()` must be called (and re-called after
// any config-portal save) before connect() is used, since the client id,
// credentials and LWT topic can all change at runtime.
class Esp32MqttClient : public IMqttClient {
public:
    explicit Esp32MqttClient(PubSubClient& client);

    void configure(const std::string& deviceNamePrefix, const std::string& user,
                   const std::string& pass, const std::string& lwtTopic);

    bool connected() override;
    bool connect() override;
    void disconnect() override;
    bool publish(const std::string& topic, const std::string& payload, bool retain) override;
    bool subscribe(const std::string& topic, MessageCallback callback) override;
    void loop() override;

private:
    // PubSubClient's incoming-message callback only fires from inside
    // loop() (called synchronously from GatewayOrchestrator::tick(), i.e.
    // normal application context, never an interrupt) -- unlike LoRa's
    // onReceive() (see Esp32LoRaReceiver), PubSubClient.h's
    // MQTT_CALLBACK_SIGNATURE is a std::function on ESP32/ESP8266, so it can
    // bind straight to a capturing lambda in the constructor. No static
    // instance pointer/trampoline indirection is needed here.
    void dispatchIncomingMessage(char* topic, uint8_t* payload, unsigned int length);

    PubSubClient& client_;
    std::string deviceNamePrefix_;
    std::string user_;
    std::string pass_;
    std::string lwtTopic_;
    std::map<std::string, MessageCallback> subscriptions_;
};

// Wraps Preferences for the "allow" (allowlist CSV), "swver" (per-node
// firmware version CSV) and "names" (per-node friendly name CSV) keys.
class Esp32NodeStore : public INodeStore {
public:
    explicit Esp32NodeStore(Preferences& prefs);

    std::string loadAllowListCsv() override;
    void saveAllowListCsv(const std::string& csv) override;
    std::string loadNodeVersionsCsv() override;
    void saveNodeVersionsCsv(const std::string& csv) override;
    std::string loadNodeNamesCsv() override;
    void saveNodeNamesCsv(const std::string& csv) override;

private:
    Preferences& prefs_;
};

// Wraps an SSD1306 display. `onActivity` is invoked on every showLines()
// call so the caller can drive its own screen-timeout/wake bookkeeping
// (kept in main.cpp) without this class needing to know about it.
class Esp32Display : public IDisplay {
public:
    using ActivityCallback = void (*)();

    Esp32Display(SSD1306& display, ActivityCallback onActivity);

    void showLines(const std::vector<std::string>& lines) override;

private:
    SSD1306& display_;
    ActivityCallback onActivity_;
};

// Wraps Arduino's millis().
class Esp32Clock : public IClock {
public:
    unsigned long millis() override;
};

} // namespace gateway
