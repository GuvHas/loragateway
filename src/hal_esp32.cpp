#include "hal_esp32.h"

#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include <esp_wifi.h>

#include <cstring>

namespace gateway {

// ---------------------------------------------------------------------
// Esp32WifiRadio
// ---------------------------------------------------------------------

bool Esp32WifiRadio::connected() {
    return WiFi.status() == WL_CONNECTED;
}

void Esp32WifiRadio::reconnect() {
    WiFi.reconnect();
}

void Esp32WifiRadio::hardReset() {
    // WiFi.reconnect() above only calls esp_wifi_connect(). That does nothing
    // when WiFiManager's setup portal switched the station off, and fails
    // with "sta is connecting" when the driver is stuck mid-attempt. So:
    // switch the station back on, cancel whatever it is doing, and start
    // over from the credentials the driver already holds. begin(ssid, pass)
    // rather than begin() so the scan and sort method set in setup() apply.
    WiFi.enableSTA(true);
    WiFi.disconnect();

    wifi_config_t conf;
    if (esp_wifi_get_config(WIFI_IF_STA, &conf) == ESP_OK && conf.sta.ssid[0] != 0) {
        char ssid[sizeof(conf.sta.ssid) + 1] = {0};
        char pass[sizeof(conf.sta.password) + 1] = {0};
        memcpy(ssid, conf.sta.ssid, sizeof(conf.sta.ssid));
        memcpy(pass, conf.sta.password, sizeof(conf.sta.password));
        WiFi.begin(ssid, pass);
    } else {
        WiFi.begin();
    }
}

// ---------------------------------------------------------------------
// Esp32LoRaReceiver
// ---------------------------------------------------------------------

Esp32LoRaReceiver* Esp32LoRaReceiver::instance_ = nullptr;

namespace {
// SX127x registers and IRQ flag bits (datasheet section 6.4).
constexpr uint8_t kRegIrqFlags = 0x12;
constexpr uint8_t kIrqRxDone = 0x40;
constexpr uint8_t kIrqPayloadCrcError = 0x20;
// The same SPI settings the LoRa library uses (LORA_DEFAULT_SPI_FREQUENCY).
const SPISettings kLoRaSpi(8E6, MSBFIRST, SPI_MODE0);
// Above loop() (priority 1) so a packet is read as soon as it lands, and
// pinned to the core begin() runs on (loop()'s), so it never runs at the
// same time as loop()'s own LoRa calls (radio init in serviceRadio()).
constexpr UBaseType_t kRxTaskPriority = 5;
constexpr uint32_t kRxTaskStackBytes = 4096;
}  // namespace

Esp32LoRaReceiver::Esp32LoRaReceiver() {
    instance_ = this;
}

void Esp32LoRaReceiver::begin(int ssPin, int dio0Pin) {
    ssPin_ = ssPin;
    if (task_ == nullptr) {
        xTaskCreatePinnedToCore(&Esp32LoRaReceiver::taskEntry, "lora_rx", kRxTaskStackBytes, this,
                                kRxTaskPriority, &task_, xPortGetCoreID());
    }
    pinMode(dio0Pin, INPUT);
    attachInterrupt(digitalPinToInterrupt(dio0Pin), &Esp32LoRaReceiver::onDio0Isr, RISING);
    LoRa.receive(); // continuous receive; DIO0 maps to RxDone
}

void IRAM_ATTR Esp32LoRaReceiver::onDio0Isr() {
    if (instance_ == nullptr || instance_->task_ == nullptr) return;
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(instance_->task_, &woken);
    if (woken == pdTRUE) portYIELD_FROM_ISR();
}

void Esp32LoRaReceiver::taskEntry(void* self) {
    static_cast<Esp32LoRaReceiver*>(self)->taskLoop();
}

void Esp32LoRaReceiver::taskLoop() {
    for (;;) {
        // Blocks until DIO0 fires. Several notifications collapse into one;
        // the radio holds one packet at a time anyway.
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        handleRxDone();
    }
}

uint8_t Esp32LoRaReceiver::readIrqFlags() {
    // RegIrqFlags read without clearing it (the library's parsePacket()
    // clears it below); the library keeps its register access private.
    SPI.beginTransaction(kLoRaSpi);
    digitalWrite(ssPin_, LOW);
    SPI.transfer(kRegIrqFlags & 0x7F);
    uint8_t flags = SPI.transfer(0x00);
    digitalWrite(ssPin_, HIGH);
    SPI.endTransaction();
    return flags;
}

void Esp32LoRaReceiver::handleRxDone() {
    const uint8_t flags = readIrqFlags();
    if ((flags & kIrqRxDone) && (flags & kIrqPayloadCrcError)) {
        crcErrors_.fetch_add(1, std::memory_order_relaxed);
    }

    // parsePacket() clears the IRQ flags and, for a good packet, points the
    // FIFO at it and returns its length (the radio goes to standby). For a
    // bad one it returns 0. Either way receive() below puts the radio back
    // into continuous receive.
    const int packetSize = LoRa.parsePacket();
    if (packetSize > 0) {
        size_t head = head_.load(std::memory_order_relaxed);
        size_t tail = tail_.load(std::memory_order_acquire);
        if (head - tail >= kRingCapacity) {
            // receive() (drained every orchestrator tick()) isn't keeping
            // up; drop rather than overrun the ring.
            droppedByIsr_.fetch_add(1, std::memory_order_relaxed);
        } else {
            RxSlot& slot = ring_[head % kRingCapacity];
            slot.length = 0;
            while (LoRa.available() && slot.length < kMaxPacketBytes) {
                slot.data[slot.length++] = static_cast<uint8_t>(LoRa.read());
            }
            slot.rssi = LoRa.packetRssi();
            slot.snr = LoRa.packetSnr();
            // Publish the slot to the consumer only after it's fully written.
            head_.store(head + 1, std::memory_order_release);
        }
    }
    LoRa.receive();
}

bool Esp32LoRaReceiver::receive(RawPacket& out) {
    size_t tail = tail_.load(std::memory_order_relaxed);
    if (tail == head_.load(std::memory_order_acquire)) {
        return false; // ring buffer empty
    }

    const RxSlot& slot = ring_[tail % kRingCapacity];
    out.data.assign(reinterpret_cast<const char*>(slot.data), slot.length);
    out.rssi = slot.rssi;
    out.snr = slot.snr;

    tail_.store(tail + 1, std::memory_order_release);
    return true;
}

// ---------------------------------------------------------------------
// Esp32MqttClient
// ---------------------------------------------------------------------

Esp32MqttClient::Esp32MqttClient(PubSubClient& client) : client_(client) {
    // PubSubClient.h picks MQTT_CALLBACK_SIGNATURE as a std::function on
    // ESP32 (vs. a bare function pointer on platforms without <functional>),
    // so this capturing lambda can bind directly -- no static instance
    // pointer/trampoline needed here, unlike LoRa.onReceive() in
    // Esp32LoRaReceiver, which only accepts a plain function pointer with no
    // user-data slot.
    client_.setCallback([this](char* topic, uint8_t* payload, unsigned int length) {
        dispatchIncomingMessage(topic, payload, length);
    });
}

void Esp32MqttClient::configure(const std::string& deviceNamePrefix, const std::string& user,
                                 const std::string& pass, const std::string& lwtTopic) {
    deviceNamePrefix_ = deviceNamePrefix;
    user_ = user;
    pass_ = pass;
    lwtTopic_ = lwtTopic;
}

bool Esp32MqttClient::connected() {
    return client_.connected();
}

bool Esp32MqttClient::connect() {
    // Stable per board (device name + MAC), not random: with the same id
    // the broker drops the previous, dead connection at connect and sends
    // its last will "offline" then, before this session says "online". A
    // random id left that old session open until its keepalive ran out, so
    // the will landed after "online" (the orchestrator also corrects that).
    // getEfuseMac() holds the MAC's first byte in its lowest bits, so bits
    // 24-47 are the last three bytes, the part unique to this board.
    uint64_t mac = ESP.getEfuseMac();
    char suffix[7];
    snprintf(suffix, sizeof(suffix), "%06x", static_cast<unsigned>((mac >> 24) & 0xFFFFFF));
    String clientId = String(deviceNamePrefix_.c_str()) + "-" + suffix;
    bool ok = client_.connect(clientId.c_str(), user_.c_str(), pass_.c_str(), lwtTopic_.c_str(), 1,
                               true, "offline");
    // The retained "online" is published by GatewayOrchestrator, after the
    // nodes' availability (see attemptMqttReconnect()).
    return ok;
}

void Esp32MqttClient::disconnect() {
    client_.disconnect();
}

bool Esp32MqttClient::publish(const std::string& topic, const std::string& payload, bool retain) {
    return client_.publish(topic.c_str(), payload.c_str(), retain);
}

bool Esp32MqttClient::subscribe(const std::string& topic, MessageCallback callback) {
    subscriptions_[topic] = std::move(callback);
    return client_.subscribe(topic.c_str());
}

void Esp32MqttClient::dispatchIncomingMessage(char* topic, uint8_t* payload, unsigned int length) {
    auto it = subscriptions_.find(topic);
    if (it == subscriptions_.end()) return;
    it->second(topic, std::string(reinterpret_cast<const char*>(payload), length));
}

void Esp32MqttClient::loop() {
    client_.loop();
}

// ---------------------------------------------------------------------
// Esp32NodeStore
// ---------------------------------------------------------------------

Esp32NodeStore::Esp32NodeStore(Preferences& prefs) : prefs_(prefs) {}

std::string Esp32NodeStore::loadAllowListCsv() {
    return std::string(prefs_.getString("allow", "").c_str());
}

void Esp32NodeStore::saveAllowListCsv(const std::string& csv) {
    prefs_.putString("allow", csv.c_str());
}

std::string Esp32NodeStore::loadNodeVersionsCsv() {
    return std::string(prefs_.getString("swver", "").c_str());
}

void Esp32NodeStore::saveNodeVersionsCsv(const std::string& csv) {
    prefs_.putString("swver", csv.c_str());
}

std::string Esp32NodeStore::loadNodeNamesCsv() {
    return std::string(prefs_.getString("names", "").c_str());
}

void Esp32NodeStore::saveNodeNamesCsv(const std::string& csv) {
    prefs_.putString("names", csv.c_str());
}

// ---------------------------------------------------------------------
// Esp32Display
// ---------------------------------------------------------------------

namespace {

constexpr int kLineHeightPx = 13;    // ArialMT_Plain_10's own line height
constexpr int kFooterTopPx = 52;     // where the footer starts; content must stay above this
constexpr int kScreenWidthPx = 128;

// Truncates `text` (appending "...") until it fits on one physical row, so a
// showLines() entry can never wrap into more rows than the caller accounted
// for and can never collide with the footer drawn below it.
String fitToOneLine(SSD1306& display, const std::string& text) {
    String full(text.c_str());
    if (display.getStringWidth(full) <= kScreenWidthPx) return full;

    std::string truncated = text;
    while (!truncated.empty() &&
           display.getStringWidth(String((truncated + "...").c_str())) > kScreenWidthPx) {
        truncated.pop_back();
    }
    return String((truncated + "...").c_str());
}

} // namespace

Esp32Display::Esp32Display(SSD1306& display, ActivityCallback onActivity)
    : display_(display), onActivity_(onActivity) {}

void Esp32Display::showLines(const std::vector<std::string>& lines) {
    if (onActivity_) onActivity_();

    display_.clear();
    display_.setFont(ArialMT_Plain_10);

    // Each entry is drawn as exactly one physical row (truncated if it
    // doesn't fit), so `y` always advances by a known amount and the loop
    // stops before it would ever draw into the footer's territory below.
    int y = 0;
    for (const auto& line : lines) {
        if (y >= kFooterTopPx) break;
        display_.drawString(0, y, fitToOneLine(display_, line));
        y += kLineHeightPx;
    }

    // Footer: IP address + a coarse signal-strength indicator, drawn on
    // every update (mirrors the gateway's previous drawFooter() helper).
    display_.drawLine(0, 52, 128, 52);
    display_.setFont(ArialMT_Plain_10);
    display_.drawString(0, 54, WiFi.localIP().toString());
    long rssi = WiFi.RSSI();
    int bars = (rssi > -55) ? 4 : (rssi > -65) ? 3 : (rssi > -75) ? 2 : 1;
    if (rssi == 0) bars = 0;
    String signalStr = String(bars) + "/4";
    int strWidth = display_.getStringWidth(signalStr);
    display_.drawString(128 - strWidth, 54, signalStr);

    display_.display();
}

// ---------------------------------------------------------------------
// Esp32Clock
// ---------------------------------------------------------------------

unsigned long Esp32Clock::millis() {
    return ::millis();
}

} // namespace gateway
