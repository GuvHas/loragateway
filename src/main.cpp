#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include "SSD1306.h"
#include <WiFiManager.h>
#include <Preferences.h>
#include <string>
#include <ArduinoOTA.h>
#include <esp_arduino_version.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <atomic>

#include "hal_esp32.h"
#include "orchestrator.h"
#include "payload_parser.h"
#include "log_level.h"

// Serial output filtered by LOG_LEVEL (include/log_level.h).
#define LOGF(level, ...)                                                   \
  do {                                                                     \
    if (gateway::logLevelAllows(LOG_LEVEL, (level))) Serial.printf(__VA_ARGS__); \
  } while (0)
#include "radio_profile.h"

// ==========================================
//        HARDWARE PINS (TTGO LoRa32 V2.1)
// ==========================================
#define SCK_PIN  5
#define MISO_PIN 19
#define MOSI_PIN 27
#define SS_PIN   18
#define RST_PIN  23
#define DI0_PIN  26
// Frequency, spreading factor and the other radio settings are in
// include/radio_profile.h, shared with loratemp.

// ==========================================
//              TIMING CONSTANTS
// ==========================================
#define SCREEN_TIMEOUT_MS      30000
#define MQTT_RECONNECT_MS      5000
#define WIFI_RECONNECT_MS      10000
#define WAKE_ON_SAVE_MS        10000
#define WAKE_ON_PACKET_MS      5000
#define WDT_TIMEOUT_S          30
// WiFiManager's boot-time connect. Must stay well under WDT_TIMEOUT_S: its
// default (0) falls back to WiFi.waitForConnectResult()'s 60 s, so a boot
// while the AP was up but DHCP wasn't answering tripped the watchdog.
#define WIFI_CONNECT_TIMEOUT_S 15
// How long the setup portal stays open after a boot without WiFi before
// handing the radio back to the reconnect loop. It stays open while a phone
// is connected to it. Without a timeout the portal (which switches the WiFi
// station off) stayed up forever and the gateway never rejoined the network.
#define CONFIG_PORTAL_TIMEOUT_S 300

// ==========================================
//              BUFFER SIZES
// ==========================================
#define MQTT_BUFFER_SIZE 1024
#define FIELD_LEN        gateway::kConfigFieldLength  // review Q7: was 40
#define PORT_LEN         6
#define LORA_MAX_PACKET  255

// ==========================================
//              LOGO BITMAP
// ==========================================
const unsigned char my_bitmap_logo1_modified [] PROGMEM = {
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0xa0,0x0a,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x54,0xb5,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x95,
  0x4a,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x80,0x52,0x52,
  0x0a,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x40,0xaa,0xaa,0x02,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xa0,0x4a,0x49,0x01,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x50,0x29,0x55,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x28,0x55,0x15,0x20,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x48,0x49,0x12,0x50,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x54,0xaa,0x0a,0x28,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0xa4,0xaa,0x00,0x08,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0xaa,0x92,0x00,0x8a,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x94,0x54,0x00,0x84,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x52,0x15,0x00,0x45,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x2a,0x05,0x80,0x82,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x4a,0x01,0x40,0xa1,0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x52,
  0x01,0x20,0xa0,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x55,0x00,
  0xa0,0x90,0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x2a,0x00,0x48,
  0x50,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x04,0x00,0x10,0xa8,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x02,0x00,0x14,0x94,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x0a,0xa4,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x05,0xaa,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x09,0x55,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x40,0x05,0x49,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x40,0x02,0x15,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0xa0,0x80,0x12,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x90,0x80,0x14,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x28,0x40,0x05,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x24,0xa0,0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x2a,0x20,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x08,0x50,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x10,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0xfe,0x3f,0xfc,0x7f,0xfc,0xff,0x01,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0xab,0x2a,0x56,0xd5,0x54,0xd7,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x80,0x01,0x60,0x02,0x80,0x00,0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x01,0x00,0x06,0x00,0x00,0x03,0xf8,0x3f,0xfe,0xff,0xc7,0xff,0x01,0x00,
  0x01,0x00,0x02,0x00,0x00,0x02,0x58,0x75,0xae,0xae,0xc6,0xaa,0x03,0x80,0x01,
  0x00,0x02,0x00,0x00,0x02,0x0c,0x20,0x02,0x04,0x4c,0x00,0x02,0x00,0x01,0x00,
  0x06,0x00,0x00,0x03,0x08,0x60,0x06,0x06,0xc4,0x00,0x02,0x00,0x01,0x3e,0x02,
  0xf8,0x00,0x02,0x0c,0x40,0x04,0x04,0x4c,0x00,0x03,0x80,0x01,0x34,0x06,0xa8,
  0x00,0x03,0xf8,0x77,0x06,0x0c,0xc8,0x00,0x02,0x00,0x01,0x60,0x02,0x80,0x00,
  0x02,0xac,0x5a,0x04,0x06,0x4c,0x00,0x02,0x00,0x01,0x20,0x06,0xc0,0x00,0x02,
  0x08,0x00,0x02,0x04,0x44,0x00,0x03,0x80,0x01,0x20,0x02,0x80,0x00,0x03,0x0c,
  0x00,0x06,0x04,0xcc,0x00,0x02,0x00,0x01,0x60,0x06,0x80,0x00,0x02,0x08,0x00,
  0x04,0x0c,0x44,0x00,0x03,0x00,0x6f,0x35,0x54,0xd5,0x00,0x03,0x58,0x55,0x06,
  0x06,0xcc,0x55,0x03,0x00,0xfb,0x1f,0xfc,0x7f,0x00,0x02,0xf8,0x3f,0x02,0x04,
  0xc4,0xff,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x40,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x40,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xc0,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x40,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00
};

// ==========================================
//        DEFAULT / STORAGE VARIABLES
// ==========================================
char mqtt_server[FIELD_LEN] = "";
char mqtt_port[PORT_LEN] = "1883";
char mqtt_user[FIELD_LEN] = "";
char mqtt_pass[FIELD_LEN] = "";
char mqtt_topic[FIELD_LEN] = "lora/incoming";
char device_name[FIELD_LEN] = "LoRaGateway";

bool shouldSaveConfig = false;
unsigned long lastScreenUpdate = 0;
unsigned long screenTimeout = SCREEN_TIMEOUT_MS;
bool isScreenOn = true;
unsigned long lastStatusPublish = 0;
// orchestrator.packetsReceived() at the last status publish: a change means
// a packet arrived since, so the status goes out early (statusPublishDue()).
unsigned long packetsAtLastStatus = 0;
// Global (not function-local) so the config-save handler below can reset it
// when the base topic/device name changes: otherwise gateway-level
// discovery (sensors + the restart button) would keep pointing Home
// Assistant at the old topics/device id until the next reboot, even though
// orchestrator.setIdentity() and clearDiscoveredNodes() already refresh the
// per-node discovery bookkeeping for exactly the same kind of change.
bool gatewayDiscoverySent = false;

// ESP-IDF reason code of the last station disconnect, written from the WiFi
// event task and published in <base>/gateway/state as wifi_disc_reason.
// An independent diagnostic value, so relaxed atomic access is enough;
// volatile alone gives no C++ synchronization across tasks.
std::atomic<int> lastWifiDisconnectReason{0};
// ArduinoOTA (and its mDNS) is started on the first WiFi connection rather
// than in setup(), so OTA by hostname also works after a boot without WiFi.
bool otaStarted = false;
// Set once serviceRadio() has brought the LoRa radio up; published as
// radio_ok in <base>/gateway/state.
bool radioReady = false;

// Forward declaration: Esp32Display (below) invokes this on every display
// update so the existing screen-timeout bookkeeping keeps working without
// that display adapter needing to know about it.
void wakeDisplay(unsigned long duration_ms);

// Forward declaration: passed to the orchestrator (below) as its
// PacketLogCallback, so the full JSON payload is still visible over Serial
// even though the OLED (see Esp32Display::showLines()) only shows a short,
// curated summary of each forwarded reading.
void logForwardedPacket(const std::string& topic, const std::string& payload);

// ==========================================
//             GLOBAL OBJECTS
// ==========================================
SSD1306 display(0x3C, 21, 22);
WiFiClient espClient;
PubSubClient client(espClient);
Preferences preferences;
WiFiManager wm;

// Hardware Abstraction Layer adapters (include/hal_esp32.h) and the
// orchestrator that owns all WiFi/LoRa/MQTT/allowlist business logic
// (include/orchestrator.h, unit-tested natively in test/test_orchestrator).
gateway::Esp32WifiRadio wifiRadio;
gateway::Esp32LoRaReceiver loRaReceiver;
gateway::Esp32MqttClient mqttAdapter(client);
gateway::Esp32NodeStore nodeStore(preferences);
gateway::Esp32Display esp32Display(display, []() { wakeDisplay(WAKE_ON_PACKET_MS); });
gateway::Esp32Clock esp32Clock;

gateway::GatewayOrchestrator orchestrator(wifiRadio, loRaReceiver, mqttAdapter, nodeStore,
                                           esp32Display, esp32Clock, std::string(device_name),
                                           std::string(mqtt_topic), MQTT_RECONNECT_MS,
                                           WIFI_RECONNECT_MS, logForwardedPacket);

// WiFiManager Parameters
WiFiManagerParameter custom_device_name("devname", "Device Name", "LoRaGateway", FIELD_LEN);
WiFiManagerParameter custom_mqtt_server("server", "MQTT Server IP", "", FIELD_LEN);
WiFiManagerParameter custom_mqtt_port("port", "MQTT Port", "1883", PORT_LEN);
WiFiManagerParameter custom_mqtt_user("user", "MQTT User", "", FIELD_LEN);
WiFiManagerParameter custom_mqtt_pass("pass", "MQTT Password", "", FIELD_LEN);
WiFiManagerParameter custom_mqtt_topic("topic", "MQTT Base Topic", "lora/incoming", FIELD_LEN);

void saveConfigCallback () {
  LOGF(gateway::kLogInfo, "Settings changed via Web Portal!\n");
  shouldSaveConfig = true;
}

// ==========================================
//          SAFE STRING HELPERS
// ==========================================

void safeCopy(char* dest, const char* src, size_t destSize) {
  strncpy(dest, src, destSize - 1);
  dest[destSize - 1] = '\0';
}

gateway::GatewayIdentity currentGatewayIdentity() {
  return gateway::GatewayIdentity{std::string(device_name), std::string(mqtt_topic)};
}

// "1d 2h 3m 4s"-style formatting for the /devices live-metrics panel;
// omits leading zero units (e.g. "45s" alone once uptime is under a minute).
String formatUptime(unsigned long totalSeconds) {
  unsigned long days = totalSeconds / 86400;
  unsigned long hours = (totalSeconds % 86400) / 3600;
  unsigned long minutes = (totalSeconds % 3600) / 60;
  unsigned long seconds = totalSeconds % 60;

  String out;
  if (days > 0) out += String(days) + "d ";
  if (days > 0 || hours > 0) out += String(hours) + "h ";
  if (days > 0 || hours > 0 || minutes > 0) out += String(minutes) + "m ";
  out += String(seconds) + "s";
  return out;
}

// ==========================================
//         DEVICE MANAGEMENT WEB PAGE
// ==========================================
// "Last heard 3m 12s ago · RSSI -97 dBm · SNR 4.5 dB · loss 1.0 %" for an
// approved node, or "Not heard since the gateway started".
String nodeStatsHtml(const std::string& id) {
  auto s = orchestrator.nodeLinkSummary(id);
  if (!s) return "<span class='stats'>Not heard since the gateway started</span>";
  String out = String("<span class='stats") + (s->online ? "" : " off") + "'>";
  out += "Last heard " + formatUptime(s->msSinceLastRx / 1000) + " ago";
  if (!s->online) out += " (offline)";
  out += " &middot; RSSI " + String(s->rssi) + " dBm";
  out += " &middot; SNR " + String(s->snr, 1) + " dB";
  if (s->lossPct) out += " &middot; loss " + String(*s->lossPct, 1) + " %";
  out += "</span>";
  return out;
}

void handleDevicesPage() {
  String html = "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>";
  html += "<title>Device Management</title>";
  html += "<style>";
  html += "body{font-family:sans-serif;margin:20px;background:#1a1a2e;color:#e0e0e0;}";
  html += "h1{color:#0fbcf9;}h2{color:#aaa;border-bottom:1px solid #333;padding-bottom:5px;}";
  html += ".dev{display:flex;justify-content:space-between;align-items:center;padding:10px;margin:5px 0;background:#16213e;border-radius:6px;}";
  html += ".dev .name{font-size:1.1em;font-weight:bold;}";
  html += ".btn{padding:8px 16px;border:none;border-radius:4px;cursor:pointer;font-size:0.9em;text-decoration:none;color:#fff;}";
  html += ".approve{background:#27ae60;}.remove{background:#c0392b;}.clear{background:#2980b9;}";
  html += ".none{color:#666;font-style:italic;padding:10px;}";
  html += ".dev form{display:flex;gap:6px;align-items:center;flex-wrap:wrap;}";
  html += ".dev input[type=text]{padding:7px;border-radius:4px;border:1px solid #444;background:#0f1a30;color:#e0e0e0;}";
  html += ".save{background:#2980b9;}.id{color:#888;font-size:0.85em;margin-left:6px;}";
  html += "a.back{color:#0fbcf9;display:inline-block;margin-top:15px;}";
  html += ".stats{color:#aaa;font-size:0.85em;display:block;margin-top:3px;font-weight:normal;}";
  html += ".off{color:#e67e22;}";
  html += "</style></head><body>";
  html += "<h1>Device Management</h1>";

  // --- Live gateway metrics ---
  html += "<h2>Gateway Status</h2>";
  html += "<div class='dev'><span class='name'>Uptime</span><span>" + formatUptime(millis() / 1000) +
          "</span></div>";
  html += "<div class='dev'><span class='name'>WiFi RSSI</span><span>" + String(WiFi.RSSI()) +
          " dBm</span></div>";
  html += "<div class='dev'><span class='name'>Queue Depth</span><span>" +
          String(orchestrator.queuedMessageCount()) + "</span></div>";
  html += "<div class='dev'><span class='name'>Packets Dropped</span><span>" +
          String(orchestrator.droppedMessageCount()) + "</span></div>";
  html += "<div class='dev'><span class='name'>Discovered Nodes</span>";
  html += "<form method='post' action='/clear-discovered'><button class='btn clear' type='submit'>Clear Discovered Nodes</button></form></div>";

  // --- Pending (unapproved) nodes ---
  // Node ids come from unauthenticated LoRa packets. Display text and form
  // field values are HTML-escaped (gateway::htmlEscape); the browser encodes
  // field values for the request itself. Approve, remove, rename and clear
  // are POST forms (review O7): as GET links, any page opened on the LAN
  // could trigger them with a link or an <img>.
  html += "<h2>Pending Devices</h2>";
  auto pendingIds = orchestrator.pendingNodeIds();
  if (pendingIds.empty()) {
    html += "<div class='none'>No new devices detected yet.</div>";
  } else {
    for (const auto& id : pendingIds) {
      String name = String(gateway::htmlEscape(id).c_str());
      html += "<div class='dev'><span class='name'>" + name + "</span>";
      html += "<form method='post' action='/approve'><input type='hidden' name='id' value='" + name + "'>";
      html += "<button class='btn approve' type='submit'>Approve</button></form></div>";
    }
  }

  // --- Approved nodes ---
  html += "<h2>Approved Devices</h2>";
  if (orchestrator.allowList().entries().empty()) {
    html += "<div class='none'>No approved devices.</div>";
  } else {
    // Each row has a name field: the friendly name Home Assistant shows for
    // the node (see GatewayOrchestrator::setNodeName()). The id stays the
    // key; a form field value only needs HTML-escaping, the browser encodes
    // it for the request.
    for (const auto& entry : orchestrator.allowList().entries()) {
      String id = String(gateway::htmlEscape(entry).c_str());
      std::string friendly = orchestrator.nodeName(entry);
      html += "<div class='dev'><span class='name'>";
      if (friendly.empty()) {
        html += id;
      } else {
        html += String(gateway::htmlEscape(friendly).c_str());
        html += "<span class='id'>" + id + "</span>";
      }
      html += nodeStatsHtml(entry);
      html += "</span><form method='post' action='/rename'>";
      html += "<input type='hidden' name='id' value='" + id + "'>";
      html += "<input type='text' name='name' maxlength='" + String(static_cast<unsigned>(gateway::kMaxNodeNameLength)) +
              "' placeholder='Name in Home Assistant' value='" + String(gateway::htmlEscape(friendly).c_str()) + "'>";
      html += "<button class='btn save' type='submit'>Save</button>";
      html += "<button class='btn remove' type='submit' formaction='/remove'>Remove</button></form></div>";
    }
  }

  html += "<a class='back' href='/'>Back to settings</a>";
  html += "</body></html>";
  wm.server->send(200, "text/html", html);
}

// Refuses a cross-site browser POST (see gateway::isSameOriginRequest()).
// Returns true when the caller may go on.
bool acceptDevicesPost() {
  std::string origin = wm.server->header("Origin").c_str();
  std::string host = wm.server->header("Host").c_str();
  if (gateway::isSameOriginRequest(origin, host)) return true;
  wm.server->send(403, "text/plain", "Forbidden");
  return false;
}

void redirectToDevices() {
  wm.server->sendHeader("Location", "/devices", true);
  wm.server->send(303, "text/plain", "Redirecting...");
}

void handleApprove() {
  if (!acceptDevicesPost()) return;
  if (wm.server->hasArg("id")) {
    orchestrator.approveNode(wm.server->arg("id").c_str());
  }
  redirectToDevices();
}

void handleRemove() {
  if (!acceptDevicesPost()) return;
  if (wm.server->hasArg("id")) {
    orchestrator.removeNode(wm.server->arg("id").c_str());
  }
  redirectToDevices();
}

// Sets or clears an approved node's friendly name from the /devices form.
void handleRename() {
  if (!acceptDevicesPost()) return;
  if (wm.server->hasArg("id") && wm.server->hasArg("name")) {
    orchestrator.setNodeName(wm.server->arg("id").c_str(), wm.server->arg("name").c_str());
  }
  redirectToDevices();
}

// Forces every node to re-run Home Assistant auto-discovery on its next
// packet (see GatewayOrchestrator::clearDiscoveredNodes()). Does not touch
// the allowlist -- approved nodes stay approved, this only clears the
// "already discovered" bookkeeping.
void handleClearDiscovered() {
  if (!acceptDevicesPost()) return;
  orchestrator.clearDiscoveredNodes();
  redirectToDevices();
}

// WiFiManager creates a new web server each time a portal starts, so the
// device management routes must be registered again every time.
void registerWebRoutes() {
  if (!wm.server) return;
  // Origin and Host are read by acceptDevicesPost(); WebServer keeps only
  // the headers it is asked to collect.
  static const char* kHeaders[] = {"Origin", "Host"};
  wm.server->collectHeaders(kHeaders, 2);
  wm.server->on("/devices", handleDevicesPage);
  // State-changing actions are POST only (review O7); a GET gets a 404.
  wm.server->on("/approve", HTTP_POST, handleApprove);
  wm.server->on("/remove",  HTTP_POST, handleRemove);
  wm.server->on("/rename",  HTTP_POST, handleRename);
  wm.server->on("/clear-discovered", HTTP_POST, handleClearDiscovered);
}

// Brings up what needs a network once WiFi is connected: the settings and
// /devices web pages (again, if the setup portal timed out and took its
// server down) and OTA.
void ensureNetworkServices() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (!wm.getConfigPortalActive() && !wm.getWebPortalActive()) {
    wm.startWebPortal();
    registerWebRoutes();
  }
  if (!otaStarted) {
    ArduinoOTA.begin();
    otaStarted = true;
  }
}

// ==========================================
//           HELPER FUNCTIONS
// ==========================================

// Drawn without waiting: the old 5 s hold ran before LoRa was listening, so
// packets sent during every reboot and OTA restart were lost (review Q7).
// The logo stays up until setup() writes its next status screen.
void present_logo() {
  display.clear();
  display.displayOn();
  display.drawXbm(0,0,112,64,my_bitmap_logo1_modified);
  display.display();
}

void setup_display() {
  display.init();
  display.flipScreenVertically();
  display.setFont(ArialMT_Plain_10);
}

void wakeDisplay(unsigned long duration_ms) {
  display.displayOn();
  isScreenOn = true;
  lastScreenUpdate = millis();
  screenTimeout = duration_ms;
}

// The OLED only shows a short summary of each forwarded reading (see
// Esp32Display::showLines()), so the full JSON is logged here instead —
// this is the orchestrator's PacketLogCallback, fired for every packet
// that's successfully parsed and routed to an approved node.
void logForwardedPacket(const std::string& topic, const std::string& payload) {
  LOGF(gateway::kLogDebug, "RX %s: %s\n", topic.c_str(), payload.c_str());
}

// ==========================================
//         GATEWAY STATUS PUBLISHING
// ==========================================
// Per-node auto-discovery, LoRa ingestion/routing, sensor-state publishing
// and MQTT reconnect are all owned by `orchestrator` (see
// include/orchestrator.h). What's left here is the gateway's own periodic
// diagnostic status, which isn't part of that per-packet flow.

void publishGatewayStatus() {
  if (!orchestrator.online()) return;

  gateway::GatewayStats stats;
  // esp_timer is 64-bit; millis() wraps after 49.7 days, which would look
  // like a reboot in Home Assistant.
  stats.uptimeSeconds = static_cast<unsigned long>(esp_timer_get_time() / 1000000LL);
  stats.freeHeapBytes = ESP.getFreeHeap();
  stats.minFreeHeapBytes = ESP.getMinFreeHeap();
  stats.wifiRssi = WiFi.RSSI();
  stats.packetsReceived = orchestrator.packetsReceived();
  stats.ipAddress = WiFi.localIP().toString().c_str();
  stats.onlyKnownNodes = !orchestrator.allowList().entries().empty();
  stats.queueDepth = orchestrator.queuedMessageCount();
  stats.packetsDropped = orchestrator.droppedMessageCount();
  stats.wifiReconnects = orchestrator.wifiReconnectAttempts();
  stats.wifiDisconnectReason = lastWifiDisconnectReason.load(std::memory_order_relaxed);
  stats.rxRingDrops = loRaReceiver.droppedByIsr();
  stats.rxCrcErrors = loRaReceiver.crcErrors();
  stats.resetReason = static_cast<int>(esp_reset_reason());
  stats.radioReady = radioReady;

  gateway::MqttMessage msg = gateway::buildGatewayStatusMessage(currentGatewayIdentity(), stats);
  mqttAdapter.publish(msg.topic, msg.payload, true);
}

// True only if every discovery config was written; the caller retries on
// the next status interval otherwise.
bool sendGatewayDiscovery() {
  const auto identity = currentGatewayIdentity();
  return gateway::publishAllRetained(mqttAdapter, gateway::buildGatewayDiscoveryMessages(identity)) &&
         gateway::publishAllRetained(mqttAdapter, gateway::buildGatewayCommandDiscoveryMessages(identity));
}

// Task watchdog: panic (and so reboot) if loop() stops calling
// esp_task_wdt_reset() for WDT_TIMEOUT_S.
//
// Arduino core 3.x (platform 8.x, ESP-IDF 5) takes a config struct, and the
// core has already started the watchdog with a 5 s default by the time setup()
// runs, so esp_task_wdt_init() would fail with ESP_ERR_INVALID_STATE. Reconfigure
// it instead, and init only if it is not running. Core 0's idle task stays
// watched, as it was under core 2.x's sdkconfig.
void setupWatchdog() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wdtConfig = {
    .timeout_ms = WDT_TIMEOUT_S * 1000,
    .idle_core_mask = (1 << 0),
    .trigger_panic = true,
  };
  if (esp_task_wdt_reconfigure(&wdtConfig) == ESP_ERR_INVALID_STATE) {
    esp_task_wdt_init(&wdtConfig);
  }
#else
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
#endif
  esp_task_wdt_add(NULL);
}

// Brings the LoRa radio up, retrying every kRadioInitRetryMs from loop()
// while LoRa.begin() fails. It used to `while (1)` in setup(), which starved
// the task watchdog and rebooted the gateway before WiFi, MQTT diagnostics
// or OTA were available. SPI.begin() and LoRa.setPins() stay in setup().

void serviceRadio() {
  static bool attempted = false;
  static uint32_t lastAttemptMs = 0;
  const uint32_t now = millis();
  if (!gateway::radioInitDue(radioReady, attempted, lastAttemptMs, now)) return;
  attempted = true;
  lastAttemptMs = now;

  if (!LoRa.begin(kRadioProfile.frequencyHz)) {
    LOGF(gateway::kLogError, "LoRa init failed; retrying in 30 s\n");
    wakeDisplay(SCREEN_TIMEOUT_MS);
    display.clear();
    display.drawString(0, 0, "LoRa Hardware Fail!");
    display.drawString(0, 15, "Retrying in 30 s");
    display.display();
    return;
  }
  // Every setting applied explicitly rather than left to library defaults,
  // so the gateway matches the nodes' radio_profile.h exactly.
  LoRa.setSpreadingFactor(kRadioProfile.spreadingFactor);
  LoRa.setSignalBandwidth(kRadioProfile.bandwidthHz);
  LoRa.setCodingRate4(kRadioProfile.codingRateDenominator);
  LoRa.setPreambleLength(kRadioProfile.preambleSymbols);
  LoRa.setSyncWord(kRadioProfile.syncWord);
  if (kRadioProfile.crc) {
    LoRa.enableCrc();
  } else {
    LoRa.disableCrc();
  }

  // Switches from polling LoRa.parsePacket() (once per loop() iteration) to
  // an interrupt-driven receive via the SX1276's DIO0 pin, so a packet
  // arriving while loop() is stuck in blocking MQTT/network I/O still gets
  // captured instead of missed. See Esp32LoRaReceiver::begin() and its
  // class comment in hal_esp32.h.
  loRaReceiver.begin(SS_PIN, DI0_PIN);
  radioReady = true;
}

// ==========================================
//                 SETUP
// ==========================================
void setup() {
#if LOG_LEVEL > 0
  Serial.begin(115200);
#endif
  // WiFiManager logs straight to Serial; quiet below the debug level.
  wm.setDebugOutput(gateway::wifiManagerDebugEnabled(LOG_LEVEL));

  setupWatchdog();

  setup_display();
  present_logo();
  wakeDisplay(SCREEN_TIMEOUT_MS);

  preferences.begin("loraconf", false);
  if(preferences.getString("server", "").length() > 0){
     preferences.getString("server").toCharArray(mqtt_server, FIELD_LEN);
     preferences.getString("port").toCharArray(mqtt_port, PORT_LEN);
     preferences.getString("user").toCharArray(mqtt_user, FIELD_LEN);
     preferences.getString("pass").toCharArray(mqtt_pass, FIELD_LEN);
     preferences.getString("topic").toCharArray(mqtt_topic, FIELD_LEN);
  }
  if(preferences.getString("devname", "").length() > 0){
     preferences.getString("devname").toCharArray(device_name, FIELD_LEN);
  }

  orchestrator.setIdentity(device_name, mqtt_topic);
  mqttAdapter.configure(device_name, mqtt_user, mqtt_pass,
                         gateway::availabilityTopic(std::string(mqtt_topic)));
  orchestrator.begin(); // loads the persisted allowlist via nodeStore

  WiFi.setHostname(device_name);
  // With more than one AP on the SSID, join the strongest rather than the
  // first one heard; the ESP32 does not roam afterwards.
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.onEvent([](WiFiEvent_t event, WiFiEventInfo_t info) {
    lastWifiDisconnectReason.store(info.wifi_sta_disconnected.reason, std::memory_order_relaxed);
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);

  custom_mqtt_server.setValue(mqtt_server, FIELD_LEN);
  custom_mqtt_port.setValue(mqtt_port, PORT_LEN);
  custom_mqtt_user.setValue(mqtt_user, FIELD_LEN);
  custom_mqtt_pass.setValue(mqtt_pass, FIELD_LEN);
  custom_mqtt_topic.setValue(mqtt_topic, FIELD_LEN);
  custom_device_name.setValue(device_name, FIELD_LEN);

  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, SS_PIN);
  LoRa.setPins(SS_PIN, RST_PIN, DI0_PIN);
  // A failed init no longer halts here: setup() continues so WiFi, MQTT
  // (radio_ok in the status) and OTA come up, and loop() retries.
  serviceRadio();

  wm.setConfigPortalBlocking(false);
  wm.setConnectTimeout(WIFI_CONNECT_TIMEOUT_S);
  wm.setConfigPortalTimeout(CONFIG_PORTAL_TIMEOUT_S);
  wm.setAPClientCheck(true);
  wm.setSaveConfigCallback(saveConfigCallback);

  // Add "Manage Devices" link to the main portal menu
  const char* menu[] = {"wifi", "param", "info", "custom", "exit"};
  wm.setMenu(menu, 5);
  wm.setCustomMenuHTML("<form action='/devices' method='get'><button type='submit'>Manage Devices</button></form>");

  wm.addParameter(&custom_device_name);
  wm.addParameter(&custom_mqtt_server);
  wm.addParameter(&custom_mqtt_port);
  wm.addParameter(&custom_mqtt_user);
  wm.addParameter(&custom_mqtt_pass);
  wm.addParameter(&custom_mqtt_topic);

  display.clear();
  display.drawString(0, 0, "Connecting WiFi...");
  display.drawString(0, 15, "AP: LoRaGateway-Setup");
  display.display();

  esp_task_wdt_reset(); // autoConnect can take up to WIFI_CONNECT_TIMEOUT_S
  if(wm.autoConnect("LoRaGateway-Setup")) {
      LOGF(gateway::kLogInfo, "WiFi Connected!\n");
  } else {
      LOGF(gateway::kLogInfo, "WiFi Portal Active\n");
  }
  esp_task_wdt_reset();

  // Mains powered: modem sleep only adds missed beacons and latency.
  WiFi.setSleep(false);

  if (wm.getConfigPortalActive()) {
    registerWebRoutes(); // on the setup portal's server
  }
  // Web pages and OTA start from loop() via ensureNetworkServices(), after
  // ArduinoOTA.setHostname() below: ArduinoOTA.begin() fixes the mDNS
  // hostname, and a later setHostname() is ignored.

  client.setServer(mqtt_server, atoi(mqtt_port));
  client.setBufferSize(MQTT_BUFFER_SIZE);

  // Setup OTA updates
  ArduinoOTA.setHostname(device_name);
  ArduinoOTA.onStart([]() {
    display.displayOn();
    display.clear();
    display.drawString(0, 0, "OTA Update...");
    display.display();
  });
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    int pct = progress / (total / 100);
    display.clear();
    display.drawString(0, 0, "OTA Update...");
    display.drawProgressBar(0, 20, 120, 10, pct);
    display.drawString(0, 35, String(pct) + "%");
    display.display();
  });
  ArduinoOTA.onEnd([]() {
    display.clear();
    display.drawString(0, 0, "OTA Complete!");
    display.drawString(0, 15, "Rebooting...");
    display.display();
  });
  ArduinoOTA.onError([](ota_error_t error) {
    display.clear();
    display.drawString(0, 0, "OTA Failed!");
    display.display();
    LOGF(gateway::kLogError, "OTA Error[%u]\n", error);
  });
  // ArduinoOTA.begin() is in ensureNetworkServices(), once WiFi is up.

  display.clear();
  display.setFont(ArialMT_Plain_16);
  display.drawString(0, 0, "Gateway Ready");
  display.setFont(ArialMT_Plain_10);
  display.drawString(0, 20, "IP: " + WiFi.localIP().toString());
  display.drawString(0, 35, "Screen off in 30s");
  display.display();
}

// ==========================================
//                 LOOP
// ==========================================
void loop() {
  esp_task_wdt_reset();

  wm.process();
  serviceRadio();
  ensureNetworkServices();
  if (otaStarted) ArduinoOTA.handle();

  if (isScreenOn && (millis() - lastScreenUpdate > screenTimeout)) {
    display.displayOff();
    isScreenOn = false;
  }

  if (shouldSaveConfig) {
    shouldSaveConfig = false;
    wakeDisplay(WAKE_ON_SAVE_MS);
    display.clear();
    display.drawString(0,0, "Saving Settings...");
    display.display();

    String new_name = String(custom_device_name.getValue());
    bool nameChanged = (new_name != String(device_name));

    safeCopy(mqtt_server, custom_mqtt_server.getValue(), sizeof(mqtt_server));
    safeCopy(mqtt_port,   custom_mqtt_port.getValue(),   sizeof(mqtt_port));
    safeCopy(mqtt_user,   custom_mqtt_user.getValue(),   sizeof(mqtt_user));
    safeCopy(mqtt_pass,   custom_mqtt_pass.getValue(),   sizeof(mqtt_pass));
    safeCopy(mqtt_topic,  custom_mqtt_topic.getValue(),  sizeof(mqtt_topic));
    safeCopy(device_name, custom_device_name.getValue(), sizeof(device_name));

    preferences.putString("server", mqtt_server);
    preferences.putString("port", mqtt_port);
    preferences.putString("user", mqtt_user);
    preferences.putString("pass", mqtt_pass);
    preferences.putString("topic", mqtt_topic);
    preferences.putString("devname", device_name);

    orchestrator.setIdentity(device_name, mqtt_topic);
    orchestrator.clearDiscoveredNodes();
    // Same reasoning as clearDiscoveredNodes() above, but for the gateway's
    // own discovery (sensors + restart button) rather than per-node: without
    // this, Home Assistant would keep the old topic/device id cached from
    // before this change until the gateway is manually rebooted, silently
    // breaking the restart button in the meantime.
    gatewayDiscoverySent = false;
    mqttAdapter.configure(device_name, mqtt_user, mqtt_pass,
                           gateway::availabilityTopic(std::string(mqtt_topic)));
    client.setServer(mqtt_server, atoi(mqtt_port));
    mqttAdapter.disconnect();

    if (nameChanged) {
      WiFi.setHostname(device_name);
      ArduinoOTA.setHostname(device_name);
      WiFi.disconnect();
      WiFi.reconnect();
    }
  }

  // WiFi reconnect (with backoff), LoRa ingestion, allowlist/routing
  // decisions, sensor-state and discovery publishing, the store-and-forward
  // queue, and MQTT connect/backoff all live in the orchestrator
  // (include/orchestrator.h), unit-tested natively in test/test_orchestrator.
  // The setup portal owns the radio while it is open (see
  // CONFIG_PORTAL_TIMEOUT_S); WiFi recovery resumes once it closes.
  orchestrator.setWifiRecoveryEnabled(!wm.getConfigPortalActive());
  orchestrator.tick();

  // Home Assistant restarted: resend the gateway's own discovery now rather
  // than never (node discovery is already reset inside the orchestrator).
  if (orchestrator.takeHomeAssistantRestart()) {
    gatewayDiscoverySent = false;
    lastStatusPublish = millis() - gateway::kStatusPublishIntervalMs;
  }

  // online(), not mqttAdapter.connected(): PubSubClient keeps reporting
  // connected over a dead socket after WiFi drops.
  // Every minute, and within kStatusAfterRxMinGapMs (5 s) of a received
  // packet, so packets_rx in HA follows the radio.
  const bool rxSinceStatus = orchestrator.packetsReceived() != packetsAtLastStatus;
  if (orchestrator.online() &&
      gateway::statusPublishDue(lastStatusPublish, millis(), rxSinceStatus)) {
    lastStatusPublish = millis();
    packetsAtLastStatus = orchestrator.packetsReceived();
    if (!gatewayDiscoverySent) {
      gatewayDiscoverySent = sendGatewayDiscovery();
    }
    publishGatewayStatus();
  }

  // Set by GatewayOrchestrator when a valid restart command arrives on the
  // gateway's command topic, or after WiFi has been down for
  // kWifiOfflineRestartMs (see restartReason()) (see gatewayCommandTopic() and the HA "Restart"
  // button discovery in buildGatewayCommandDiscoveryMessages()). Actually
  // restarting the hardware is this file's job, not the orchestrator's,
  // since that's not something a hardware-free, natively-tested class
  // should do itself.
  if (orchestrator.restartRequested()) {
    display.displayOn();
    display.clear();
    display.drawString(0, 0, "Restart requested");
    display.drawString(0, 15, orchestrator.restartReason().c_str());
    display.display();
    LOGF(gateway::kLogError, "Restarting (%s)...\n", orchestrator.restartReason().c_str());
    delay(500); // let the OLED/Serial message actually be seen before rebooting
    ESP.restart();
  }
}
