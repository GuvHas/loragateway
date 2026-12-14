#include <unity.h>

#include <ArduinoJson.h>

#include <cstring>

#include "radio_profile.h"
#include "payload_parser.h"
#include "log_level.h"

using namespace gateway;

void setUp(void) {}
void tearDown(void) {}

// ---------------------------------------------------------------------
// parseSensorPayload: the sensor payload contract from the loratemp node
// ---------------------------------------------------------------------

static void test_parse_success_payload(void) {
    const char* json =
        R"({"id":"node_name","t":22.5,"h":45.0,"v":4.1,"boot":12,"seq":10,"lb":0,"err":"none"})";
    ParseResult result = parseSensorPayload(json);

    TEST_ASSERT_TRUE(result.ok());
    TEST_ASSERT_EQUAL_STRING("node_name", result.reading.id.c_str());
    TEST_ASSERT_TRUE(result.reading.temperatureC.has_value());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 22.5f, *result.reading.temperatureC);
    TEST_ASSERT_TRUE(result.reading.humidityPct.has_value());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 45.0f, *result.reading.humidityPct);
    TEST_ASSERT_TRUE(result.reading.batteryVoltage.has_value());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 4.1f, *result.reading.batteryVoltage);
    TEST_ASSERT_EQUAL_UINT32(12, result.reading.bootCount);
    TEST_ASSERT_EQUAL_UINT32(10, result.reading.seq);
    TEST_ASSERT_TRUE(result.reading.hasSeq);
    TEST_ASSERT_FALSE(result.reading.lowBattery);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(SensorError::None), static_cast<int>(result.reading.err));
    TEST_ASSERT_EQUAL_STRING("none", result.reading.rawErr.c_str());
}

static void test_parse_dht_failure_payload_keeps_t_and_h_null(void) {
    const char* json =
        R"({"id":"node_name","t":null,"h":null,"v":4.1,"boot":13,"seq":11,"lb":0,"err":"dht"})";
    ParseResult result = parseSensorPayload(json);

    TEST_ASSERT_TRUE(result.ok());
    TEST_ASSERT_FALSE(result.reading.temperatureC.has_value());
    TEST_ASSERT_FALSE(result.reading.humidityPct.has_value());
    TEST_ASSERT_TRUE(result.reading.batteryVoltage.has_value());
    TEST_ASSERT_EQUAL_INT(static_cast<int>(SensorError::Dht), static_cast<int>(result.reading.err));
    TEST_ASSERT_EQUAL_STRING("dht", result.reading.rawErr.c_str());
}

static void test_parse_low_battery_payload(void) {
    const char* json =
        R"({"id":"node_name","t":22.5,"h":45.0,"v":3.2,"boot":14,"seq":12,"lb":1,"err":"none"})";
    ParseResult result = parseSensorPayload(json);

    TEST_ASSERT_TRUE(result.ok());
    TEST_ASSERT_TRUE(result.reading.lowBattery);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.2f, *result.reading.batteryVoltage);
}

static void test_parse_defaults_when_optional_fields_missing(void) {
    ParseResult result = parseSensorPayload(std::string(R"({"id":"minimal"})"));

    TEST_ASSERT_TRUE(result.ok());
    TEST_ASSERT_FALSE(result.reading.temperatureC.has_value());
    TEST_ASSERT_FALSE(result.reading.humidityPct.has_value());
    TEST_ASSERT_FALSE(result.reading.batteryVoltage.has_value());
    TEST_ASSERT_EQUAL_UINT32(0, result.reading.bootCount);
    TEST_ASSERT_EQUAL_UINT32(0, result.reading.seq);
    // A payload that never sends "seq" at all must be distinguishable from
    // one that legitimately sends seq:0 -- see SensorReading::hasSeq.
    TEST_ASSERT_FALSE(result.reading.hasSeq);
    TEST_ASSERT_FALSE(result.reading.lowBattery);
    TEST_ASSERT_EQUAL_STRING("none", result.reading.rawErr.c_str());
    // No "sw" in the payload at all -- the overwhelmingly common case, since
    // nodes only send it on a cold-boot packet.
    TEST_ASSERT_FALSE(result.reading.swVersion.has_value());
}

// A node only sends "sw" on its cold-boot packet (bootCount == 0), to avoid
// spending airtime/battery repeating a value that can't have changed since
// the last transmission from an already-running node.
static void test_parse_cold_boot_sw_field_is_captured(void) {
    ParseResult result =
        parseSensorPayload(std::string(R"({"id":"kitchen","boot":0,"seq":0,"sw":"a1b2c3d"})"));

    TEST_ASSERT_TRUE(result.ok());
    TEST_ASSERT_TRUE(result.reading.swVersion.has_value());
    TEST_ASSERT_EQUAL_STRING("a1b2c3d", result.reading.swVersion->c_str());
}

static void test_parse_sw_wrong_type_is_rejected(void) {
    ParseResult result = parseSensorPayload(std::string(R"({"id":"n1","sw":123})"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::WrongType), static_cast<int>(result.error));
}

static void test_parse_empty_string_is_invalid_json(void) {
    ParseResult result = parseSensorPayload("", 0);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::InvalidJson), static_cast<int>(result.error));
}

static void test_parse_truncated_json_is_invalid_json(void) {
    const char* json = R"({"id":"node_name","t":22.5,"h":)"; // cut mid-value
    ParseResult result = parseSensorPayload(json, strlen(json));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::InvalidJson), static_cast<int>(result.error));
}

static void test_parse_garbage_bytes_is_invalid_json(void) {
    const char raw[] = {0x01, 0x02, (char)0xff, 0x00};
    ParseResult result = parseSensorPayload(raw, sizeof(raw) - 1);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::InvalidJson), static_cast<int>(result.error));
}

static void test_parse_non_object_json_is_rejected(void) {
    ParseResult result = parseSensorPayload(std::string("[1,2,3]"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::NotAnObject), static_cast<int>(result.error));
}

static void test_parse_missing_id_is_rejected(void) {
    ParseResult result = parseSensorPayload(std::string(R"({"t":22.5,"h":45.0})"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::MissingId), static_cast<int>(result.error));
}

static void test_parse_id_wrong_type_is_rejected(void) {
    ParseResult result = parseSensorPayload(std::string(R"({"id":12345})"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::WrongType), static_cast<int>(result.error));
}

static void test_parse_blank_id_is_rejected(void) {
    ParseResult result = parseSensorPayload(std::string(R"({"id":"   "})"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::EmptyId), static_cast<int>(result.error));
}

static void test_parse_temperature_wrong_type_is_rejected(void) {
    ParseResult result = parseSensorPayload(std::string(R"({"id":"n1","t":"warm"})"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::WrongType), static_cast<int>(result.error));
}

static void test_parse_humidity_wrong_type_is_rejected(void) {
    ParseResult result = parseSensorPayload(std::string(R"({"id":"n1","h":true})"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::WrongType), static_cast<int>(result.error));
}

static void test_parse_boot_wrong_type_is_rejected(void) {
    ParseResult result = parseSensorPayload(std::string(R"({"id":"n1","boot":"twelve"})"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::WrongType), static_cast<int>(result.error));
}

static void test_parse_negative_boot_is_rejected(void) {
    ParseResult result = parseSensorPayload(std::string(R"({"id":"n1","boot":-1})"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::WrongType), static_cast<int>(result.error));
}

static void test_parse_fractional_boot_is_rejected(void) {
    // boot/seq are contractually non-negative integers; a fractional value
    // must not be silently truncated (e.g. 1.5 -> 1).
    ParseResult result = parseSensorPayload(std::string(R"({"id":"n1","boot":1.5})"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::WrongType), static_cast<int>(result.error));
}

static void test_parse_boot_overflow_is_rejected(void) {
    ParseResult result = parseSensorPayload(std::string(R"({"id":"n1","boot":1e20})"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::WrongType), static_cast<int>(result.error));
}

static void test_parse_lb_out_of_range_is_rejected(void) {
    ParseResult result = parseSensorPayload(std::string(R"({"id":"n1","lb":5})"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::WrongType), static_cast<int>(result.error));
}

static void test_parse_lb_fractional_is_rejected(void) {
    // as<int>() would truncate 0.5 -> 0 and 1.9 -> 1, silently accepting an
    // out-of-contract value as if it were a valid boolean flag.
    ParseResult result = parseSensorPayload(std::string(R"({"id":"n1","lb":0.5})"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::WrongType), static_cast<int>(result.error));

    ParseResult result2 = parseSensorPayload(std::string(R"({"id":"n1","lb":1.9})"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::WrongType), static_cast<int>(result2.error));
}

static void test_parse_lb_accepts_json_bool(void) {
    ParseResult result = parseSensorPayload(std::string(R"({"id":"n1","lb":true})"));
    TEST_ASSERT_TRUE(result.ok());
    TEST_ASSERT_TRUE(result.reading.lowBattery);
}

static void test_parse_err_wrong_type_is_rejected(void) {
    ParseResult result = parseSensorPayload(std::string(R"({"id":"n1","err":123})"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::WrongType), static_cast<int>(result.error));
}

static void test_parse_unknown_err_value_is_forwarded_not_rejected(void) {
    ParseResult result = parseSensorPayload(std::string(R"({"id":"n1","err":"radio_timeout"})"));
    TEST_ASSERT_TRUE(result.ok());
    TEST_ASSERT_EQUAL_INT(static_cast<int>(SensorError::Unknown), static_cast<int>(result.reading.err));
    TEST_ASSERT_EQUAL_STRING("radio_timeout", result.reading.rawErr.c_str());
}

// ---------------------------------------------------------------------
// Adversarial / untrusted node ids (the LoRa layer has no authentication)
// ---------------------------------------------------------------------

static void test_parse_sanitizes_mqtt_wildcards_out_of_id(void) {
    ParseResult result = parseSensorPayload(std::string(R"({"id":"evil/topic#+id"})"));
    TEST_ASSERT_TRUE(result.ok());
    TEST_ASSERT_EQUAL_STRING("eviltopicid", result.reading.id.c_str());
}

static void test_sanitize_mqtt_topic_segment_truncates_long_ids(void) {
    std::string longId(100, 'a');
    std::string sanitized = sanitizeMqttTopicSegment(longId, 40);
    TEST_ASSERT_EQUAL_UINT32(40, sanitized.size());
}

static void test_sanitize_mqtt_topic_segment_strips_control_characters(void) {
    std::string raw("node\x01\x02name", 10);
    std::string sanitized = sanitizeMqttTopicSegment(raw);
    TEST_ASSERT_EQUAL_STRING("nodename", sanitized.c_str());
}

static void test_html_escape_neutralizes_script_tag(void) {
    std::string escaped = htmlEscape("<script>alert(1)</script>");
    TEST_ASSERT_EQUAL_STRING("&lt;script&gt;alert(1)&lt;/script&gt;", escaped.c_str());
}

static void test_adversarial_id_is_topic_safe_but_still_needs_html_escaping(void) {
    // sanitizeMqttTopicSegment only guarantees MQTT-topic safety; it does not
    // strip HTML metacharacters. htmlEscape() must be applied separately
    // whenever a node id is rendered into the device-management page.
    ParseResult result = parseSensorPayload(std::string(R"({"id":"<script>alert(1)</script>"})"));
    TEST_ASSERT_TRUE(result.ok());
    TEST_ASSERT_TRUE(result.reading.id.find('/') == std::string::npos);
    TEST_ASSERT_TRUE(result.reading.id.find('#') == std::string::npos);

    std::string renderedInHtml = htmlEscape(result.reading.id);
    TEST_ASSERT_TRUE(renderedInHtml.find("<script>") == std::string::npos);
}

static void test_url_encode_component_escapes_reserved_characters(void) {
    // sanitizeMqttTopicSegment doesn't strip '&', '=', ' ', etc., since none
    // of those are MQTT-unsafe -- but they ARE query-string-unsafe, so a
    // node id containing them must still be percent-encoded before being
    // placed in an href's query string.
    TEST_ASSERT_EQUAL_STRING("a%26b", urlEncodeComponent("a&b").c_str());
    TEST_ASSERT_EQUAL_STRING("a%3Db", urlEncodeComponent("a=b").c_str());
    TEST_ASSERT_EQUAL_STRING("a%20b", urlEncodeComponent("a b").c_str());
    TEST_ASSERT_EQUAL_STRING("abc-_.~123", urlEncodeComponent("abc-_.~123").c_str());
}

static void test_ha_safe_slug_keeps_clean_ids_unchanged(void) {
    // Home Assistant's discovery topic restricts node_id/object_id segments
    // to [a-z0-9_-] -- stricter than plain MQTT topic rules, which allow
    // '~' (e.g. a corrupted-in-transit reading like "ga~agetemp"). An
    // already-clean id needs no substitution, so it comes back unchanged --
    // this keeps existing HA entities for well-formed node names stable.
    TEST_ASSERT_EQUAL_STRING("kitchen", haSafeSlug("Kitchen").c_str());
    TEST_ASSERT_EQUAL_STRING("garage-temp_1", haSafeSlug("garage-temp_1").c_str());
}

static void test_ha_safe_slug_starts_with_the_substituted_prefix(void) {
    std::string slug = haSafeSlug("ga~agetemp");
    TEST_ASSERT_EQUAL_INT(0, strncmp(slug.c_str(), "ga_agetemp_", strlen("ga_agetemp_")));
}

static void test_ha_safe_slug_disambiguates_illegal_character_collisions(void) {
    // Naively substituting every disallowed character with '_' would map
    // "a.b", "a~b" and the already-legal "a_b" all onto the same slug,
    // letting one node's discovery config silently overwrite another's in
    // Home Assistant. Any id that actually needed substitution must get a
    // distinguishing suffix, so none of these three collide.
    std::string slugClean = haSafeSlug("a_b"); // already legal: unchanged
    std::string slugDot = haSafeSlug("a.b");
    std::string slugTilde = haSafeSlug("a~b");

    TEST_ASSERT_EQUAL_STRING("a_b", slugClean.c_str());
    TEST_ASSERT_TRUE(slugDot != slugClean);
    TEST_ASSERT_TRUE(slugTilde != slugClean);
    TEST_ASSERT_TRUE(slugDot != slugTilde);

    // Deterministic: the same input always produces the same slug, so a
    // node's discovery topic stays stable across reboots/reconnects.
    TEST_ASSERT_EQUAL_STRING(slugDot.c_str(), haSafeSlug("a.b").c_str());
}

static void test_url_encoding_survives_html_escaping_round_trip(void) {
    // The bug this guards against: htmlEscape("a&b") -> "a&amp;b", which a
    // browser decodes straight back to "a&b" before parsing the query
    // string, so /approve?id=a&amp;b is requested as /approve?id=a&b and
    // only "a" reaches the server. URL-encoding first closes that gap.
    std::string raw = "a&b";
    std::string hrefValue = htmlEscape(urlEncodeComponent(raw));
    TEST_ASSERT_TRUE(hrefValue.find('&') == std::string::npos);
    TEST_ASSERT_EQUAL_STRING("a%26b", hrefValue.c_str());
}

// ---------------------------------------------------------------------
// AllowList
// ---------------------------------------------------------------------

static void test_allowlist_parses_csv_and_checks_case_insensitively(void) {
    AllowList list("Kitchen, Garage ,Attic");
    TEST_ASSERT_TRUE(list.isAllowed("kitchen"));
    TEST_ASSERT_TRUE(list.isAllowed("GARAGE"));
    TEST_ASSERT_TRUE(list.isAllowed("Attic"));
    TEST_ASSERT_FALSE(list.isAllowed("basement"));
}

static void test_allowlist_empty_csv_allows_nothing(void) {
    AllowList list("");
    TEST_ASSERT_FALSE(list.isAllowed("anything"));
}

static void test_allowlist_approve_adds_and_dedupes(void) {
    AllowList list("kitchen");
    TEST_ASSERT_TRUE(list.approve("garage"));
    TEST_ASSERT_FALSE(list.approve("Kitchen")); // already present, case-insensitive
    TEST_ASSERT_TRUE(list.isAllowed("garage"));
    TEST_ASSERT_EQUAL_UINT32(2, list.entries().size());
}

static void test_allowlist_approve_rejects_blank_id(void) {
    AllowList list;
    TEST_ASSERT_FALSE(list.approve("   "));
    TEST_ASSERT_EQUAL_UINT32(0, list.entries().size());
}

static void test_allowlist_remove_deletes_entry(void) {
    AllowList list("kitchen,garage");
    TEST_ASSERT_TRUE(list.remove("Garage"));
    TEST_ASSERT_FALSE(list.isAllowed("garage"));
    TEST_ASSERT_FALSE(list.remove("garage")); // already gone
}

static void test_allowlist_to_csv_round_trips(void) {
    AllowList list("kitchen,garage");
    AllowList reloaded(list.toCsv());
    TEST_ASSERT_TRUE(reloaded.isAllowed("kitchen"));
    TEST_ASSERT_TRUE(reloaded.isAllowed("garage"));
}

// ---------------------------------------------------------------------
// Routing
// ---------------------------------------------------------------------

static void test_decide_route_pending_for_unknown_node(void) {
    AllowList list("kitchen");
    RoutingResult result = decideRoute("garage", "lora/incoming", list);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RouteDecision::Pending), static_cast<int>(result.decision));
    TEST_ASSERT_TRUE(result.topic.empty());
}

static void test_decide_route_approved_builds_lowercase_topic(void) {
    AllowList list("Kitchen");
    RoutingResult result = decideRoute("Kitchen", "lora/incoming", list);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RouteDecision::Approved), static_cast<int>(result.decision));
    TEST_ASSERT_EQUAL_STRING("lora/incoming/kitchen", result.topic.c_str());
}

// ---------------------------------------------------------------------
// Outbound MQTT message builders
// ---------------------------------------------------------------------

static void test_availability_topic_suffix(void) {
    TEST_ASSERT_EQUAL_STRING("lora/incoming/gateway/status", availabilityTopic("lora/incoming").c_str());
}

static void test_gateway_command_topic_format(void) {
    TEST_ASSERT_EQUAL_STRING("lora/incoming/gateway/command/restart",
                              gatewayCommandTopic("lora/incoming", "restart").c_str());
}

static void test_build_sensor_state_message_preserves_null_readings(void) {
    ParseResult parsed = parseSensorPayload(std::string(
        R"({"id":"node_name","t":null,"h":null,"v":4.1,"boot":13,"seq":11,"lb":0,"err":"dht"})"));
    TEST_ASSERT_TRUE(parsed.ok());

    MqttMessage msg = buildSensorStateMessage(parsed.reading, LinkQuality{-72}, "lora/incoming/node_name");
    TEST_ASSERT_EQUAL_STRING("lora/incoming/node_name", msg.topic.c_str());

    StaticJsonDocument<1024> doc;
    DeserializationError err = deserializeJson(doc, msg.payload);
    TEST_ASSERT_FALSE(err);
    TEST_ASSERT_TRUE(doc["t"].isNull());
    TEST_ASSERT_TRUE(doc["h"].isNull());
    TEST_ASSERT_EQUAL_STRING("dht", doc["err"].as<const char*>());
    TEST_ASSERT_EQUAL_INT(-72, doc["rssi"].as<int>());
    TEST_ASSERT_EQUAL_INT(0, doc["lb"].as<int>());
}

static void test_build_auto_discovery_messages_covers_all_entities(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    std::vector<MqttMessage> messages = buildAutoDiscoveryMessages("Kitchen", gateway);

    TEST_ASSERT_EQUAL_UINT32(kNodeDiscoveryEntityCount, messages.size());
    TEST_ASSERT_EQUAL_UINT32(16, kNodeDiscoveryEntityCount);
    TEST_ASSERT_EQUAL_STRING("homeassistant/sensor/lora_kitchen_t/config", messages[0].topic.c_str());

    // Deserializing (rather than just measuring) a document needs more pool
    // capacity than serializing it did, so this buffer is deliberately
    // larger than the StaticJsonDocument<600> used to build the payload.
    StaticJsonDocument<1024> doc;
    DeserializationError err = deserializeJson(doc, messages[0].payload);
    TEST_ASSERT_FALSE(err);
    TEST_ASSERT_EQUAL_STRING("lora/incoming/kitchen", doc["stat_t"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("LoRaGateway", doc["dev"]["via_device"].as<const char*>());
    // Node devices publish an explicit JSON null for "sw", not an omitted
    // key: Home Assistant merges device-info fields across a device's
    // several discovery configs, so merely omitting the key would leave a
    // stale gateway-version string in place for any node already discovered
    // under earlier firmware (Codex review on PR #22) -- explicit null is
    // needed to actually clear it. See the comment at the call site.
    TEST_ASSERT_TRUE(doc["dev"].containsKey("sw"));
    TEST_ASSERT_TRUE(doc["dev"]["sw"].isNull());
}

// Once GatewayOrchestrator has learned a node's real firmware version (from
// a cold-boot packet's "sw" field), it re-publishes discovery with that
// version threaded through instead of null.
static void test_build_auto_discovery_messages_includes_known_sw_version(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    std::vector<MqttMessage> messages = buildAutoDiscoveryMessages("kitchen", gateway, "a1b2c3d");

    TEST_ASSERT_EQUAL_UINT32(kNodeDiscoveryEntityCount, messages.size());

    StaticJsonDocument<1024> doc;
    DeserializationError err = deserializeJson(doc, messages[0].payload);
    TEST_ASSERT_FALSE(err);
    TEST_ASSERT_FALSE(doc["dev"]["sw"].isNull());
    TEST_ASSERT_EQUAL_STRING("a1b2c3d", doc["dev"]["sw"].as<const char*>());
}

// 2026-12-08: Home Assistant puts the device name in front of an MQTT
// entity's name, so "GarageTemp Temperature" on device "GarageTemp" showed
// as "GarageTemp GarageTemp Temperature" (sensor.garagetemp_garagetemp_...).
// Every discovery config names only the entity; the device carries the name.
static void test_discovery_entity_names_do_not_repeat_device_name(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    std::vector<std::vector<MqttMessage>> sets = {
        buildAutoDiscoveryMessages("GarageTemp", gateway),
        buildAutoDiscoveryMessages("n-a1b2c3", gateway, "", "Garage"),
        buildGatewayDiscoveryMessages(gateway),
        buildGatewayCommandDiscoveryMessages(gateway),
    };
    size_t checked = 0;
    for (const auto& messages : sets) {
        for (const auto& msg : messages) {
            StaticJsonDocument<1536> doc;
            TEST_ASSERT_FALSE(deserializeJson(doc, msg.payload));
            const std::string name = doc["name"].as<const char*>();
            const std::string device = doc["dev"]["name"].as<const char*>();
            TEST_ASSERT_FALSE_MESSAGE(name.empty(), msg.topic.c_str());
            TEST_ASSERT_TRUE_MESSAGE(name.rfind(device, 0) != 0, name.c_str());
            ++checked;
        }
    }
    TEST_ASSERT_TRUE(checked >= kNodeDiscoveryEntityCount * 2);
}

// A friendly name replaces the id in the device name and entity names only;
// topics, unique ids and the device id stay on the node id.
static void test_build_auto_discovery_messages_uses_display_name(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    std::vector<MqttMessage> messages = buildAutoDiscoveryMessages("n-a1b2c3", gateway, "", "Garage");

    StaticJsonDocument<1024> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, messages[0].payload));
    TEST_ASSERT_EQUAL_STRING("Temperature", doc["name"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("Garage", doc["dev"]["name"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("lora_n-a1b2c3_t", doc["uniq_id"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("lora_n-a1b2c3", doc["dev"]["ids"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("lora/incoming/n-a1b2c3", doc["stat_t"].as<const char*>());
}

// ArduinoJson drops fields silently when the document is full, so every
// config is built with the longest name and a version, then checked for the
// fields added last.
static void test_build_auto_discovery_messages_fit_longest_display_name(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    std::string longName(kMaxNodeNameLength, 'N');
    std::vector<MqttMessage> messages =
        buildAutoDiscoveryMessages("ToolroomTemp", gateway, "fde884a", longName);

    for (const auto& msg : messages) {
        StaticJsonDocument<1536> doc;
        TEST_ASSERT_FALSE(deserializeJson(doc, msg.payload));
        TEST_ASSERT_EQUAL_STRING(longName.c_str(), doc["dev"]["name"].as<const char*>());
        TEST_ASSERT_EQUAL_STRING("fde884a", doc["dev"]["sw"].as<const char*>());
        TEST_ASSERT_EQUAL_STRING("LoRaGateway", doc["dev"]["via_device"].as<const char*>());
        // Availability fields are added last, so a full document would drop
        // them first.
        TEST_ASSERT_EQUAL_STRING("all", doc["avty_mode"].as<const char*>());
        TEST_ASSERT_EQUAL_UINT32(2, doc["avty"].size());
    }
}

// Every node entity is available only while both the gateway (its MQTT last
// will) and the node (reported by the gateway from LoRa receive times) are.
static void test_node_discovery_uses_gateway_and_node_availability(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    std::vector<MqttMessage> messages = buildAutoDiscoveryMessages("Kitchen", gateway);
    TEST_ASSERT_EQUAL_STRING("lora/incoming/kitchen/availability",
                             nodeAvailabilityTopic("lora/incoming", "Kitchen").c_str());

    for (const auto& msg : messages) {
        StaticJsonDocument<1536> doc;
        TEST_ASSERT_FALSE(deserializeJson(doc, msg.payload));
        TEST_ASSERT_FALSE(doc.containsKey("avty_t"));
        TEST_ASSERT_EQUAL_STRING("all", doc["avty_mode"].as<const char*>());
        TEST_ASSERT_EQUAL_UINT32(2, doc["avty"].size());
        TEST_ASSERT_EQUAL_STRING("lora/incoming/gateway/status", doc["avty"][0]["t"].as<const char*>());
        TEST_ASSERT_EQUAL_STRING("lora/incoming/kitchen/availability", doc["avty"][1]["t"].as<const char*>());
    }
}

static void test_node_offline_after_allows_for_missed_reports_and_critical_sleep(void) {
    const unsigned long min = 60UL * 1000UL;
    // Unknown interval: 2 x 60 min critical sleep + 5 min.
    TEST_ASSERT_EQUAL_UINT32(125 * min, nodeOfflineAfterMs(0, false));
    // Known interval: 3 missed reports + 2 min.
    TEST_ASSERT_EQUAL_UINT32(17 * min, nodeOfflineAfterMs(5 * min, false));
    TEST_ASSERT_EQUAL_UINT32(182 * min, nodeOfflineAfterMs(60 * min, false));
    // Low battery: never less than the critical-sleep allowance.
    TEST_ASSERT_EQUAL_UINT32(125 * min, nodeOfflineAfterMs(5 * min, true));
    TEST_ASSERT_EQUAL_UINT32(182 * min, nodeOfflineAfterMs(60 * min, true));
}

// The gateway and loratemp must use identical radio settings; loratemp pins
// the same values in its own test. Change both together.
static void test_radio_profile_matches_nodes(void) {
    TEST_ASSERT_EQUAL_INT(868100000L, kRadioProfile.frequencyHz);
    TEST_ASSERT_EQUAL_INT(9, kRadioProfile.spreadingFactor);
    TEST_ASSERT_EQUAL_INT(125000L, kRadioProfile.bandwidthHz);
    TEST_ASSERT_EQUAL_INT(5, kRadioProfile.codingRateDenominator);
    TEST_ASSERT_EQUAL_INT(8, kRadioProfile.preambleSymbols);
    TEST_ASSERT_EQUAL_INT(0x12, kRadioProfile.syncWord);
    TEST_ASSERT_TRUE(kRadioProfile.crc);
}

static void test_sanitize_node_name(void) {
    TEST_ASSERT_EQUAL_STRING("Garage", sanitizeNodeName("  Garage  ").c_str());
    TEST_ASSERT_EQUAL_STRING("ab", sanitizeNodeName("a,=b").c_str());
    TEST_ASSERT_EQUAL_STRING("ab", sanitizeNodeName("a\n\tb\x7f").c_str());
    TEST_ASSERT_EQUAL_STRING("", sanitizeNodeName("   ").c_str());
    TEST_ASSERT_EQUAL_STRING("Växthus", sanitizeNodeName("Växthus").c_str());

    std::string tooLong(kMaxNodeNameLength + 10, 'x');
    TEST_ASSERT_EQUAL_UINT32(kMaxNodeNameLength, sanitizeNodeName(tooLong).size());

    // A cut inside a two-byte UTF-8 character drops the whole character.
    std::string utf8(kMaxNodeNameLength - 1, 'x');
    utf8 += "\xc3\xa4"; // 'ä'
    TEST_ASSERT_EQUAL_STRING(std::string(kMaxNodeNameLength - 1, 'x').c_str(), sanitizeNodeName(utf8).c_str());

    // Trailing space left by the cut is trimmed too.
    std::string spaced(kMaxNodeNameLength - 1, 'x');
    spaced += " yyy";
    TEST_ASSERT_EQUAL_STRING(std::string(kMaxNodeNameLength - 1, 'x').c_str(), sanitizeNodeName(spaced).c_str());
}

static void test_build_gateway_discovery_messages_covers_diagnostics(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    std::vector<MqttMessage> messages = buildGatewayDiscoveryMessages(gateway);

    // wifi, heap, packets_rx, queue_depth, packets_dropped, uptime,
    // rx_ring_drops, then (Q2) wifi_reconnects, wifi_disc_reason,
    // reset_cause, min_heap, then (A4) rx_crc_errors.
    TEST_ASSERT_EQUAL_UINT32(12, messages.size());
    TEST_ASSERT_EQUAL_STRING("homeassistant/sensor/loragateway_wifi/config", messages[0].topic.c_str());
    TEST_ASSERT_EQUAL_STRING("homeassistant/sensor/loragateway_queue/config", messages[3].topic.c_str());
    TEST_ASSERT_EQUAL_STRING("homeassistant/sensor/loragateway_dropped/config", messages[4].topic.c_str());
    TEST_ASSERT_EQUAL_STRING("homeassistant/sensor/loragateway_uptime/config", messages[5].topic.c_str());

    StaticJsonDocument<1024> doc;
    DeserializationError err = deserializeJson(doc, messages[5].payload);
    TEST_ASSERT_FALSE(err);
    TEST_ASSERT_EQUAL_STRING("{{ value_json.uptime_s }}", doc["val_tpl"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("s", doc["unit_of_meas"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("duration", doc["dev_cla"].as<const char*>());
    // The exact value is the build's git hash (or "dev" for this native test
    // env -- see platformio.ini/GATEWAY_FW_VERSION's comment), which isn't
    // knowable at test-write time; just confirm the field is populated.
    TEST_ASSERT_TRUE(doc["dev"]["sw"].is<const char*>());
    TEST_ASSERT_TRUE(strlen(doc["dev"]["sw"].as<const char*>()) > 0);

    // Packets lost because the gateway's own receive ring was full, kept
    // apart from MQTT queue evictions ("Packets Dropped"), so a seq gap is
    // not mistaken for poor radio coverage.
    TEST_ASSERT_EQUAL_STRING("homeassistant/sensor/loragateway_rx_ring_drops/config", messages[6].topic.c_str());
    doc.clear();
    TEST_ASSERT_FALSE(deserializeJson(doc, messages[6].payload));
    TEST_ASSERT_EQUAL_STRING("{{ value_json.rx_ring_drops }}", doc["val_tpl"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("loragateway_rx_ring_drops", doc["uniq_id"].as<const char*>());
}

static void test_build_gateway_command_discovery_messages_covers_restart_button(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    std::vector<MqttMessage> messages = buildGatewayCommandDiscoveryMessages(gateway);

    TEST_ASSERT_EQUAL_UINT32(1, messages.size());
    TEST_ASSERT_EQUAL_STRING("homeassistant/button/loragateway_restart/config", messages[0].topic.c_str());

    StaticJsonDocument<1024> doc;
    DeserializationError err = deserializeJson(doc, messages[0].payload);
    TEST_ASSERT_FALSE(err);
    TEST_ASSERT_EQUAL_STRING("lora/incoming/gateway/command/restart", doc["cmd_t"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING(kRestartCommandPayload, doc["payload_press"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("restart", doc["dev_cla"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("config", doc["ent_cat"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("lora/incoming/gateway/status", doc["avty_t"].as<const char*>());
    // Same reasoning as the diagnostics test above: the exact value is the
    // build's git hash (or "dev" in this native env), not knowable here.
    TEST_ASSERT_TRUE(doc["dev"]["sw"].is<const char*>());
    TEST_ASSERT_TRUE(strlen(doc["dev"]["sw"].as<const char*>()) > 0);
}

namespace {
bool isHaDiscoveryTopicSafe(const std::string& topic) {
    for (char c : topic) {
        bool ok = (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '/';
        if (!ok) return false;
    }
    return true;
}
} // namespace

static void test_build_auto_discovery_messages_sanitizes_ha_illegal_characters(void) {
    // Regression test for a real incident: a node id like "ga~agetemp"
    // (e.g. an over-the-air bit error that still passed LoRa's CRC) must not
    // produce an illegal Home Assistant discovery topic. HA logs and drops
    // such a message rather than erroring back to the gateway, so this only
    // ever surfaces as "missing entities" unless it's tested here.
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    std::vector<MqttMessage> messages = buildAutoDiscoveryMessages("ga~agetemp", gateway);

    for (const auto& msg : messages) {
        TEST_ASSERT_TRUE(isHaDiscoveryTopicSafe(msg.topic));
    }

    StaticJsonDocument<1536> doc;
    DeserializationError err = deserializeJson(doc, messages[0].payload);
    TEST_ASSERT_FALSE(err);
    std::string uniqId = doc["uniq_id"].as<const char*>();
    std::string devId = doc["dev"]["ids"].as<const char*>();
    TEST_ASSERT_TRUE(uniqId.find('~') == std::string::npos);
    TEST_ASSERT_TRUE(devId.find('~') == std::string::npos);
    // The state topic is untouched by this fix: it must keep matching
    // decideRoute()'s actual publish topic, which only guarantees
    // MQTT-safety, not HA's stricter discovery-topic charset.
    TEST_ASSERT_EQUAL_STRING("lora/incoming/ga~agetemp", doc["stat_t"].as<const char*>());
}

static void test_build_gateway_discovery_messages_sanitizes_ha_illegal_characters(void) {
    // deviceName is user-editable via the config portal and isn't restricted
    // to HA-safe characters, so it needs the same treatment as a node id.
    GatewayIdentity gateway{"Kitchen's Gateway!", "lora/incoming"};
    std::vector<MqttMessage> messages = buildGatewayDiscoveryMessages(gateway);

    for (const auto& msg : messages) {
        TEST_ASSERT_TRUE(isHaDiscoveryTopicSafe(msg.topic));
    }
}

// Review O8: LOG_LEVEL 0 silent, 1 errors, 2 status, 3 every packet
// (the default, what the gateway printed before).
static void test_log_levels(void) {
    TEST_ASSERT_EQUAL_INT(3, LOG_LEVEL);
    TEST_ASSERT_FALSE(logLevelAllows(0, kLogError));
    TEST_ASSERT_TRUE(logLevelAllows(1, kLogError));
    TEST_ASSERT_FALSE(logLevelAllows(1, kLogInfo));
    TEST_ASSERT_TRUE(logLevelAllows(2, kLogInfo));
    TEST_ASSERT_FALSE(logLevelAllows(2, kLogDebug));
    TEST_ASSERT_TRUE(logLevelAllows(3, kLogDebug));
    // WiFiManager prints its own debug output straight to Serial; it is on
    // only at the debug level, so 1 and 2 really are quiet (Codex on #54).
    TEST_ASSERT_FALSE(wifiManagerDebugEnabled(0));
    TEST_ASSERT_FALSE(wifiManagerDebugEnabled(1));
    TEST_ASSERT_FALSE(wifiManagerDebugEnabled(2));
    TEST_ASSERT_TRUE(wifiManagerDebugEnabled(3));
}

// Review O7: approve, remove, rename and clear are POST only now, and a
// browser POST must come from the gateway's own page. Origin is what
// browsers send on a cross-site form POST; a request without it (curl,
// older browsers) is allowed, since POST already stops <img>/link GETs.
static void test_same_origin_post_check(void) {
    TEST_ASSERT_TRUE(isSameOriginRequest("", "192.168.2.96"));
    TEST_ASSERT_TRUE(isSameOriginRequest("http://192.168.2.96", "192.168.2.96"));
    TEST_ASSERT_TRUE(isSameOriginRequest("http://loragateway.local", "LoRaGateway.local"));
    TEST_ASSERT_FALSE(isSameOriginRequest("http://evil.example", "192.168.2.96"));
    TEST_ASSERT_FALSE(isSameOriginRequest("http://192.168.2.96.evil.example", "192.168.2.96"));
    TEST_ASSERT_FALSE(isSameOriginRequest("null", "192.168.2.96"));
    TEST_ASSERT_FALSE(isSameOriginRequest("http://192.168.2.96", ""));
}

// Review Q7: the portal's text fields (MQTT server, user, password, base
// topic, device name) were 40 bytes, so a longer MQTT password or hostname
// was cut without warning. The buffer holds 63 characters plus the NUL.
static void test_config_field_length_holds_long_mqtt_credentials(void) {
    TEST_ASSERT_EQUAL_UINT32(64, kConfigFieldLength);
    const std::string password(63, 'p');
    TEST_ASSERT_TRUE(password.size() + 1 <= kConfigFieldLength);
}


// Audit 2026-12-07: a failed LoRa.begin() used to hang setup() until the
// watchdog rebooted the gateway, before WiFi, MQTT or OTA were up. Init is
// now retried from loop() every kRadioInitRetryMs.
static void test_status_publish_due(void) {
    const uint32_t P = kStatusPublishIntervalMs;
    const uint32_t G = kStatusAfterRxMinGapMs;
    TEST_ASSERT_EQUAL_UINT32(60000, P);
    TEST_ASSERT_EQUAL_UINT32(5000, G);
    // No RX: only the regular interval.
    TEST_ASSERT_FALSE(statusPublishDue(1000, 1000 + P - 1, false));
    TEST_ASSERT_TRUE(statusPublishDue(1000, 1000 + P, false));
    // RX soon after the last publish waits for the minimum gap...
    TEST_ASSERT_FALSE(statusPublishDue(1000, 1000 + G - 1, true));
    TEST_ASSERT_TRUE(statusPublishDue(1000, 1000 + G, true));
    // ...and goes out at once when the last publish is older than that.
    TEST_ASSERT_TRUE(statusPublishDue(1000, 1000 + 30000, true));
    // millis() wrap
    TEST_ASSERT_TRUE(statusPublishDue(0xFFFFFFF0u, G, true));
    TEST_ASSERT_FALSE(statusPublishDue(0xFFFFFFF0u, 5, true));
    TEST_ASSERT_FALSE(statusPublishDue(0xFFFFFFF0u, G, false));
}

static void test_radio_init_due(void) {
    const uint32_t r = kRadioInitRetryMs;
    TEST_ASSERT_TRUE(radioInitDue(false, false, 0, 0));          // first attempt
    TEST_ASSERT_FALSE(radioInitDue(true, false, 0, 0));          // already up
    TEST_ASSERT_FALSE(radioInitDue(false, true, 1000, 1000 + r - 1));
    TEST_ASSERT_TRUE(radioInitDue(false, true, 1000, 1000 + r));
    // millis() wrap
    TEST_ASSERT_TRUE(radioInitDue(false, true, 0xFFFFFFF0u, r));
    TEST_ASSERT_FALSE(radioInitDue(false, true, 0xFFFFFFF0u, 5));
}

static void test_status_message_reports_radio_state(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    GatewayStats stats;
    StaticJsonDocument<1024> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, buildGatewayStatusMessage(gateway, stats).payload));
    TEST_ASSERT_FALSE(doc["radio_ok"].as<bool>());
    stats.radioReady = true;
    doc.clear();
    TEST_ASSERT_FALSE(deserializeJson(doc, buildGatewayStatusMessage(gateway, stats).payload));
    TEST_ASSERT_TRUE(doc["radio_ok"].as<bool>());
}

static void test_build_gateway_status_message(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    GatewayStats stats;
    stats.uptimeSeconds = 42;
    stats.freeHeapBytes = 123456;
    stats.wifiRssi = -55;
    stats.packetsReceived = 7;
    stats.ipAddress = "192.168.1.50";
    stats.onlyKnownNodes = true;
    stats.queueDepth = 3;
    stats.packetsDropped = 2;
    stats.wifiReconnects = 5;
    stats.wifiDisconnectReason = 200;
    stats.rxRingDrops = 4;
    stats.resetReason = 6;
    stats.uptimeSeconds = 5000000UL;  // past millis()' 49.7-day wrap

    MqttMessage msg = buildGatewayStatusMessage(gateway, stats);
    TEST_ASSERT_EQUAL_STRING("lora/incoming/gateway/state", msg.topic.c_str());

    StaticJsonDocument<1024> doc;
    DeserializationError err = deserializeJson(doc, msg.payload);
    TEST_ASSERT_FALSE(err);
    TEST_ASSERT_EQUAL_UINT32(5000000UL, doc["uptime_s"].as<uint32_t>());
    TEST_ASSERT_EQUAL_STRING("192.168.1.50", doc["ip"].as<const char*>());
    TEST_ASSERT_TRUE(doc["onlyknown"].as<bool>());
    TEST_ASSERT_EQUAL_UINT32(3, doc["queue_depth"].as<uint32_t>());
    TEST_ASSERT_EQUAL_UINT32(2, doc["packets_dropped"].as<uint32_t>());
    // WiFi recovery diagnostics: how often the gateway had to reconnect, and
    // the ESP-IDF reason code of the last disconnect (200 = beacon timeout).
    TEST_ASSERT_EQUAL_UINT32(5, doc["wifi_reconnects"].as<uint32_t>());
    TEST_ASSERT_EQUAL_INT(200, doc["wifi_disc_reason"].as<int>());
    TEST_ASSERT_EQUAL_UINT32(4, doc["rx_ring_drops"].as<uint32_t>());
    // esp_reset_reason_t of this boot (6 = task watchdog).
    TEST_ASSERT_EQUAL_INT(6, doc["reset_reason"].as<int>());
}


// ---------------------------------------------------------------------
// Binary sensor frame, version 1 (see CLAUDE.md "Binary frame v1").
// The hex vectors here are the golden vectors loratemp's encoder must
// reproduce byte for byte.
// ---------------------------------------------------------------------

static std::string fromHex(const char* hex) {
    std::string out;
    auto nibble = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    };
    int hi = -1;
    for (const char* p = hex; *p; ++p) {
        int v = nibble(*p);
        if (v < 0) continue;  // spaces allowed for readability
        if (hi < 0) { hi = v; } else { out.push_back(static_cast<char>((hi << 4) | v)); hi = -1; }
    }
    return out;
}

// GarageTemp, t 21.5, h 55.2, v 3.90, boot 7, seq 4, no flags.
static const char* kVectorHealthy =
    "C1 00 0A 47617261676554656D70 070000 040000 D700 2802 BE";
// ToolroomTemp, DHT failed (t/h null), low battery, v 3.25, boot 1, seq 1,
// sw "49a521c".
static const char* kVectorDhtFailLowBatSw =
    "C1 07 0C 546F6F6C726F6F6D54656D70 010000 010000 0080 FFFF 7D 07 34396135323163";

// v2 additions (flag bit 3): the same readings followed by a 4-byte
// little-endian session id, 0x12345678. Golden vectors for loratemp.
static const char* kVectorHealthyV2 =
    "C1 08 0A 47617261676554656D70 070000 040000 D700 2802 BE 78563412";
static const char* kVectorDhtFailLowBatSwV2 =
    "C1 0F 0C 546F6F6C726F6F6D54656D70 010000 010000 0080 FFFF 7D 07 34396135323163 78563412";

static void test_binary_healthy_frame_decodes(void) {
    ParseResult result = parseSensorPacket(fromHex(kVectorHealthy));

    TEST_ASSERT_TRUE(result.ok());
    TEST_ASSERT_EQUAL_STRING("GarageTemp", result.reading.id.c_str());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 21.5f, *result.reading.temperatureC);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 55.2f, *result.reading.humidityPct);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.90f, *result.reading.batteryVoltage);
    TEST_ASSERT_EQUAL_UINT32(7, result.reading.bootCount);
    TEST_ASSERT_EQUAL_UINT32(4, result.reading.seq);
    TEST_ASSERT_TRUE(result.reading.hasSeq);
    TEST_ASSERT_FALSE(result.reading.lowBattery);
    TEST_ASSERT_EQUAL_STRING("none", result.reading.rawErr.c_str());
    TEST_ASSERT_FALSE(result.reading.swVersion.has_value());
}

static void test_binary_flags_null_readings_and_sw_decode(void) {
    ParseResult result = parseSensorPacket(fromHex(kVectorDhtFailLowBatSw));

    TEST_ASSERT_TRUE(result.ok());
    TEST_ASSERT_EQUAL_STRING("ToolroomTemp", result.reading.id.c_str());
    TEST_ASSERT_FALSE(result.reading.temperatureC.has_value());
    TEST_ASSERT_FALSE(result.reading.humidityPct.has_value());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.25f, *result.reading.batteryVoltage);
    TEST_ASSERT_TRUE(result.reading.lowBattery);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(SensorError::Dht), static_cast<int>(result.reading.err));
    TEST_ASSERT_EQUAL_STRING("dht", result.reading.rawErr.c_str());
    TEST_ASSERT_TRUE(result.reading.swVersion.has_value());
    TEST_ASSERT_EQUAL_STRING("49a521c", result.reading.swVersion->c_str());
    TEST_ASSERT_EQUAL_UINT32(1, result.reading.bootCount);
}

static void test_binary_negative_temperature_and_24bit_counters(void) {
    // id "n", t -12.5 (0xFF83), h 0.0, v 2.00, boot 0xABCDEF, seq 0xFFFFFF.
    ParseResult result = parseSensorPacket(fromHex("C1 00 01 6E EFCDAB FFFFFF 83FF 0000 00"));

    TEST_ASSERT_TRUE(result.ok());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -12.5f, *result.reading.temperatureC);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, *result.reading.humidityPct);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 2.0f, *result.reading.batteryVoltage);
    TEST_ASSERT_EQUAL_UINT32(0xABCDEF, result.reading.bootCount);
    TEST_ASSERT_EQUAL_UINT32(0xFFFFFF, result.reading.seq);
}

static void test_binary_v2_session_id_decodes(void) {
    ParseResult v1 = parseSensorPacket(fromHex(kVectorHealthy));
    TEST_ASSERT_TRUE(v1.ok());
    TEST_ASSERT_FALSE(v1.reading.sessionId.has_value());

    ParseResult v2 = parseSensorPacket(fromHex(kVectorHealthyV2));
    TEST_ASSERT_TRUE(v2.ok());
    TEST_ASSERT_TRUE(v2.reading.sessionId.has_value());
    TEST_ASSERT_EQUAL_HEX32(0x12345678, *v2.reading.sessionId);
    TEST_ASSERT_EQUAL_STRING("GarageTemp", v2.reading.id.c_str());
    TEST_ASSERT_EQUAL_UINT32(7, v2.reading.bootCount);
    TEST_ASSERT_EQUAL_UINT32(4, v2.reading.seq);

    ParseResult v2sw = parseSensorPacket(fromHex(kVectorDhtFailLowBatSwV2));
    TEST_ASSERT_TRUE(v2sw.ok());
    TEST_ASSERT_EQUAL_HEX32(0x12345678, *v2sw.reading.sessionId);
    TEST_ASSERT_EQUAL_STRING("49a521c", v2sw.reading.swVersion->c_str());
    TEST_ASSERT_TRUE(v2sw.reading.lowBattery);
}

static void test_binary_v2_session_length_and_zero_rejected(void) {
    std::string good = fromHex(kVectorHealthyV2);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::BadFrame),
                          static_cast<int>(parseSensorPacket(good.substr(0, good.size() - 1)).error));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::BadFrame),
                          static_cast<int>(parseSensorPacket(good + std::string(1, '\x01')).error));
    // Session id 0 is reserved (the node retries a zero draw).
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::BadFrame),
                          static_cast<int>(parseSensorPacket(fromHex(
                              "C1 08 0A 47617261676554656D70 070000 040000 D700 2802 BE 00000000")).error));
}

static void test_state_message_session_changes(void) {
    SensorReading r;
    r.id = "n";
    LinkQuality link;
    StaticJsonDocument<1024> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, buildSensorStateMessage(r, link, "t").payload));
    TEST_ASSERT_TRUE(doc.containsKey("sess_chg"));
    TEST_ASSERT_TRUE(doc["sess_chg"].isNull());  // v1 node: unknown

    link.sessionChanges = 3;
    doc.clear();
    TEST_ASSERT_FALSE(deserializeJson(doc, buildSensorStateMessage(r, link, "t").payload));
    TEST_ASSERT_EQUAL_UINT32(3, doc["sess_chg"].as<uint32_t>());
}

static void test_discovery_has_observed_session_changes(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    auto messages = buildAutoDiscoveryMessages("kitchen", gateway);
    const MqttMessage* m = nullptr;
    for (const auto& msg : messages) {
        if (msg.topic == "homeassistant/sensor/lora_kitchen_sess_chg/config") m = &msg;
    }
    TEST_ASSERT_NOT_NULL(m);
    StaticJsonDocument<1536> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, m->payload));
    TEST_ASSERT_EQUAL_STRING("Observed Session Changes", doc["name"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("{{ value_json.sess_chg }}", doc["val_tpl"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("diagnostic", doc["ent_cat"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("total_increasing", doc["stat_cla"].as<const char*>());
}

// The point of the migration: Home Assistant must not be able to tell
// which format a node used.
static void test_binary_and_json_produce_identical_state_message(void) {
    ParseResult bin = parseSensorPacket(fromHex(kVectorHealthy));
    ParseResult json = parseSensorPacket(std::string(
        R"({"id":"GarageTemp","t":21.5,"h":55.2,"v":3.90,"boot":7,"seq":4,"lb":0,"err":"none"})"));
    TEST_ASSERT_TRUE(bin.ok());
    TEST_ASSERT_TRUE(json.ok());

    MqttMessage a = buildSensorStateMessage(bin.reading, LinkQuality{-80}, "lora/incoming/garagetemp");
    MqttMessage b = buildSensorStateMessage(json.reading, LinkQuality{-80}, "lora/incoming/garagetemp");
    TEST_ASSERT_EQUAL_STRING(b.payload.c_str(), a.payload.c_str());
}

static void test_binary_dht_failure_state_message_matches_json(void) {
    ParseResult bin = parseSensorPacket(fromHex(kVectorDhtFailLowBatSw));
    ParseResult json = parseSensorPacket(std::string(
        R"({"id":"ToolroomTemp","t":null,"h":null,"v":3.25,"boot":1,"seq":1,"lb":1,"err":"dht","sw":"49a521c"})"));
    TEST_ASSERT_TRUE(bin.ok());
    TEST_ASSERT_TRUE(json.ok());

    MqttMessage a = buildSensorStateMessage(bin.reading, LinkQuality{-80}, "t");
    MqttMessage b = buildSensorStateMessage(json.reading, LinkQuality{-80}, "t");
    TEST_ASSERT_EQUAL_STRING(b.payload.c_str(), a.payload.c_str());
}

static void test_binary_frame_id_is_sanitized_like_json(void) {
    // id "a/b#" must not reach an MQTT topic unsanitized.
    ParseResult result = parseSensorPacket(fromHex("C1 00 04 612F6223 010000 010000 0000 0000 00"));
    TEST_ASSERT_TRUE(result.ok());
    TEST_ASSERT_EQUAL_STRING(sanitizeMqttTopicSegment("a/b#").c_str(), result.reading.id.c_str());
}

static void test_binary_truncated_frames_rejected(void) {
    std::string full = fromHex(kVectorHealthy);
    for (size_t len = 1; len < full.size(); ++len) {
        ParseResult result = parseSensorPacket(full.substr(0, len));
        TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::BadFrame), static_cast<int>(result.error));
    }
}

static void test_binary_trailing_bytes_rejected(void) {
    ParseResult result = parseSensorPacket(fromHex(kVectorHealthy) + std::string(1, '\0'));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::BadFrame), static_cast<int>(result.error));
}

static void test_binary_sw_flag_without_sw_bytes_rejected(void) {
    // Healthy vector with the sw flag set but no sw field.
    std::string frame = fromHex(kVectorHealthy);
    frame[1] = 0x04;
    ParseResult result = parseSensorPacket(frame);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::BadFrame), static_cast<int>(result.error));
}

static void test_binary_empty_sw_rejected(void) {
    std::string frame = fromHex(kVectorHealthy);
    frame[1] = 0x04;
    frame.push_back('\0');  // sw length 0
    ParseResult result = parseSensorPacket(frame);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::BadFrame), static_cast<int>(result.error));
}

static void test_binary_zero_length_id_rejected(void) {
    ParseResult result = parseSensorPacket(fromHex("C1 00 00 010000 010000 0000 0000 00"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::EmptyId), static_cast<int>(result.error));
}

static void test_binary_unknown_flag_bits_ignored(void) {
    // Bits 5-7 are reserved: a newer node may set them, and this gateway
    // must still publish the fields it understands. (Bit 3 is the v2
    // session id, bit 4 the extension block.)
    std::string frame = fromHex(kVectorHealthy);
    frame[1] = static_cast<char>(0xE0);
    ParseResult result = parseSensorPacket(frame);
    TEST_ASSERT_TRUE(result.ok());
    TEST_ASSERT_FALSE(result.reading.lowBattery);
}

static void test_packet_with_other_first_byte_still_parsed_as_json(void) {
    ParseResult result = parseSensorPacket(std::string("not json"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::InvalidJson), static_cast<int>(result.error));
}

// ---------------------------------------------------------------------
// Link quality: SNR and packet loss in the state message and in HA
// ---------------------------------------------------------------------

static void test_state_message_carries_snr_and_loss(void) {
    ParseResult parsed = parseSensorPayload(std::string(
        R"({"id":"kitchen","t":22.5,"h":45.0,"v":4.1,"boot":12,"seq":10,"lb":0,"err":"none"})"));
    TEST_ASSERT_TRUE(parsed.ok());

    MqttMessage msg = buildSensorStateMessage(parsed.reading, LinkQuality{-91, 7.25f, 12.5f}, "t");

    StaticJsonDocument<1024> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, msg.payload));
    TEST_ASSERT_EQUAL_INT(-91, doc["rssi"].as<int>());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 7.25f, doc["snr"].as<float>());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 12.5f, doc["loss"].as<float>());
}

static void test_state_message_unknown_snr_and_loss_are_null(void) {
    ParseResult parsed = parseSensorPayload(std::string(R"({"id":"kitchen","t":22.5})"));
    TEST_ASSERT_TRUE(parsed.ok());

    MqttMessage msg = buildSensorStateMessage(parsed.reading, LinkQuality{-91}, "t");

    StaticJsonDocument<1024> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, msg.payload));
    TEST_ASSERT_TRUE(doc.containsKey("snr"));
    TEST_ASSERT_TRUE(doc["snr"].isNull());
    TEST_ASSERT_TRUE(doc.containsKey("loss"));
    TEST_ASSERT_TRUE(doc["loss"].isNull());
}

static const MqttMessage* findDiscovery(const std::vector<MqttMessage>& msgs, const char* suffix) {
    std::string tail = std::string("_") + suffix + "/config";
    for (const auto& m : msgs) {
        if (m.topic.size() >= tail.size() &&
            m.topic.compare(m.topic.size() - tail.size(), tail.size(), tail) == 0) {
            return &m;
        }
    }
    return nullptr;
}

// Review Q2 (2026-12): metrics the gateway already measures become HA
// entities, the two constant status fields go, and counters get a
// state_class so HA keeps long-term statistics for them.
static void test_gateway_discovery_publishes_q2_diagnostics(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    std::vector<MqttMessage> messages = buildGatewayDiscoveryMessages(gateway);

    struct Expect { const char* suffix; const char* tpl; const char* stateClass; };
    const Expect expected[] = {
        {"wifi_reconnects", "{{ value_json.wifi_reconnects }}", "total_increasing"},
        {"wifi_disc_reason", "{{ value_json.wifi_disc_reason }}", ""},
        {"reset_cause", "{{ value_json.reset_cause }}", ""},
        {"min_heap", "{{ value_json.min_free_heap }}", "measurement"},
        {"heap", "{{ value_json.free_heap }}", "measurement"},
        {"wifi", "{{ value_json.wifi_rssi }}", "measurement"},
        {"pkts", "{{ value_json.packets_rx }}", "total_increasing"},
        {"dropped", "{{ value_json.packets_dropped }}", "total_increasing"},
        {"rx_ring_drops", "{{ value_json.rx_ring_drops }}", "total_increasing"},
    };
    for (const auto& e : expected) {
        const MqttMessage* msg = findDiscovery(messages, e.suffix);
        TEST_ASSERT_NOT_NULL_MESSAGE(msg, e.suffix);
        StaticJsonDocument<1024> doc;
        TEST_ASSERT_FALSE(deserializeJson(doc, msg->payload));
        TEST_ASSERT_EQUAL_STRING(e.tpl, doc["val_tpl"].as<const char*>());
        TEST_ASSERT_EQUAL_STRING((std::string("loragateway_") + e.suffix).c_str(),
                                 doc["uniq_id"].as<const char*>());
        if (e.stateClass[0] == '\0') {
            TEST_ASSERT_FALSE_MESSAGE(doc.containsKey("stat_cla"), e.suffix);
        } else {
            TEST_ASSERT_EQUAL_STRING_MESSAGE(e.stateClass, doc["stat_cla"].as<const char*>(), e.suffix);
        }
        // Text sensors must not carry a unit, or HA treats them as numeric.
        if (std::string(e.suffix) == "reset_cause" || std::string(e.suffix) == "wifi_disc_reason") {
            TEST_ASSERT_FALSE_MESSAGE(doc.containsKey("unit_of_meas"), e.suffix);
        }
    }
}

static void test_status_message_drops_constants_and_adds_q2_fields(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    GatewayStats stats;
    stats.minFreeHeapBytes = 98765;
    stats.resetReason = 9;
    StaticJsonDocument<1024> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, buildGatewayStatusMessage(gateway, stats).payload));
    TEST_ASSERT_FALSE(doc.containsKey("enablecrc"));
    TEST_ASSERT_FALSE(doc.containsKey("invertiq"));
    TEST_ASSERT_EQUAL_UINT32(98765, doc["min_free_heap"].as<uint32_t>());
    TEST_ASSERT_EQUAL_INT(9, doc["reset_reason"].as<int>());
    TEST_ASSERT_EQUAL_STRING("brownout", doc["reset_cause"].as<const char*>());
}

static void test_reset_reason_names(void) {
    // esp_reset_reason_t values from ESP-IDF 5.
    TEST_ASSERT_EQUAL_STRING("unknown", resetReasonName(0));
    TEST_ASSERT_EQUAL_STRING("power_on", resetReasonName(1));
    TEST_ASSERT_EQUAL_STRING("external", resetReasonName(2));
    TEST_ASSERT_EQUAL_STRING("software", resetReasonName(3));
    TEST_ASSERT_EQUAL_STRING("panic", resetReasonName(4));
    TEST_ASSERT_EQUAL_STRING("int_watchdog", resetReasonName(5));
    TEST_ASSERT_EQUAL_STRING("task_watchdog", resetReasonName(6));
    TEST_ASSERT_EQUAL_STRING("watchdog", resetReasonName(7));
    TEST_ASSERT_EQUAL_STRING("deep_sleep", resetReasonName(8));
    TEST_ASSERT_EQUAL_STRING("brownout", resetReasonName(9));
    TEST_ASSERT_EQUAL_STRING("sdio", resetReasonName(10));
    TEST_ASSERT_EQUAL_STRING("usb", resetReasonName(11));
    TEST_ASSERT_EQUAL_STRING("jtag", resetReasonName(12));
    TEST_ASSERT_EQUAL_STRING("efuse", resetReasonName(13));
    TEST_ASSERT_EQUAL_STRING("power_glitch", resetReasonName(14));
    TEST_ASSERT_EQUAL_STRING("cpu_lockup", resetReasonName(15));
    TEST_ASSERT_EQUAL_STRING("unknown", resetReasonName(99));
    TEST_ASSERT_EQUAL_STRING("unknown", resetReasonName(-1));
}

// "Boot Count" counts wakes (loratemp bumps it on every deep-sleep wake),
// not restarts. Only the name and unit change: the uniq_id stays, so HA
// keeps the entity and its history.
static void test_boot_entity_is_named_wake_count(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    std::vector<MqttMessage> messages = buildAutoDiscoveryMessages("kitchen", gateway);
    const MqttMessage* boot = findDiscovery(messages, "boot");
    TEST_ASSERT_NOT_NULL(boot);
    StaticJsonDocument<1024> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, boot->payload));
    TEST_ASSERT_EQUAL_STRING("Wake Count", doc["name"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("wakes", doc["unit_of_meas"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("lora_kitchen_boot", doc["uniq_id"].as<const char*>());
}


// Review A4: the receive task reads RegIrqFlags itself, so packets that
// failed the radio's CRC check (interference, collisions, a node at the
// edge of range) are counted instead of vanishing.
static void test_gateway_publishes_radio_crc_errors(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    GatewayStats stats;
    stats.rxCrcErrors = 12;
    StaticJsonDocument<1024> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, buildGatewayStatusMessage(gateway, stats).payload));
    TEST_ASSERT_EQUAL_UINT32(12, doc["rx_crc_errors"].as<uint32_t>());

    std::vector<MqttMessage> messages = buildGatewayDiscoveryMessages(gateway);
    const MqttMessage* crc = findDiscovery(messages, "rx_crc_errors");
    TEST_ASSERT_NOT_NULL(crc);
    doc.clear();
    TEST_ASSERT_FALSE(deserializeJson(doc, crc->payload));
    TEST_ASSERT_EQUAL_STRING("Radio CRC Errors", doc["name"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("{{ value_json.rx_crc_errors }}", doc["val_tpl"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("total_increasing", doc["stat_cla"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("loragateway_rx_crc_errors", doc["uniq_id"].as<const char*>());
}


// ---------------------------------------------------------------------
// Extension block (flag bit 4, review A2/O1): after the session id,
// ext_len (u8) then entries of type (u8), len (u8), value. Golden vectors
// for loratemp: kVectorHealthyV2 plus
//   0x01 reset reason 9 (brownout)
//   0x03 fault counters: 2 watchdog/panic resets, 1 brownout, 0 radio-init fails
//   0x02 max report interval 30 min
// ---------------------------------------------------------------------
static const char* kVectorHealthyExt =
    "C1 18 0A 47617261676554656D70 070000 040000 D700 2802 BE 78563412 0B 010109 0303020100 02011E";
static const char* kVectorHealthyIntervalOnly =
    "C1 18 0A 47617261676554656D70 070000 040000 D700 2802 BE 78563412 03 02011E";

static void test_binary_extension_block_decodes(void) {
    ParseResult r = parseSensorPacket(fromHex(kVectorHealthyExt));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::None), static_cast<int>(r.error));
    TEST_ASSERT_EQUAL_HEX32(0x12345678, *r.reading.sessionId);
    TEST_ASSERT_TRUE(r.reading.resetReason.has_value());
    TEST_ASSERT_EQUAL_UINT8(9, *r.reading.resetReason);
    TEST_ASSERT_TRUE(r.reading.faults.has_value());
    TEST_ASSERT_EQUAL_UINT8(2, r.reading.faults->watchdogResets);
    TEST_ASSERT_EQUAL_UINT8(1, r.reading.faults->brownouts);
    TEST_ASSERT_EQUAL_UINT8(0, r.reading.faults->radioInitFailures);
    TEST_ASSERT_TRUE(r.reading.maxIntervalMin.has_value());
    TEST_ASSERT_EQUAL_UINT8(30, *r.reading.maxIntervalMin);
    TEST_ASSERT_EQUAL_FLOAT(21.5f, *r.reading.temperatureC);

    ParseResult only = parseSensorPacket(fromHex(kVectorHealthyIntervalOnly));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::None), static_cast<int>(only.error));
    TEST_ASSERT_FALSE(only.reading.resetReason.has_value());
    TEST_ASSERT_FALSE(only.reading.faults.has_value());
    TEST_ASSERT_EQUAL_UINT8(30, *only.reading.maxIntervalMin);

    // Without bit 4 nothing is set.
    ParseResult v2 = parseSensorPacket(fromHex(kVectorHealthyV2));
    TEST_ASSERT_FALSE(v2.reading.resetReason.has_value());
    TEST_ASSERT_FALSE(v2.reading.faults.has_value());
    TEST_ASSERT_FALSE(v2.reading.maxIntervalMin.has_value());

    // An extension block works without a session id and with sw.
    ParseResult v1sw = parseSensorPacket(fromHex(
        "C1 17 0C 546F6F6C726F6F6D54656D70 010000 010000 0080 FFFF 7D 07 34396135323163 03 010101"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::None), static_cast<int>(v1sw.error));
    TEST_ASSERT_EQUAL_STRING("49a521c", v1sw.reading.swVersion->c_str());
    TEST_ASSERT_EQUAL_UINT8(1, *v1sw.reading.resetReason);
}

static void test_binary_extension_unknown_types_are_skipped(void) {
    ParseResult r = parseSensorPacket(fromHex(
        "C1 18 0A 47617261676554656D70 070000 040000 D700 2802 BE 78563412 08 7F03AABBCC 010104"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::None), static_cast<int>(r.error));
    TEST_ASSERT_EQUAL_UINT8(4, *r.reading.resetReason);
    // Zero-length unknown entry is fine too.
    ParseResult z = parseSensorPacket(fromHex(
        "C1 18 0A 47617261676554656D70 070000 040000 D700 2802 BE 78563412 02 7E00"));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ParseError::None), static_cast<int>(z.error));
}

static void test_binary_extension_malformed_is_rejected(void) {
    const char* bad[] = {
        // ext_len says 4, 3 bytes follow
        "C1 18 0A 47617261676554656D70 070000 040000 D700 2802 BE 78563412 04 010109",
        // ext_len says 3, 4 bytes follow
        "C1 18 0A 47617261676554656D70 070000 040000 D700 2802 BE 78563412 03 01010900",
        // entry length runs past the block
        "C1 18 0A 47617261676554656D70 070000 040000 D700 2802 BE 78563412 03 010209",
        // half an entry header left over
        "C1 18 0A 47617261676554656D70 070000 040000 D700 2802 BE 78563412 04 01010901",
        // empty block
        "C1 18 0A 47617261676554656D70 070000 040000 D700 2802 BE 78563412 00",
        // bit 4 but no ext_len byte at all
        "C1 18 0A 47617261676554656D70 070000 040000 D700 2802 BE 78563412",
        // known type with the wrong length
        "C1 18 0A 47617261676554656D70 070000 040000 D700 2802 BE 78563412 04 01020900",
        "C1 18 0A 47617261676554656D70 070000 040000 D700 2802 BE 78563412 04 03020201",
        // max interval 0 makes no sense
        "C1 18 0A 47617261676554656D70 070000 040000 D700 2802 BE 78563412 03 020100",
    };
    for (const char* hex : bad) {
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(ParseError::BadFrame),
                                      static_cast<int>(parseSensorPacket(fromHex(hex)).error), hex);
    }
}

static void test_state_message_node_health(void) {
    SensorReading r;
    r.id = "n";
    LinkQuality link;
    StaticJsonDocument<768> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, buildSensorStateMessage(r, link, "t").payload));
    const char* keys[] = {"rst", "wdt", "bo", "rif"};
    for (const char* k : keys) {
        TEST_ASSERT_TRUE_MESSAGE(doc.containsKey(k), k);
        TEST_ASSERT_TRUE_MESSAGE(doc[k].isNull(), k);  // never reported: unknown
    }

    link.resetReason = 6;
    link.faults = NodeFaultCounters{3, 1, 7};
    doc.clear();
    TEST_ASSERT_FALSE(deserializeJson(doc, buildSensorStateMessage(r, link, "t").payload));
    TEST_ASSERT_EQUAL_STRING("task_watchdog", doc["rst"].as<const char*>());
    TEST_ASSERT_EQUAL_UINT32(3, doc["wdt"].as<uint32_t>());
    TEST_ASSERT_EQUAL_UINT32(1, doc["bo"].as<uint32_t>());
    TEST_ASSERT_EQUAL_UINT32(7, doc["rif"].as<uint32_t>());
}

static void test_discovery_has_node_health_entities(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    auto messages = buildAutoDiscoveryMessages("kitchen", gateway);
    TEST_ASSERT_EQUAL_UINT32(kNodeDiscoveryEntityCount, messages.size());
    TEST_ASSERT_EQUAL_UINT32(16, kNodeDiscoveryEntityCount);
    struct Expect { const char* suffix; const char* name; const char* tpl; bool counter; };
    const Expect expected[] = {
        {"rst", "Last Reset Reason", "{{ value_json.rst }}", false},
        {"wdt", "Watchdog Resets", "{{ value_json.wdt }}", true},
        {"bo", "Brownouts", "{{ value_json.bo }}", true},
        {"rif", "Radio Init Failures", "{{ value_json.rif }}", true},
    };
    for (const auto& e : expected) {
        const MqttMessage* m = findDiscovery(messages, e.suffix);
        TEST_ASSERT_NOT_NULL_MESSAGE(m, e.suffix);
        StaticJsonDocument<1536> doc;
        TEST_ASSERT_FALSE(deserializeJson(doc, m->payload));
        TEST_ASSERT_EQUAL_STRING(e.name, doc["name"].as<const char*>());
        TEST_ASSERT_EQUAL_STRING(e.tpl, doc["val_tpl"].as<const char*>());
        TEST_ASSERT_EQUAL_STRING((std::string("lora_kitchen_") + e.suffix).c_str(),
                                 doc["uniq_id"].as<const char*>());
        TEST_ASSERT_EQUAL_STRING("diagnostic", doc["ent_cat"].as<const char*>());
        if (e.counter) {
            TEST_ASSERT_EQUAL_STRING("total_increasing", doc["stat_cla"].as<const char*>());
        } else {
            TEST_ASSERT_FALSE(doc.containsKey("stat_cla"));
            TEST_ASSERT_FALSE(doc.containsKey("unit_of_meas"));
        }
    }
}

// Review O5: battery percent from the node's voltage, on a single-cell
// LiPo resting-voltage curve, so HA battery cards and low-battery
// automations work without a template.
static void test_lipo_battery_percent(void) {
    TEST_ASSERT_EQUAL_INT(100, lipoBatteryPercent(4.25f));
    TEST_ASSERT_EQUAL_INT(100, lipoBatteryPercent(4.20f));
    TEST_ASSERT_EQUAL_INT(50, lipoBatteryPercent(3.84f));
    TEST_ASSERT_EQUAL_INT(58, lipoBatteryPercent(3.86f));  // halfway 55..60
    TEST_ASSERT_EQUAL_INT(0, lipoBatteryPercent(3.27f));
    TEST_ASSERT_EQUAL_INT(0, lipoBatteryPercent(2.00f));
    int last = -1;
    for (int mv = 3000; mv <= 4300; mv += 10) {
        int pct = lipoBatteryPercent(mv / 1000.0f);
        TEST_ASSERT_TRUE(pct >= last);  // never goes down as voltage rises
        TEST_ASSERT_TRUE(pct >= 0 && pct <= 100);
        last = pct;
    }
}

static void test_state_and_discovery_carry_battery_percent(void) {
    SensorReading r;
    r.id = "n";
    LinkQuality link;
    StaticJsonDocument<1024> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, buildSensorStateMessage(r, link, "t").payload));
    TEST_ASSERT_TRUE(doc.containsKey("bat_pct"));
    TEST_ASSERT_TRUE(doc["bat_pct"].isNull());  // no voltage, no percent
    r.batteryVoltage = 3.84f;
    doc.clear();
    TEST_ASSERT_FALSE(deserializeJson(doc, buildSensorStateMessage(r, link, "t").payload));
    TEST_ASSERT_EQUAL_INT(50, doc["bat_pct"].as<int>());

    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    auto messages = buildAutoDiscoveryMessages("kitchen", gateway);
    const MqttMessage* m = findDiscovery(messages, "bat_pct");
    TEST_ASSERT_NOT_NULL(m);
    StaticJsonDocument<1536> d;
    TEST_ASSERT_FALSE(deserializeJson(d, m->payload));
    TEST_ASSERT_EQUAL_STRING("Battery Level", d["name"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("{{ value_json.bat_pct }}", d["val_tpl"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("%", d["unit_of_meas"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("battery", d["dev_cla"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("measurement", d["stat_cla"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("lora_kitchen_bat_pct", d["uniq_id"].as<const char*>());
    // The existing voltage entity keeps its id.
    TEST_ASSERT_NOT_NULL(findDiscovery(messages, "v"));
}


// Temperature goes to Home Assistant in 0.1 degree steps and humidity in
// whole percent, whatever precision the node sent (JSON nodes can send more).
static void test_state_message_rounds_temperature_and_humidity(void) {
    ParseResult parsed = parseSensorPayload(std::string(
        R"({"id":"kitchen","t":21.56,"h":55.6,"v":4.1,"boot":1,"seq":1,"lb":0,"err":"none"})"));
    TEST_ASSERT_TRUE(parsed.ok());

    MqttMessage msg = buildSensorStateMessage(parsed.reading, LinkQuality{-80}, "t");

    TEST_ASSERT_TRUE(msg.payload.find("\"t\":21.6,") != std::string::npos);
    TEST_ASSERT_TRUE(msg.payload.find("\"h\":56,") != std::string::npos);
}

// JSON parses into a float, so 21.55 arrives as 21.549999... and would round
// down without the nudge in buildSensorStateMessage().
static void test_state_message_rounds_decimal_midpoints_up(void) {
    const char* cases[][2] = {{R"({"id":"k","t":21.55})", "\"t\":21.6,"},
                              {R"({"id":"k","t":21.65})", "\"t\":21.7,"},
                              {R"({"id":"k","t":-21.55})", "\"t\":-21.6,"},
                              {R"({"id":"k","t":21.54})", "\"t\":21.5,"}};
    for (const auto& c : cases) {
        ParseResult parsed = parseSensorPayload(std::string(c[0]));
        TEST_ASSERT_TRUE(parsed.ok());
        MqttMessage msg = buildSensorStateMessage(parsed.reading, LinkQuality{-80}, "t");
        TEST_ASSERT_TRUE(msg.payload.find(c[1]) != std::string::npos);
    }
}

static void test_state_message_rounds_negative_temperature(void) {
    ParseResult parsed = parseSensorPayload(std::string(R"({"id":"freezer","t":-18.25,"h":0.4})"));
    TEST_ASSERT_TRUE(parsed.ok());

    MqttMessage msg = buildSensorStateMessage(parsed.reading, LinkQuality{-80}, "t");

    TEST_ASSERT_TRUE(msg.payload.find("\"t\":-18.3,") != std::string::npos);
    TEST_ASSERT_TRUE(msg.payload.find("\"h\":0,") != std::string::npos);
}

static void test_discovery_sets_temperature_and_humidity_display_precision(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    std::vector<MqttMessage> messages = buildAutoDiscoveryMessages("kitchen", gateway);

    const MqttMessage* t = findDiscovery(messages, "t");
    TEST_ASSERT_TRUE(t != nullptr);
    StaticJsonDocument<1024> tDoc;
    TEST_ASSERT_FALSE(deserializeJson(tDoc, t->payload));
    TEST_ASSERT_TRUE(tDoc.containsKey("sug_dsp_prc"));
    TEST_ASSERT_EQUAL_INT(1, tDoc["sug_dsp_prc"].as<int>());

    const MqttMessage* h = findDiscovery(messages, "h");
    TEST_ASSERT_TRUE(h != nullptr);
    StaticJsonDocument<1024> hDoc;
    TEST_ASSERT_FALSE(deserializeJson(hDoc, h->payload));
    TEST_ASSERT_TRUE(hDoc.containsKey("sug_dsp_prc"));
    TEST_ASSERT_EQUAL_INT(0, hDoc["sug_dsp_prc"].as<int>());
}


// Home Assistant's abbreviation is "sug_dsp_prc"; it silently ignored the
// old "sugg_dsp_prec", so voltage showed as "4 V" instead of "4.12 V".
static void test_discovery_uses_home_assistant_precision_abbreviation(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    std::vector<MqttMessage> messages = buildAutoDiscoveryMessages("kitchen", gateway);
    for (const MqttMessage& m : messages) {
        TEST_ASSERT_TRUE(m.payload.find("sugg_dsp_prec") == std::string::npos);
    }
}

static void test_discovery_sets_voltage_display_precision_to_two(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    std::vector<MqttMessage> messages = buildAutoDiscoveryMessages("kitchen", gateway);
    const MqttMessage* v = findDiscovery(messages, "v");
    TEST_ASSERT_TRUE(v != nullptr);
    StaticJsonDocument<1024> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, v->payload));
    TEST_ASSERT_TRUE(doc.containsKey("sug_dsp_prc"));
    TEST_ASSERT_EQUAL_INT(2, doc["sug_dsp_prc"].as<int>());
}

// The voltage is a float (10 mV steps from the frame, or parsed JSON), so
// without rounding it serialized as e.g. 4.119999886.
static void test_state_message_rounds_voltage_to_hundredths(void) {
    const char* cases[][2] = {{R"({"id":"k","v":4.12})", "\"v\":4.12,"},
                              {R"({"id":"k","v":3.905})", "\"v\":3.91,"},
                              {R"({"id":"k","v":3.3})", "\"v\":3.3,"}};
    for (const auto& c : cases) {
        ParseResult parsed = parseSensorPayload(std::string(c[0]));
        TEST_ASSERT_TRUE(parsed.ok());
        MqttMessage msg = buildSensorStateMessage(parsed.reading, LinkQuality{-80}, "t");
        TEST_ASSERT_TRUE_MESSAGE(msg.payload.find(c[1]) != std::string::npos, msg.payload.c_str());
    }
}

static void test_discovery_includes_snr_sensor(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    std::vector<MqttMessage> messages = buildAutoDiscoveryMessages("kitchen", gateway);
    const MqttMessage* snr = findDiscovery(messages, "snr");
    TEST_ASSERT_TRUE(snr != nullptr);

    StaticJsonDocument<1024> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, snr->payload));
    TEST_ASSERT_EQUAL_STRING("homeassistant/sensor/lora_kitchen_snr/config", snr->topic.c_str());
    TEST_ASSERT_EQUAL_STRING("SNR", doc["name"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("{{ value_json.snr }}", doc["val_tpl"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("dB", doc["unit_of_meas"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("signal_strength", doc["dev_cla"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("diagnostic", doc["ent_cat"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("lora_kitchen_snr", doc["uniq_id"].as<const char*>());
}

// Home Assistant keeps long-term (hourly) statistics only for sensors with a
// state_class. The unique ids must not change, or HA would create new
// entities and orphan the existing history.
static void test_discovery_marks_measurements_for_long_term_statistics(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    std::vector<MqttMessage> messages = buildAutoDiscoveryMessages("kitchen", gateway);

    const char* measured[] = {"t", "h", "v", "r", "snr"};
    for (const char* suffix : measured) {
        const MqttMessage* msg = findDiscovery(messages, suffix);
        TEST_ASSERT_TRUE(msg != nullptr);
        StaticJsonDocument<1024> doc;
        TEST_ASSERT_FALSE(deserializeJson(doc, msg->payload));
        TEST_ASSERT_EQUAL_STRING("measurement", doc["stat_cla"].as<const char*>());
        TEST_ASSERT_EQUAL_STRING((std::string("lora_kitchen_") + suffix).c_str(),
                                 doc["uniq_id"].as<const char*>());
    }

    const char* notMeasured[] = {"boot", "seq", "lb", "err"};
    for (const char* suffix : notMeasured) {
        const MqttMessage* msg = findDiscovery(messages, suffix);
        TEST_ASSERT_TRUE(msg != nullptr);
        StaticJsonDocument<1024> doc;
        TEST_ASSERT_FALSE(deserializeJson(doc, msg->payload));
        TEST_ASSERT_FALSE(doc.containsKey("stat_cla"));
    }
}

static void test_discovery_includes_packet_loss_sensor(void) {
    GatewayIdentity gateway{"LoRaGateway", "lora/incoming"};
    std::vector<MqttMessage> messages = buildAutoDiscoveryMessages("kitchen", gateway);
    const MqttMessage* loss = findDiscovery(messages, "loss");
    TEST_ASSERT_TRUE(loss != nullptr);

    StaticJsonDocument<1024> doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, loss->payload));
    TEST_ASSERT_EQUAL_STRING("Packet Loss", doc["name"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("{{ value_json.loss }}", doc["val_tpl"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("%", doc["unit_of_meas"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("diagnostic", doc["ent_cat"].as<const char*>());
    TEST_ASSERT_EQUAL_INT(1, doc["sug_dsp_prc"].as<int>());
}

// ---------------------------------------------------------------------
// PacketLossWindow: loss % over the last kWindow expected packets
// ---------------------------------------------------------------------

static void test_loss_window_empty_has_no_value(void) {
    PacketLossWindow w;
    TEST_ASSERT_FALSE(w.lossPercent().has_value());
}

static void test_loss_window_consecutive_seq_is_zero_loss(void) {
    PacketLossWindow w;
    for (uint32_t seq = 1; seq <= 10; ++seq) w.received(seq);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, *w.lossPercent());
}

static void test_loss_window_counts_seq_gaps(void) {
    PacketLossWindow w;
    w.received(10);
    w.received(11);
    w.received(14);  // 12 and 13 lost: 2 of 5 expected
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 40.0f, *w.lossPercent());
}

static void test_loss_window_only_covers_last_window(void) {
    PacketLossWindow w;
    w.received(1);
    w.received(52);  // 50 lost
    for (uint32_t seq = 53; seq < 53 + PacketLossWindow::kWindow; ++seq) w.received(seq);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, *w.lossPercent());
}

static void test_loss_window_huge_gap_is_capped_at_window(void) {
    PacketLossWindow w;
    w.received(1);
    w.received(1000000);
    // 1 received out of kWindow expected, not a million-entry queue.
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 99.0f, *w.lossPercent());
}

static void test_loss_window_reset_starts_over(void) {
    PacketLossWindow w;
    w.received(1);
    w.received(5);
    w.reset();
    w.received(1);  // new boot session: seq restarts
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, *w.lossPercent());
}

static void test_loss_window_rounds_to_one_decimal(void) {
    PacketLossWindow w;
    w.received(1);
    w.received(3);  // 1 of 3 lost = 33.333...
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 33.3f, *w.lossPercent());
}

int main(int argc, char** argv) {
    UNITY_BEGIN();

    RUN_TEST(test_state_message_carries_snr_and_loss);
    RUN_TEST(test_state_message_rounds_temperature_and_humidity);
    RUN_TEST(test_state_message_rounds_negative_temperature);
    RUN_TEST(test_state_message_rounds_decimal_midpoints_up);
    RUN_TEST(test_discovery_sets_temperature_and_humidity_display_precision);
    RUN_TEST(test_discovery_uses_home_assistant_precision_abbreviation);
    RUN_TEST(test_discovery_sets_voltage_display_precision_to_two);
    RUN_TEST(test_state_message_rounds_voltage_to_hundredths);
    RUN_TEST(test_state_message_unknown_snr_and_loss_are_null);
    RUN_TEST(test_discovery_includes_snr_sensor);
    RUN_TEST(test_discovery_includes_packet_loss_sensor);
    RUN_TEST(test_discovery_marks_measurements_for_long_term_statistics);
    RUN_TEST(test_loss_window_empty_has_no_value);
    RUN_TEST(test_loss_window_consecutive_seq_is_zero_loss);
    RUN_TEST(test_loss_window_counts_seq_gaps);
    RUN_TEST(test_loss_window_only_covers_last_window);
    RUN_TEST(test_loss_window_huge_gap_is_capped_at_window);
    RUN_TEST(test_loss_window_reset_starts_over);
    RUN_TEST(test_loss_window_rounds_to_one_decimal);

    RUN_TEST(test_binary_healthy_frame_decodes);
    RUN_TEST(test_binary_flags_null_readings_and_sw_decode);
    RUN_TEST(test_binary_negative_temperature_and_24bit_counters);
    RUN_TEST(test_binary_and_json_produce_identical_state_message);
    RUN_TEST(test_binary_dht_failure_state_message_matches_json);
    RUN_TEST(test_binary_frame_id_is_sanitized_like_json);
    RUN_TEST(test_binary_truncated_frames_rejected);
    RUN_TEST(test_binary_trailing_bytes_rejected);
    RUN_TEST(test_binary_sw_flag_without_sw_bytes_rejected);
    RUN_TEST(test_binary_empty_sw_rejected);
    RUN_TEST(test_binary_zero_length_id_rejected);
    RUN_TEST(test_binary_unknown_flag_bits_ignored);
    RUN_TEST(test_packet_with_other_first_byte_still_parsed_as_json);

    RUN_TEST(test_parse_success_payload);
    RUN_TEST(test_parse_dht_failure_payload_keeps_t_and_h_null);
    RUN_TEST(test_parse_low_battery_payload);
    RUN_TEST(test_parse_defaults_when_optional_fields_missing);
    RUN_TEST(test_parse_cold_boot_sw_field_is_captured);
    RUN_TEST(test_parse_sw_wrong_type_is_rejected);

    RUN_TEST(test_parse_empty_string_is_invalid_json);
    RUN_TEST(test_parse_truncated_json_is_invalid_json);
    RUN_TEST(test_parse_garbage_bytes_is_invalid_json);
    RUN_TEST(test_parse_non_object_json_is_rejected);
    RUN_TEST(test_parse_missing_id_is_rejected);
    RUN_TEST(test_parse_id_wrong_type_is_rejected);
    RUN_TEST(test_parse_blank_id_is_rejected);
    RUN_TEST(test_parse_temperature_wrong_type_is_rejected);
    RUN_TEST(test_parse_humidity_wrong_type_is_rejected);
    RUN_TEST(test_parse_boot_wrong_type_is_rejected);
    RUN_TEST(test_parse_negative_boot_is_rejected);
    RUN_TEST(test_parse_fractional_boot_is_rejected);
    RUN_TEST(test_parse_boot_overflow_is_rejected);
    RUN_TEST(test_parse_lb_out_of_range_is_rejected);
    RUN_TEST(test_parse_lb_fractional_is_rejected);
    RUN_TEST(test_parse_lb_accepts_json_bool);
    RUN_TEST(test_parse_err_wrong_type_is_rejected);
    RUN_TEST(test_parse_unknown_err_value_is_forwarded_not_rejected);

    RUN_TEST(test_parse_sanitizes_mqtt_wildcards_out_of_id);
    RUN_TEST(test_sanitize_mqtt_topic_segment_truncates_long_ids);
    RUN_TEST(test_sanitize_mqtt_topic_segment_strips_control_characters);
    RUN_TEST(test_html_escape_neutralizes_script_tag);
    RUN_TEST(test_adversarial_id_is_topic_safe_but_still_needs_html_escaping);
    RUN_TEST(test_url_encode_component_escapes_reserved_characters);
    RUN_TEST(test_ha_safe_slug_keeps_clean_ids_unchanged);
    RUN_TEST(test_ha_safe_slug_starts_with_the_substituted_prefix);
    RUN_TEST(test_ha_safe_slug_disambiguates_illegal_character_collisions);
    RUN_TEST(test_url_encoding_survives_html_escaping_round_trip);

    RUN_TEST(test_allowlist_parses_csv_and_checks_case_insensitively);
    RUN_TEST(test_allowlist_empty_csv_allows_nothing);
    RUN_TEST(test_allowlist_approve_adds_and_dedupes);
    RUN_TEST(test_allowlist_approve_rejects_blank_id);
    RUN_TEST(test_allowlist_remove_deletes_entry);
    RUN_TEST(test_allowlist_to_csv_round_trips);

    RUN_TEST(test_decide_route_pending_for_unknown_node);
    RUN_TEST(test_decide_route_approved_builds_lowercase_topic);

    RUN_TEST(test_availability_topic_suffix);
    RUN_TEST(test_gateway_command_topic_format);
    RUN_TEST(test_build_sensor_state_message_preserves_null_readings);
    RUN_TEST(test_build_auto_discovery_messages_covers_all_entities);
    RUN_TEST(test_build_auto_discovery_messages_includes_known_sw_version);
    RUN_TEST(test_build_gateway_discovery_messages_covers_diagnostics);
    RUN_TEST(test_build_gateway_command_discovery_messages_covers_restart_button);
    RUN_TEST(test_build_auto_discovery_messages_sanitizes_ha_illegal_characters);
    RUN_TEST(test_build_gateway_discovery_messages_sanitizes_ha_illegal_characters);
    RUN_TEST(test_build_auto_discovery_messages_uses_display_name);
    RUN_TEST(test_discovery_entity_names_do_not_repeat_device_name);
    RUN_TEST(test_build_auto_discovery_messages_fit_longest_display_name);
    RUN_TEST(test_sanitize_node_name);
    RUN_TEST(test_node_discovery_uses_gateway_and_node_availability);
    RUN_TEST(test_node_offline_after_allows_for_missed_reports_and_critical_sleep);
    RUN_TEST(test_radio_profile_matches_nodes);
    RUN_TEST(test_build_gateway_status_message);
    RUN_TEST(test_gateway_discovery_publishes_q2_diagnostics);
    RUN_TEST(test_status_message_drops_constants_and_adds_q2_fields);
    RUN_TEST(test_reset_reason_names);
    RUN_TEST(test_boot_entity_is_named_wake_count);
    RUN_TEST(test_binary_v2_session_id_decodes);
    RUN_TEST(test_binary_v2_session_length_and_zero_rejected);
    RUN_TEST(test_state_message_session_changes);
    RUN_TEST(test_discovery_has_observed_session_changes);
    RUN_TEST(test_radio_init_due);
    RUN_TEST(test_log_levels);
    RUN_TEST(test_same_origin_post_check);
    RUN_TEST(test_lipo_battery_percent);
    RUN_TEST(test_state_and_discovery_carry_battery_percent);
    RUN_TEST(test_gateway_publishes_radio_crc_errors);
    RUN_TEST(test_binary_extension_block_decodes);
    RUN_TEST(test_binary_extension_unknown_types_are_skipped);
    RUN_TEST(test_binary_extension_malformed_is_rejected);
    RUN_TEST(test_state_message_node_health);
    RUN_TEST(test_discovery_has_node_health_entities);
    RUN_TEST(test_config_field_length_holds_long_mqtt_credentials);
    RUN_TEST(test_status_publish_due);
    RUN_TEST(test_status_message_reports_radio_state);

    return UNITY_END();
}
