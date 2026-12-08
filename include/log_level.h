#pragma once

// Gateway serial logging (review O8). Build with -D LOG_LEVEL=<n>:
//   0  silent: Serial is never started
//   1  errors (radio init failed, OTA error, restart)
//   2  plus status (WiFi connected or portal open, settings saved)
//   3  plus every forwarded packet ("RX <topic>: <payload>") and
//      WiFiManager's own debug output, the default
// The gateway is mains powered, so this is about a quiet serial console,
// not power.
#ifndef LOG_LEVEL
#define LOG_LEVEL 3
#endif

static_assert(LOG_LEVEL >= 0 && LOG_LEVEL <= 3, "LOG_LEVEL: 0 to 3");

namespace gateway {

constexpr int kLogError = 1;
constexpr int kLogInfo = 2;
constexpr int kLogDebug = 3;

// A message at messageLevel is printed when configuredLevel is at least that.
constexpr bool logLevelAllows(int configuredLevel, int messageLevel) {
    return configuredLevel >= messageLevel;
}

// WiFiManager writes its own debug lines to Serial (AutoConnect results,
// portal status, the station IP). They count as debug output.
constexpr bool wifiManagerDebugEnabled(int configuredLevel) {
    return logLevelAllows(configuredLevel, kLogDebug);
}

} // namespace gateway
