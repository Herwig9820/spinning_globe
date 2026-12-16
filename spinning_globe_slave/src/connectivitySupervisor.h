#ifndef FG_CONNECTIVITY_SUPERVISOR_h
#define FG_CONNECTIVITY_SUPERVISOR_h

#include <Arduino.h>

// Only references are stored, so forward-declare (keeps this header light and
// avoids include cycles). The .cpp includes the full headers.
class MQTTmessages;
class WiFiConnection;

// ============================================================================
// Watches WiFi/MQTT health, recovers when it stays down, and reports each time
// MQTT reaches a stable connection.
//   - no stable connection for RECYCLE_AFTER_MS -> count a recycle + real WiFi teardown
//     (repeats every RECYCLE_AFTER_MS while it stays down)
//   - unhealthy >= REBOOT_AFTER_MS  -> ESP.restart()  [DISABLED Dec 2026 - reboot-loop risk, see .cpp]
// On the stable edge (MQTT connected for >= STABLE_DWELL_MS) it publishes one
// connect report via MQTTmessages: how many recycles it took, and - on the
// first connect after a boot - the boot number, boot time and reset reason.
// ============================================================================
class ConnectivitySupervisor {

public:
    // bootNumber and resetReason are read once at startup (see setup()) and
    // reported on the first stable connect after this boot.
    ConnectivitySupervisor(MQTTmessages& mqtt, WiFiConnection& wifi,
                           uint32_t bootNumber, int resetReason);

    // Call once per main loop().
    void update();

private:
    // ---- tuning ----
    static constexpr uint32_t STABLE_DWELL_MS     = 30UL * 1000;      // MQTT must hold this long to count as stable
    static constexpr uint32_t RECYCLE_AFTER_MS    = STABLE_DWELL_MS + 30UL * 1000;      // no stable connection this long -> WiFi recycle
    static constexpr uint32_t REBOOT_AFTER_MS     = 5UL * 60 * 1000;  // unhealthy this long -> reboot (disabled)
    static constexpr uint32_t CLOCK_WAIT_MAX_MS   = 60UL * 1000;      // max extra wait for NTP before reporting anyway

    static constexpr uint16_t RECYCLE_TRIES_MAX = 999;   // saturates: 999 means "at least 999"
    
    void reportStableConnection();          // publish one connect report on the stable edge

    MQTTmessages&   _mqtt;
    WiFiConnection& _wifi;
    const uint32_t  _bootNumber;            // this boot's number (from the NVS counter)
    const int       _resetReason;           // this boot's esp_reset_reason() code

    bool     _connectedStreak{ false };         // is MQTT currently in a connected streak?
    uint32_t _connectedSinceMs{ 0 };            // when the current streak began (valid only while _connectedStreak)
    uint32_t _recycleTimerStartMs{ millis() };  // last stable moment or last recycle; next recycle RECYCLE_AFTER_MS later
    uint32_t _recycleTries{ 0 };                // recycles since the last stable connect (reported, then reset)
    bool     _reportedThisConnection{ false };  // already reported the current stable episode?
    bool     _firstConnectReported{ false };    // has the first stable connect since boot been reported?
};

#endif
