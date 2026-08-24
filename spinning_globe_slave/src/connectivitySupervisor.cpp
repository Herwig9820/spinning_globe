#include "ConnectivitySupervisor.h"

#include "MQTTmessages.h"
#include "WiFiConnection.h"
#include "debug.h"

#include <WiFi.h>

// ============================================================================
// constructor
// ============================================================================
ConnectivitySupervisor::ConnectivitySupervisor(MQTTmessages& mqtt, WiFiConnection& wifi, Diagnostics& diag)
    : _mqtt(mqtt), _wifi(wifi), _diag(diag) {
}

// ============================================================================
// prepare snapshot with connection settings
// ============================================================================
Diagnostics::Snapshot ConnectivitySupervisor::snapshot(Diagnostics::SupervisorAction supervisorAction, uint32_t unhealthyForMs) {
    return Diagnostics::Snapshot{
        unhealthyForMs,
        _mqtt.clientState(),        // sampled BEFORE any disconnect below -> reflects the fault
        (uint8_t)WiFi.status(),
        (int8_t)WiFi.RSSI(),
        supervisorAction            // supervisor recycle or restart
    };
}

// ============================================================================
// Supervise WiFi and MQTT connectivity and act accordingly
// ============================================================================
void ConnectivitySupervisor::supervise() {
    uint32_t now = millis();
    const bool healthy = _mqtt.isConnected();

    if (healthy) {
        if (_connectedSinceMs == 0) { _connectedSinceMs = now; }
        if (now - _connectedSinceMs >= STABLE_DWELL_MS) {
            _lastStableMs = now;                                    // connection is stable as soon as minimum dwell time is reached
            _lastRecycleMs = now - RECYCLE_COOLDOWN_MS;             // ready for recycling if required
        }
        return;                                                     // don't tear down a live link
    }

    _connectedSinceMs = 0;

    // unhealthy connection: requires a complete restart ?
    // ===================================================
    uint32_t unhealthyFor = now - _lastStableMs;                    
    if (unhealthyFor >= RESTART_AFTER_MS) {
        _diag.record(snapshot(Diagnostics::SupervisorAction::Restart, unhealthyFor));
        if (DEBUG) {
            char timeBuf[32]; if (!timeHelpers::getLocalTimeString(timeBuf, sizeof(timeBuf))) {
                snprintf(timeBuf, sizeof(timeBuf), "at %13.3fs", now / 1000.);
            }
            DEBUG_PRINTLNF("\r\n-- %s : SUPERVISOR restart: unhealthy %lus, clientState=%d, wifi=%u, rssi=%d",
                timeBuf, (unsigned long)(unhealthyFor / 1000),
                _mqtt.clientState(), (unsigned)WiFi.status(), (int)WiFi.RSSI());
            delay(50);
        }
        ESP.restart();
    }


    // unhealthy connection: requires MQTT disconnect, WiFi reconnect ? 
    // ================================================================
    if (unhealthyFor >= RECYCLE_AFTER_MS && now - _lastRecycleMs >= RECYCLE_COOLDOWN_MS) {
        _lastRecycleMs = now;
        _diag.recordAndReportRecycle(snapshot(Diagnostics::SupervisorAction::Recycle, unhealthyFor));
        if (DEBUG) {
            char timeBuf[32]; if (!timeHelpers::getLocalTimeString(timeBuf, sizeof(timeBuf))) {
                snprintf(timeBuf, sizeof(timeBuf), "at %13.3fs", now / 1000.);
            }
            DEBUG_PRINTLNF("\r\n-- %s : SUPERVISOR recycle: unhealthy %lus, clientState=%d, wifi=%u, rssi=%d",
                timeBuf, (unsigned long)(unhealthyFor / 1000),
                _mqtt.clientState(), (unsigned)WiFi.status(), (int)WiFi.RSSI());
        }
        _mqtt.forceDisconnect();
        _wifi.forceReconnect();
    }
}