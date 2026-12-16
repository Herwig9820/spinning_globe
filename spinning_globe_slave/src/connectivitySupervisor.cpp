#include "connectivitySupervisor.h"
#include "MQTTmessages.h"
#include "WiFiConnection.h"
#include <WiFi.h>
#include "time_helpers.h"
#include "debug.h"

ConnectivitySupervisor::ConnectivitySupervisor(MQTTmessages& mqtt, WiFiConnection& wifi,
    uint32_t bootNumber, int resetReason)
    : _mqtt(mqtt), _wifi(wifi), _bootNumber(bootNumber), _resetReason(resetReason) {
}

// ============================================================================
// Called every loop(): track health, report stable connections, recover
// ============================================================================
void ConnectivitySupervisor::update() {
    uint32_t now = millis();

    // 1. Track MQTT health. A connection must hold for STABLE_DWELL_MS before we
    //    trust it, so a connection that flaps every few seconds never counts as
    //    stable and never restarts the recycle timer.
    if (_mqtt.isConnected()) {
        if (!_connectedStreak) {                        // connection just came up: start the streak
            _connectedStreak = true;
            _connectedSinceMs = now;
        }

        if (now - _connectedSinceMs >= STABLE_DWELL_MS) {
            _recycleTimerStartMs = now;                 // healthy: restart the recycle timer

            // Stable edge: report once per stable connection. Wait for the NTP clock
            // so the report carries real times (connect time, boot time), but never
            // longer than CLOCK_WAIT_MAX_MS: without internet the clock never syncs.
            if (!_reportedThisConnection) {
                bool clockSynced = timeHelpers::ntpSynced();
                bool clockWaitOver = (now - _connectedSinceMs >= STABLE_DWELL_MS + CLOCK_WAIT_MAX_MS);
                if (clockSynced || clockWaitOver) {
                    reportStableConnection();
                    _reportedThisConnection = true;
                }
            }
        }
    }
    else {
        _connectedStreak = false;
        _reportedThisConnection = false;                // dropped; the next stable connect reports again
    }

    // 2. last resort -- DISABLED (Dec 2026). The supervisor no longer restarts
    //    the ESP32; it recovers by recycling WiFi/MQTT only (step 3 below).
    //
    //    Restart lockup (Dec 2026):
    //      After a supervisor ESP.restart() the board occasionally ends in a loop
    //      of early software resets (a repeating blue-red-green LED fade) that
    //      never reaches the sketch. It survives the RST button, USB plugged or
    //      unplugged, and the AVR master held in reset. Only a power cycle ends it.
    //      Ruled out: the broker, the AVR master, the PC/USB host, and the power
    //      source (USB and VIN). Root cause not identified -- some state inside the
    //      ESP32 module that survives RST but not a power-off.
    //      Consequence: other ESP-only resets (watchdog, panic, brownout, OTA) may
    //      still trigger it; they're rare, but recovery would need a power cycle.
    //      A proper last resort needs a hardware power-cut watchdog.
    //      Also known: USBCDC::write() (core 2.0.17) blocks forever if a host has
    //      the port open but doesn't read, so debug over USB can hang the board.
    //    If re-enabled: it needs its own timer (time since the last stable
    //    connection). _recycleTimerStartMs restarts on every recycle, so it never
    //    reaches REBOOT_AFTER_MS.
    /*
    if (unhealthyForMs >= REBOOT_AFTER_MS) {
        ESP.restart();   // never returns -- disabled, see note above
    }
    */

    // 3. recovery: no stable connection for RECYCLE_AFTER_MS -> count a recycle,
    //    then a real WiFi teardown. The recycle restarts the timer, so recycles
    //    are at least RECYCLE_AFTER_MS apart. The count rides out in the next
    //    connect report, then resets.
    if (now - _recycleTimerStartMs >= RECYCLE_AFTER_MS) {
        _recycleTimerStartMs = now;                     // restart the timer: next recycle after another RECYCLE_AFTER_MS
        if (_recycleTries < RECYCLE_TRIES_MAX) { ++_recycleTries; }
        if (DEBUG) {
            char timeBuf[32]; if (!timeHelpers::getLocalTimeString(timeBuf, sizeof(timeBuf))) {
                snprintf(timeBuf, sizeof(timeBuf), "at %13.3fs", millis() / 1000.);
            }
            DEBUG_PRINTLNF("-- %s : SUPERVISOR recycle #%lu: MQTT=%s, WiFi=%s, RSSI=%d",
                timeBuf, (unsigned long)_recycleTries,
                MQTTmessages::MQTTstatusStr(_mqtt.clientState()),
                WiFiConnection::WiFiStatusStr((uint8_t)WiFi.status()), (int)WiFi.RSSI());
        }
        _mqtt.forceDisconnect();
        _wifi.forceReconnect();
    }
}

// ============================================================================
// Stable edge: publish one connect report, then reset the recycle counter
// ============================================================================
void ConnectivitySupervisor::reportStableConnection() {
    bool firstSinceBoot = !_firstConnectReported;

    time_t connectEpoch = 0;                            // stays 0 (= "time unknown" in the report) if not synced
    uint32_t bootEpoch = 0;
    bool timeValid = timeHelpers::getUTC(&connectEpoch);
    if (timeValid) {
        bootEpoch = (uint32_t)connectEpoch - (millis() / 1000);   // when this boot started = now - uptime
    }

    _mqtt.publishConnectReport(firstSinceBoot, _recycleTries,
        _bootNumber, _resetReason,
        bootEpoch, (uint32_t)connectEpoch);

    _firstConnectReported = true;
    _recycleTries = 0;                                  // reset for the next connection episode
}
