#ifndef FG_CONNECTIVITY_SUPERVISOR_h
#define FG_CONNECTIVITY_SUPERVISOR_h

#include "Diagnostics.h"     // needed: Snapshot appears in a member signature

#include <Arduino.h>

class MQTTmessages;          // fwd: only a reference is stored
class WiFiConnection;        // fwd: only a reference is stored

class ConnectivitySupervisor {
    static constexpr uint32_t STABLE_DWELL_MS = 30UL * 1000;
    static constexpr uint32_t RECYCLE_AFTER_MS = 60UL * 1000;
    static constexpr uint32_t RESTART_AFTER_MS = 5UL * 60 * 1000;
    static constexpr uint32_t RECYCLE_COOLDOWN_MS = 45UL * 1000;

    MQTTmessages& _mqtt;
    WiFiConnection& _wifi;
    Diagnostics& _diag;

    uint32_t _connectedSinceMs{ 0 };
    uint32_t _lastStableMs{ millis() };
    uint32_t _lastRecycleMs{ 0 };

    Diagnostics::Snapshot snapshot(Diagnostics::SupervisorAction action, uint32_t unhealthyForMs);

public:
    ConnectivitySupervisor(MQTTmessages& mqtt, WiFiConnection& wifi, Diagnostics& diag);
    void supervise();   // call unconditionally, once per main loop()
};

#endif