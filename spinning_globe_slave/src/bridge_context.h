/*
==================================================================================================
Spinning globe extension: using the Wire interface to exchange messages with an Arduino nano esp32.
The nano esp32 acts as a bridge between MQTT and the spinning globe nano (I2C).
over WiFi, e.g. using MQTT.
---------------------------------------------------------------------------------------------------
Copyright 2026 Herwig Taveirne

Program written and tested for Arduino Nano esp32.

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program.  If not, see <http://www.gnu.org/licenses/>.

See GitHub for more information and documentation: https://github.com/Herwig9820/spinning_globe

A complete description of the project can be found here:
https://www.instructables.com/Floating-and-Spinning-Earth-Globe/

===============================================================================================
*/


#ifndef FG_SLAVE_CONTEXT_h
#define FG_SLAVE_CONTEXT_h

#include "shared/wire_protocol.h"

#include <pins_arduino.h>
#include <stddef.h>


enum rotStatus :uint8_t {
    rotNoPosSync, rotFreeRunning, rotMeasuring, rotUnlocked, rotLocked, // rotNoPosSync: also if rotation OFF or not floating   
    errDroppedGlobe = 0x11, errStickyGlobe, errMagnetLoad, errTemp
};
enum colorCycles :uint8_t { cLedstripOff = 0, cCstBrightWhite, cCstBrightMagenta, cCstBrightBlue, cWhiteBlue, cRedGreenBlue };      // led strip color cycle 
enum colorTiming :uint8_t { cLedstripVeryFast = 0, cLedstripFast, cLedstripSlow, cLedStripVerySlow };                               // led strip color cycle 


// ========== MQTT topics ==========

static constexpr size_t MQTT_TOPIC_BUF_SIZE = 128;
static constexpr size_t MQTT_PAYLOAD_BUF_SIZE = 320;

// ---------- publish ----------
inline constexpr char TOPIC_STATUS[] = "globe/status";                                        // publish spinning globe status and settings
inline constexpr char TOPIC_GREENWICH[] = "globe/greenwich";
inline constexpr char TOPIC_TELEMETRY[] = "globe/telemetry";
inline constexpr char TOPIC_TELEMETRY_EXTRA[] = "globe/telemetryExtra";

inline constexpr char TOPIC_GLOBE_SETTINGS[] = "globe/settings";
inline constexpr char TOPIC_PID_SETTINGS[] = "globe/PIDsettings";
inline constexpr char TOPIC_VERT_POS_SETPOINT[] = "globe/vertPosSetpoint";
inline constexpr char TOPIC_COIL_PHASE_ADJUST[] = "globe/coilPhaseAdjust";

inline constexpr char TOPIC_IP_ADDRESS[] = "globe/ipAddress"; 
inline constexpr char TOPIC_WIRE_COMM_QUALITY[] = "globe/wireCommQuality";
inline constexpr char TOPIC_WIRE_BOOT_REPORT[] = "globe/bootReport";
inline constexpr char TOPIC_WIRE_RECYCLE_REPORT[] = "globe/recycleReport";

// ---------- subscribed to ----------

// node-red publishes settings
inline constexpr char TOPIC_GLOBE_SETTINGS_SET[] = "globe/settings/set";                      // spinning globe settings published by node-red or other dashboard
inline constexpr char TOPIC_PID_SETTINGS_SET[] = "globe/PIDsettings/set";
inline constexpr char TOPIC_VERT_POS_SETPOINT_SET[] = "globe/vertPosSetpoint/set";
inline constexpr char TOPIC_COIL_PHASE_ADJUST_SET[] = "globe/coilPhaseAdjust/set";
inline constexpr char TOPIC_HEARTBEAT_SET[] = "globe/heartbeat/set";

// node-red requests settings
inline constexpr char TOPIC_GLOBE_SETTINGS_REQUEST[] = "globe/settings/request";              // node-red (or other dashboard) request to publish spinning globe settings
inline constexpr char TOPIC_PID_SETTINGS_REQUEST[] = "globe/PIDsettings/request";
inline constexpr char TOPIC_VERT_POS_SETPOINT_REQUEST[] = "globe/vertPosSetpoint/request";
inline constexpr char TOPIC_COIL_PHASE_ADJUST_REQUEST[] = "globe/coilPhaseAdjust/request";

// node-red requests a ring / alarm start or stop
inline constexpr char TOPIC_RING_REQUEST[] = "globe/ring/request";        // node-red (or other dashboard) request for 'visual ring' action (ring or alarm)


// ========== MQTT payloads: JSON payload field keys ==========

// ----------  boot and recycle report ----------
inline constexpr char PL_KEY_HAS_RECORD[] = "hasBootRecord";
inline constexpr char PL_KEY_BOOT_NUM[] = "bootNumber";                   // always: boot number when report is printed (incremented on each boot)   //// check
inline constexpr char PL_KEY_RECYCLE_COUNT[] = "recycleCount";            // supervisor recycle count within one boot
inline constexpr char PL_KEY_LAST_RESET_REASON[] = "lastResetReason";     // always: last reset reason (esp32 reset reason code)

inline constexpr char PL_KEY_DETAILS_THIS_BOOT[] = "detailsThisBoot";     // this LAST BOOT was launched by the connectivity supervisor (esp/restart())
                                                                        // note that supervisor also creates a boot record when recycling WiFi and MQTT 
inline constexpr char PL_KEY_CAUSE[] = "cause";                           // supervisor action: recycle WiFi/MQTT or restart ?                           
inline constexpr char PL_KEY_WHEN[] = "when";                             // when was boot record created ?
inline constexpr char PL_KEY_UNHEALTHY_TIME[] = "unhealthyTime";          // time connection was not healthy (seconds)
inline constexpr char PL_KEY_MQTT_STATE[] = "MQTTclientState";            // MQTT client state
inline constexpr char PL_KEY_WIFI_STATE[] = "WiFiState";                  // WiFi state
inline constexpr char PL_KEY_RSSI[] = "rssi";                             // WiFi signal strength (dBm)
inline constexpr char PL_KEY_AT_BOOT_NUM[] = "atBootNumber";              // boot nulber when record was written (resulting in recycle or restart) 

// ---------- settings ----------
inline constexpr char PAYLOAD_SECRET_TOKEN[] = "token";                   // proves 'local network' for sensitive settings

inline constexpr char PL_KEY_SET_ROT_TIME[] = "setRotTime";
inline constexpr char PL_KEY_SET_LED_EFFECT[] = "setLedEffect";
inline constexpr char PL_KEY_SET_LED_EFFECT_SPEED[] = "setLedEffectSpeed";
inline constexpr char PL_KEY_SET_GAIN_ADJUST[] = "setGainAdjust";
inline constexpr char PL_KEY_SET_DIFF_TIME_ADJUST[] = "setDifTimeAdjust";
inline constexpr char PL_KEY_SET_INTEGR_TIME_ADJUST[] = "setIntTimeAdjust";
inline constexpr char PL_KEY_SET_VERT_POS_SETPOINT[] = "setVertPosSetpoint";
inline constexpr char PL_KEY_SET_COIL_PHASE_ADJUST[] = "setCoilPhaseAdjust";

// ---------- actual values, measurements ----------
inline constexpr char PL_KEY_STATUS[] = "s";                              // globe (error) status (frequent messages: keep length short)
inline constexpr char PL_KEY_FLAGS[] = "f";                               // globe state flags  (frequent messages: keep length short)
inline constexpr char PL_KEY_ACT_TIME[] = "actRotTime";
inline constexpr char PL_KEY_GLOBE_SLIP_MS[] = "globeSlip_ms";
inline constexpr char PL_KEY_GLOBE_SLIP_DEGREES[] = "globeSlip_degrees";
inline constexpr char PL_KEY_HEATSINK_TEMP[] = "heatsinkTemp";
inline constexpr char PL_KEY_MAGNET_DUTY_CYCLE[] = "magnetDutyCycle";
inline constexpr char PL_KEY_ISR_DURATION[] = "ISRduration";
inline constexpr char PL_KEY_PROC_LOAD[] = "load";
inline constexpr char PL_KEY_VERT_POS_ERROR[] = "vertPosError";
inline constexpr char PL_KEY_TTT_INTEGR_TERM[] = "TTTintegrTerm";
inline constexpr char PL_KEY_SECONDS_FLOATING[] = "secondsFloating";
inline constexpr char PL_KEY_EVENTS_MISSED[] = "eventsMissed";
inline constexpr char PL_KEY_MAX_EVENTS_PENDING[] = "maxEventsPending";
inline constexpr char PL_KEY_MAX_EVENT_QUEUE_BYTES_USED[] = "maxEventQueueBytesUsed";
inline constexpr char PL_KEY_RESET_COUNT_SINCE_POWER_ON[]="resetCount";
inline constexpr char PL_KEY_UNUSED_RAM_SINCE_PWER_ON[]="untouchedRam";

// ----------  rings and alarms ----------
inline constexpr char PL_KEY_START_RING[] = "start ring";
inline constexpr char PL_KEY_STOP_RING[] = "stop ring";
inline constexpr char PL_KEY_START_ALARM[] = "start alarm";


struct I2C_wireSlaveCommStats {
    uint32_t I_stats_sent = 0;              // send: msg from tx queue -> wire out
    uint32_t E_stats_tx_full = 0;           // send: tx queue full (enqueue failed)
    uint32_t E_stats_tx_msgLength = 0;      // send: msg is too long (enqueue failed)
    
    uint32_t I_stats_received = 0;          // receive: msg from wire in -> rx queue
    uint32_t E_stats_rx_full = 0;           // receive: rx queue full (copy from wire failed)
    uint32_t E_stats_rx_msgLength = 0;      // receive: msg either too long, too short or msg length byte disagrees with wire length
    uint32_t E_stats_rx_invalidCtrl = 0;    // this is not a valid ctrl message
    uint32_t E_stats_rx_checksum = 0;       // receive: checksum error

    uint32_t W_stats_syncHandshake = 0;     // resync handshakes received from the wire master
    uint32_t W_stats_wireReinit = 0;        // supervise: I2C peripheral re-initialised after no activity
    uint32_t W_stats_rx_stale = 0;          // receive: msg discarded unserved (loop task did not drain the slot in time)
};

template<typename T, size_t N>

class SPSCQueue {
    T buffer[N];
    size_t head = 0;
    size_t tail = 0;

public:
    bool push(const T& item) {
        size_t next = (head + 1) % N;
        if (next == tail) {
            return false; // full
        }
        buffer[head] = item;
        head = next;
        return true;
    }

    bool pop(T& out) {
        if (tail == head) {
            return false; // empty
        }
        out = buffer[tail];
        tail = (tail + 1) % N;
        return true;
    }

    T* front() {
        return &buffer[tail];
    }

    bool isEmpty() const {
        return head == tail;
    }

    bool isFull() const {
        return ((head + 1) % N) == tail;
    }

    void clear() {
        head = tail = 0;
    }
};


struct MQTTmsgFromWire {
    char topic[MQTT_TOPIC_BUF_SIZE];
    char payload[MQTT_PAYLOAD_BUF_SIZE];
    bool retain{ true };
};

struct MQTTmsgToWire {
    char topic[MQTT_TOPIC_BUF_SIZE];
    char payload[MQTT_PAYLOAD_BUF_SIZE];
};

struct SharedContext {

    // ---------- Queues ----------

    // queues with inbound and outbound MQTT messages
    SPSCQueue<MQTTmsgFromWire, 16> queueToMQTT;
    SPSCQueue<MQTTmsgToWire, 16> queueToWire;

    // MQTT to wire flows: holding queue 
    SPSCQueue<I2C_s_ack, 16> holdAckResponses;                // message types to be sent by master to send data to wire slave


    // ---------- other variables ----------
    bool triggerWireCommLed{ false };

    // MQTT publish timestamp
    uint32_t lastMQTTpublish = 0;

    // Optional: MQTT shared counters
    uint32_t mqttMessagesSent = 0;
    uint32_t wireMessagesSent = 0;


    // ---------- wire slave has data for wire master ----------

    I2C_s_globeSettings_set pendingGlobeSettings;
    I2C_s_globeSettings_set committedGlobeSettings;

    I2C_s_PIDsettings_set pendingPIDsettings;
    I2C_s_PIDsettings_set committedPIDsettings;

    I2C_s_coilPhaseAdjust_set pendingCoilPhaseAdjust;
    I2C_s_coilPhaseAdjust_set committedCoilPhaseAdjust;

    I2C_s_vertPosSetpoint_set pendingVertPosSetpoint;
    I2C_s_vertPosSetpoint_set committedVertPosSetpoint;
};


#endif

