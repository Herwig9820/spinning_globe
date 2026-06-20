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


#include <esp_system.h>             // esp_reset_reason()
#include <Preferences.h>
#include "MQTTmessages.h"
#include "../secrets.h"
#include "debug.h"
#include "json_helpers.h"
#include "time_helpers.h"

// ==========
// file scope
// ==========
static const char* resetReasonStr(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON:   return "power-on";
        case ESP_RST_EXT:       return "external pin reset (manual)";
        case ESP_RST_SW:        return "software reset (ESP.restart)";
        case ESP_RST_PANIC:     return "panic / exception (crash)";
        case ESP_RST_INT_WDT:   return "interrupt watchdog";
        case ESP_RST_TASK_WDT:  return "task watchdog (loop hang)";
        case ESP_RST_WDT:       return "other watchdog";
        case ESP_RST_DEEPSLEEP: return "wake from deep sleep";
        case ESP_RST_BROWNOUT:  return "brownout (power dip)";
        default:                return "unknown / other";   // newer IDF adds a few more
    }
}

static const char* causeStr(uint8_t c) {
    switch (c) {
        case 1:  return "WiFi recycle";
        case 2:  return "supervisor reboot";
        default: return "none";
    }
}


// trampoline
MQTTmessages* MQTTmessages::_instance = nullptr;


// ============================================================================
// MQTT messages: constructor
// ============================================================================
MQTTmessages::MQTTmessages(SharedContext& sharedContext, WiFiConnection& WiFiConn) :

#if MQTT_BROKER_HIVEMQ 
    _MQTTclient(_tlsSocket), _sharedContext(sharedContext), _pWiFiConnection(&WiFiConn) {

    _instance = this;

    _tlsSocket.setCACert(ROOT_CA);                      // Set the Root CA for the secure client
    _MQTTclient.setCallback(mqttCallback);
    _MQTTclient.setKeepAlive(60);                       // seconds; HiveMQ free tier disconnects after this idle time
#else
    _MQTTclient(_socket), _sharedContext(sharedContext), _pWiFiConnection(&WiFiConn) {

    _instance = this;

    _MQTTclient.setCallback(mqttCallback);
    _MQTTclient.setKeepAlive(60);                       // seconds; HiveMQ free tier disconnects after this idle time
    _MQTTclient.setBufferSize(MQTT_CLIENT_BUF_SIZE);////    dit staat hier nieuw

#endif
}


// ============================================================================
// MQTT messages loop: call directly from main loop(), call regularly 
// ============================================================================
MQTTmessages::ConnectionState MQTTmessages::loop(bool WiFiConnected) {

    // first, maintain WiFi and MQTT connections
    maintainMQTT(WiFiConnected);

    if (_mqttState == MQTT_connected) {

        // ---------------------------
        // data available to publish ?
        // ---------------------------
        if (!_sharedContext.queueToMQTT.empty()) {
            MQTTmsgFromWire* pMsgToMQTT{};
            _MQTTnewMessageFlag = true;                 // cleared by inline .newMQTTmessage() method
            pMsgToMQTT = _sharedContext.queueToMQTT.front();
            // .publish(...) builds an MQTT PUBLISH packet, writes it into the underlying TCP client, returns immediately(success or failure)
            bool publish_OK = _MQTTclient.publish(pMsgToMQTT->topic, pMsgToMQTT->payload, pMsgToMQTT->retain);
            if (publish_OK) { _sharedContext.lastMQTTpublish = millis(); }
        #if (!DEBUG)
            int payloadLen = strlen(pMsgToMQTT->payload);
            bool connected = _MQTTclient.connected();

            DEBUG_PRINTF("publish failed - topic=%s, payloadLen=%d, connected=%d, state=%d\r\n",
                pMsgToMQTT->topic, payloadLen, connected, _MQTTclient.state());
        }
    #endif
        _sharedContext.queueToMQTT.pop(*pMsgToMQTT);
        }

        // -----------------------------------------------
        // topics available the nano esp32 subscribed to ? 
        // -----------------------------------------------
    if (!_sharedContext.queueToWire.empty()) {
        MQTTmsgToWire* pMsgToWire{};
        _MQTTnewMessageFlag = true;
        pMsgToWire = _sharedContext.queueToWire.front();

        // ---------- message (settings, ...) available for wire master, NOT fitting in a wire slave 'ack' response ----------

        if (strcmp(pMsgToWire->topic, TOPIC_GLOBE_SETTINGS_SET) == 0) {                 // MQTT has globe settings available ?
            convertMQTTtoGlobeSettings(pMsgToWire);
        }
        else if (strcmp(pMsgToWire->topic, TOPIC_PID_SETTINGS_SET) == 0) {              // MQTT has PID settings available ?            
            convertMQTTtoPIDsettings(pMsgToWire);
        }
        else if (strcmp(pMsgToWire->topic, TOPIC_VERT_POS_SETPOINT_SET) == 0) {         // MQTT has vertical pos. setpoint available ?  
            convertMQTTtoVertPosSetpoint(pMsgToWire);
        }
        else if (strcmp(pMsgToWire->topic, TOPIC_COIL_PHASE_ADJUST_SET) == 0) {         // MQTT has coil phase adjustment available ?   
            convertMQTTtoCoilPhaseAdjust(pMsgToWire);
        }


        // ---------- message (request for action, or data, from master) available for wire master, fitting in a wire slave 'ack' response ----------

        // requests for wire master action:
        else if (strcmp(pMsgToWire->topic, TOPIC_RING_REQUEST) == 0) {                      // request wire master RING action   
            Action action = (strcmp(pMsgToWire->payload, PL_KEY_START_RING) == 0) ? M_ACTION_START_RING :
                (strcmp(pMsgToWire->payload, PL_KEY_START_ALARM) == 0) ? M_ACTION_START_ALARM :
                (strcmp(pMsgToWire->payload, PL_KEY_STOP_RING) == 0) ? M_ACTION_STOP_RING : M_ACTION_NONE;

            // wire master: perform action and respond with status
            if (action != M_ACTION_NONE) { holdRequestForWireMaster(M_MSG_STATUS, action); }    // test: safety only
        }

        else if (strcmp(pMsgToWire->topic, TOPIC_HEARTBEAT_SET) == 0) {                     // node-red heartbeat
            holdRequestForWireMaster(Action::M_ACTION_HEARTBEAT);
        }

        // requests for wire master message types:       
        else if (strcmp(pMsgToWire->topic, TOPIC_GLOBE_SETTINGS_REQUEST) == 0) {            // request globe settings
            holdRequestForWireMaster(MsgType::M_MSG_GLOBE_SETTINGS);
        }
        else if (strcmp(pMsgToWire->topic, TOPIC_PID_SETTINGS_REQUEST) == 0) {              // request globe PID settings
            holdRequestForWireMaster(MsgType::M_MSG_PID_SETTINGS);
        }
        else if (strcmp(pMsgToWire->topic, TOPIC_VERT_POS_SETPOINT_REQUEST) == 0) {         // request vertical position setpoint
            holdRequestForWireMaster(MsgType::M_MSG_VERT_POS_SETPOINT);
        }
        else if (strcmp(pMsgToWire->topic, TOPIC_COIL_PHASE_ADJUST_REQUEST) == 0) {         // request coils phase adjust
            holdRequestForWireMaster(MsgType::M_MSG_COIL_PHASE_ADJUST);
        }

        // remove entry in MQTT in queue
        _sharedContext.queueToWire.pop(*pMsgToWire);
    }
    }

    // handles MQTT keep-alive, incoming MQTT packets; detects broken connections, calls the MQTT user callback  
_MQTTclient.loop(); // placed at the end, after all states machines ran, after an eventual publish that was just queued  

superviseConnectivity();

return _mqttState;
}


// ============================================================================================
// Process received MQTT messages containing data for the wire master (spinning globe nano)
// ----------------------------------------------------------------------------------------
// Parse the MQTT message and create a payload for a subsequent wire reply message.
// Store the wire payload into a separate intermediate 2-level holding buffer per message type.
// The data will be transmitted over wire after wire master requests for it.
// ============================================================================================

bool MQTTmessages::convertMQTTtoGlobeSettings(MQTTmsgToWire* pMsgToWire) {
    bool ok{ false };
    unsigned int tmp{};

    ok = JsonParse::getUInt(pMsgToWire->payload, PL_KEY_SET_ROT_TIME, &tmp);
    _sharedContext.pendingGlobeSettings.rotationPeriodIndex = tmp;
    ok &= JsonParse::getUInt(pMsgToWire->payload, PL_KEY_SET_LED_EFFECT, &tmp);
    _sharedContext.pendingGlobeSettings.ledEffect = tmp;
    ok &= JsonParse::getUInt(pMsgToWire->payload, PL_KEY_SET_LED_EFFECT_SPEED, &tmp);
    _sharedContext.pendingGlobeSettings.ledCycleSpeed = tmp;
    _sharedContext.pendingGlobeSettings.slaveHasData = (uint8_t)ok;         // overwrite previous if not committed in time
    return ok;
}

bool MQTTmessages::convertMQTTtoPIDsettings(MQTTmsgToWire* pMsgToWire) {

    // Token check: only accept PID settings from local network
    char token[32] = "";
    JsonParse::getString(pMsgToWire->payload, PAYLOAD_SECRET_TOKEN, token, sizeof(token));
    if (strcmp(token, SECRET_TOKEN) != 0) { return false; }                 // wrong or missing token: silently ignore

    bool ok{ false };
    unsigned int tmp{};

    ok = JsonParse::getUInt(pMsgToWire->payload, PL_KEY_SET_GAIN_ADJUST, &tmp);
    _sharedContext.pendingPIDsettings.gainAdjustSteps = tmp;
    ok &= JsonParse::getUInt(pMsgToWire->payload, PL_KEY_SET_DIFF_TIME_ADJUST, &tmp);
    _sharedContext.pendingPIDsettings.difTimeCstAdjustSteps = tmp;
    ok &= JsonParse::getUInt(pMsgToWire->payload, PL_KEY_SET_INTEGR_TIME_ADJUST, &tmp);
    _sharedContext.pendingPIDsettings.intTimeCstAdjustSteps = tmp;
    _sharedContext.pendingPIDsettings.slaveHasData = (uint8_t)ok;           // overwrite previous if not committed in time
    return ok;
}

bool MQTTmessages::convertMQTTtoVertPosSetpoint(MQTTmsgToWire* pMsgToWire) {
    // Token check: only accept vertical position setpoint from local network
    char token[32] = "";
    JsonParse::getString(pMsgToWire->payload, PAYLOAD_SECRET_TOKEN, token, sizeof(token));
    if (strcmp(token, SECRET_TOKEN) != 0) { return false; }                 // wrong or missing token: silently ignore

    bool ok{ false };
    unsigned int tmp{};

    ok = JsonParse::getUInt(pMsgToWire->payload, PL_KEY_SET_VERT_POS_SETPOINT, &tmp);
    _sharedContext.pendingVertPosSetpoint.vertPosIndex = tmp;
    _sharedContext.pendingVertPosSetpoint.slaveHasData = (uint8_t)ok;       // overwrite previous if not committed in time
    return ok;
}

bool MQTTmessages::convertMQTTtoCoilPhaseAdjust(MQTTmsgToWire* pMsgToWire) {
    // Token check: only accept coil phase adjustment from local network
    char token[32] = "";
    JsonParse::getString(pMsgToWire->payload, PAYLOAD_SECRET_TOKEN, token, sizeof(token));
    if (strcmp(token, SECRET_TOKEN) != 0) { return false; }                 // wrong or missing token: silently ignore

    bool ok{ false };
    unsigned int tmp{};

    ok = JsonParse::getUInt(pMsgToWire->payload, PL_KEY_SET_COIL_PHASE_ADJUST, &tmp);
    _sharedContext.pendingCoilPhaseAdjust.coilPhaseAdjust = tmp;
    _sharedContext.pendingCoilPhaseAdjust.slaveHasData = (uint8_t)ok;       // overwrite previous if not committed in time
    return ok;
}


// ============================================================================================
// Process received MQTT messages containing a (small) payload for an ACK reply wire message
// -----------------------------------------------------------------------------------------
// Parse MQTT message and store the data (an action or message type requested from the master) 
// in a common intermediate ACK reply queue. The data will be transmitted over wire as payload  
// of a subsequent ACK reply in [wireSlaveMessages.loop()].
// ============================================================================================
void MQTTmessages::holdRequestForWireMaster(MsgType m_msgType, Action m_action) {
    I2C_s_ack ackResponse{};
    ackResponse.requestMasterMsgType = m_msgType;
    ackResponse.action = m_action;
    _sharedContext.holdAckResponses.push(ackResponse);
}

void MQTTmessages::holdRequestForWireMaster(Action m_action) {
    I2C_s_ack ackResponse{};
    ackResponse.requestMasterMsgType = MsgType::M_MSG_NONE;
    ackResponse.action = m_action;
    _sharedContext.holdAckResponses.push(ackResponse);
}


// ============================================================================
// MQTT CALLBACK for incoming MQTT topics
// ============================================================================

// --- static trampoline ---

void MQTTmessages::mqttCallback(char* topic, byte* payload, unsigned int length)
{
    if (_instance) {
        _instance->pushIncomingMQTTmsg(topic, payload, length);
    }
}


void MQTTmessages::pushIncomingMQTTmsg(char* topic, byte* payload, unsigned int length)
{
    // do not loose time here decoding the topic to wire msgType en msgLen
    if (_sharedContext.queueToWire.full()) { return; }
    MQTTmsgToWire msg;
    strlcpy(msg.topic, topic, sizeof(msg.topic));
    if (length < sizeof(msg.payload)) {
        strlcpy((char*)msg.payload, (const char*)payload, length + 1);
    }
    _sharedContext.queueToWire.push(msg);
}


// ============================================================================
// MQTT MAINTENANCE: state machine (call regularly from MQTT messages loop() )
// ============================================================================
MQTTmessages::ConnectionState MQTTmessages::maintainMQTT(bool WiFiConnected) {

    // Variable '_mqttState' maintains the state of the MQTT connection('state machine').If this maintained state
    // (e.g., 'MQTT connected') does not correspond to the actual state(e.g., MQTT connection was lost), action is taken

    uint32_t now = millis();

    if (!WiFiConnected) { _mqttState = MQTT_notConnected; return _mqttState; }

    switch (_mqttState) {

        // state: MQTT is currently not connected
        // --------------------------------------
        case MQTT_notConnected:
        {
            // time for a next MQTT connection attempt ?
            if (now - _lastMqttMaintenanceTime > MQTT_UP_CHECK_INTERVAL) {
            #if MQTT_BROKER_HIVEMQ
                _tlsSocket.stop();  // force-close any lingering socket before new attempt                
            #else
                _socket.stop();
            #endif

                // Determine which broker to use based on the connected Wi-Fi network
                const LocationConfig* loc = findCurrentLocation();
                if (loc == nullptr) {
                    if (DEBUG) {
                        char timeBuf[32]; if (!timeHelpers::getLocalTimeString(timeBuf, sizeof(timeBuf))) {
                            snprintf(timeBuf, sizeof(timeBuf), "at %13.3fs", now / 1000.);
                        }
                        DEBUG_PRINTLNF("-- %s : ERROR — connected SSID '%s' not in known locations table; cannot connect to MQTT broker",
                            timeBuf, WiFi.SSID().c_str());
                    }
                    _lastMqttMaintenanceTime = now;
                    break;
                }

                _MQTTclient.setServer(loc->mqttServer, loc->mqttPort);

                if (DEBUG) {
                    char timeBuf[32]; if (!timeHelpers::getLocalTimeString(timeBuf, sizeof(timeBuf))) {
                        snprintf(timeBuf, sizeof(timeBuf), "at %13.3fs", now / 1000.);
                    }
                    DEBUG_PRINTLNF("-- %s : Trying to connect to MQTT broker %s:%u (location: %s)...",
                        timeBuf, loc->mqttServer, loc->mqttPort, loc->ssid);
                }

                char clientId[48];
                snprintf(clientId, sizeof(clientId), "spinning-globe-esp32-%s", WiFi.macAddress().c_str());
                if (!_MQTTclient.connect(clientId, MQTT_USER, MQTT_PASS, TOPIC_STATUS, 0, true, "99", true)) {     // last will: status "99" means 'offline'
                    if (DEBUG) {
                        DEBUG_PRINTLNF("MQTT connect failed, state=%d", _MQTTclient.state());
                    }
                }

                _mqttState = MQTT_waitForConnecton;

                // remember time of this MQTT connection attempt; this is also the time of the last debug print (if enabled)
                _lastMqttWaitReportedAt = _lastMqttMaintenanceTime = now;
            }
        }
        break;


        // state: currently waiting for MQTT connection
        // --------------------------------------------
        case MQTT_waitForConnecton:
        {
            // time for a next MQTT connection check ?
            if (now - _lastMqttMaintenanceTime > MQTT_UP_CHECK_INTERVAL) {
                if (_MQTTclient.connected()) {                                          // MQTT is now connected ?
                    _mqttState = MQTT_connected;
                    _sharedContext.lastMQTTpublish = millis();                          // arm stall timer on (re)connect so a stale value can't false-fire

                    _MQTTclient.subscribe(TOPIC_GLOBE_SETTINGS_SET, 1);                 // MQTT publishing settings etc. 
                    _MQTTclient.subscribe(TOPIC_PID_SETTINGS_SET, 1);
                    _MQTTclient.subscribe(TOPIC_VERT_POS_SETPOINT_SET, 1);
                    _MQTTclient.subscribe(TOPIC_COIL_PHASE_ADJUST_SET, 1);

                    _MQTTclient.subscribe(TOPIC_HEARTBEAT_SET, 0);                      // 'node red' heartbeat (QoS 0 ok)

                    _MQTTclient.subscribe(TOPIC_GLOBE_SETTINGS_REQUEST, 1);             // MQTT publishing a request for spinning globe to send sends out settings
                    _MQTTclient.subscribe(TOPIC_PID_SETTINGS_REQUEST, 1);
                    _MQTTclient.subscribe(TOPIC_VERT_POS_SETPOINT_REQUEST, 1);
                    _MQTTclient.subscribe(TOPIC_COIL_PHASE_ADJUST_REQUEST, 1);

                    _MQTTclient.subscribe(TOPIC_RING_REQUEST, 1);                       // MQTT requesting that nano esp32 performs an action        

                    if (DEBUG) {
                        char timeBuf[32]; if (!timeHelpers::getLocalTimeString(timeBuf, sizeof(timeBuf))) {
                            snprintf(timeBuf, sizeof(timeBuf), "at %13.3fs", now / 1000.);
                        }
                        char s[80]; snprintf(s, sizeof(s), "-- %s : MQTT connected", timeBuf);
                        DEBUG_PRINTLN(s);
                    }
                }

                else {                                                                  // MQTT is not yet connected
                    _mqttState = MQTT_notConnected;
                    if (DEBUG) {
                        if (now - _lastMqttWaitReportedAt > MQTT_REPORT_INTERVAL) {
                            _lastMqttWaitReportedAt = now;
                            DEBUG_PRINT(".");
                        }
                    }
                }
                _lastMqttMaintenanceTime = now;                                         // remember time of last MQTT maintenance 
            }
        }
        break;


        // state: MQTT is connected
        // ------------------------
        case MQTT_connected:
        {
            //  prepare for reconnection if connection is lost OR per user program request 
            bool connectionLost = !_MQTTclient.connected();
            bool publishStalled = _sharedContext.lastMQTTpublish > 0 &&
                (millis() - _sharedContext.lastMQTTpublish > MQTT_PUBLISH_TIMEOUT);

            if (connectionLost or publishStalled) {
                _MQTTclient.disconnect();
                _mqttState = MQTT_notConnected;
                _MQTTnewMessageFlag = false;
                _lastMqttMaintenanceTime = now;                                         // remember time of last MQTT maintenance 
                if (DEBUG) {
                    char timeBuf[32]; if (!timeHelpers::getLocalTimeString(timeBuf, sizeof(timeBuf))) {
                        snprintf(timeBuf, sizeof(timeBuf), "at %13.3fs", now / 1000.);
                    }
                    char s[80]; snprintf(s, sizeof(s), "-- %s : MQTT disconnected, client state = %d", timeBuf, _MQTTclient.state());
                    DEBUG_PRINTLN(s);
                }
            }
        }
        break;
    }

    return _mqttState;

}

const LocationConfig* MQTTmessages::findCurrentLocation() {
    String currentSSID = WiFi.SSID();
    if (currentSSID.length() == 0) return nullptr;
    for (size_t i = 0; i < knownLocationsCount; i++) {
        if (currentSSID == knownLocations[i].ssid) {
            return &knownLocations[i];
        }
    }
    return nullptr;
}

void MQTTmessages::superviseConnectivity() {
    uint32_t now = millis();

    if (_mqttState == MQTT_connected) {
        if (_connectedSinceMs == 0) { _connectedSinceMs = now; }                  // streak begins
        if (now - _connectedSinceMs >= STABLE_DWELL_MS) { _lastStableMs = now; }  // credit health only after dwell
    }
    else {
        _connectedSinceMs = 0;                                                    // streak broken
    }

    uint32_t unhealthyFor = now - _lastStableMs;

    // ===== escalation block 1: unhealthy too long -> save record, then reboot =====
    if (unhealthyFor >= REBOOT_AFTER_MS) {
        writeDiagRecord(2, unhealthyFor);                 
        if (DEBUG) {
            DEBUG_PRINTLNF("-- SUPERVISOR reboot: unhealthy %lus, mqttState=%d, clientState=%d, wifi=%u, rssi=%d",
                (unsigned long)(unhealthyFor / 1000),
                _mqttState, _MQTTclient.state(), (unsigned)WiFi.status(), (int)WiFi.RSSI());
            delay(50);                                    // flush serial before reset
        }
        ESP.restart();                                    // never returns
    }

    // ===== escalation block 2: unhealthy a while -> save record, then a real WiFi teardown =====
    if (unhealthyFor >= RECYCLE_AFTER_MS && now - _lastRecycleMs >= RECYCLE_COOLDOWN_MS) {
        _lastRecycleMs = now;
        writeDiagRecord(1, unhealthyFor);                 
        if (DEBUG) {
            DEBUG_PRINTLNF("-- SUPERVISOR recycle: unhealthy %lus, mqttState=%d, clientState=%d, wifi=%u, rssi=%d",
                (unsigned long)(unhealthyFor / 1000),
                _mqttState, _MQTTclient.state(), (unsigned)WiFi.status(), (int)WiFi.RSSI());
        }
        _MQTTclient.disconnect();
        _mqttState = MQTT_notConnected;
        if (_pWiFiConnection) { _pWiFiConnection->forceReconnect(); }
    }
}

// Snapshot WHY we're escalating and persist it to NVS so it survives the reboot.
// Every field is sampled live, at this instant, from the source in its comment.
// Nothing here is automatic — this is you hand-building your own black-box record.
void MQTTmessages::writeDiagRecord(uint8_t cause, uint32_t unhealthyForMs) {
    DiagRecord rec{};

    rec.cause = cause;                                              // passed in by the caller (which branch fired)
    rec.unhealthyForMs = unhealthyForMs;                            // you already computed this in superviseConnectivity()
    time_t t = 0;
    rec.epoch = timeHelpers::getUTC(&t) ? (uint32_t)t : 0;          // 0 = clock not synced at capture

    rec.mqttClientState = _MQTTclient.state();                      // ask PubSubClient for its current state code
    rec.wifiStatus = (uint8_t)WiFi.status();                        // ask the WiFi driver for L2/L3 association state
    rec.rssi = (int8_t)WiFi.RSSI();                                 // ask the WiFi driver for signal strength (dBm)

    Preferences p;
    p.begin("diag", false);                                         // same namespace the boot reporter uses
    rec.bootCount = p.getUInt("boots", 0);                          // stamp which boot this snapshot belongs to
    p.putBytes("last", &rec, sizeof(rec));                          // overwrite the single "last event" slot
    p.end();                                                        // end() commits to flash synchronously — it's durable now
}


void MQTTmessages::reportBootDiagnostics() {
    esp_reset_reason_t rr = esp_reset_reason();   // authoritative: why THIS boot happened

    // --- gather (always, even if DEBUG is off: the counter must advance,
    //     and these are the same keys the deferred globe/lastReboot publish will read) ---
    Preferences p;
    p.begin("diag", false);                       // RW
    uint32_t bootCount = p.getUInt("boots", 0) + 1;
    p.putUInt("boots", bootCount);

    DiagRecord rec{};
    bool haveRec = (p.getBytes("last", &rec, sizeof(rec)) == sizeof(rec));
    p.end();

    char whenBuf[40];
    if (rec.epoch == 0) {
        strncpy(whenBuf, "time unknown (clock not synced)", sizeof(whenBuf));
    }
    else {
        time_t t = (time_t)rec.epoch;
        struct tm tmLocal;
        localtime_r(&t, &tmLocal);
        strftime(whenBuf, sizeof(whenBuf), "%Y-%m-%d %H:%M:%S", &tmLocal);
    }
    
    // --- print (only meaningful with a terminal attached, so gate on DEBUG) ---
    if (DEBUG) {
        DEBUG_PRINTLNF("-- BOOT #%lu : last reset = %s",
            (unsigned long)bootCount, resetReasonStr(rr));

        if (haveRec) {
            bool explainsThis = (rr == ESP_RST_SW && rec.cause == 2);
            DEBUG_PRINTLNF("   %s supervisor record: cause=%s, unhealthyFor=%lus, "
                "clientState=%d, wifi=%u, rssi=%d, atBoot=#%lu, when=%s\r\n",
                explainsThis ? "[explains this reboot]" : "[from an earlier run]",
                causeStr(rec.cause),
                (unsigned long)(rec.unhealthyForMs / 1000),
                rec.mqttClientState, (unsigned)rec.wifiStatus, (int)rec.rssi,
                (unsigned long)rec.bootCount, whenBuf);
        }
        else {
            DEBUG_PRINTLN("   no supervisor record stored\r\n");
        }
    }
}
