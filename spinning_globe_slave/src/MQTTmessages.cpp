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


#include <WiFi.h>
#include <ESPmDNS.h>                    // MDNS.queryHost() in resolveBroker()
#include "MQTTmessages.h"
#include <spinning_globe_secrets.h>	    // in library folder spinning_globe_secrets
#include "debug.h"
#include "json_helpers.h"
#include "time_helpers.h"

#if MQTT_USE_TLS 
namespace{
    // Certificate is only used if broker is hiveMQ
    constexpr char ROOT_CA[] = R"EOF(
-----BEGIN CERTIFICATE-----
MIIFazCCA1OgAwIBAgIRAIIQz7DSQONZRGPgu2OCiwAwDQYJKoZIhvcNAQELBQAw
TzELMAkGA1UEBhMCVVMxKTAnBgNVBAoTIEludGVybmV0IFNlY3VyaXR5IFJlc2Vh
cmNoIEdyb3VwMRUwEwYDVQQDEwxJU1JHIFJvb3QgWDEwHhcNMTUwNjA0MTEwNDM4
WhcNMzUwNjA0MTEwNDM4WjBPMQswCQYDVQQGEwJVUzEpMCcGA1UEChMgSW50ZXJu
ZXQgU2VjdXJpdHkgUmVzZWFyY2ggR3JvdXAxFTATBgNVBAMTDElTUkcgUm9vdCBY
MTCCAiIwDQYJKoZIhvcNAQEBBQADggIPADCCAgoCggIBAK3oJHP0FDfzm54rVygc
h77ct984kIxuPOZXoHj3dcKi/vVqbvYATyjb3miGbESTtrFj/RQSa78f0uoxmyF+
0TM8ukj13Xnfs7j/EvEhmkvBioZxaUpmZmyPfjxwv60pIgbz5MDmgK7iS4+3mX6U
A5/TR5d8mUgjU+g4rk8Kb4Mu0UlXjIB0ttov0DiNewNwIRt18jA8+o+u3dpjq+sW
T8KOEUt+zwvo/7V3LvSye0rgTBIlDHCNAymg4VMk7BPZ7hm/ELNKjD+Jo2FR3qyH
B5T0Y3HsLuJvW5iB4YlcNHlsdu87kGJ55tukmi8mxdAQ4Q7e2RCOFvu396j3x+UC
B5iPNgiV5+I3lg02dZ77DnKxHZu8A/lJBdiB3QW0KtZB6awBdpUKD9jf1b0SHzUv
KBds0pjBqAlkd25HN7rOrFleaJ1/ctaJxQZBKT5ZPt0m9STJEadao0xAH0ahmbWn
OlFuhjuefXKnEgV4We0+UXgVCwOPjdAvBbI+e0ocS3MFEvzG6uBQE3xDk3SzynTn
jh8BCNAw1FtxNrQHusEwMFxIt4I7mKZ9YIqioymCzLq9gwQbooMDQaHWBfEbwrbw
qHyGO0aoSCqI3Haadr8faqU9GY/rOPNk3sgrDQoo//fb4hVC1CLQJ13hef4Y53CI
rU7m2Ys6xt0nUW7/vGT1M0NPAgMBAAGjQjBAMA4GA1UdDwEB/wQEAwIBBjAPBgNV
HRMBAf8EBTADAQH/MB0GA1UdDgQWBBR5tFnme7bl5AFzgAiIyBpY9umbbjANBgkq
hkiG9w0BAQsFAAOCAgEAVR9YqbyyqFDQDLHYGmkgJykIrGF1XIpu+ILlaS/V9lZL
ubhzEFnTIZd+50xx+7LSYK05qAvqFyFWhfFQDlnrzuBZ6brJFe+GnY+EgPbk6ZGQ
3BebYhtF8GaV0nxvwuo77x/Py9auJ/GpsMiu/X1+mvoiBOv/2X/qkSsisRcOj/KK
NFtY2PwByVS5uCbMiogziUwthDyC3+6WVwW6LLv3xLfHTjuCvjHIInNzktHCgKQ5
ORAzI4JMPJ+GslWYHb4phowim57iaztXOoJwTdwJx4nLCgdNbOhdjsnvzqvHu7Ur
TkXWStAmzOVyyghqpZXjFaH3pO3JLF+l+/+sKAIuvtd7u+Nxe5AW0wdeRlN8NwdC
jNPElpzVmbUq4JUagEiuTDkHzsxHpFKVK7q4+63SM1N95R1NbdWhscdCb+ZAJzVc
oyi3B43njTOQ5yOf+1CceWxG1bQVs5ZufpsMljq4Ui0/1lvh+wjChP4kqKOJ2qxq
4RgqsahDYVvTH9w7jXbyLeiNdd8XM2w9U/t7y0Ff/9yi0GE44Za4rF2LN9d11TPA
mRGunUHBcnWEvgJBQl9nJEiU0Zsnvgc/ubhPgXRR4Xq37Z0j4r7g1SgEEzwxA57d
emyPxgcYxn/eR44/KJ4EBs+lVDR3veyJm+kXQ99b21/+jh5Xos1AnX5iItreGCc=
-----END CERTIFICATE-----
)EOF";
}
#endif

// trampoline
MQTTmessages* MQTTmessages::_instance = nullptr;


// ============================================================================
// MQTT messages: constructor
// ============================================================================
MQTTmessages::MQTTmessages(SharedContext& sharedContext) :

#if MQTT_USE_TLS
    _sharedContext(sharedContext), _MQTTclient(_tlsSocket) {
    _instance = this;
    _tlsSocket.setCACert(ROOT_CA);                      // Set the Root CA for the secure client
    _tlsSocket.setHandshakeTimeout(10);                 // seconds; default 120 s exceeds the 60 s task WDT
    _MQTTclient.setCallback(mqttCallback);
    _MQTTclient.setKeepAlive(60);                       // seconds; HiveMQ free tier disconnects after this idle time
    _MQTTclient.setBufferSize(MQTT_BUFFER_SIZE);
    _MQTTclient.setSocketTimeout(2);
#else
    _sharedContext(sharedContext), _MQTTclient(_socket) {
    _instance = this;
    _MQTTclient.setCallback(mqttCallback);
    _MQTTclient.setKeepAlive(60);                       // seconds; HiveMQ free tier disconnects after this idle time
    _MQTTclient.setBufferSize(MQTT_BUFFER_SIZE);
    _MQTTclient.setSocketTimeout(2);
#endif
}


// ============================================================================
// resolve MQTT broker IP using mDNS
// ============================================================================

bool MQTTmessages::resolveBroker(const char* host, IPAddress & out) {
    IPAddress ip;
    if (ip.fromString(host)) { out = ip; return true; }
    ip = MDNS.queryHost(host, 2000);
    if (ip == IPAddress(0, 0, 0, 0)) return false;
    out = ip;
    return true;
}

// ============================================================================
// disconnect the MQTT client now
// ============================================================================
void MQTTmessages::forceDisconnect() {
    _MQTTclient.disconnect();
    _mqttState = MQTT_notConnected;
}


// ============================================================================
// Publish a 'connection became stable' report (non-retained log event)
// ============================================================================
void MQTTmessages::publishConnectReport(bool firstSinceBoot, uint32_t recycleTries,
    uint32_t bootNumber, int resetReason,
    uint32_t bootEpoch, uint32_t connectEpoch) {
    char json[MQTT_PAYLOAD_BUF_SIZE];
    const size_t n = sizeof(json);
    JsonAssemble::startJson(json, n);
    JsonAssemble::add(json, n, PL_KEY_CONNECT_EPOCH, "%lu", (unsigned long)connectEpoch);
    JsonAssemble::add(json, n, PL_KEY_RECYCLE_TRIES, "%lu", (unsigned long)recycleTries);
    JsonAssemble::add(json, n, PL_KEY_FIRST_SINCE_BOOT, "%s", firstSinceBoot ? "true" : "false");
    if (firstSinceBoot) {                                   // boot context only on the first connect after a boot
        JsonAssemble::add(json, n, PL_KEY_BOOT_NUM, "%lu", (unsigned long)bootNumber);
        JsonAssemble::add(json, n, PL_KEY_BOOT_EPOCH, "%lu", (unsigned long)bootEpoch);
        JsonAssemble::add(json, n, PL_KEY_LAST_RESET_REASON, "%d", resetReason);
    }
    JsonAssemble::closeJson(json, n);

    MQTTmsgFromWire msg{};
    snprintf(msg.topic, sizeof(msg.topic), "%s", TOPIC_WIRE_CONNECT_REPORT);
    snprintf(msg.payload, sizeof(msg.payload), "%s", json);
    msg.retain = false;                                     // log event: not retained (no replay on resubscribe)
    bool ok = _sharedContext.queueToMQTT.push(msg);
    if (DEBUG) {
        char timeBuf[32]; if (!timeHelpers::getLocalTimeString(timeBuf, sizeof(timeBuf))) {
            snprintf(timeBuf, sizeof(timeBuf), "at %13.3fs", millis() / 1000.);
        }
        if (ok) {
            DEBUG_PRINTLNF("-- %s : connect report queued for MQTT: tries=%lu firstSinceBoot=%d",
                timeBuf, (unsigned long)recycleTries, (int)firstSinceBoot);
        }
        else { DEBUG_PRINTLNF("-- %s : connect report: MQTT QUEUE FULL", timeBuf); }
    }
}


// ============================================================================
// MQTT messages loop: call directly from main loop(), call regularly 
// ============================================================================
MQTTmessages::ConnectionState MQTTmessages::loop(bool WiFiConnected) {

    // first, maintain WiFi and MQTT connections
    maintainMQTT(WiFiConnected);

    if (_mqttState == MQTT_connected) {

        // (connect reports are queued by the supervisor via publishConnectReport)

        // ----------------------------------------------------------------
        // publish own IP: Node-RED uses it for the local-reachability ping
        // ----------------------------------------------------------------
        {
            static uint32_t lastPublishedIP{ 0 };
            static bool ipPushWarned{ false };
            uint32_t currentIP = (uint32_t)WiFi.localIP();
            if ((currentIP != 0) && (currentIP != lastPublishedIP)) {
                MQTTmsgFromWire msg{};
                snprintf(msg.topic, sizeof(msg.topic), "%s", TOPIC_IP_ADDRESS);
                IPAddress ip = WiFi.localIP();
                snprintf(msg.payload, sizeof(msg.payload), "%u.%u.%u.%u",
                    (unsigned)ip[0], (unsigned)ip[1], (unsigned)ip[2], (unsigned)ip[3]);
                msg.retain = true;
                bool ok = _sharedContext.queueToMQTT.push(msg);

                // state bookkeeping: must run with or without DEBUG
                bool printQueueFullWarning = false;
                if (ok) {
                    lastPublishedIP = currentIP;            // stop re-queuing the same IP
                    ipPushWarned = false;
                }
                else if (!ipPushWarned) {
                    printQueueFullWarning = true;           // warn once per queue-full episode
                    ipPushWarned = true;
                }

                if (DEBUG && (ok || printQueueFullWarning)) {
                    char timeBuf[32]; if (!timeHelpers::getLocalTimeString(timeBuf, sizeof(timeBuf))) {
                        snprintf(timeBuf, sizeof(timeBuf), "at %13.3fs", millis() / 1000.);
                    }
                    if (ok) {
                        DEBUG_PRINTLNF("-- %s : IP address %s: queued for MQTT", timeBuf, msg.payload);
                    }
                    else {
                        DEBUG_PRINTLNF("-- %s : IP address: MQTT QUEUE FULL, retrying", timeBuf);
                    }
                }
            }
        }

        // ------------------------------------------------------------------------
        // publish WiFi signal strength (RSSI, dBm) every RSSI_PUBLISH_INTERVAL ms
        // slave timing: independent of the master-driven telemetry
        // ------------------------------------------------------------------------
        {
            static uint32_t lastRssiPublishAt{ 0 };
            static bool rssiTimingStarted{ false };     // explicit flag: no 'time 0 = not set'
            static bool rssiPushWarned{ false };
            uint32_t now = millis();

            if (!rssiTimingStarted || (now - lastRssiPublishAt >= RSSI_PUBLISH_INTERVAL)) {
                MQTTmsgFromWire msg{};
                snprintf(msg.topic, sizeof(msg.topic), "%s", TOPIC_WIFI_RSSI);
                snprintf(msg.payload, sizeof(msg.payload), "%d", (int)WiFi.RSSI());     // value only (no key)
                msg.retain = false;                     // a stale RSSI must not be replayed to Node-RED
                bool ok = _sharedContext.queueToMQTT.push(msg);

                // advance the timer even if the queue was full: this sample is skipped, the next one follows
                lastRssiPublishAt = now;
                rssiTimingStarted = true;

                if (ok) { rssiPushWarned = false; }
                else if (!rssiPushWarned) {
                    rssiPushWarned = true;
                    if (DEBUG) {
                        char timeBuf[32]; if (!timeHelpers::getLocalTimeString(timeBuf, sizeof(timeBuf))) {
                            snprintf(timeBuf, sizeof(timeBuf), "at %13.3fs", now / 1000.);
                        }
                        DEBUG_PRINTLNF("-- %s : RSSI: MQTT QUEUE FULL, sample skipped", timeBuf);
                    }
                }
            }
        }
        
        // ---------------------------
        // data available to publish ?
        // ---------------------------
        if (!_sharedContext.queueToMQTT.isEmpty()) {
            MQTTmsgFromWire* pMsgToMQTT{};
            _MQTTnewMessageFlag = true;                 // cleared by inline .newMQTTmessage() method
            pMsgToMQTT = _sharedContext.queueToMQTT.front();
            // .publish(...) builds an MQTT PUBLISH packet, writes it into the underlying TCP client, returns immediately(success or failure)
            bool publish_OK = _MQTTclient.publish(pMsgToMQTT->topic, pMsgToMQTT->payload, pMsgToMQTT->retain);
            if (publish_OK) { _sharedContext.lastMQTTpublish = millis(); }
            else {
                if (DEBUG) {
                    int payloadLen = strlen(pMsgToMQTT->payload);
                    bool connected = _MQTTclient.connected();

                    char timeBuf[32]; if (!timeHelpers::getLocalTimeString(timeBuf, sizeof(timeBuf))) {
                        snprintf(timeBuf, sizeof(timeBuf), "at %13.3fs", millis() / 1000.);
                    }
                    DEBUG_PRINTLNF("-- %s : ERROR - MQTT publish failed. Topic=%s, payloadLen=%d, connected=%d, MQTT state=%s",
                        timeBuf, pMsgToMQTT->topic, payloadLen, connected, MQTTstatusStr(_MQTTclient.state()));
                }
            }

            _sharedContext.queueToMQTT.pop(*pMsgToMQTT);
        }

        // -----------------------------------------------
        // topics available the nano esp32 subscribed to ? 
        // -----------------------------------------------
        if (!_sharedContext.queueToWire.isEmpty()) {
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

    return _mqttState;
}


// ============================================================================================
// Process received MQTT messages containing data for the wire master (spinning globe nano)
// ----------------------------------------------------------------------------------------
// Parse the MQTT message and create a payload for a subsequent wire reply message.
// Store the wire payload into a separate intermediate 2-level holding buffer per message type.
// The data will be transmitted over wire after wire master requests for it.
// ============================================================================================

bool MQTTmessages::convertMQTTtoGlobeSettings(MQTTmsgToWire * pMsgToWire) {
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

bool MQTTmessages::convertMQTTtoPIDsettings(MQTTmsgToWire * pMsgToWire) {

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

bool MQTTmessages::convertMQTTtoVertPosSetpoint(MQTTmsgToWire * pMsgToWire) {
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

bool MQTTmessages::convertMQTTtoCoilPhaseAdjust(MQTTmsgToWire * pMsgToWire) {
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

void MQTTmessages::mqttCallback(char* topic, byte * payload, unsigned int length)
{
    if (_instance) {
        _instance->pushIncomingMQTTmsg(topic, payload, length);
    }
}


void MQTTmessages::pushIncomingMQTTmsg(char* topic, byte * payload, unsigned int length)
{
    // do not loose time here decoding the topic to wire msgType en msgLen
    if (_sharedContext.queueToWire.isFull()) { return; }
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
    case MQTT_noBroker:
    {
        // time for a next MQTT connection attempt ?
        if (now - _lastMqttMaintenanceTime > MQTT_UP_CHECK_INTERVAL) {
#if MQTT_USE_TLS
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
                    DEBUG_PRINTLNF("-- %s : ERROR - connected SSID '%s' not in known locations table",
                        timeBuf, WiFi.SSID().c_str());
                }
                _lastMqttMaintenanceTime = now;
                break;
            }

#if MQTT_USE_TLS
            _MQTTclient.setServer(loc->mqttServer, loc->mqttPort);  // TLS: name needed for SNI + certificate
#else
            IPAddress brokerIp;
            if (!resolveBroker(loc->mqttServer, brokerIp)) {
                _mqttState = MQTT_noBroker;
                _lastMqttMaintenanceTime = millis();        // retry after MQTT_UP_CHECK_INTERVAL, not on the next pass
                return _mqttState;
            }
            _mqttState = MQTT_notConnected;
            _MQTTclient.setServer(brokerIp, loc->mqttPort);
#endif

            if (DEBUG) {
                char timeBuf[32]; if (!timeHelpers::getLocalTimeString(timeBuf, sizeof(timeBuf))) {
                    snprintf(timeBuf, sizeof(timeBuf), "at %13.3fs", now / 1000.);
                }
                DEBUG_PRINTLNF("-- %s : Trying to connect to MQTT broker %s:%u, SSID %s...",
                    timeBuf, loc->mqttServer, loc->mqttPort, loc->ssid);
            }

            char clientId[48];
            snprintf(clientId, sizeof(clientId), "spinning-globe-esp32-%s", WiFi.macAddress().c_str());
            // note: the TCP connect inside _MQTTclient.connect is blocking (3s timeout): do it in a separate step with a smaller timeout
#if MQTT_USE_TLS
            bool tcpUp = true;                                                  // TLS: let PubSubClient connect (needs host name for SNI)
#else
            bool tcpUp = _socket.connect(brokerIp, loc->mqttPort, MQTT_TCP_CONNECT_TIMEOUT_MS);  // fail fast; PubSubClient reuses the open socket
#endif
            if (!tcpUp || !_MQTTclient.connect(clientId, MQTT_USER, MQTT_PASS, TOPIC_STATUS, 0, true, "99", true)) {
                if (DEBUG) {
                    char timeBuf[32]; if (!timeHelpers::getLocalTimeString(timeBuf, sizeof(timeBuf))) {
                        snprintf(timeBuf, sizeof(timeBuf), "at %13.3fs", now / 1000.);
                    }
                    if (tcpUp) { DEBUG_PRINTLNF("-- %s : ERROR - MQTT connect failed, state=%s", timeBuf, MQTTstatusStr(_MQTTclient.state())); }
                    else { DEBUG_PRINTLNF("-- %s : ERROR - TCP connect failed, state=%s", timeBuf, MQTTstatusStr(_MQTTclient.state())); }
                }
            }

            _mqttState = MQTT_waitForConnecton;

            // remember time of this MQTT connection attempt; this is also the time of the last debug print (if enabled)
            _lastMqttMaintenanceTime = now;
        }
    }
    break;


    // state: currently waiting for MQTT connection
    // --------------------------------------------
    case MQTT_waitForConnecton:
    {
        static bool dotsPrinted{ false };

        // time for a next MQTT connection check ?
        if (now - _lastMqttMaintenanceTime > MQTT_UP_CHECK_INTERVAL) {
            if (_MQTTclient.connected()) {                                          // MQTT is now connected ?
                _mqttState = MQTT_connected;
                if (dotsPrinted) { DEBUG_PRINTLN(); }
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
                    DEBUG_PRINTLNF("-- %s : MQTT connected", timeBuf);
                }
            }

            else {                                                                  // MQTT is not yet connected
                _mqttState = MQTT_notConnected;
                if (DEBUG) {
                    DEBUG_PRINT(".");
                    dotsPrinted = true;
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
                DEBUG_PRINTLNF("-- %s : MQTT disconnected, client state = %s", timeBuf, MQTTstatusStr(_MQTTclient.state()));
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
