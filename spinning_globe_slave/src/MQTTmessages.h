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


#ifndef FG_MQTT_MESSAGES_h
#define FG_MQTT_MESSAGES_h

#include <spinning_globe_secrets.h>         // in library folder spinning_globe_secrets
#include "bridge_context.h"

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>


class MQTTmessages {

    // PubSubClient packet: fixed header + remaining-length + topic length field + topic + payload
    static constexpr size_t MQTT_BUFFER_SIZE = MQTT_TOPIC_BUF_SIZE + MQTT_PAYLOAD_BUF_SIZE + 16;   // 464, headroom rounded up


    static constexpr uint32_t MQTT_UP_CHECK_INTERVAL = 2000;
    static constexpr int32_t MQTT_TCP_CONNECT_TIMEOUT_MS = 250;                 // LAN RTT is ~5–11 ms: generous
    static constexpr uint32_t MQTT_PUBLISH_TIMEOUT = 5UL * 60 * 1000; // 5 min

    bool _MQTTnewMessageFlag{ false };

public:
    enum ConnectionState {
        MQTT_notConnected,                              // MQTT not yet connected
        MQTT_noBroker,                                  // no MQTT server //// pc
        MQTT_waitForConnecton,                          // waiting for MQTT to connect
        MQTT_connected                                  // MQTT connected
    };

    // PubSubClient library status codes (see PubSub.h)
    static const char* MQTTstatusStr(int a) {
        switch (a) {
        case MQTT_CONNECTION_TIMEOUT: return "-4 connection timeout";   // error < 0: local or transport
        case MQTT_CONNECTION_LOST: return "-3 connection lost";
        case MQTT_CONNECT_FAILED: return "-2 connect failed";           // TCP connect to IP failed 
        case MQTT_DISCONNECTED: return "-1 disconnected";
        case MQTT_CONNECTED: return "0 connected";
        case MQTT_CONNECT_BAD_PROTOCOL: return "1 bad protocol ";       // error > 0: broker rejected
        case MQTT_CONNECT_BAD_CLIENT_ID: return "2 bad client ID";
        case MQTT_CONNECT_UNAVAILABLE: return "3 server unavailable";
        case MQTT_CONNECT_BAD_CREDENTIALS: return "4 bad credentials";
        case MQTT_CONNECT_UNAUTHORIZED: return "5 not authorized";
        default: return "other";
        }
    }


private:
    ConnectionState _mqttState{ MQTT_notConnected };

    uint32_t _lastMqttMaintenanceTime{ millis() };

    SharedContext& _sharedContext;

#if MQTT_USE_TLS 
    WiFiClientSecure _tlsSocket;
#else
    WiFiClient _socket;
#endif

    PubSubClient _MQTTclient;


    // ========== methods ==========
    const LocationConfig* findCurrentLocation();

    bool resolveBroker(const char* host, IPAddress& out);
    ConnectionState maintainMQTT(bool WiFiConnected);

    // --- Callback plumbing ---
    static MQTTmessages* _instance;
    static void mqttCallback(char* topic, byte* payload, unsigned int length);

    // --- Real handler ---
    void pushIncomingMQTTmsg(char* topic, byte* payload, unsigned int length);

public:

    MQTTmessages(SharedContext& sharedContext);
    ConnectionState loop(bool WiFiConnected);

    bool isConnected() const { return _mqttState == MQTT_connected; }
    int  clientState() { return _MQTTclient.state(); }   // not const: PubSubClient::state() isn't
    void forceDisconnect();

    // Publish one 'connection became stable' report (non-retained). Called by the
    // supervisor on the stable edge. On the first connect after a boot it also
    // carries the boot number, boot time and reset reason.
    void publishConnectReport(bool firstSinceBoot, uint32_t recycleTries,
                              uint32_t bootNumber, int resetReason,
                              uint32_t bootEpoch, uint32_t connectEpoch);

    // get flag and clear
    bool newMQTTmessage() { bool flag = _MQTTnewMessageFlag; _MQTTnewMessageFlag = false; return flag; }

    bool convertMQTTtoGlobeSettings(MQTTmsgToWire* pMsgToWire);
    bool convertMQTTtoPIDsettings(MQTTmsgToWire* pMsgToWire);
    bool convertMQTTtoVertPosSetpoint(MQTTmsgToWire* pMsgToWire);
    bool convertMQTTtoCoilPhaseAdjust(MQTTmsgToWire* pMsgToWire);
    void holdRequestForWireMaster(MsgType m_msgtype, Action m_action = M_ACTION_NONE);
    void holdRequestForWireMaster(Action m_action);
};

#endif

