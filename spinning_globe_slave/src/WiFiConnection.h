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


#ifndef FG_WIFI_CONNECTION_h
#define FG_WIFI_CONNECTION_h

#include <spinning_globe_secrets.h>					// in library folder spinning_globe_secrets
#include "bridge_context.h"
#include "debug.h"

#include <WiFi.h>
#include <WiFiMulti.h>
#include <ESPmDNS.h>

#if MQTT_USE_TLS 
#include <WiFiClientSecure.h>
#else
#include <WiFiClient.h>
#endif

#include <PubSubClient.h>
#include <esp_sntp.h>                               // needed for sntp_get_sync_status()

/*
// Note that next 4 definitions will only be used if using a static IP address.
// If using DHCP instead (with or without a static lease), outcomment line
// "WiFi.config(clientAddress, gatewayAddress, subnetMask, DNSaddress)"  in WiFiConnection.cpp ////
const IPAddress clientAddress(192, 168, 0, 95);     // STATIC client IP (LAN)
const IPAddress gatewayAddress(192, 168, 0, 1);
const IPAddress subnetMask(255, 255, 255, 0);
const IPAddress DNSaddress(195, 130, 130, 5);
*/

// The 'ping esp32' exec node in node-red uses the 'NANO_ESP32_MQTT_BRIDGE' value + .local to ping the nano esp32 (mDNS),
// allowing the nano esp32 not to have a fixed IP¨address (static IP or static DHCP lease not mandatory).
static constexpr char NANO_ESP32_MQTT_BRIDGE[] = "spinning-globe-mqtt-bridge";

// the esp32 uses mDNS to retrieves the IP of the PC running Mosquitto (to avoid setting a static IP on the PC, 
// because it (the PC) can connect over ethernet as well as over WiFi
static constexpr char MQTT_BROKER_HOST[] = "MSI-Herwig-2026";

class WiFiConnection {

    static constexpr uint32_t WIFI_UP_CHECK_INTERVAL = 3000;
    static constexpr uint32_t WIFI_CONNECT_TIMEOUT = 15000;

public:
    enum ConnectionState {
        WiFi_notConnected,                                          // WiFi not yet connected
        WiFi_waitForConnecton,                                      // waiting for WiFi to connect
        WiFi_connected,                                             // WiFi connected
    };

    // WiFi library status codes (see WiFi.h)
    static const char* WiFiStatusStr(uint8_t a) {
        switch (a) {
        case WL_NO_SHIELD: return "255 no shield";
        case WL_IDLE_STATUS: return  "0 idle";
        case WL_NO_SSID_AVAIL: return "1 no SSID";
        case WL_SCAN_COMPLETED: return "2 scan completed";
        case WL_CONNECTED: return "3 connected";
        case WL_CONNECT_FAILED: return "4 connection failed";
        case WL_CONNECTION_LOST: return "5 connection lost";
        case WL_DISCONNECTED: return "6 disconnected";
        default: return "other";
        }
    }


private:
    const LocationConfig* _networks;
    size_t _count;    WiFiMulti wifiMulti;
    ConnectionState _wifiState{ WiFi_notConnected };

    uint32_t _lastWiFiMaintenanceTime{ 0 };                         // last WiFi maintenance time (ms)
    uint32_t _WiFiWaitStartedAt{ 0 };                               // wait for WiFi status WiFiConnected started at (ms)

public:
    WiFiConnection(const LocationConfig* networks, size_t count);
    void begin();
    ConnectionState maintainWiFi();
    void onWiFiConnected(unsigned long now);
    void forceReconnect();
};

#endif

