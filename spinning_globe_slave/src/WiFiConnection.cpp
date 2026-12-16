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


#include "WiFiConnection.h"

#include "time_helpers.h"

#include <WiFi.h>
#include <WiFiMulti.h>
#include <ESPmDNS.h>
#include <time.h>

namespace {
    // The 'ping esp32' exec node in node-red uses the 'NANO_ESP32_MQTT_BRIDGE' value + .local to ping the nano esp32 (mDNS),
    // allowing the nano esp32 not to have a fixed IP¨address (static IP or static DHCP lease not mandatory).
    constexpr char NANO_ESP32_MQTT_BRIDGE[] = "spinning-globe-mqtt-bridge";
}

// ============================================================================
// WiFi MAINTENANCE: state machine (call regularly from main loop() )
// ============================================================================

WiFiConnection::WiFiConnection(const LocationConfig* networks, size_t count)
    : _networks(networks), _count(count) {
}

void WiFiConnection::begin() {
    for (size_t i = 0; i < _count; i++) {
        wifiMulti.addAP(_networks[i].ssid, _networks[i].wifiPass);
    }
}

WiFiConnection::ConnectionState WiFiConnection::maintainWiFi() {

    uint32_t now = millis();

    switch (_wifiState) {

        // state: WiFi is currently not connected
        // --------------------------------------
    case WiFi_notConnected:
    {
        // time for a next WiFi connection attempt ?
        if (now - _lastWiFiMaintenanceTime > WIFI_UP_CHECK_INTERVAL) {

            // If DHCP reservation (or 'static lease') instead of static IP address: IP for specific nano esp32 MAC address is set in the router.
            // The nano esp32 still goes through the normal DHCP process — it asks the router "give me an IP" — 
            // but the router always hands out the same one based on the MAC address. From the ESP32's perspective it's just using DHCP normally.
            // Static IP breaks silently when the network assumptions don't match (different gateway, subnet, DNS, or an IP conflict).
            // Also, the ESP32's network stack appears to be more sensitive to static IP mismatches than the Nano 33 IoT's NINA chip

            // WiFi.config(...) is only needed if using a static IP address (not if DHCP, whether you use DHCP reservation ('static lease') or not).
            // => Outcomment next line if using DHCP (with or without a static lease) instead of assigning a static IP.

            ////WiFi.config(clientAddress, gatewayAddress, subnetMask, DNSaddress);

            if (DEBUG) {
                char timeBuf[32]; if (!timeHelpers::getLocalTimeString(timeBuf, sizeof(timeBuf))) {
                    snprintf(timeBuf, sizeof(timeBuf), "at %13.3fs", now / 1000.);
                }
                DEBUG_PRINTLNF("-- %s : Trying to connect to WiFi. MAC is %s...", timeBuf, WiFi.macAddress().c_str());
            }

            uint8_t result = wifiMulti.run(0);
            if (result == WL_CONNECTED) {               // if it connects immediately
                onWiFiConnected(now);
                WiFi.setSleep(false);
                _wifiState = WiFi_connected;
            }
            else {
                _wifiState = WiFi_waitForConnecton;
                _WiFiWaitStartedAt = now;
            }
            // remember time of this WiFi connection attempt
            _lastWiFiMaintenanceTime = now;
        }
    }
    break;


    // state: currently waiting for WiFi connection
    // --------------------------------------------
    case WiFi_waitForConnecton:
    {
        static bool dotsPrinted{ false };

        // WiFi is enabled AND it's time for a next WiFi connection check ?
        if (now - _lastWiFiMaintenanceTime > WIFI_UP_CHECK_INTERVAL) {
            if (WiFi.status() == WL_CONNECTED) {                                    // WiFi is now connected ?
                if (dotsPrinted) { DEBUG_PRINTLN(); }
                onWiFiConnected(now);
                WiFi.setSleep(false);
                _wifiState = WiFi_connected;
            }

            else if (now - _WiFiWaitStartedAt > WIFI_CONNECT_TIMEOUT) {
                if (dotsPrinted) { DEBUG_PRINTLN(); }
                _wifiState = WiFi_notConnected;                                     // re-scan via wifiMulti
            }

            else {                                                                  // WiFi is not yet connected
                // regularly report status ('still trying...' etc.)
                if (DEBUG) {
                    DEBUG_PRINT(".");
                    dotsPrinted = true;
                }
            }
            _lastWiFiMaintenanceTime = now;                                         // remember time of last WiFi maintenance 
        }
    }
    break;


    // state: WiFi is connected
    // ------------------------
    case WiFi_connected:
    {
        //  prepare for reconnection if connection is lost OR per user program request 
        if (WiFi.status() != WL_CONNECTED) {
            _wifiState = WiFi_notConnected;

            if (DEBUG) {
                char timeBuf[32]; if (!timeHelpers::getLocalTimeString(timeBuf, sizeof(timeBuf))) {
                    snprintf(timeBuf, sizeof(timeBuf), "at %13.3fs", now / 1000.);
                }
                DEBUG_PRINTLNF("-- %s : WiFi disconnected", timeBuf);
            }
            WiFi.disconnect();
#if !defined ARDUINO_ARCH_ESP32
            WiFi.end();
#endif
            _lastWiFiMaintenanceTime = now;                                         // remember time of last WiFi maintenance 
        }
    }
    break;
    }

    return (_wifiState);
}


void WiFiConnection::onWiFiConnected(unsigned long now) {
    // CET: Central European Time; -1: 1 hour east of ETC (UTC+1); CEST: Central European Summer Time (Automatic daylight saving)
    // CEST = CET+1 = UTC+2
    // last Sunday of March, at 2:00 AM clocks go forward to 3:00 AM; last Sunday of October, at 3:00 AM clocks go back to 2:00 AM
    configTzTime(timeHelpers::TZ_BELGIUM, "pool.ntp.org");

    // mDNS: (re)start responder and querier on every WiFi connect.
    //  - responder: makes the ESP32 reachable as NANO_ESP32_MQTT_BRIDGE + ".local" (manual access)
    //  - querier:   used by resolveBroker() to find the MQTT broker by name (test build: laptop)
    // Note: Node-RED does not use mDNS to find the ESP32. It pings the IP from retained globe/ipAddress,
    //       which it needs at least to determine whether it sits on the same LAN as the ESP32.
    MDNS.end();
    bool mDNSsuccess = MDNS.begin(NANO_ESP32_MQTT_BRIDGE);

    if (DEBUG) {
        char timeBuf[32];
        if (!timeHelpers::getLocalTimeString(timeBuf, sizeof(timeBuf))) {
            snprintf(timeBuf, sizeof(timeBuf), "at %13.3fs", now / 1000.);
        }
        IPAddress IP = WiFi.localIP();
        DEBUG_PRINTLNF("-- %s : WiFi connected, Local IP %d.%d.%d.%d (%d dBm), SSID %s",
            timeBuf, IP[0], IP[1], IP[2], IP[3], WiFi.RSSI(), WiFi.SSID().c_str());
        DEBUG_PRINTLNF("-- %s : %s%s", timeBuf,
            (mDNSsuccess ? "mDNS responder started: hostname is " : "mDNS responder failed"),
            mDNSsuccess ? NANO_ESP32_MQTT_BRIDGE : "");
    }
}


// WiFiConnection.cpp
void WiFiConnection::forceReconnect() {
    // Real teardown. Plain WiFi.disconnect() (no args) leaves the radio powered and
    // lets the core's auto-reconnect silently re-associate to the same (possibly dead)
    // AP, so a half-open state never clears and status() keeps lying "WL_CONNECTED".
    // Passing 'true' powers the radio down; the next wifiMulti.run() rebuilds the link
    // from scratch. Stored credentials are kept (eraseap defaults to false).
    if (DEBUG) {
        uint32_t now = millis();
        char timeBuf[32];
        if (!timeHelpers::getLocalTimeString(timeBuf, sizeof(timeBuf))) {
            snprintf(timeBuf, sizeof(timeBuf), "at %13.3fs", now / 1000.);
        }
        DEBUG_PRINTLNF("-- %s : WiFi forceReconnect (radio teardown); status was %d, rssi %d",
            timeBuf, WiFi.status(), WiFi.RSSI());
    }

    WiFi.disconnect(true);          // true = power down radio; credentials retained
    ////WiFi.mode(WIFI_STA);            // ready the interface for the next wifiMulti.run()

    // Hand control back to the normal connect path. Backdating the timestamp makes the
    // gate in WiFi_notConnected fire on the *next* maintainWiFi() tick instead of
    // waiting a full WIFI_UP_CHECK_INTERVAL. (Unsigned modular arithmetic makes this
    // correct even right after boot.)
    _wifiState = WiFi_notConnected;
    _lastWiFiMaintenanceTime = millis() - WIFI_UP_CHECK_INTERVAL - 1;
}