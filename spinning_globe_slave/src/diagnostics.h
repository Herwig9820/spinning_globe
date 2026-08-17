#ifndef FG_DIAGNOSTICS_h
#define FG_DIAGNOSTICS_h

#include <Arduino.h>
#include <esp_system.h>
#include <Preferences.h>
#include "debug.h"
#include "time_helpers.h"
#include "WiFiConnection.h"
#include "MQTTmessages.h"
#include "bridge_context.h"
#include "json_helpers.h"

inline const char* resetReasonStr(esp_reset_reason_t r) {
    switch (r) {
        // defined in esp_system.h; stored by esp 32 system
    case ESP_RST_POWERON:   return "power-on";
    case ESP_RST_EXT:       return "external pin reset (manual)";
    case ESP_RST_SW:        return "software reset (ESP.restart)";
    case ESP_RST_PANIC:     return "panic / exception (crash)";
    case ESP_RST_INT_WDT:   return "interrupt watchdog";
    case ESP_RST_TASK_WDT:  return "task watchdog (loop hang)";
    case ESP_RST_WDT:       return "other watchdog";
    case ESP_RST_DEEPSLEEP: return "wake from deep sleep";
    case ESP_RST_BROWNOUT:  return "brownout (power dip)";
    default:                return "unknown / other";
    }
}


class Diagnostics {
public:

    char _bootReportJson[256];          // built in reportBoot(), published later
    int _bootReportPending{ false };    // nothing pending

    enum class SupervisorAction : uint8_t { None = 0, Recycle = 1, Reboot = 2 };   // Cross-subsystem readings the caller already holds, supplied at an escalation.

    static const char* actionStr(SupervisorAction a) {
        switch (a) {
        case SupervisorAction::Recycle: return "connection recycle";
        case SupervisorAction::Reboot:  return "supervisor reboot";
        default: return "none";
        }
    }

    // Persisted black-box format (NVS). Layout changes invalidate old records (length-checked on read).
    struct Record {
        uint32_t bootCount;                 // boot counter at capture
        uint32_t unhealthyForMs;            // supervisor metric at escalation
        uint32_t epoch;                     // UTC seconds at capture (0 = clock unsynced then)
        int      mqttClientState;           // PubSubClient state() code
        uint8_t  wifiStatus;                // wl_status_t
        int8_t   rssi;                      // dBm
        SupervisorAction actionTrigger;     // recycle or reboot
    };

    struct Snapshot {
        uint32_t unhealthyForMs;
        int      mqttClientState;
        uint8_t  wifiStatus;
        int8_t   rssi;
        SupervisorAction actionTrigger;    // SupervisorAction::Recycle (1) or SupervisorAction::Reboot (2)
    };

    inline void record(const Snapshot& s) {
        Record rec{};
        rec.unhealthyForMs = s.unhealthyForMs;
        rec.mqttClientState = s.mqttClientState;
        rec.wifiStatus = s.wifiStatus;
        rec.rssi = s.rssi;
        rec.actionTrigger = s.actionTrigger;

        time_t t = 0;
        rec.epoch = timeHelpers::getUTC(&t) ? (uint32_t)t : 0;   // 0 = clock unsynced at capture

        Preferences p;
        p.begin("diag", false);
        rec.bootCount = p.getUInt("boots", 0);
        p.putBytes("last", &rec, sizeof(rec));
        p.end();
    }

    inline void reportBoot() {
        esp_reset_reason_t rr = esp_reset_reason();     // auto stored by esp 32 system at the time of reset 

        Preferences p;
        p.begin("diag", false);
        uint32_t bootCount = p.getUInt("boots", 0) + 1;
        p.putUInt("boots", bootCount);
        Record rec{};
        bool haveRec = (p.getBytes("last", &rec, sizeof(rec)) == sizeof(rec));
        p.end();

        if (DEBUG) {
            DEBUG_PRINTLNF("-- BOOT #%lu : last reset = %s",
                (unsigned long)bootCount, resetReasonStr(rr));
        }
        if (haveRec) {
            char whenBuf[40];
            if (rec.epoch == 0) {
                strncpy(whenBuf, "time unknown (clock unsynced)", sizeof(whenBuf));
            }
            else {
                time_t tt = (time_t)rec.epoch;
                struct tm tmLocal;
                localtime_r(&tt, &tmLocal);
                strftime(whenBuf, sizeof(whenBuf), "%Y-%m-%d %H:%M:%S", &tmLocal);
            }

            // is boot record from this boot(last reset was commanded by supervisor reboot) or from an earlier boot(all other cases) ?
            bool explainsThis = (rr == ESP_RST_SW && rec.actionTrigger == SupervisorAction::Reboot);

            if (DEBUG) {
                DEBUG_PRINTLNF("   %s record: cause=%s, when=%s, unhealthyFor=%lus, MQTTclientState=%s, wifiStatus=%s, rssi=%ddBm, atBoot=#%lu\r\n",

                    explainsThis ? "[explains this reboot]" : "[from an earlier run]",
                    actionStr(rec.actionTrigger),                       // was boot record stored as a result of supervisor recycle or supervisoe reboot ?
                    whenBuf,                                            // at what time did the supervisor command the recycle or reboot ?
                    // at the time of the supervisor recycle or reboot :
                    (unsigned long)(rec.unhealthyForMs / 1000),         // during what time was the system unhealthy ?
                    MQTTmessages::MQTTstatusStr(rec.mqttClientState),   // what was the MQTT client state ?  
                    WiFiConnection::WiFiStatusStr(rec.wifiStatus),      // what was the WiFi client state ?
                    (int)rec.rssi,                                      // what was the WiFi signal strength ?
                    (unsigned long)rec.bootCount);                      // what was the boot count ?
            }


            // prepare payload for MQTT topic
            JsonAssemble::startJson(_bootReportJson, sizeof(_bootReportJson));
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_HAS_RECORD, "%s", "true");
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_BOOT_NUM, "%lu", (unsigned long)bootCount);
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_LAST_RESET_REASON, "%d", (int)rr);
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_DETAILS_THIS_BOOT, "%s", explainsThis ? "true" : "false");
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_CAUSE, "%lu", (unsigned long)rec.actionTrigger);
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_WHEN, "\"%s\"", whenBuf);
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_UNHEALTHY_TIME, "%lu", (unsigned long)(rec.unhealthyForMs / 1000));
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_MQTT_STATE, "%d", (int)rec.mqttClientState);
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_WIFI_STATE, "%u", (unsigned)rec.wifiStatus);
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_RSSI, "%d", (int)rec.rssi);
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_AT_BOOT_NUM, "%lu", (unsigned long)rec.bootCount);
            JsonAssemble::closeJson(_bootReportJson, sizeof(_bootReportJson));

            _bootReportPending = true;
        }
        else {
            if (DEBUG) {
                DEBUG_PRINTLN("   no record stored\r\n");
            }

            // prepare payload for MQTT topic
            JsonAssemble::startJson(_bootReportJson, sizeof(_bootReportJson));
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_HAS_RECORD, "%s", "false");
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_BOOT_NUM, "%lu", (unsigned long)bootCount);
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_LAST_RESET_REASON, "%d", (int)rr);
            JsonAssemble::closeJson(_bootReportJson, sizeof(_bootReportJson));

            _bootReportPending = true;
        }
    }
};
#endif
