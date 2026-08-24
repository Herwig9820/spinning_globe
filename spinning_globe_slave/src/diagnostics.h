#ifndef FG_DIAGNOSTICS_h
#define FG_DIAGNOSTICS_h

#include "debug.h"
#include "time_helpers.h"
#include "json_helpers.h"
#include "bridge_context.h"
#include "WiFiConnection.h"
#include "MQTTmessages.h"

#include <Arduino.h>
#include <esp_system.h>
#include <Preferences.h>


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

    uint32_t _bootCount{ 0 };                  // cached in reportBoot()    
    char _bootReportJson[MQTT_PAYLOAD_BUF_SIZE];
    char _recycleReportJson[MQTT_PAYLOAD_BUF_SIZE];
    bool _bootReportPending{ false };            // nothing pending
    bool _recycleReportPending{ false };

    int _recycleCount{ 0 };               

    enum class SupervisorAction : uint8_t { None = 0, Recycle = 1, Restart = 2 };   // Cross-subsystem readings the caller already holds, supplied at an escalation.

    static const char* actionStr(SupervisorAction a) {
        switch (a) {
        case SupervisorAction::Recycle: return "connection recycle";
        case SupervisorAction::Restart:  return "supervisor restart";
        default: return "none";
        }
    }

    // ------------------------------------------------------------------------------------------------
    // Persisted black-box format (NVS). Layout changes invalidate old records (length-checked on read)
    // ------------------------------------------------------------------------------------------------
    struct Record {
        uint32_t atBootNumber;              // boot counter at capture (recycle or restart supervisor action)
        uint32_t unhealthyForMs;            // supervisor metric at escalation
        uint32_t epoch;                     // UTC seconds at capture (0 = clock unsynced then)
        int      mqttClientState;           // PubSubClient state() code
        uint8_t  wifiStatus;                // wl_status_t
        int8_t   rssi;                      // dBm
        SupervisorAction supervisorAction;     // recycle or restart
    };

    // ---------------------------------
    // WiFi & MQTT connectivity snapshot
    // ---------------------------------
    struct Snapshot {
        uint32_t unhealthyForMs;
        int      mqttClientState;
        uint8_t  wifiStatus;
        int8_t   rssi;
        SupervisorAction supervisorAction;    // SupervisorAction::Recycle (1) or SupervisorAction::Restart (2)
    };

    // ---------------------------------------------------------------------------------------
    // store a connectivity status report in NVM before a supervisor restart or recycle action
    // (the only path that survives a reboot; read back by reportBoot() next boot)
    // ---------------------------------------------------------------------------------------
    inline void record(const Snapshot& s) {     // prepare record for NVM 
        Record rec{};
        rec.unhealthyForMs = s.unhealthyForMs;
        rec.mqttClientState = s.mqttClientState;
        rec.wifiStatus = s.wifiStatus;
        rec.rssi = s.rssi;
        rec.supervisorAction = s.supervisorAction;    // recycle or restart 

        time_t t = 0;
        rec.epoch = timeHelpers::getUTC(&t) ? (uint32_t)t : 0;   // 0 = clock unsynced at capture

        Preferences p;
        p.begin("diag", false);
        rec.atBootNumber = p.getUInt("boots", 0);          // store current boot count as boot where recycle or restart will occur
        p.putBytes("last", &rec, sizeof(rec));
        p.end();
    }

    // -------------------------------------------------------------------------------------------------------------------
    // after each BOOT, print a stored connectivity status report to Serial Monitor and create a corresponding Json report
    // (The Json report will be sent later, as soon as mqtt is connected)
    // -------------------------------------------------------------------------------------------------------------------
    inline void reportBoot() {
        _recycleCount = 0;

        esp_reset_reason_t rr = esp_reset_reason();     // auto stored by esp 32 system at the time of reset 

        Preferences p;
        p.begin("diag", false);                         // create if needed, open for    R/W
        _bootCount = p.getUInt("boots", 0) + 1;         // read boot count (0 if this value pair does not yet exist) and increment
        p.putUInt("boots", _bootCount);                 // store incremented boot count  
        
        Record rec{};                                   // fill up rec members with data blob
        bool haveRec = (p.getBytes("last", &rec, sizeof(rec)) == sizeof(rec));
        p.end();

        if (DEBUG) {
            DEBUG_PRINTLNF("-- BOOT #%lu : last reset = %s",
                (unsigned long)_bootCount, resetReasonStr(rr));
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

            // is boot record from this boot(last reset was commanded by supervisor restart) or from an earlier boot(all other cases) ?
            bool explainsThis = (rr == ESP_RST_SW && rec.supervisorAction == SupervisorAction::Restart);

            if (DEBUG) {
                DEBUG_PRINTLNF("   %s record: cause=%s, when=%s, unhealthyFor=%lus, MQTTclientState=%s, wifiStatus=%s, rssi=%ddBm, atBoot=#%lu\r\n",

                    explainsThis ? "[explains this boot]" : "[from an earlier run]",
                    actionStr(rec.supervisorAction),                    // was boot record stored as a result of supervisor recycle or supervisor restart ?
                    whenBuf,                                            // at what time did the supervisor command the recycle or restart ?
                    // at the time of the supervisor recycle or restart :
                    (unsigned long)(rec.unhealthyForMs / 1000),         // during what time was the system unhealthy ?
                    MQTTmessages::MQTTstatusStr(rec.mqttClientState),   // what was the MQTT client state ?  
                    WiFiConnection::WiFiStatusStr(rec.wifiStatus),      // what was the WiFi client state ?
                    (int)rec.rssi,                                      // what was the WiFi signal strength ?
                    (unsigned long)rec.atBootNumber);                   // what was the boot count ?
            }


            // prepare payload for MQTT topic
            JsonAssemble::startJson(_bootReportJson, sizeof(_bootReportJson));
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_HAS_RECORD, "%s", "true");
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_BOOT_NUM, "%lu", (unsigned long)_bootCount);
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_LAST_RESET_REASON, "%d", (int)rr);               // stored by esp32 
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_DETAILS_THIS_BOOT, "%s", explainsThis ? "true" : "false");
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_CAUSE, "%lu", (unsigned long)rec.supervisorAction); // recycle or restart
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_WHEN, "\"%s\"", whenBuf);                        
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_UNHEALTHY_TIME, "%lu", (unsigned long)(rec.unhealthyForMs / 1000));
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_MQTT_STATE, "%d", (int)rec.mqttClientState);
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_WIFI_STATE, "%u", (unsigned)rec.wifiStatus);
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_RSSI, "%d", (int)rec.rssi);
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_AT_BOOT_NUM, "%lu", (unsigned long)rec.atBootNumber);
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
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_BOOT_NUM, "%lu", (unsigned long)_bootCount);
            JsonAssemble::add(_bootReportJson, sizeof(_bootReportJson), PL_KEY_LAST_RESET_REASON, "%d", (int)rr);
            JsonAssemble::closeJson(_bootReportJson, sizeof(_bootReportJson));

            _bootReportPending = true;
        }
    }

    
    // ---------------------------------------------------------------------------------------------------------------------------
    // before a supervisor recycle action, store a connectivity status report in NVM and create a corresponding Json report in RAM
    //  - the Json report will be sent as soon as MQTT is connected again; 
    //  - the NVM copy covers the case where MQTT never returns and a reboot follows
    // ---------------------------------------------------------------------------------------------------------------------------
    inline void recordAndReportRecycle(const Snapshot &s) {

        record(s);                                               // store in NVM (in case it only gets sent after full reboot)
        time_t t{};

        bool timeSet = timeHelpers::getUTC(&t);                  // false = clock unsynced at capture
        char whenBuf[40];
        if (!timeSet) {
            strncpy(whenBuf, "time unknown (clock unsynced)", sizeof(whenBuf));
        }
        else {
            struct tm tmLocal;
            localtime_r(&t, &tmLocal);
            strftime(whenBuf, sizeof(whenBuf), "%Y-%m-%d %H:%M:%S", &tmLocal);
        }

        // prepare payload for MQTT topic
        const size_t repSize = sizeof(_recycleReportJson);
        JsonAssemble::startJson(_recycleReportJson, repSize);
        JsonAssemble::add(_recycleReportJson, repSize, PL_KEY_BOOT_NUM, "%lu", (unsigned long)_bootCount);
        JsonAssemble::add(_recycleReportJson, repSize, PL_KEY_RECYCLE_COUNT, "%lu", (unsigned long) ++_recycleCount);
        JsonAssemble::add(_recycleReportJson, repSize, PL_KEY_CAUSE, "%lu", (unsigned long)s.supervisorAction);
        JsonAssemble::add(_recycleReportJson, repSize, PL_KEY_WHEN, "\"%s\"", whenBuf);
        JsonAssemble::add(_recycleReportJson, repSize, PL_KEY_UNHEALTHY_TIME, "%lu", (unsigned long)(s.unhealthyForMs / 1000));
        JsonAssemble::add(_recycleReportJson, repSize, PL_KEY_MQTT_STATE, "%d", (int)s.mqttClientState);
        JsonAssemble::add(_recycleReportJson, repSize, PL_KEY_WIFI_STATE, "%u", (unsigned)s.wifiStatus);
        JsonAssemble::add(_recycleReportJson, repSize, PL_KEY_RSSI, "%d", (int)s.rssi);
        JsonAssemble::closeJson(_recycleReportJson, repSize);
        _recycleReportPending = true;

    }
};

#endif
