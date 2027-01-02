/*
==================================================================================================
Floating and spinning earth globe
---------------------------------
Copyright 2019, 2026 Herwig Taveirne

Program written and tested for classic (8-bit) Arduino Nano.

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

A complete description of this project can be found here:
https://www.instructables.com/Floating-and-Spinning-Earth-Globe/


Spinning globe extension: using the Wire interface to exchange messages with an Arduino nano esp32.
---------------------------------------------------------------------------------------------------
Include this line:
#define WITH_WIRE_COMM 1
An Arduino nano esp32, acting as a bridge, will control the spinning globe (changing settings, checking states)
over WiFi, e.g. using MQTT.

Note that, if the program is compiled with this option enabled, hardware buttons and LCD (connector SV2)...
...will be inoperable (switches are still functioning). USB terminal is not used except for a welcome message.

===============================================================================================
*/


#include <LiquidCrystal.h>                                      // LCD
#include <util/atomic.h>                                        // atomic operations
#include <avr/wdt.h>                                            // watchdog timer
#include <limits.h>                                             // specific constants

#include <wire_hw_config.h>                                     // library folder spinning_globe_shared
#include "src/master_context.h"

#if WITH_WIRE_COMM                                              // 0: earlier floating globe version without WiFi
#include "src/master_messages.h"
#include <wire_transport_protocol.h>                            // library folder spinning_globe_shared
#endif

#define SPINNING_GLOBE_VERSION 2.01                             
#define BOARD_VERSION 101                                       // main globe board version: 100 = hardware v1, 101 = v1 rev A and B

// ========== enumerations ==========

enum userCmds :int {
    uNoCmd = -1,
    uPrevious, uNext, uDown, uUp, uEdit, uReset, uCancel, uShowAll, uLive, uTimeStamp, uHelp,   // cmds without parameters: 0 - 99
    uAttributeChangeMode = 20,
    uMeasure = 100,                                             // cmds with 1 parameter: 100-199
    uLedstripSettings = 200,                                    // cmds with 2 parameters: 200-299
    uUnknownCmd = 999                                           // unknown command receives code 999
};


// ========== digital IO ==========

// port A 
constexpr uint8_t A0_liftHallPin{ A0 };                         // port A analog input pin A0: vertical position sensor
constexpr uint8_t A1_temperaturePin{ A1 };                      // port A analog input pin A1: temperature sensor


// port B                                                       
constexpr uint8_t B1_OC1Apin{ 9 };                              // port B bit 1 (Nano pin D9): output pin for 16-bit timer 1 channel A (drives magnet)  

#if (BOARD_VERSION == 100)                                       
constexpr uint8_t B2_LCDenablePin{ 13 };                        // port B bit 5 (Nano pin D13): LCD enable  

constexpr uint8_t portB_IOchannelSelectBitMask{ B00011100 };    // port B bits 432: I/O channel select (74HCT138 decoder)

constexpr uint8_t portB_coilFlipFlopSelect{ 0 << 2 };           // decoder select lines: bits ---432-- = 000, 001, 010, 011              
constexpr uint8_t portB_auxFlipFlopSelect{ 1 << 2 };
constexpr uint8_t portB_switchesBufferSelect{ 2 << 2 };
constexpr uint8_t portB_ledstripSelect{ 3 << 2 };
#else                                                           
constexpr  uint8_t B2_LCDenablePin{ 10 };                       // port B bit 2 (Nano pin D10): LCD enable

constexpr uint8_t portB_IOchannelSelectBitMask{ B00110001 };    // port B bits 540: I/O channel select (74HCT138 decoder)

// 74LS138 decoder select lines: bits --54---0 = 000, 001, 010, 011 (    
constexpr uint8_t portB_coilFlipFlopSelect{ B00000000 };        // 74LS138 binary select inputs: 000: selects (pulls low) output O0 (coils)
constexpr uint8_t portB_auxFlipFlopSelect{ B00000001 };         // 74LS138 binary select inputs: 001: selects (pulls low) output O1 (aux)
constexpr uint8_t portB_switchesBufferSelect{ B00010000 };      // 74LS138 binary select inputs: 010: selects (pulls low) output O2 (switch)
constexpr uint8_t portB_ledstripSelect{ B00010001 };            // 74LS138 binary select inputs: 011: selects (pulls low) output O3 (ledstrip)
#endif                                                          

constexpr uint8_t portB_D13ledSelect{ B00100000 };              // port B bit 5 (nano pin D13): onboard led


// port C                                                       
constexpr uint8_t A2_IONotEnablePin{ A2 };                      // port C bit 2 (Nano pin A2): I/O channel not enable (74HCT138 decoder)
constexpr uint8_t portC_IOdisableBit{ B00000100 };              // port C bit 2


// port D                                                       
constexpr uint8_t D3_LCDregSelPin{ 3 };                         // port D bit 3 (Nano pin D3): LCD register select

constexpr uint8_t portD_redStatusLedbit{ B00001000 };           // port D bit 3: red status led bit mask
constexpr uint8_t portD_greenStatusLedBit{ B00010000 };         // port D bit 4: green status led bit mask
#if (BOARD_VERSION == 100)                                       
constexpr uint8_t portD_interruptInProgressBit{ B00100000 };    // port D bit 5: interrupt in progress bit mask
constexpr uint8_t portD_blueStatusLedBit{ B01000000 };          // port D bit 6: blue status led bit mask
#else                                                           
constexpr uint8_t portD_blueStatusLedBit{ B00100000 };          // port D bit 5: blue status led bit mask
constexpr uint8_t portD_interruptInProgressBit{ B01000000 };    // port D bit 6: interrupt in progress bit mask
#endif                                                          
constexpr uint8_t portD_enableMotorBit{ B10000000 };            // port D bit 7: enable motor bit mask

constexpr uint8_t pinD_firstKeyBit{ B00000100 };                // port D bit 2: first key bit
constexpr uint8_t pinD_switchStateBits{ B01111100 };            // port D bits 65432: all switches AND keys (producing switch states)
constexpr uint8_t pinD_keyBits{ B00111100 };                    // port D bits 5432: keys ONLY (producing key codes when pressed)
constexpr uint8_t pinD_greenwichBit{ B10000000 };               // port D bit 7: Greenwich sync bit mask

uint8_t portDbuffer{ 0 }, dataInBuffer{ 0 };


// port depending on board version
#if (BOARD_VERSION == 100)
constexpr uint8_t A3_ledstripDataPin{ A3 };                     // port C bit 3 (Nano pin A3): led strip data
constexpr uint8_t portC_ledstripDataBit{ B00001000 };           // port C bit 3 

#else
constexpr uint8_t ledstripDataBits{ B11000000 };                // port D bits 7 and 6
#endif 


// ========== flash memory constants ==========

constexpr char str_build_start[] PROGMEM = "=== Spinning Globe Master  v";
constexpr char str_build_end[] PROGMEM = " ===\r\n";
constexpr char str_copyRight[] PROGMEM = "Copyright 2019, 2026 ";
constexpr char str_herwig[] PROGMEM = "Herwig Taveirne";
constexpr char str_star_line[] PROGMEM = "******************";

constexpr char str_empty16[] PROGMEM = "                ";

constexpr char str_noPosSync[] PROGMEM = "wait for pos sync";
constexpr char str_freeRunning[] PROGMEM = "free running";
constexpr char str_measuring[] PROGMEM = "measuring";
constexpr char str_notLocked[] PROGMEM = "not locked";
constexpr char str_locked[] PROGMEM = "locked";
constexpr char str_rotationOff[] PROGMEM = "rotation off";
constexpr char str_notFloating[] PROGMEM = "not floating";
constexpr char str_unknown[] PROGMEM = "unknown";

constexpr char str_ErrDroppedGlobe[] PROGMEM = "E! dropped globe";
constexpr char str_ErrStickyGlobe[] PROGMEM = "E! sticky globe";
constexpr char str_ErrOverload[] PROGMEM = "E! overload";
constexpr char str_ErrTemp[] PROGMEM = "E! temp too high";
constexpr char str_ErrUnknown[] PROGMEM = "E! unknown";

constexpr char str_rotTimeSet[] PROGMEM = "rot time>";          // '>': user setting         
constexpr char str_rotTimeAct[] PROGMEM = "rot t act";
constexpr char str_syncError[] PROGMEM = "sync err";
constexpr char str_tLocked[] PROGMEM = "t locked ";
constexpr char str_tFloat[] PROGMEM = "t float  ";
constexpr char str_tempAct[] PROGMEM = "temp     ";
constexpr char str_avgDutyC[] PROGMEM = "avg duty c";
constexpr char str_vertPos[] PROGMEM = "vert pos!";
constexpr char str_errSigVar[] PROGMEM = "vp avg err";
constexpr char str_intTerm[] PROGMEM = "integ term";
constexpr char str_avgPhase[] PROGMEM = "gl.slip";              // with respect to (stable) magnetic field rotation
constexpr char str_isrTime[] PROGMEM = "adc isr t";
constexpr char str_procLoad[] PROGMEM = "proc load";
constexpr char str_eventsMissed[] PROGMEM = "events missed";
constexpr char str_maxEventsPending[] PROGMEM = "max ev pending";
constexpr char str_maxBufferUse[] PROGMEM = "max ev mem";
constexpr char str_gain[] PROGMEM = "gain!";                    // '!': system setting (take care when changing these settings)
constexpr char str_intTimeCst[] PROGMEM = "int t c!";
constexpr char str_difTimeCst[] PROGMEM = "dif t c!";
constexpr char str_phaseAdj[] PROGMEM = "ph adj!";

constexpr char str_editValue[] PROGMEM = "  << +, - to change value, E to end edit, C to cancel";
constexpr char str_editValueWithDefault[] PROGMEM = "  << +, - to change value, R for reset value, E to end edit, C to cancel";     // during edit
constexpr char str_help1[] PROGMEM = "Type + or - to show next/previous, E to edit value, S to show or stop live values, A to show all values, T for time stamp,";
constexpr char str_help2[] PROGMEM = "LC0..5 to change led strip cycle (0 = off), LT1..4 to change led strip cycle time (1 = fastest), M0..1 to measure (step) response, ? for help";
constexpr char str_cmdError[] PROGMEM = "== Not a valid command or parameter";
constexpr char str_showLive[] PROGMEM = "== Show Live";
constexpr char str_stopLive[] PROGMEM = "== Stop Live";
constexpr char str_colorCycle[] PROGMEM = "== led strip color cycle ";
constexpr char str_timeStamp[] PROGMEM = "== Time stamp ";
constexpr char str_stepResponse[] PROGMEM = "== (Step) response (ms;hall;ctr)";
constexpr char str_stepResponseEnd[] PROGMEM = "== (Step) response end";
constexpr char str_programMode[] PROGMEM = "PROGRAM MODE";


constexpr const char* const globeMetricsLabels[] PROGMEM = { str_rotTimeSet, str_rotTimeAct, str_syncError, str_tLocked, str_tFloat, str_tempAct, str_avgDutyC,
    str_vertPos, str_errSigVar, str_intTerm, str_avgPhase, str_isrTime, str_procLoad, str_eventsMissed, str_maxEventsPending, str_maxBufferUse, str_gain, str_intTimeCst, str_difTimeCst, str_phaseAdj };
static_assert(globeMetricsCount == sizeof(globeMetricsLabels) / sizeof(globeMetricsLabels[0]), "review globe metrics count");

// globe attributes: '1': editable setting / '0': calculated value
constexpr long const globeMetrics_editableFlags{ 0b11110000000010000001 };          // LSB: first globe selGlobeAttribute in list


constexpr uint8_t eepromByteIndex_rotTime{ 0 };
constexpr uint8_t eepromByteIndex_vertSetPoint{ 1 };
constexpr uint8_t eepromByteIndex_ledStripSetting{ 2 };
constexpr uint8_t eepromByteIndex_3secondCue{ 3 };                                  // not used (see '3-second cue' comment, below) 
constexpr uint8_t eepromByteIndex_gain{ 4 };
constexpr uint8_t eepromByteIndex_intTimeConst{ 5 };
constexpr uint8_t eepromByteIndex_difTimeConst{ 6 };
constexpr uint8_t eepromByteIndex_coilPhaseAdjust{ 7 };

// ========== unit strings ==========

constexpr char degreesSymbol[] = { ' ', 'C', 0 };                                   // character '°' not in LCD character set
constexpr char milliSecSymbol[] = { 'm', 's', 0 };                                  // character 'µ' not in LCD character set: use 'u'
constexpr char microSecSymbol[] = { 'u', 's', 0 };                                  // character 'µ' not in LCD character set: use 'u'


// ========== .noinit segment: keep  during reset ==========

uint16_t stackUnusedSincePowerOn __attribute__((section(".noinit")));               // lowest unused stack(high-water mark - if enabled)
uint32_t magic      __attribute__((section(".noinit")));
uint16_t resetCount __attribute__((section(".noinit")));                            // reset count after power on


// ========== general purpose character buffers ==========

char shortText[30];                                                                 // general purpose character string
#if !WITH_WIRE_COMM
char longText[150];                                                                 // general purpose long and short character strings
#endif


// ========== time and other measurements ==========

#if (F_CPU != 16000000L)
#error code expects CPU frequency 16 MHz
#endif

constexpr uint8_t keyBufferLength{ 3 };

bool showLiveValues{ true };
bool forceWriteLedstripSpecs{ false };
uint8_t ISRevent{ eNoEvent };                                                       // current ISR event retrieved for processing in main loop
int userCommand{ uNoCmd }, commandParam1, commandParam2;

// interface between ISR and main
volatile bool resetHWwatchDog{ false };                                             // periodic reset of hardware watchdog (disabling magnets)
volatile bool forceStatusEvent{ false };
volatile bool ISRoccurred{ false };                                                 // for idle time counting
volatile bool ledstripBusy{ false };
volatile bool highLoad{ false };
volatile bool ADCisTemp{ false };                                                   // comm. between timer 1 overflow ISR and ADC conversion complete ISR
volatile bool programMode{ false };
volatile bool switchesSetRotationTime{ false }, switchesSetLedstrip{ false };       // signals SW3 to SW0: interpret as switches for specific settings ?
volatile bool switchesSetHallmVoltRef{ false };
volatile int8_t keyBuffer[keyBufferLength]{ 0 };                                    // can hold negative key codes
volatile uint8_t rotationStatus{ rotNoPosSync }, errorCondition{ errNoError };
volatile uint8_t switchStates{ 0 };                                                 // current and previous state of the board switches / buttons
volatile uint8_t keysAvailable{ 0 };                                                // No of keys available in board key buffer
volatile unsigned int idleLoopNanos500{ 0 };                                        // at least reset every mS = 1000 micro seconds: will not overflow
volatile unsigned int millis16bits{ 0 };
volatile long tempSmooth{ 0 };                                                      // temperature smoothed by first order filter; long for speed, used by ISR

#if WITH_WIRE_COMM
uint32_t dashboardIsAliveAt{ millis() };                                            // time of last msg received from mqtt dashboard
#endif

// ========== PID controller ==========

#if HIGH_ANALOG_GAIN
constexpr float analogGain{ 15. };
constexpr float presetGain{ 0.70 * 10. / analogGain };                              // PID: gain (total gain: gain x 1023 ADC steps / 5000 millivolt x analog gain)
constexpr float presetIntTimeCst{ 10.0 };                                           // PID: integrator  time constant (seconds) 
constexpr float presetDifTimeCst{ 0.023 };                                          // PID: differentiator time constant (seconds) 

constexpr long initialTTTintTerm{ (800 * (long)analogGain) / 10 };                  // PID: initial value integrator term (for easier globe handling) --> depends on gain !
#else
constexpr float analogGain{ 10. };                                                  // 10. is the analog gain on the first board version
constexpr float presetGain{ 0.70 };                                                 // PID: gain (total gain: gain x 1023 ADC steps / 5000 millivolt x analog gain)
constexpr float presetIntTimeCst{ 10.0 };                                           // PID: integrator  time constant (seconds)
constexpr float presetDifTimeCst{ 0.023 };                                          // PID: differentiator time constant (seconds)

constexpr long initialTTTintTerm{ 800 };                                            // PID: initial value integrator term (for easier globe handling) --> depends on gain !
#endif

// step sizes for user adjustments
// !!! connection to Arduino cloud via dedicated MCU, communicating via I2C:
// !!! step size that can be stored in float variables without rounding (1/2, 1/4, 1/8)
// !!! gain: Arduino widget displays/changes 'gain x 10' value because of widget limitations
constexpr float gainStepSize{ 0.0125 };                                             // PID: gain step size
constexpr float intTimeCstStepSize{ 0.5 };                                          // PID: integrator time constant step size (seconds)
constexpr float difTimeStepSize{ 0.000125 };                                        // PID: differentiator time constant step size (seconds)

constexpr long maxTTTintTerm{ (long)(initialTTTintTerm * 1.5) };                    // PID: max. value integrator term

constexpr int gain_BinaryFractionDigits{ 8 };                                       // added TTTgain accuracy (binary fraction digits) because of small TTTgain
constexpr int TTTintFactor_BinaryFractionDigits{ 18 };                              // added TTTintFactor accuracy (binary fraction digits) because of small TTTintFactor                           
constexpr int TTTdifFactor_BinaryFractionDigits{ 3 };                               // added TTTdifFactor accuracy (binary fraction digits) because of small TTTdifFactor

constexpr uint16_t printPIDperiod{ 20000 }, PIDstepTime{ 1000 };                    // for step response measurement


volatile long targetHallRef_ADCsteps{};                                             // globe vertical position ref (controller reference input) to reach after changing ref, in ADC steps 
volatile long hallRef_ADCsteps{};                                                   // current globe vertical position ref (controller reference input) in ADC steps 
volatile uint32_t firstFullAccIntTerm{};                                            // for printing step response (allows PC simulations)
volatile uint16_t printPIDtimeCounter{ printPIDperiod + 1 };                        // for step response measurement; printPIDperiod + 1 : 'printing stopped'   
volatile bool applyStep{ false };                                                   // apply step when measuring (step) response

// -1 if display only (no changeable globe selGlobeAttribute); otherwise default value - needed in case the eeprom is not used 
int globeMetrics[] = { 2, -1, -1, -1, -1, -1, -1, 0, -1, -1, -1, -1, -1,-1, -1, -1,  0, 0, 0, 0 };
static_assert(globeMetricsCount <= sizeof(globeMetrics) / sizeof(globeMetrics[0]), "review globe metrics count");


// ========== globe rotation controller ==========

// unlocked globe rotation: rotation time / target rotation time ratio ranges
// --------------------------------------------------------------------------

// 1. slow down/speed up ranges. If measured globe rotation time / target rotation time ratio is...:
//    - less than lower limit: adjust magnetic field rotation time with a calculated ratio (slow down)
//    - greater than upper limit: adjust magnetic field rotation time with a calculated ratio (speed up)
//    - within limits: adjustment magnetic field rotation time to target rotation time

// array values are specified for high (T<3s) and low (T>=3s) target rotation speeds, respectively 
constexpr float speedAdjustCenterRange_low[2]{ 0.95, 0.8 };
constexpr float speedAdjustCenterRange_high[2]{ 1.05, 1.2 };

// 2. autolock ranges
//    when measured globe rotation time / target rotation time ratio is INSIDE the limits specified here during a number of successive rotations, then change rotation status to 'locked'
//    these limits must be set NARROWER than the slow down/speed up ranges !

// array values are specified for high (T<3s) and low (T>=3s) target rotation speeds, respectively 
constexpr float autoLockRange_low[2]{ 0.98, 0.9 };
constexpr float autoLockRange_high[2]{ 1.02, 1.1 };


// unlocked globe rotation: rotation speed ratio's used to calculate new rotation time
// -----------------------------------------------------------------------------------

// first, the speed ratio to use is calculated by interpolating the speed ratio's set for fast (T=1s) and slow (T=12S) rotation times, using the measured rotation time 
// new rotation time to set is then calculated based on the (measured) rotation time and the calculated speed ratio
// NOTE: when rotation time / target rotation time ratio is in the center range (see above), magnetic field range is adjusted to target rotation time

// array values are specified for slowing down and speeding up, respectively
constexpr float speedRatioFastTurns[2]{ 0.8, 1.2 };                                 // rotation time 1 second (fast)  
constexpr float speedRatioSlowTurns[2]{ 0.9, 1.1 };                                 // rotation time 12 seconds (slow)


// unlocked globe rotation: calculation of globe rotation lag to set for next rotation
// -----------------------------------------------------------------------------------

// the globe rotation lag is calculated using the lag for a rotation time of 1 second and a set slope   

// array values are specified for slowing down and speeding up, respectively
constexpr long globeRotationLag_1s[2]{ 100, 105 };                                  // rotation time 1 second (fast): rotation lag (degrees) 
constexpr long globeRotationLag_slope[2]{ 20, 55 };                                 // slope 

// globe rotation: other definitions 
// -------------------------------------------------------------------------------------

constexpr long defaultStepTime{ 750L };                                             // one turn = stepTime * # steps, milliseconds;
constexpr long stepCount{ 12L };                                                    // #steps must be equivalent to 360 degrees AND 1 step must be equivalent to WHOLE number of degrees

// interface between ISR and main
volatile int rotationTimerSamplePeriod{};
volatile uint8_t phaseAdjustSteps{ 0 };                                             // adjustment to cater for hall detector position changes (stored in eeprom, 0 to 179 2-degree steps)

volatile long targetStepTime{ defaultStepTime }, targetGlobeRotationTime{ targetStepTime * stepCount };
volatile long slowDown_maxGlobeRotationTime{};                                      // if rotation time lower than limit, then slow down 
volatile long speedUp_minGlobeRotationTime{};                                       // if rotation time higher than limit, then speed up
volatile long autoLock_minGlobeRotationTime{};                                      // if rotation time lower than limit, then set phase 
volatile long autoLock_maxGlobeRotationTime{};                                      // if rotation time lower than limit, then set phase 
volatile long stepTimeNewRotation{ targetStepTime };


// ========== wire interface  ==========
volatile bool triggerWireCommLed{ false };

// ========== for testing purposes ==========
constexpr bool enableSafety{ true };                                                // enable safety checks lifting magnet ? (Note: temperature check lifting magnet is always ON)


// ========== objects ==========

#if ! WITH_WIRE_COMM
LiquidCrystal lcd(D3_LCDregSelPin, B2_LCDenablePin, 4, 5, 6, 7);    // define I/O pins (LCD RS, LCD enable, data = PORT D bits 4 to 7) 
#endif

GlobeTime globeTime;
GlobeEvents globeEvents;
EventData globeEventSnapshot;
VisualRing visualRing;

// retain values from event message buffer
GreenwichData greenwichData;
StatusData statusData;
SecondData secondData;

// globe settings and calculated values
GlobeAttribute selGlobeAttribute;
SmoothedMeasurements smoothedMeasurements{};
PIDsettings pidSettings{};
LedStripSettings ledStripSettings{};

LedStripCtrl ledStripCtrl{};                                    // led strip control 
// ledstrip: for each led color 4 bytes: 0xFF and 3 8-bit RGB values, gamma corrected. Main led: first byte is not used 
uint8_t colorGammaCorrected[LSbrightnessItemCount + 1]{ 0xFF, 0x00, 0x00, 0x00 };

// pointers into event message buffer
FastRateData* fastRateDataPtr;
LedstripData* ledstripDataPtr;
StepResponseData* stepResponseDataPtr;

#if WITH_WIRE_COMM
MessageHandling messageHandling(greenwichData, statusData, secondData, smoothedMeasurements, pidSettings,
    globeMetrics, ledStripSettings, globeEventSnapshot, visualRing,
    triggerWireCommLed);
#endif



// ========== forward declarations ==========

void saveAndUseGlobeAttribute(uint8_t attributeIndex, uint8_t attributeValue);
void setColorCycle(uint8_t newColorCycle, uint8_t newColorTiming, bool initColorCycle = false);

void getEventOrUserCommand();                                   // retrieve an event or a user command - exit if nothing available
void getISRevent();                                             // copy one ISR event (Greenwich, status change, second cue, blink, fast rate data events, ...) for processing, if available
void getCommand();                                              // parse one user command - exit if no more characters available or command is complete 
#if WITH_WIRE_COMM
void handleActions(Action);
MsgType processEvent();                                         // process one event, if available
#else
void processEvent();
#endif
void processCommand();                                          // process one user command, if available
void checkSwitches(bool forceSwitchCheck = false);              // if SW3 to SW0 to be interpreted as switches only (instead of buttons

void writeStatus();
void writeAttributeLabelAndValue();                             // print on event or on command


void writeLedStrip();                                           // apply gamma correction and write led strip
void LSout(uint8_t* led, uint8_t* ledstripMasks);               // write led strip
void LSoneLedOut(uint8_t holdPortC, uint8_t* LedData, uint8_t ledMask = B111);      // write one led strip led
void idleLoop();

void formatTime(bool doPrint, uint32_t totalSeconds, uint32_t millis, uint16_t* days = nullptr, uint8_t* hours = nullptr, uint8_t* minutes = nullptr, uint8_t* seconds = nullptr);
void readKey(char* keyAscii);                                   // from Serial interface and on board keys
void printAttributeValue(Print& print, long attributeIndex, int attributeValue);
void setPIDcontroller();
void setRotationTime(int attributeValue);
void checkUnusedRam();

uint16_t stackUnused(void);                                     // high-water mark

/*
============================================================================
Arduino setup()
============================================================================
*/

void setup()
{
    // ========== disable watchdog, open serial port and LCD ==========

    wdt_disable();                                              // disable watchdog during setup

    bool isPowerOn = (magic != 0xDEADBEEF);                     // magic: kept during reset (.noinit area)
    if (isPowerOn) {
        magic = 0xDEADBEEF;
        resetCount = 0;
        stackUnusedSincePowerOn = 0xFFFF;                       // no stack measurement  yet
    }
    else {
        resetCount++;
    }

    Serial.begin(115200);


#if     !WITH_WIRE_COMM
    lcd.begin(16, 2);                                           // 16 characters, 2 rows
#endif

    // ========== hardware: initialize ports ==========

    // PORT A & C (same Nano pins)
    pinMode(A0_liftHallPin, INPUT);                             // A0: hall sensor analog input pin
    pinMode(A1_temperaturePin, INPUT);                          // A1: temperature sensor analog input pin
    pinMode(A2_IONotEnablePin, OUTPUT);                         // port C bit 2 (Nano pin A2): I/O channel not enable (74HCT138 decoder)  

#if (BOARD_VERSION == 100)
    pinMode(A3_ledstripDataPin, OUTPUT);
#else
    pinMode(A3, INPUT_PULLUP);                                  // not used
#endif

    pinMode(A4, INPUT_PULLUP);                                  // wire SDA
    pinMode(A5, INPUT_PULLUP);                                  // wire SCL

#if WITH_WIRE_COMM
    messageHandling.begin();                                    // free the I2C bus if needed, then start Wire
#endif

    PORTC = (PORTC | portC_IOdisableBit);                       // disable I/O hardware

    // PORT B 
    pinMode(B1_OC1Apin, OUTPUT);                                // timer 1 channel A to output pin

    DDRB = DDRB | portB_IOchannelSelectBitMask;                 // set other port B output pins
    PORTB = PORTB | portB_IOchannelSelectBitMask;


    // ========== read initial switch status and adapt settings accordingly ==========

    PORTD = PORTD | B11111100;                                                          // PORT D pins 2 to 7: prepare to enable pull ups   
    DDRD = DDRD & B00000011;                                                            // PORT D pins 2 to 7: inputs (pins 0 and 1: serial I/O)
    PORTB = ((PORTB & ~portB_IOchannelSelectBitMask) | portB_switchesBufferSelect);     // PORT B: select switch buffers
    PORTC = (PORTC & ~portC_IOdisableBit);                                              // enable switch buffers

    switchStates = PIND;                                                                // read switches twice (stall) - allow for setup time (see Atmel data sheet)
    switchStates = PIND & pinD_switchStateBits;                                         // (read twice)

    PORTC = (PORTC | portC_IOdisableBit);                                               // disable switch buffers
    PORTB = PORTB | portB_IOchannelSelectBitMask;
    DDRD = DDRD | B11111100;                                                            // PORT D pins 2 to 7: outputs (pins 0 and 1: serial I/O)


    // ========== retrieve settings from eeprom and switches ==========
    uint8_t cnt{ 0 };
    uint8_t eepromValue{ 0 };
    uint8_t ledstripCycle{}, ledstripTiming{};

    // read rotation time from eeprom and set
    eepromValue = eeprom_read_byte((uint8_t*)eepromByteIndex_rotTime);              // restore globe rotation time from eeprom
    cnt = pgm_read_byte(&globeMetrics_listLengths[attributeIndex_rotTimes]);        // No of defined rotation times 
    eepromValue = ((eepromValue < 0) || (eepromValue >= cnt)) ? 0 : eepromValue;
    globeMetrics[attributeIndex_rotTimes] = eepromValue;
    setRotationTime(eepromValue);                                                   // set rotation time and store in eeprom


    // read globe vertical position setpoint from eeprom 
    eepromValue = eeprom_read_byte((uint8_t*)eepromByteIndex_vertSetPoint);
    cnt = pgm_read_byte(&globeMetrics_listLengths[attributeIndex_hallmVoltRefs]);   // No of defined hall setpoints in millivolt
    eepromValue = ((eepromValue < 0) || (eepromValue >= cnt)) ? 0 : eepromValue;
    globeMetrics[attributeIndex_hallmVoltRefs] = eepromValue;
    long hallmVoltRef = (long)(pgm_read_word(&hallMilliVolts[eepromValue]));        // globe vertical position ref in mVolt (after analog amplification)
    targetHallRef_ADCsteps = ((float)(ADCsteps * hallmVoltRef)) / ADCvolt;          // globe vertical position ref in ADC steps
    hallRef_ADCsteps = targetHallRef_ADCsteps;

    // NEW version 1.0.3: read gain, integration & differentiation time constants from eeprom
    // set PID controller
    eepromValue = eeprom_read_byte((uint8_t*)eepromByteIndex_gain);
    pidSettings.gainAdjustSteps = (eepromValue >= settingSteps - 1) ? settingSteps - 1 : eepromValue;           // preset gain corresponds to gainAdjustSteps mid value   
    globeMetrics[attributeIndex_gainAdjust] = pidSettings.gainAdjustSteps;

    eepromValue = eeprom_read_byte((uint8_t*)eepromByteIndex_intTimeConst);
    pidSettings.intTimeCstAdjustSteps = (eepromValue >= settingSteps - 1) ? settingSteps - 1 : eepromValue;     // preset time constant corresponds to intTimeCstAdjustSteps mid value 
    globeMetrics[attributeIndex_intTimeConstAdjust] = pidSettings.intTimeCstAdjustSteps;

    eepromValue = eeprom_read_byte((uint8_t*)eepromByteIndex_difTimeConst);
    pidSettings.difTimeCstAdjustSteps = (eepromValue >= settingSteps - 1) ? settingSteps - 1 : eepromValue;     // preset time constant corresponds to difTimeCstAdjustSteps mid value 
    globeMetrics[attributeIndex_difTimeConstAdjust] = pidSettings.difTimeCstAdjustSteps;

    setPIDcontroller();


    // NEW version 1.0.3: read phase adjustment for coils rotation start delay (non-locked rotation) from eeprom and store in memory     
    eepromValue = eeprom_read_byte((uint8_t*)eepromByteIndex_coilPhaseAdjust);
    phaseAdjustSteps = (eepromValue >= 179) ? 179u : eepromValue;                        // phase adjustment in 2-degree increments (0 to 358 degrees)                                 
    globeMetrics[attributeIndex_coilPhaseAdjust] = (int)phaseAdjustSteps;


    // read led strip cycle & timing from eeprom and set 
    eepromValue = eeprom_read_byte((uint8_t*)eepromByteIndex_ledStripSetting);          // b7654 = led strip cycle time, b3210 = led strip cycle
    ledstripCycle = eepromValue & (uint8_t)0x0F;
    ledstripTiming = eepromValue >> 4;
    ledstripCycle = ((ledstripCycle < cLedstripOff) || (ledstripCycle > cRedGreenBlue)) ? cLedstripOff : ledstripCycle;
    ledstripTiming = ((ledstripTiming < cLedstripVeryFast) || (ledstripTiming > cLedStripVerySlow)) ? cLedstripVeryFast : ledstripTiming;

    // wait a little before accessing ports (not sure why, but writing initial ledstrip data may not work)
    delay(100);

    setColorCycle(ledstripCycle, ledstripTiming, true);                                 // set led strip cycle and timing and store in eeprom

    /* not used but could be used for a 3-second cue
    eepromValue = eepromValue + (eeprom_read_byte((uint8_t*)eepromByteIndex_3secondCue) & (uint8_t)0x01);   // if running time after previous reset was small: switch to next led strip color cycle
    */

    // DIP switches 2 to 5 (signals SW3 to SW0): interpret as buttons if ALL 4 switches OFF (= 'HIGH') after reset. 
    // If NOT all OFF, then interpret as switches and enter program mode (do not connect buttons then)
    // if in program mode, a selected setting restored from eeprom will be overridden 
    programMode = (switchStates & pinD_keyBits) != pinD_keyBits;
    switchesSetLedstrip = (switchStates & pinD_keyBits) == (uint8_t)0x00;               // signals SW3 to SW0: interpret as switches and use to program led strip
    switchesSetRotationTime = ((switchStates & pinD_keyBits) >> 2) == (uint8_t)0x01;    // signals SW3 to SW0: interpret as switches and use to program rotation time
    switchesSetHallmVoltRef = ((switchStates & pinD_keyBits) >> 2) == (uint8_t)0x02;    // signals SW3 to SW0: interpret as switches and use to program globe vertical position reference
    // if Wire communication is enabled, connected hardware buttons and/or LCD (connector SV2) are NOT operational
    checkSwitches(true);                                                                // adapt settings according to switch states - note that switch 1 (signal SW4) is currently not used

    /* not used but could be used for a 3-second cue
    eeprom_update_byte((uint8_t*)eepromByteIndex_3secondCue, (uint8_t)1);               // flag that reset took place
    */

    // initial setting to display: rotation time, except if currently in program mode
    selGlobeAttribute.attributeIndex = switchesSetHallmVoltRef ? attributeIndex_hallmVoltRefs : attributeIndex_rotTimes;
    selGlobeAttribute.attributeValue = globeMetrics[selGlobeAttribute.attributeIndex];


    // ========== do a first temp reading here and assign it to temperature filter output, to avoid slow temperature ramp up ==========

    // TMP36 sensor: 10 mV per °C, 750 mV at 25 °C : 1 ADC step * 5000 mV / 1024 steps *  1 °C / 10 mV = 0.488 °C which gives sufficient accuracy for safety purposes
    tempSmooth = (((long)analogRead(A1_temperaturePin) * (500/*mV at 0°C*/ * 100L /*in °C x 100*/) - ((long)ADCvolt << 10)) >> 10);    // convert to degrees Celsius x 100 (multiply or divide by 1024 = ADC resolution: shift 10 bits instead)


    // ========== init serial and LCD ==========

    while (!Serial);
    Serial.println();

    Serial.print(strcpy_P(shortText, str_star_line));
    Serial.println(strcpy_P(shortText, str_star_line));
    Serial.print(strcpy_P(shortText, str_build_start));
    Serial.print(SPINNING_GLOBE_VERSION);
    Serial.print(strcpy_P(shortText, str_build_end));
#if WITH_WIRE_COMM   
    Serial.print(F("Wire transport library - v ")); 
    Serial.println(WIRE_TRANSPORT_PROTOCOL_VERSION);
#endif
    Serial.println();

    Serial.print(strcpy_P(shortText, str_copyRight));
    Serial.println(strcpy_P(shortText, str_herwig));
    Serial.print(F("Build date:    "));
    Serial.print(__DATE__); Serial.print(F("  ")); Serial.println(__TIME__);
    Serial.print(strcpy_P(shortText, str_star_line));
    Serial.println(strcpy_P(shortText, str_star_line));
    Serial.println();

    Serial.print(F("Reset count since last power on: ")); Serial.println(resetCount);
    Serial.println();


#if WITH_WIRE_COMM
    Serial.println(F("Control over I2C enabled. Hardware buttons, USB input and LCD disabled.\r\nUse on-board switches to change settings locally.\r\n"));

#else
    Serial.println(F("Local mode. Control over I2C disabled."));
    Serial.println(strcpy_P(longText, str_help1));
    Serial.println(strcpy_P(longText, str_help2));
    Serial.println();
    lcd.clear();
    lcd.noAutoscroll();
#endif

    if (programMode) {
        Serial.println(strcpy_P(shortText, str_programMode));
        Serial.println();
    }

    // ========== enable watchdog timer (2 seconds) ==========

    wdt_enable(WDTO_2S);                                    // watchdog reset after 2 seconds

    // ========== setup timer 1 (16 bit) for phase correct PWM 1 Khz and enable overflow interrupt ==========

    // timer 1 is used as timebase AND to generate PWM for lifting magnet
    // Prescaler 8 (16MHz / 8 = 2 MHz clock => T = 500 nanoS), 1 kHz = 2 Mhz / (2 * 1000 = 2 * TOP value) 
    TCCR1A = _BV(COM1A1) | _BV(WGM11);                      // COM1A1 set: clear OC1A pin on compare match when up-counting, set when down-counting
    TCCR1B = _BV(WGM13) | _BV(CS11);                        // WGM13 & WGM11 set: PWM, phase correct, TOP = ICR1 register; CS11: prescaler factor 8 
    ICR1 = timer1Top;                                       // counter TOP value 
    do {} while (TCNT1 < 100);                              // prevent first of two timer interrupts in succession after reset, with ADC re-trigger before ADC interrupt
    TIMSK1 = _BV(TOIE1);                                    // enable overflow interrupt for this timer 
}


/*
============================================================================
Arduino loop()
============================================================================
*/

void loop()
{
    checkUnusedRam();       // RAM high-water mark

    checkSwitches();        // only if SW3 to SW0 to be interpreted as switches (instead of buttons) as determined during setup

#if WITH_WIRE_COMM

    constexpr MsgType initialMessages[4]{ M_MSG_GLOBE_SETTINGS, M_MSG_PID_SETTINGS, M_MSG_VERT_POS_SETPOINT, M_MSG_COIL_PHASE_ADJUST };
    constexpr int8_t initialMessagesCount{ sizeof(initialMessages) / sizeof(initialMessages[0]) };

    static MsgType nextMsgTypeOut{ MsgType::M_MSG_NONE };               // next to enqueue
    static MsgType slaveRequestNextMsgTypeOut{ MsgType::M_MSG_NONE };   // master message type requested by slave

    // control sending initial master messages after enabling wire comm. 
    static uint8_t initialMsgIndex{ 0 };
    static bool initialMsgInFlight{ false };
    static bool msgHandled{ true };
    static bool appMsgReplyOK{ false };                                 // init


    Action slaveRequestNextAction{ Action::M_ACTION_NONE };

    // Take ONE globe event (if available) and process it in EVERY loop pass, whatever the wire comm state.
    // The ISR adds events to the event queue every millisecond. If a loop pass skips this step (for instance
    // while the initial messages wait for a slave that is still connecting to WiFi/MQTT), the queue fills up
    // and events are missed.
    getEventOrUserCommand();                                            // get ONE event; exit anyway if none available
    MsgType eventMsgTypeOut = processEvent();                           // message type that belongs to this event (M_MSG_NONE if none)

    if (!messageHandling.commEnabled()) {                               // even if slave app layer not yet active
        slaveRequestNextMsgTypeOut = M_MSG_NONE;   // keep initialized (once wire comm. is enabled, restart with initial messages) 
        nextMsgTypeOut = M_MSG_NONE;                                    // wire comm not enabled: the event message is not sent

        // control sending initial master messages after enabling wire comm. 
        initialMsgIndex = 0;
        initialMsgInFlight = false;
        msgHandled = true;
        appMsgReplyOK = false;
    }
    else {
        // priority 1: answer slave request (requested in last (slave reply) MSG_ACK message) by sending a message
        // the event message of this loop pass is not sent (status is sent again every second, telemetry every 4 seconds)
        if (slaveRequestNextMsgTypeOut != M_MSG_NONE) {
#if DEBUG_WIRE_MASTER
            Serial.println(F("** 1"));
#endif
            nextMsgTypeOut = slaveRequestNextMsgTypeOut; slaveRequestNextMsgTypeOut = M_MSG_NONE;
        }

        // priority 2: messages after startup
        // the event message of this loop pass is not sent (only ONE initial message may be in flight)
        else if (initialMsgIndex < initialMessagesCount) {
            if (msgHandled && (initialMsgIndex < initialMessagesCount)) {
#if DEBUG_WIRE_MASTER
                Serial.println(F("** 2"));
#endif
                nextMsgTypeOut = initialMessages[initialMsgIndex]; initialMsgInFlight = true;
            }
        }

        // priority 3: send the message that belongs to the event processed above (if any)
        else {
            nextMsgTypeOut = eventMsgTypeOut;
            if (nextMsgTypeOut != M_MSG_NONE) {
#if DEBUG_WIRE_MASTER
                Serial.println(F("** 3"));
#endif
            }
        }
    }    

    // during initial message phase, only ONE message is in flight at any one time -> sendAndReceiveMessage() arguments report status of LAST msg enqueued
    messageHandling.enqueueI2CmessageToSlave(nextMsgTypeOut);
    messageHandling.sendAndReceiveMessage(msgHandled, appMsgReplyOK);       // SEND and RECEIVE (returns 'no error' or master or slave message error number)
    messageHandling.dequeueI2CmessageFromSlave(slaveRequestNextMsgTypeOut, slaveRequestNextAction, dashboardIsAliveAt);   // if incoming i2c message available, dequeue
    handleActions(slaveRequestNextAction);

    if (initialMsgInFlight && msgHandled) {         // initial message in flight was handled ? (with or without error). Reset to 'not handled' 
        if (appMsgReplyOK) { initialMsgIndex++; }   // if valid reply received, add one to initial msg index
        initialMsgInFlight = false;                 // reset flag
    }

    // stop ring or alarm if contact with dashboard lost
    if (millis() - dashboardIsAliveAt > DASHBOARD_ALIVE_TIMEOUT) { visualRing.stopRing(); }

#if DEBUG_WIRE_COMM_MODE_STATUS
    writeStatus();
#endif

#else   // #if WITH_WIRE_COM
    getEventOrUserCommand();                        // get ONE event or assembled user command, exit anyway if none available
    processEvent();
    processCommand();                               // process command, if available
    writeStatus();                                  // print status to Serial and LCD (if connected)
    writeAttributeLabelAndValue();                  // print selGlobeAttribute label and value to Serial and LCD (if connected)
#endif   // #if WITH_WIRE_COM

    writeLedStrip();                                // write led strip on event      
    globeEvents.removeOldestChunk(ISRevent != eNoEvent);   // has an event been processed now ? remove from message queue
    ISRevent = eNoEvent;

    wdt_reset();                                    // reset watchdog timer
    resetHWwatchDog = true;                         // allow ISR to set ISR-IN-EXEC signal high then low (set low again in ISR). Tmax around 400mS                                                  
    idleLoop();                                     // only for idle time measuring. Results in slight jitter on start of ISR (+/- 10 micros)
}


/*
============================================================================
helper routines
============================================================================
*/

// ========== get either an event or a user command, but not both at the same time ==========

void getEventOrUserCommand() {
    ISRevent = eNoEvent;
    userCommand = uNoCmd;
    getISRevent();                                          // retrieve an event for processing, if available
#if !WITH_WIRE_COMM
    if (ISRevent == eNoEvent) { getCommand(); }             // if no event waiting to be processed and character(s) available, parse until command is complete or out of characters 
#endif
}


// ========== process a single ISR event ==========

void getISRevent() {
    // select an ISR event (greenwich, status change, second cue, blink, fast rate data events, ...) for processing
    // note that pressing and releasing HW buttons results in updating a character buffer, NOT in setting an event

    globeEvents.takeSnapshot(&globeEventSnapshot);          // current event status (active event data & statistics)
    ISRevent = globeEventSnapshot.activeEventType;          // event type to process now (oldest), if any

    // handle ISR events
    if (ISRevent != eNoEvent) {
        switch (ISRevent) {
        case eStatusChange: statusData = *(StatusData*)(globeEventSnapshot.activeMsgPtr); return;                   // status change
        case eGreenwich: greenwichData = *(GreenwichData*)(globeEventSnapshot.activeMsgPtr); return;                // Greenwich position event
        case eSecond: secondData = *(SecondData*)(globeEventSnapshot.activeMsgPtr); return;                         // second tick event
        case eFastRateData: fastRateDataPtr = (FastRateData*)(globeEventSnapshot.activeMsgPtr); return;             // 'fast rate data logging' event
        case eLedstripData: ledstripDataPtr = (LedstripData*)(globeEventSnapshot.activeMsgPtr);  return;            // led strip event
        case eStepResponseData: stepResponseDataPtr = (StepResponseData*)(globeEventSnapshot.activeMsgPtr); return; // step response event
        case eBlink: return;                                                                        // do nothing here (no data associated with event)
        }
    }
}


#if WITH_WIRE_COMM

// ========== execute actions requested by wire slave ==========

void handleActions(Action slaveRequestNextAction) {

    if (slaveRequestNextAction == M_ACTION_NONE) { return; }

    switch (slaveRequestNextAction) {
    case Action::M_ACTION_START_RING:
    {
        // initiate a ring sequence
        // <p1> times <p2> color changes, color change after <p3> steps, pause <p4> steps (one step is 128 ms - see .advinceRing())
        // The total ring time = ) x 128 ms (step time) = [(p1 x p2 x p3 + (p1 - 1) x p4] x 128 ms
        visualRing.startRing(5, 9, 2, 8, 0);        // 5 sequences of 9 color changes; alt. color duration = 2 steps; pause duration = 8 steps      
    }
    break;

    case Action::M_ACTION_START_ALARM:
    {
        // initiate an alarm sequence with a duration of approx. 3 minutes (note: 'sequences = 0 => until stopped manually)
        visualRing.startRing(231, 5, 1, 2, 1);      // 231 sequences of 5 color changes; color duration = 1 step; pause duration = 2 steps            
    }
    break;

    case Action::M_ACTION_STOP_RING:
    {
        // stop any ring or alarm that is underway
        visualRing.stopRing();
    }
    break;

    case M_ACTION_HEARTBEAT:
    case M_ACTION_NONE:
    {
        // do nothing
    }
    break;
    }
}

#else
// ========== parse multiple characters until either a command is complete OR no characters available (even if command is not yet complete) ==========

void getCommand() {

    // all user commands are 1 character, without the need for a CR or LF (both are ignored) because globe buttons do not have these keys
    // commands can take single-character parameters (currently, only one parameter, but this can be extended)
    // commands come either from key presses read from within the ISR or from the Serial interface
    // exit even if command is not complete, and  continue assembly in next main loop

    // command -1: no command to execute
    // commands 0 - 99: without parameters
    // command 100 - 199: with one parameter
    // command 200 - 299: with two parameters
    // command 999: command error

    // commandState: 0 = wait for new command, 1 = wait for command parameter 1, 9 = command complete, 10 = command error


    constexpr bool enterCmdUsingSeparators{ false };    // enter with separators: not useful because Globe keyboard has no keys to type in separators and CR
    char keyAscii{ 0 };

    static int commandBuffer{ 0 }, commandParam1Buffer{ 0 }, commandParam2Buffer{ 0 }, commandState{ 0 };

    userCommand = uNoCmd;                                                                                   // init: no assembled command yet

    do {
        readKey(&keyAscii);                                                                                 // from HW buttons AND from Serial

        if (keyAscii == 0) {
            return;                                                                                         // no character read
        }

        bool ignoreChar = ((keyAscii == (char)0x20) || (keyAscii == (char)0x0D) || (keyAscii == (char)0x0A)) && !enterCmdUsingSeparators; // space, CR, LF characters

        if ((keyAscii == (char)0x1B) || (keyAscii == '/')) {                                                // use ESC or '/' as abort characters
            commandState = 0;                                                                               // abort: wait for new command
        }

        else if (!ignoreChar) {
            switch (commandState) {
            case 0:                                                                                     // currently no command: read command
                commandBuffer = uNoCmd;
                if (keyAscii == '-') { commandBuffer = uPrevious; }                                     // previous
                else if (keyAscii == '+') { commandBuffer = uNext; }                                    // next
                else if ((keyAscii == 'e') || (keyAscii == 'E')) { commandBuffer = uEdit; }             // enter edit / end edit
                else if ((keyAscii == 'c') || (keyAscii == 'C')) { commandBuffer = uCancel; }
                else if ((keyAscii == 'u') || (keyAscii == 'U')) { commandBuffer = uUp; }
                else if ((keyAscii == 'd') || (keyAscii == 'D')) { commandBuffer = uDown; }
                else if ((keyAscii == 'r') || (keyAscii == 'R')) { commandBuffer = uReset; }
                else if ((keyAscii == 'a') || (keyAscii == 'A')) { commandBuffer = uShowAll; }          // show all parameters (Serial output only)
                else if ((keyAscii == 's') || (keyAscii == 'S')) { commandBuffer = uLive; }             // show / stop live values
                else if ((keyAscii == 't') || (keyAscii == 'T')) { commandBuffer = uTimeStamp; }        // time stamp (Serial output only) 
                else if (keyAscii == '?') { commandBuffer = uHelp; }
                else if ((keyAscii == 'm') || (keyAscii == 'M')) { commandBuffer = uMeasure; }          // measure (with or w/o step response)
                else if ((keyAscii == 'l') || (keyAscii == 'L')) { commandBuffer = uLedstripSettings; } // select led strip color cycle or cycle timing

                if ((commandBuffer == uPrevious) || (commandBuffer == uNext) || (commandBuffer == uDown) || (commandBuffer == uUp)
                    || (commandBuffer == uReset) || (commandBuffer == uEdit) || (commandBuffer == uCancel)) {
                    commandBuffer = commandBuffer + (selGlobeAttribute.attributeChangeMode ? uAttributeChangeMode : 0);
                }

                if ((commandBuffer >= 0) && (commandBuffer <= 99)) { commandState = 9; }                // these command take no parameter: signal 'command complete' if command detected
                else if (commandBuffer >= 100) { commandState = 1; }                                    // command takes at least 1 parameter: signal 'look for parameter 1'
                else { commandState = 10; }                                                             // unknown command: error
                break;

            case 1:                                                                                     // command needing 1 parameter has been read: read parameter
                // limit allowable characters for parameters (additional parameter checks depending on command: enter in execution block)
                commandParam1Buffer = -1;                                                               // no command parameter 1 yet: read 
                if ((keyAscii >= '0') && (keyAscii <= '9')) { commandParam1Buffer = ((uint8_t)keyAscii & B00001111); }
                else if (keyAscii == '-') { commandParam1Buffer = 20; }
                else if (keyAscii == '+') { commandParam1Buffer = 21; }
                else if (keyAscii == '=') { commandParam1Buffer = 22; }
                else if (((keyAscii >= 'A') && (keyAscii <= 'Z')) || ((keyAscii >= 'a') && (keyAscii <= 'z'))) { commandParam1Buffer = keyAscii & ~0x20; }

                if (commandParam1Buffer >= 0) {
                    if (commandBuffer <= 199) { commandState = 9; }                                     // command takes 1 parameter only: signal 'command complete' if command detected
                    else { commandState = 2; }                                                          // command takes at least one additional parameter: signal 'look for parameter'
                }
                else { commandState = 10; }                                                             // illegal parameter value: error
                break;

            case 2:
                commandParam2Buffer = -1;                                                               // no command parameter 1 yet: read 
                if ((keyAscii >= '0') && (keyAscii <= '9')) { commandParam2Buffer = ((uint8_t)keyAscii & B00001111); }

                if (commandParam2Buffer >= 0) { commandState = 9; }
                else { commandState = 10; }                                                             // illegal parameter value: error
                break;

            }
        }

        if (commandState == 9) {                                                                            // command assembled
            userCommand = commandBuffer;

            commandParam1 = commandParam1Buffer;
            commandParam2 = commandParam2Buffer;
            commandState = 0;
        }

        else if (commandState == 10) {                                                                      // command error
            userCommand = uUnknownCmd;
            commandState = 0;
        }

    } while (commandState != 0);
}


// ========== execute a user command (except printing) ==========

void processCommand() {
    if (userCommand == uNoCmd) { return; }

    bool commandParamError{ false };
    bool doSaveParams{ false };

    switch (userCommand) {
        // zero-parameter commands
    case uEdit:                                                     // edit item
        selGlobeAttribute.attributeChangeMode = (globeMetrics_editableFlags & (1L << selGlobeAttribute.attributeIndex));
        if (!selGlobeAttribute.attributeChangeMode) { break; }      // item is not editable

    case uPrevious:                                                 // previous item
    case uNext:                                                     // next item
        if (userCommand == uPrevious) { selGlobeAttribute.attributeIndex--; }
        else if (userCommand == uNext) { selGlobeAttribute.attributeIndex++; }
        selGlobeAttribute.attributeIndex = (selGlobeAttribute.attributeIndex + globeMetricsCount) % globeMetricsCount;

        switch (selGlobeAttribute.attributeIndex) {
        case attributeIndex_gainAdjust: selGlobeAttribute.attributeValue = pidSettings.gainAdjustSteps; break;
        case attributeIndex_intTimeConstAdjust: selGlobeAttribute.attributeValue = pidSettings.intTimeCstAdjustSteps; break;
        case attributeIndex_difTimeConstAdjust: selGlobeAttribute.attributeValue = pidSettings.difTimeCstAdjustSteps; break;
        case attributeIndex_coilPhaseAdjust: selGlobeAttribute.attributeValue = (int)phaseAdjustSteps; break;
        default: selGlobeAttribute.attributeValue = globeMetrics[selGlobeAttribute.attributeIndex]; break;
        }
        break;

    case uCancel:                                       // cancel: no function if not in aatribute value change mode
        break;

    case uShowAll:                                      // show all values once: yes / no
        break;

    case uLive:                                         // show values continuously: yes / no
        showLiveValues = !showLiveValues;
        break;

    case uTimeStamp:                                    // time stamp
        break;

    case uHelp:                                         // show help
        break;

    case uReset + uAttributeChangeMode:                 // select default value (not for rotation time)
    {
        switch (selGlobeAttribute.attributeIndex) {
        case attributeIndex_gainAdjust:
        case attributeIndex_intTimeConstAdjust:
        case attributeIndex_difTimeConstAdjust:
            selGlobeAttribute.attributeValue = centerPointStep; break;
        case attributeIndex_coilPhaseAdjust:
            selGlobeAttribute.attributeValue = 0; break;
        }
    }
    break;

    case uDown:                                         // decrement current value of attribute                    
    case uDown + uAttributeChangeMode:
    case uPrevious + uAttributeChangeMode:

    case uUp:                                           // increment current value of attribute 
    case uUp + uAttributeChangeMode:
    case uNext + uAttributeChangeMode:
    {
        bool down = (userCommand == uDown) || (userCommand == (uDown + uAttributeChangeMode)) || (userCommand == (uPrevious + uAttributeChangeMode));
        bool immediateSave = ((userCommand == uDown) || (userCommand == uUp));

        if (!(globeMetrics_editableFlags & (1L << selGlobeAttribute.attributeIndex))) { break; }; // if item is not editable, break

        // only for seleced settings (PID & rotation controller)
        switch (selGlobeAttribute.attributeIndex) {
        case attributeIndex_gainAdjust:
        case attributeIndex_intTimeConstAdjust:
        case attributeIndex_difTimeConstAdjust:
        {
            if (down) { if (selGlobeAttribute.attributeValue > 0) { selGlobeAttribute.attributeValue--; } }
            else { if (selGlobeAttribute.attributeValue < settingSteps) { selGlobeAttribute.attributeValue++; } }
        }
        break;

        case attributeIndex_coilPhaseAdjust:
        {
            if (down) { if (selGlobeAttribute.attributeValue > 0) { selGlobeAttribute.attributeValue--; } else { selGlobeAttribute.attributeValue = 179; } }    // max. is 179 (x2 = 358 degrees)
            else { if (selGlobeAttribute.attributeValue < 179) { selGlobeAttribute.attributeValue++; } else { selGlobeAttribute.attributeValue = 0; } }
        }
        break;

        default:
            const int attributeListLength = (int)pgm_read_byte(&globeMetrics_listLengths[selGlobeAttribute.attributeIndex]);

            // sanitize
            if (selGlobeAttribute.attributeValue < 0) { selGlobeAttribute.attributeValue = 0; }
            else if (selGlobeAttribute.attributeValue >= attributeListLength) { selGlobeAttribute.attributeValue = attributeListLength - 1; }

            if (down) { if (selGlobeAttribute.attributeValue > 0) { selGlobeAttribute.attributeValue--; } }
            else { if (selGlobeAttribute.attributeValue < attributeListLength - 1) { selGlobeAttribute.attributeValue++; } }
            break;
        }

        if (immediateSave) {
            switch (selGlobeAttribute.attributeIndex) {
            case attributeIndex_gainAdjust:         pidSettings.gainAdjustSteps = selGlobeAttribute.attributeValue; break;
            case attributeIndex_intTimeConstAdjust: pidSettings.intTimeCstAdjustSteps = selGlobeAttribute.attributeValue; break;
            case attributeIndex_difTimeConstAdjust: pidSettings.difTimeCstAdjustSteps = selGlobeAttribute.attributeValue; break;
            case attributeIndex_coilPhaseAdjust:    phaseAdjustSteps = (uint8_t)selGlobeAttribute.attributeValue; break;
            }
            globeMetrics[selGlobeAttribute.attributeIndex] = selGlobeAttribute.attributeValue;
            doSaveParams = true;
        }
    }
    break;

    case uEdit + uAttributeChangeMode:                                    // exit edit mode (and save)
        switch (selGlobeAttribute.attributeIndex) {
        case attributeIndex_gainAdjust:         pidSettings.gainAdjustSteps = selGlobeAttribute.attributeValue; break;
        case attributeIndex_intTimeConstAdjust: pidSettings.intTimeCstAdjustSteps = selGlobeAttribute.attributeValue; break;
        case attributeIndex_difTimeConstAdjust: pidSettings.difTimeCstAdjustSteps = selGlobeAttribute.attributeValue; break;
        case attributeIndex_coilPhaseAdjust:    phaseAdjustSteps = (uint8_t)selGlobeAttribute.attributeValue; break;
        }
        globeMetrics[selGlobeAttribute.attributeIndex] = selGlobeAttribute.attributeValue;
        selGlobeAttribute.attributeChangeMode = false;
        doSaveParams = true;
        break;

    case uCancel + uAttributeChangeMode:                                  // cancel edit mode 
        switch (selGlobeAttribute.attributeIndex) {
        case attributeIndex_gainAdjust: selGlobeAttribute.attributeValue = pidSettings.gainAdjustSteps; break;
        case attributeIndex_intTimeConstAdjust: selGlobeAttribute.attributeValue = pidSettings.intTimeCstAdjustSteps; break;
        case attributeIndex_difTimeConstAdjust: selGlobeAttribute.attributeValue = pidSettings.difTimeCstAdjustSteps; break;
        case attributeIndex_coilPhaseAdjust: selGlobeAttribute.attributeValue = (int)phaseAdjustSteps; break;
        }
        selGlobeAttribute.attributeValue = globeMetrics[selGlobeAttribute.attributeIndex];
        selGlobeAttribute.attributeChangeMode = false;
        break;

        // one-parameter commands
    case uMeasure:
        commandParamError = !((commandParam1 == 0) || (commandParam1 == 1));
        if (!commandParamError) {
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
                applyStep = (commandParam1 == 1);
                if (printPIDtimeCounter > printPIDperiod) { printPIDtimeCounter = 0; }  // start printing: only when currently stopped
            }
        }
        break;

        // two-parameter commands
    case uLedstripSettings:
        commandParamError = !((commandParam1 == 'C') && (commandParam2 >= cLedstripOff) && (commandParam2 <= cRedGreenBlue));
        if (!commandParamError) { setColorCycle((uint8_t)commandParam2, ledStripSettings.ledCycleSpeed); }
        else {
            commandParamError = !((commandParam1 == 'T') && (commandParam2 >= cLedstripVeryFast + 1) && (commandParam2 <= cLedStripVerySlow + 1));
            if (!commandParamError) { setColorCycle((uint8_t)ledStripSettings.ledEffect, commandParam2 - 1); }
        }
        break;

        // command error
    case uUnknownCmd:                                               // signal unknown command
        break;
    } // switch

    if (doSaveParams) { saveAndUseGlobeAttribute(selGlobeAttribute.attributeIndex, selGlobeAttribute.attributeValue); }

    if (commandParamError) { userCommand = uUnknownCmd; }               // command parameter error
}
#endif

// ========== process an event (except printing) ==========

#if WITH_WIRE_COMM
MsgType processEvent() {
#else
void processEvent() {
#endif
    constexpr int averagingPeriodsMagnetLoad{ 10 };
    constexpr long maxOnCycles = (long)((averagingPeriodsMagnetLoad * 256 * fastDataRateSamplingPeriods * timer1Top) * 0.8);               // can normally not occur, but as this concerns safety ...
    constexpr int tempTimeCst_BinaryFractionDigits{ 16 };
    constexpr long tempTimeCst1024 = (long)(samplingPeriod * fastDataRateSamplingPeriods * (1L << tempTimeCst_BinaryFractionDigits));      // temp time cst * 2^n for added accuracy (long integer)

    static uint8_t fastRateDataEventCounter{ 0 };                                                   // overflows at 255
    static long partialSumMagnetOnCycles{ 0 };
    static long movingSumMagnetOnCycles{ 0 };
    static long sumMagnetOnCycles[averagingPeriodsMagnetLoad] = { 0 };

#if WITH_WIRE_COMM
    constexpr uint8_t clockDivider4_bitMask = 0b11;
    constexpr uint8_t clockDivider8_bitMask = 0b0111;
    constexpr uint8_t clockDivider16_bitMask = 0b1111;

    MsgType msgTypeOut = MsgType::M_MSG_NONE;
#endif

    // first order filters below are implemented as integrator with negative feedback: 
    // y(k)   =   sampling period / time constant * sigma(x(k) - y(k-1))   =   y(k-1) + sampling period / time constant * (x(k) - y(k-1))
    // sampling period expressed in seconds / time constant 1 second (5 seconds for vertical position error signal and temp. reading)

    switch (ISRevent) {

        // ========== event fires when a status change occurs ==========
    case eStatusChange:
    {
        if (!statusData.isFloating) { smoothedMeasurements.errSignalMagnitudeSmooth = 0.f; }    // globe currently not floating ? reset smoothed error value immediately
#if WITH_WIRE_COMM
        msgTypeOut = MsgType::M_MSG_STATUS;                                 // status change ? Send status message immediately
#endif
    }
    break;

    // ========== event fires when the globe completes one 360 degrees turn ==========
    case eGreenwich:
    {
#if WITH_WIRE_COMM
        msgTypeOut = MsgType::M_MSG_GREENWICH;
#endif
    }
    break;

    // ========== event fires every every 128 ms ==========
    case eFastRateData:
    {                                                                       // data provided at a high rate (every 128 milliseconds)
#if WITH_WIRE_COMM
        msgTypeOut = MsgType::M_MSG_NONE;
#endif

        // feed idle time, ISR duration, magnet ON cycles and error signal totaled in fastDataRateSamplingPeriods to smoothing filters
        // -> NOTE that at this stage, the smoothed values are NOT AVERAGES BUT SUMS 
        smoothedMeasurements.idleLoopMicrosSmooth += ((((float)fastRateDataPtr->sumIdleLoopMicros) - smoothedMeasurements.idleLoopMicrosSmooth) * (samplingPeriod * fastDataRateSamplingPeriods / 1.0F));
        smoothedMeasurements.ISRdurationSmooth += ((((float)fastRateDataPtr->sumISRdurations) - smoothedMeasurements.ISRdurationSmooth) * (samplingPeriod * fastDataRateSamplingPeriods / 1.0F));
        smoothedMeasurements.magnetOnCyclesSmooth += ((((float)fastRateDataPtr->sumMagnetOnCycles) - smoothedMeasurements.magnetOnCyclesSmooth) * (samplingPeriod * fastDataRateSamplingPeriods / 1.0F));
        smoothedMeasurements.errSignalMagnitudeSmooth += ((((float)fastRateDataPtr->sumErrSignalMagnitude) - smoothedMeasurements.errSignalMagnitudeSmooth) * (samplingPeriod * fastDataRateSamplingPeriods / 5.0F));

        // feed temp. sensor reading to smoothing filter
        // TMP36 sensor: 10 mV per °C, 750 mV at 25 °C : 1 ADC step * 5000 mV / 1024 steps *  1 °C / 10 mV = 0.488 °C which gives sufficient accuracy for safety purposes
        // tempSmooth: in °C * 100
        long temp = ((fastRateDataPtr->sumADCtemp * 500/*mV at 0°C*/ * 100L /*in °C x 100*/ - ((long)ADCvolt << 10)/*mV/step*/) >> 10);     // convert to degrees Celsius x 100 (multiply or divide by 1024 = ADC resolution: shift 10 bits)
        long tempSm = tempSmooth + ((((temp - tempSmooth) * tempTimeCst1024) / 5L) >> tempTimeCst_BinaryFractionDigits);
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {                         // note that (volatile) 'tempSmooth' is read back to ISR for safety check high temperature
            tempSmooth = tempSm;
        }
        smoothedMeasurements.tempSmooth = tempSm;

        partialSumMagnetOnCycles += fastRateDataPtr->sumMagnetOnCycles;
        fastRateDataEventCounter++;                                 // overflows at 255 idle events = 255 * 128 mS, period = 32768 milliseconds
        if (fastRateDataEventCounter == 0) {
            movingSumMagnetOnCycles = movingSumMagnetOnCycles + partialSumMagnetOnCycles - sumMagnetOnCycles[averagingPeriodsMagnetLoad - 1];   // spans more than 5 minutes
            for (int i = averagingPeriodsMagnetLoad - 2; i >= 0; i--) { sumMagnetOnCycles[i + 1] = sumMagnetOnCycles[i]; }
            sumMagnetOnCycles[0] = partialSumMagnetOnCycles;
            partialSumMagnetOnCycles = 0;
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {                     // highLoad is passed back to ISR for safety check high magnet load
                highLoad = (movingSumMagnetOnCycles >= maxOnCycles);
            }
        }

        // if a ring is in progress: advance one step, which is '128 ms' as this routine is called every 128 ms
        visualRing.advanceRingOneStep();

#if WITH_WIRE_COMM
        // send ping (early detection of slave request to send data) every 128 ms (... >> 7), except when status is sent
        if (((fastRateDataPtr->eventMillis >> 7) & clockDivider8_bitMask)) { msgTypeOut = MsgType::M_MSG_PING; }
        else { msgTypeOut = MsgType::M_MSG_STATUS; }                // send status every second (every 8th 128ms cue)
#endif    
    }
    break;


    // ========== event fires every every second ==========
    case eSecond:
    {
#if WITH_WIRE_COMM
        // distribute less urgent messages (telemetry and comm. stats) over time
        // several telemetry and stat message types are triggered by the second cue: space different messages in time in order not to fill the 'wire tx queue completely 

        // ---------- telemetry messages sent every 4 seconds ----------
        // second i x 4 (second 0, 4, 8, ...)
        if (!(secondData.eventSecond & clockDivider4_bitMask)) { msgTypeOut = MsgType::M_MSG_TELEMETRY; }


        // ---------- extended telemetry and stat messages sent every 16 seconds, spaced in time and NOT concurrent with other stat messages  ----------
        switch (secondData.eventSecond & clockDivider16_bitMask) {          // 0, 1,... 15, 0, 1...
        case 0b0001: msgTypeOut = MsgType::M_MSG_TELEMETRY_EXTRA; break;    // second i x 16 + 1 (1, 17, 33, ...) 
        case 0b0101: msgTypeOut = MsgType::M_MSG_SEND_STATS; break;         // second i x 16 + 5 (5, 21, 37, ...)
        case 0b0110: msgTypeOut = MsgType::M_MSG_RECEIVE_STATS; break;      // second i x 16 + 6 (6, 22, 38, ...)
        }
#endif
        /*
        // capture two resets in sequence
        if (secondData.eventSecond == 3) {    // 3 seconds after reset
            eeprom_update_byte((uint8_t*)eepromByteIndex_3secondCue, (uint8_t)0);    // time after reset is longer than 3 seconds
        }
        */
    }
    break;


    // ========== no event ==========
    default:        // including eNoEvent
    {
#if WITH_WIRE_COMM
        msgTypeOut = MsgType::M_MSG_NONE;
#endif
    }
    break;
    }

#if WITH_WIRE_COMM
    return msgTypeOut;
#else
    return;               // dummy return value
#endif
}


// ========== check switch settings ==========

void checkSwitches(bool forceSwitchCheck /* = false */) {               // if SW3 to SW0 to be interpreted as switches only (instead of buttons)

    uint8_t currentSwitchStates{};
    static uint8_t prevSwitchStates{};

    currentSwitchStates = switchStates;

    if (forceSwitchCheck || (currentSwitchStates != prevSwitchStates)) {
        prevSwitchStates = currentSwitchStates;

        // here comes code for signal SW4, if used (is never interpreted as button)
        // ...

        if (switchesSetLedstrip) {                                      // set led strip cycle and timing                                
            // signal SW3 to SW0: set led strip cycle and timing
            // bit 3210: 
            // 00cc -> color cycle 0 to 3 (OFF or cst color), do not change led strip timing
            // 01tt -> color cycle 4 (white blue), timing 1 to 4
            // 10tt -> color cycle 5 (red green blue), timing 1 to 4
            // 11xx -> do not change led strip cycle and timing

            uint8_t sw = (currentSwitchStates >> 2) & (uint8_t)0x0F;
            if (sw <= 3) {                                              // led strip OFF or cst brightness: set cycle only, keep current timing
                setColorCycle(sw, ledStripSettings.ledCycleSpeed);      // see enum: cLedstripOff = 0, cCstBrightWhite = 1, cCstBrightMagenta = 2, cCstBrightBlue = 3
            }
            else if (sw <= B00001011) {                                 // led strip sequence white blue or red green blue : set cycle and timing
                uint8_t colorCycle = (sw >> 2) + cWhiteBlue - 1;
                uint8_t colorTiming = (sw & B00000011);
                setColorCycle(colorCycle, colorTiming);
            }
            forceWriteLedstripSpecs = true;
        }

        else if (switchesSetRotationTime || switchesSetHallmVoltRef) {  // set rotation time or vertical position setpoint
            // signal SW3 to SW0: set rotation time according to values stored
            uint8_t sw = (currentSwitchStates >> 2) & (uint8_t)0x0F;
            selGlobeAttribute.attributeIndex = switchesSetRotationTime ? attributeIndex_rotTimes : attributeIndex_hallmVoltRefs;    // parameter = rotation time or hall mV ref ?
            int cnt = (int)pgm_read_byte(&globeMetrics_listLengths[selGlobeAttribute.attributeIndex]);                                                   // No of defined rotation times 
            selGlobeAttribute.attributeValue = (sw >= cnt) ? 0 : sw;                                                                // if not in valid range, take first in list
            saveAndUseGlobeAttribute(selGlobeAttribute.attributeIndex, selGlobeAttribute.attributeValue);
        }
    }
}


// ========== regularly checks the number of RAM bytes never touched by stack or heap since reset ('stack high-water mark') to Serial ==========

void checkUnusedRam() {
    // print the high-water mark only in two situations: (1) after reset (unconditionally), and (2) the number of untouced bytes went down  
    // check every 10 seconds  
    static bool isInitialStackReport{ true };
    static unsigned long lastTimeCheck = 0;
    if (isInitialStackReport || (millis() - lastTimeCheck >= 10000)) {      // force an initial report; continue checking every 10 seconds
        lastTimeCheck = millis();
        uint16_t stackStillUnusedNow = stackUnused();                       // number of bytes never touched by stack or heap since last reset

        if (isInitialStackReport || (stackStillUnusedNow < stackUnusedSincePowerOn)) {
            stackUnusedSincePowerOn = stackStillUnusedNow;
            isInitialStackReport = false;
#if PRINT_UNTOUCHED_RAM
            uint32_t sec{ 0 };
            uint32_t mS = globeTime.getMillis(&sec);
            Serial.print(F("-- at "));
            formatTime(true, sec, mS);
            Serial.print(F(": unused RAM since last power on (bytes): "));
            Serial.println(stackUnusedSincePowerOn);
            Serial.println();
#endif
        }
    }
}


#if WITH_WIRE_COMM

#if DEBUG_WIRE_COMM_MODE_STATUS

// ========== write status and other info to LCD and Serial ==========
void writeStatus() {

    if ((ISRevent != eGreenwich) && (ISRevent != eStatusChange) && (ISRevent != eSecond)) { return; }
    // line 1: print event name (second event: add parentheses instead of leading and trailing '++')
    Serial.println((ISRevent == eGreenwich) ? F("++ Greenwich event ++") : (ISRevent == eStatusChange) ? F("++ Status change event ++") : F("(Second event)"));

    uint32_t event_mS = (ISRevent == eGreenwich) ? greenwichData.eventMilliSecond : (ISRevent == eStatusChange) ? statusData.eventMilliSecond : 0;
    uint32_t event_sec = (ISRevent == eGreenwich) ? greenwichData.eventSecond : (ISRevent == eStatusChange) ? statusData.eventSecond : secondData.eventSecond;

    // line 2: print event time
    formatTime(true, event_sec, event_mS);           // time of this event (days, hh:mm:ss, ms)
    Serial.println();

    // line 3: print status
    if (statusData.errorCondition == errNoError) {
        switch (statusData.rotationStatus) {
        case rotNoPosSync: strcpy_P(shortText, statusData.isFloating ? ((targetGlobeRotationTime == 0) ? str_rotationOff : str_noPosSync) : str_notFloating); break;
        case rotFreeRunning: strcpy_P(shortText, str_freeRunning); break;
        case rotMeasuring: strcpy_P(shortText, str_measuring); break;
        case rotUnlocked: strcpy_P(shortText, str_notLocked); break;
        case rotLocked: strcpy_P(shortText, str_locked); break;
        default: strcpy_P(shortText, str_unknown); break;
        }
    }

    else {
        switch (statusData.errorCondition) {
        case errDroppedGlobe: strcpy_P(shortText, str_ErrDroppedGlobe); break;
        case errStickyGlobe: strcpy_P(shortText, str_ErrStickyGlobe); break;
        case errMagnetLoad: strcpy_P(shortText, str_ErrOverload); break;
        case errTemp: strcpy_P(shortText, str_ErrTemp); break;
        default: strcpy_P(shortText, str_ErrUnknown); break;
        }
    }
    Serial.print(F("Status: "));     Serial.println(shortText);

    // next lines: print metrics, telemetry, ...
    for (long attributeIndex = 0; attributeIndex < globeMetricsCount; attributeIndex++) {
        int attributeValue = globeMetrics[attributeIndex];
        strcpy_P(shortText, (char*)pgm_read_word(&(globeMetricsLabels[attributeIndex]))); // selected attribute label
        Serial.print(shortText);
        printAttributeValue(Serial, attributeIndex, attributeValue);
        Serial.println();
    }

    // next lines: print led status and missed event count
    Serial.print(F("led effect>    ")); Serial.println(ledStripSettings.ledEffect);        // '>': setting
    if (ledStripSettings.ledEffect >= cWhiteBlue) {
        Serial.print(F("led timing>    ")); Serial.println(ledStripSettings.ledCycleSpeed + 1); Serial.println();
    }
}
#endif  // #if DEBUG_WIRE_COMM_MODE_STATUS


#else   // #if WITH_WIRE_COMM ... #else
// ========== write status and other info to LCD and Serial ==========
void writeStatus() {

    if ((ISRevent == eNoEvent) && (userCommand == uNoCmd)) { return; }

    if ((userCommand == uShowAll) || (userCommand == uTimeStamp)) {                         // time stamp (actual time) needed ?
        uint32_t sec{ 0 };
        uint32_t mS = globeTime.getMillis(&sec);
        strcpy_P(longText, str_timeStamp);
        Serial.print(longText);
        formatTime(true, sec, mS);
        Serial.println();
    }

    bool refreshStatus = ((ISRevent == eStatusChange) || (userCommand == uShowAll));        // user command Show all: print status as well  
    if (refreshStatus) {
        lcd.setCursor(0, 0);
        lcd.print(strcpy_P(shortText, str_empty16));

        if (statusData.errorCondition == errNoError) {
            switch (statusData.rotationStatus) {
            case rotNoPosSync: strcpy_P(shortText, statusData.isFloating ? ((targetGlobeRotationTime == 0) ? str_rotationOff : str_noPosSync) : str_notFloating); break;
            case rotFreeRunning: strcpy_P(shortText, str_freeRunning); break;
            case rotMeasuring: strcpy_P(shortText, str_measuring); break;
            case rotUnlocked: strcpy_P(shortText, str_notLocked); break;
            case rotLocked: strcpy_P(shortText, str_locked); break;
            }
        }

        else {
            switch (statusData.errorCondition) {
            case errDroppedGlobe: strcpy_P(shortText, str_ErrDroppedGlobe); break;
            case errStickyGlobe: strcpy_P(shortText, str_ErrStickyGlobe); break;
            case errMagnetLoad: strcpy_P(shortText, str_ErrOverload); break;
            case errTemp: strcpy_P(shortText, str_ErrTemp); break;
            }
        }

        lcd.setCursor(0, 0);
        lcd.print(shortText);

        strcat(strcat(strcpy(longText, "++ "), shortText), ((userCommand == uShowAll) ? " ++" : " ("));
        Serial.print(longText);
        if (ISRevent == eStatusChange) {
            formatTime(true, statusData.eventSecond, statusData.eventMilliSecond);           // time of this status change (which is a little earlier than globeTime.getMillis(), giving the current time)
            Serial.print(F(") ++"));
        }
        Serial.println();
    }

    if (userCommand == uShowAll) {                                                          // Print all attributes to Serial
        for (long attributeIndex = 0; attributeIndex < globeMetricsCount; attributeIndex++) {
            int attributeValue = globeMetrics[attributeIndex];
            strcpy_P(longText, (char*)pgm_read_word(&(globeMetricsLabels[attributeIndex]))); // selGlobeAttribute label
            Serial.print(longText);
            printAttributeValue(Serial, attributeIndex, attributeValue); Serial.println();
        }
        Serial.println();
    }

    if ((userCommand == uShowAll) || (userCommand == uLedstripSettings) || forceWriteLedstripSpecs) {    // change led strip cycle
        if ((userCommand == uLedstripSettings) || (forceWriteLedstripSpecs && (ISRevent != eStatusChange))) { Serial.println(); }
        forceWriteLedstripSpecs = false;

        Serial.print(strcpy_P(longText, str_colorCycle)); Serial.print(ledStripSettings.ledEffect);
        if (ledStripSettings.ledEffect >= cWhiteBlue) {
            Serial.print(F(", timing ")); Serial.print(ledStripSettings.ledCycleSpeed + 1);
        }
        Serial.println(); Serial.println();
    }

    else if (userCommand == uLive) {                                                        // show or stop printing live values
        Serial.println();
        Serial.println(strcpy_P(longText, showLiveValues ? str_showLive : str_stopLive));
    }

    else if (userCommand == uTimeStamp) {                                                   // write time stamp (actual time)
        // nothing else to do
    }

    else if (userCommand == uHelp) {                                                        // print help string
        Serial.println();
        Serial.println(strcpy_P(longText, str_help1));
        Serial.println(strcpy_P(longText, str_help2));
        Serial.println();
    }

    else if (userCommand == uMeasure) {
        Serial.println();
        Serial.println(strcpy_P(longText, str_stepResponse));
    }

    else if (userCommand == uUnknownCmd) {                                                  // signal unrecognized command
        /*
        Serial.println();
        Serial.println(strcpy_P(longText, str_cmdError));
        */
    }

    // step response test (note that if printing a lot of data every millisecond, and combining with other commands: risk of missing events)
    else if (ISRevent == eStepResponseData) {
        if (stepResponseDataPtr->count <= printPIDperiod) {
            Serial.print(stepResponseDataPtr->count); Serial.print(';'); Serial.print(stepResponseDataPtr->hallReading_ADCsteps); Serial.print(';');
            Serial.print((stepResponseDataPtr->count == 1) ? 0 : stepResponseDataPtr->TTTcontrOut);
            if (stepResponseDataPtr->count == 1) { Serial.print(';'); Serial.print(firstFullAccIntTerm); }
            Serial.println();
        }
        else {
            Serial.println();
            Serial.println(str_stepResponseEnd);
            Serial.println();
        }
    }
}


// ========== write a 'selGlobeAttribute' label and its value to LCD and Serial ==========

void writeAttributeLabelAndValue() {

    static bool blinkingTextNowOn{ true }, blinkEnabled{ false };                           // blinking values on LCD

    if (ISRevent == eBlink) { blinkingTextNowOn = false; }
    else if (ISRevent == eSecond) { blinkingTextNowOn = true; }
    blinkEnabled = selGlobeAttribute.attributeChangeMode;                                   // blink if user is changing values

    // selGlobeAttribute value type ?
    bool isSetValue = (globeMetrics_editableFlags & (1L << selGlobeAttribute.attributeIndex));// setting that can be changed by user  
    bool isRotationValue = ((selGlobeAttribute.attributeIndex == 1) || (selGlobeAttribute.attributeIndex == 2) || (selGlobeAttribute.attributeIndex == 10)); // value to print is provided by last Greenwich event
    bool isLiveValue = !(isSetValue || isRotationValue);                                    // all other values

    // refresh LCD ?
    bool LCDeraseValue = ((ISRevent == eBlink) && (!blinkingTextNowOn) && blinkEnabled);

    bool LCDwriteValue = (ISRevent == eStatusChange)
        || ((ISRevent == eGreenwich) && isRotationValue)
        || ((ISRevent == eSecond) && (isLiveValue || blinkEnabled))                         // if blink is enabled, value needs to be rewritten now as well
        || ((userCommand >= 0) && (blinkingTextNowOn || !blinkEnabled));                    // if blink is enabled, do not write value while screen is erased

    // refresh Serial ?
    bool SerialWriteValue = ((ISRevent == eStatusChange) && !(isRotationValue && statusData.isGreenwich))   // if linked Greenwich event, do not write rotation value now
        || (showLiveValues && ((ISRevent == eGreenwich) && isRotationValue))
        || (showLiveValues && ((ISRevent == eSecond) && isLiveValue))
        || ((userCommand >= 0) && (userCommand != uMeasure));

    if (ISRevent == eStepResponseData) { SerialWriteValue = SerialWriteValue || (stepResponseDataPtr->count > printPIDperiod); }    // pointer is only defined if step response event

    if (!(LCDeraseValue || LCDwriteValue || SerialWriteValue)) { return; }

    strcpy_P(longText, (char*)pgm_read_word(&(globeMetricsLabels[selGlobeAttribute.attributeIndex])));                              // selGlobeAttribute label

    if (LCDeraseValue) {                                                                    // blink
        lcd.setCursor(0, 1);
        lcd.print(longText);
    }
    if (LCDwriteValue) {
        lcd.setCursor(0, 1);
        lcd.print(longText);
        // !!!! new version of printAttributeValue(...) not yet tested for LCD !!!!
        printAttributeValue(lcd, selGlobeAttribute.attributeIndex, selGlobeAttribute.attributeValue);
    }

    if (SerialWriteValue) {
        Serial.print(longText);
        printAttributeValue(Serial, selGlobeAttribute.attributeIndex, selGlobeAttribute.attributeValue);          // selGlobeAttribute value

        // adjusting values ? print help text
        strcpy_P(longText, (selGlobeAttribute.attributeIndex > attributeIndex_gainAdjust) ? str_editValueWithDefault : str_editValue);
        Serial.println(selGlobeAttribute.attributeChangeMode ? longText : "");
    }
}
#endif    // #if WITH_WIRE_COMM


// ========== fetch a 'selGlobeAttribute' value ==========

void printAttributeValue(Print & print, long attributeIndex, int attributeValue) {
    long paramValue{ 0 };                                   // !!! do not define variables within a case clause unless you put the case clause in curly brackets
    uint16_t days;
    uint8_t hours, mn, sec;

    switch (attributeIndex) {
    case 0: {                                               // set rotation time
        paramValue = pgm_read_word(globeMetrics_valueListsPointers[attributeIndex] + attributeValue);
        if (paramValue == 0) { print.print(F("    off")); }
        else { printFloatPad(print, ((float)paramValue) / 1000., 6, 2); print.print('s'); }
        break;
    }

    case 1: {                                               // actual rotation time
        if (statusData.rotationStatus < rotUnlocked) { print.print(F(" --.--s")); }   // from latest status change event before write
        else { printFloatPad(print, ((float)greenwichData.globeRotationTime) / 1000., 6, 2); print.print('s'); }
        break;
    }

    case 2: {                                               // change v2.00: globe lead (-) /lag (+) with respect to rotating magnetic field (coils), in seconds
        if (statusData.rotationStatus != rotLocked) { print.print(F("   -.--s")); }      // from latest status change event before write
        else { printFloatPad(print, ((float)greenwichData.globeBehindCoilField_time) / 1000., 7, 2); print.print('s'); }
        break;
    }

    case 3: {                                                // time globe rotation is locked to rotating magnetic field
        formatTime(false, (statusData.rotationStatus == rotLocked ? secondData.lockedSecond : 0), 0, &days, &hours, &mn);
        if (days > 0) { printUnsignedLongPad(print, days, 3); print.print('d'); printUnsignedLongPad(print, hours, 2); print.print('h'); }
        else { printUnsignedLongPad(print, hours, 3); print.print('h'); printUnsignedLongPad(print, mn, 2); print.print('m'); }
        break;
    }

    case 4: {                                                // time globe is floating
        formatTime(false, (statusData.isFloating ? secondData.liftingSecond : 0), 0, &days, &hours, &mn, &sec);
        if (days > 0) { printUnsignedLongPad(print, days, 3); print.print('d'); printUnsignedLongPad(print, hours, 2); print.print('h'); }
        else { printUnsignedLongPad(print, hours, 3); print.print('h'); printUnsignedLongPad(print, mn, 2); print.print('m'); }
        break;
    }

    case 5: {                                               // temperature
        printFloatPad(print, ((float)tempSmooth) / 100., 5, 1);
        print.print(degreesSymbol);
        break;
    }

    case 6: {                                               // avg duty cycle
        // divide by sampling periods to get average ON cycles, divide by magnet cycles available to get ratio, x 100%
        printFloatPad(print, (smoothedMeasurements.magnetOnCyclesSmooth / fastDataRateSamplingPeriods) * 100. / ((float)timer1Top), 5, 1); // in tenths of percent
        print.print(F("%"));
        break;
    }

    case 7: {                                               // globe lifting: reference for hall detector in milliVolt as read by Arduino (sensor value x analog gain)
        paramValue = pgm_read_word(globeMetrics_valueListsPointers[attributeIndex] + attributeValue);
        printUnsignedLongPad(print, (uint32_t)paramValue, 5);
        print.print(F("mV"));
        break;
    }
    case 8: {                                               // error signal variance in milliVolt as read by Arduino (sensor value x analog gain)
        if (!statusData.isFloating) {                       // from latest fast rate update event before write
            print.print(F(" ---mV"));
        }
        else {
            // divide by sampling periods to get avg error ADC steps, divide by 1024 steps, multiply by 5000 milliVolt range
            printFloatPad(print, (smoothedMeasurements.errSignalMagnitudeSmooth / fastDataRateSamplingPeriods) * ADCvolt / (float)ADCsteps, 4, 0);
            print.print(F("mV"));
        }
        break;
    }

    case 9: {                                               // integration term
        printUnsignedLongPad(print, (uint32_t)secondData.realTTTintegrationTerm, 6);
        break;
    }

    case 10: {                                              // change v2.00: globe lead (-) /lag (+) with respect to rotating magnetic field (coils), in degrees
        if (statusData.rotationStatus == rotLocked) {
            uint8_t rotTimeIndex = globeMetrics[attributeIndex_rotTimes];
            int setRotTime = pgm_read_word(globeMetrics_valueListsPointers[attributeIndex_rotTimes] + rotTimeIndex);
            float angle = (greenwichData.globeBehindCoilField_time * 360.F) / setRotTime;
            if (abs(angle) < 100.f) { printFloatPad(print, angle, 5, 1); }
            else { printFloatPad(print, angle, 5, 0); }
            print.print(" deg");
        }
        else { print.print(" --.- deg"); }
        break;
    }
    case 11: {                                              // ADC conversion complete ISR routine duration measured
        printFloatPad(print, smoothedMeasurements.ISRdurationSmooth / fastDataRateSamplingPeriods, 5, 0); // divide by sampling periods to get average
        print.print(microSecSymbol);
        break;
    }

    case 12: {                                              // processor load
        // idleLoopMicrosSmooth: smoothed total idle micro seconds in 128 sample periods
        // 1000 * fastDataRateSamplingPeriods: total microseconds available in 128 sample periods
        printFloatPad(print, ((1E3F * (float)fastDataRateSamplingPeriods - smoothedMeasurements.idleLoopMicrosSmooth) * 100.F / (1E3F * (float)fastDataRateSamplingPeriods)), 6, 1); // as a percentage (whole number)
        print.print("%");
        break;
    }

    case 13: {
        printUnsignedLongPad(print, (uint32_t)globeEventSnapshot.eventsMissed, 3);
        break;
    }

    case 14: {
        printUnsignedLongPad(print, (uint32_t)globeEventSnapshot.largestEventsPending, 2);
        break;
    }

    case 15: {
        printUnsignedLongPad(print, (uint32_t)globeEventSnapshot.largestEventBufferBytesUsed, 6);
        break;
    }

    case 16: {
        printFloatPad(print, presetGain * analogGain / 10. + gainStepSize * (attributeValue - centerPointStep), 11, 4);
        break;
    }
    case 17: {
        printFloatPad(print, presetIntTimeCst + intTimeCstStepSize * (attributeValue - centerPointStep), 7, 1); print.print('s');
        break;
    }
    case 18: {
        printFloatPad(print, (presetDifTimeCst + difTimeStepSize * (attributeValue - centerPointStep)) * 1000., 6, 3); print.print(milliSecSymbol);
        break;
    }
    case 19: {
        // coil phase in 2-degrees increments (0: 0 degrees, 89: 178 degrees, 90: -180 degrees, 179: -2 degrees
        printSignedLongPad(print, (int32_t)((attributeValue < 90) ? (attributeValue << 1) : ((attributeValue << 1) - 360)), 5);
        print.print(F(" deg"));
        break;
    }
    }
}


// ========== write to led strip ==========

void writeLedStrip() {
    constexpr uint8_t minBrightnessGamma = (((((uint32_t)LSminBrightnessLevel) + 1UL) * (((uint32_t)LSminBrightnessLevel) + 1UL)) - 1UL) >> 8;
    constexpr uint8_t maxBrightnessGamma = (((((uint32_t)LSmaxBrightnessLevel) + 1UL) * (((uint32_t)LSmaxBrightnessLevel) + 1UL)) - 1UL) >> 8;

    // include the line below to alternate between blue with another color if ledEffect == cWhiteBlue
    // static uint8_t LSColorSequence{ 1 }; 

    /*
    // only 4 leds (above and underneath) used
    uint8_t ledstripMasks[3]{ B10100101, B10100101, B10100101 };                                // RGB led strip mask (8 leds) for red, green, blue colors, in this order
    */
    uint8_t ledstripMasks[3]{ B11111111, B11111111, B11111111 };                                // RGB led strip mask (8 leds) for red, green, blue colors, in this order 

    // ========== time to calculate new LED colors for the set color cycle ? (not yet considering ring and alarm events) ==========

    if (ISRevent == eLedstripData) {                                                            // brightness updated ?
        for (uint8_t i = 0; i < LSbrightnessItemCount; i++) {
            // assign calculated brightness values to Blue, Green and Red, respectively (order defined by led strip hardware)
            uint32_t temp = ((uint32_t)ledstripDataPtr->LScolor[i]) + 1UL;
            uint32_t brGamma = ((temp * temp) - 1UL) >> 8;                                      // gamma correction: use quadratic function (approximation for ^2.2)
            colorGammaCorrected[i + 1] = (uint8_t)brGamma;                                      // byte 0 = led brightness (fixed), bytes 123 = blue-green-red, in this order (defined by led strip hardware)                                        
        }

        if ((ledStripSettings.ledEffect >= cCstBrightWhite) && (ledStripSettings.ledEffect <= cCstBrightBlue)) {                    // constant color (white, magenta, blue) 
            colorGammaCorrected[1] = maxBrightnessGamma;                                                                            // blue: maximum brightness
            colorGammaCorrected[2] = (ledStripSettings.ledEffect == cCstBrightWhite) ? maxBrightnessGamma : minBrightnessGamma;     // green: minimum brightness except if led color is white
            colorGammaCorrected[3] = (ledStripSettings.ledEffect != cCstBrightBlue) ? maxBrightnessGamma : minBrightnessGamma;      // red: minimum brightness except if led color is white or magenta
        }

        else if (ledStripSettings.ledEffect == cWhiteBlue) {                                    // white > blue
            colorGammaCorrected[2] = colorGammaCorrected[1];                                    // set green equal to blue
            colorGammaCorrected[3] = colorGammaCorrected[1];                                    // set red equal to blue
            colorGammaCorrected[1] = maxBrightnessGamma;                                        // set blue to max brightness
            /* include this code to alternate blue with (in this sample code) magenta: white > blue > white > magenta
            if (LSColorSequence == 2) { colorGammaCorrected[3] = maxBrightnessGamma; }          // every two cycles, set red to max brightness
            if (ledstripDataPtr->LSmaxReached) {
                if (++LSColorSequence == 3) { LSColorSequence = 1; }
            }
            */
        }
    }

    // ========== process rings and alarms, determine led colors ==========

    static constexpr const uint8_t colorWhite[LSbrightnessItemCount + 1]{ 0xFF, 0xFF, 0xFF, 0xFF };
    static constexpr const uint8_t colorRed[LSbrightnessItemCount + 1]{ 0xFF, 0x00, 0x00, 0xFF };
    static constexpr const uint8_t colorBlue[LSbrightnessItemCount + 1]{ 0xFF, 0xFF, 0x00, 0x00 };

    static constexpr const uint8_t* const ringColors[2][3]{
        { colorWhite,    colorRed, colorBlue },     // color scheme 0: A, B, pause (ring)
        { colorWhite,  colorBlue, colorRed }        // color scheme 1: A, B, pause (alarm)
    };


    bool changeRingColorNow{};
    uint8_t ringColorScheme{};
    VisualRing::RingState ringState = visualRing.ringState(changeRingColorNow, ringColorScheme);
    bool endOfRing = (ringState == VisualRing::RingState::ring_rest) && changeRingColorNow;

    // inside a ring and ring color must change now ? (visual ring overrides current color setting)
    if (changeRingColorNow) {        // this includes the final change to ring_rest state
        LSout((uint8_t*)(endOfRing ? colorGammaCorrected :
            (ringState == VisualRing::RingState::ring_pause) ? ringColors[ringColorScheme][2] :
            (ringState == VisualRing::RingState::ring_state_A) ? ringColors[ringColorScheme][0] : ringColors[ringColorScheme][1]), ledstripMasks);
    }

    // inside a ring, but no color change
    else if (ringState != VisualRing::RingState::ring_rest) {}

    // outside a ring: normal led cycle color, triggered by eLedstripData event
    else if (ISRevent == eLedstripData) {
        LSout((uint8_t*)colorGammaCorrected, ledstripMasks);
    }
}

// ========== send led strip data to hardware ==========

void LSout(uint8_t * led, uint8_t * ledstripMasks) {                                            // output data to led strip 
    /*
        MCU ports used: port B bits --54---0 (74LS138 IO select), port C2 (IO enable), port D bits 76------ (ledstrip data)

        Nano pins D8, D12 and D13 (port PB0, PB4, PB5) drive spinning globe board (v101) 74LS138 (IC10) binary select inputs A,B, C respectively.
        IC10 active-low output O3 drives the clock line of the ledstrip.
        Ledstrip data is clocked in by pulsing nano pin A2 (port PC2), connected to IC10 active-low enable input G2A.
    */

    uint8_t startFrame[4]{ 0, 0, 0, 0 }, colorOffAndEndFrame[4]{ 0xFF, 0, 0, 0 };               // brightness, blue, green, red

    // NOTE: only Port C 'IO disable' and, if applicable, 'led strip data' bits, should be written to (changed) by led strip routines
    uint8_t holdPortC = PORTC;                                                                  // read current PORTC bits only once (speed)
    ledstripBusy = true;                         // before selecting the strip
    PORTB = ((PORTB & ~portB_IOchannelSelectBitMask) | portB_ledstripSelect);                   // PORT B: select led strip

    LSoneLedOut(holdPortC, startFrame);                                                         // Start-frame marker
    for (uint8_t ledNo = 0; ledNo <= 7; ledNo++, ledstripMasks[0] >>= 1, ledstripMasks[1] >>= 1, ledstripMasks[2] >>= 1) {      // For each led
        LSoneLedOut(holdPortC, led, (ledstripMasks[2] & B1) | ((ledstripMasks[1] & B1) << 1) | ((ledstripMasks[0] & B1) << 2));
    }
    LSoneLedOut(holdPortC, colorOffAndEndFrame);
    ledstripBusy = false;                                                                       // after the last clock pulse

    // (port B does not need to be restored)
}


// ========== send led strip data for one led to hardware ==========

void LSoneLedOut(uint8_t holdPortC, uint8_t * ledStrip4Bytes, uint8_t ledMask /* = B111 */) {   // output data for 1 led strip led
    uint8_t b8;      // preserve original value
    ledMask = (ledMask << 1) | B1;                                                              // add '1' because brightness byte is always sent to led as received

    for (uint8_t n = 0; n <= 3; n++, ledStrip4Bytes++, ledMask >>= 1) {                         // 4 bytes per pointer (brightness byte, blue value, green value, red value)
        b8 = (ledMask & B1) ? *ledStrip4Bytes : (uint8_t)0x00;                                  // 1 byte
        for (int8_t i = 7; i >= 0; i--, b8 <<= 1) {                                             // shift out 8 bits

#if (BOARD_VERSION == 100)
            if (b8 & (uint8_t)0x80) { holdPortC |= portC_ledstripDataBit; }
            else { holdPortC &= ~portC_ledstripDataBit; }
#else
            // NOTE: original PORT D data does NOT need to be held and restored (but interrupts should hold and restore PORT D data)  
            PORTD = (b8 & (uint8_t)0x80) ? ledstripDataBits : (uint8_t)0x00;                    // currently, two ledstrips receive same data                       
#endif
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
                // speed: no port reads, only two port writes
                PORTC = holdPortC & ~portC_IOdisableBit;                                        // setup led strip data at clock falling edge                                                        
                PORTC = holdPortC | portC_IOdisableBit;                                         // clock in led strip data at clock rising edge
            }
        }
    }
}


// ========== measure idle time (time spent in this loop) - optimized for speed ( < 7 microseconds per single do ... while loop) ==========

void idleLoop() {
    bool stopCountingTime{ false }, isFirstLoop{ true };
    unsigned int prevNanoSecond500{ 0 };

    do {                                                                            // relies on (delta T between two loops << 1000 micro seconds), no need to check for timer 1 overflow (TOV1) as in class GlobeTime
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            bool workPending = ((globeEvents.isEventsWaiting()) || (keysAvailable > 0) // need to exit idle loop because ... (NOTE: use LIVE eventData here in order to detect newly occuring events)
                || (Serial.available() > 0));                                       // (1) there is something to do (possibly as a result from previous interrupts): 
            stopCountingTime = (workPending || ISRoccurred);                        // (2) interrupt occurred (flag set in ISR) and the ISR duration may not be added to the idle time 
            // this only works for 'my' interrupts, other interrupts (e.g. timer 0) are missed as they don't set ISRoccurred, resulting in a small error    
            ISRoccurred = false;                                                    // reset flag
            if (!stopCountingTime) {
                unsigned int volatile nanoSecond500{}, nextNanoSecond500{};
                nanoSecond500 = TCNT1;                                              // one read takes 8 clock cycles (2 LDS and 2 STS instructions -> 4 * 2 = 8 clock cycles = 500 nS with 16 MHz clock) 
                nextNanoSecond500 = TCNT1;                                          // take 2 counter readings (500 nS steps) to determine slope (difference between 2 readings is exactly -1 or +1)
                if (nanoSecond500 > nextNanoSecond500) { nanoSecond500 = 2 * timer1Top - nextNanoSecond500; }   // counting down (500 nS per cycle) 
                if (!isFirstLoop) { idleLoopNanos500 = (idleLoopNanos500 + ((nanoSecond500 < prevNanoSecond500) ? 2 * timer1Top : 0) + nanoSecond500) - prevNanoSecond500; }
                prevNanoSecond500 = nanoSecond500;
                isFirstLoop = false;
            }
        }
    } while (!stopCountingTime);
}


// =====================================================================================
// Utilities
// =====================================================================================


// ========== format time, given as a number of seconds and milliseconds within a second as a string and optionally return total days, hours, minutes and seconds ==========

void formatTime(bool doPrint, uint32_t totalSeconds, uint32_t millis, uint16_t * days /* = nullptr */, uint8_t * hours /* = nullptr */, uint8_t * minutes /* = nullptr */, uint8_t * seconds /* = nullptr */) {
    uint32_t t = totalSeconds;
    uint8_t  sec = t % 60;  t /= 60;
    uint8_t  mn = t % 60;  t /= 60;
    uint8_t  hr = t % 24;  t /= 24;
    uint16_t d = (uint16_t)t;

    if (days != nullptr) { *days = d; }
    if (hours != nullptr) { *hours = hr; }
    if (minutes != nullptr) { *minutes = mn; }
    if (seconds != nullptr) { *seconds = sec; }
    if (!doPrint) { return; }

    Serial.print(d); Serial.print(F("d "));
    print2(Serial, hr); Serial.print(':'); print2(Serial, mn); Serial.print(':'); print2(Serial, sec); Serial.print(' '); printUnsignedLongPadZeros(Serial, millis, 3);
}


// ========== read a character from the hardware buttons buffer or the Serial interface ==========

void readKey(char* keyAscii) {                                  // from Serial interface and Globe keys
    constexpr char keypressChars[6] = "-+EC~";                  // note that max 5 keys are available; ~ means no code assigned

    *keyAscii = 0;
    int8_t key{ 0 };                                            // can hold negative key codes

    if (keysAvailable > 0) {
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            key = keyBuffer[0];
            for (size_t i = 0; i < keyBufferLength - 1; i++) { keyBuffer[i] = keyBuffer[i + 1]; }
            keysAvailable--;
        }

        if (key > 0) {                                          // key press: convert to ASCII for common treatment with characters read from Serial
            *keyAscii = keypressChars[key - 1];
            if (*keyAscii == '~') { *keyAscii = 0; }
        }
        else {}                                                 // key release (normal, long or extra long key press): currently not used (throw away) 
    }

    if ((*keyAscii == 0) && (Serial.available() > 0)) {         // no character from board ? read one character from serial buffer, if available
        *keyAscii = Serial.read();
    }
}


// ========== save an selGlobeAttribute value changed by user ==========

void saveAndUseGlobeAttribute(uint8_t attributeIndex, uint8_t attributeValue)
{
    // only items that can be changed need to have an entry here 

    if (attributeIndex >= globeMetricsCount) { return; }

    globeMetrics[attributeIndex] = attributeValue;

    switch (attributeIndex) {
        // set rotation time
    case attributeIndex_rotTimes:
    {
        setRotationTime(attributeValue);
        forceStatusEvent = true;                                    // 'not floating', 'no position sync' and 'rotation OFF' share same status, so force status re-write
        eeprom_update_byte((uint8_t*)eepromByteIndex_rotTime, (uint8_t)attributeValue);   // eeprom write can take longer than 1 mS (with no interrupts), but lifting magnet will hold
    }
    break;

    // vertical setpoint
    case attributeIndex_hallmVoltRefs:
    {
        long hallmVoltRef = pgm_read_word(globeMetrics_valueListsPointers[attributeIndex] + attributeValue); // globe vertical position ref in mVolt read by Arduino ADC
        long targetHaRe_ADCst = ((float)(ADCsteps * hallmVoltRef)) / ADCvolt;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            targetHallRef_ADCsteps = targetHaRe_ADCst;
            forceStatusEvent = true;                                // will force rewriting serial and LCD
        }
        eeprom_update_byte((uint8_t*)eepromByteIndex_vertSetPoint, (uint8_t)attributeValue);   // eeprom write can take longer than 1 mS (with no interrupts), but lifting magnet will hold
    }
    break;

    // coil phase
    case attributeIndex_coilPhaseAdjust:
    {
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            phaseAdjustSteps = attributeValue;
            forceStatusEvent = true;                                // will force rewriting serial and LCD
        }
        eeprom_update_byte((uint8_t*)eepromByteIndex_coilPhaseAdjust, (uint8_t)attributeValue);   // update eeprom for the selected ('1') attribute
    }
    break;

    // eeprom eepromByteIndex_gain is now pointing to gain adjust step storage (byte 4) 
    case attributeIndex_gainAdjust:
    case attributeIndex_difTimeConstAdjust:
    case attributeIndex_intTimeConstAdjust:
    {
        uint8_t* eepromByteIndex = (uint8_t*)((attributeIndex == attributeIndex_gainAdjust) ? ((uint32_t)eepromByteIndex_gain) :
            (attributeIndex == attributeIndex_difTimeConstAdjust) ? ((uint32_t)eepromByteIndex_difTimeConst) : ((uint32_t)eepromByteIndex_intTimeConst));                                                   // byte 4: gain adjust step
        // update eeprom for specified characteristic (gain, int.tc or diff.tc) AND update PID settings (pidSettings)
        setPIDcontroller();
        eeprom_update_byte((uint8_t*)eepromByteIndex, (uint8_t)attributeValue);  // update eeprom for the selected ('1') attribute
        forceStatusEvent = true;                                    // will force rewriting serial and LCD
    }
    break;
    }
}


// ==========  Set PID controller parameters ==========

void setPIDcontroller()
{
    PIDsettings newPIDsettings{ pidSettings };    // no critical section: no writer in other context (ISR)

    // multiplication factors must be chosen in relation to order of magnitude of the presets
    newPIDsettings.gain = presetGain + gainStepSize * (newPIDsettings.gainAdjustSteps - centerPointStep);
    newPIDsettings.intTimeCst = presetIntTimeCst + intTimeCstStepSize * (newPIDsettings.intTimeCstAdjustSteps - centerPointStep);
    newPIDsettings.difTimeCst = presetDifTimeCst + difTimeStepSize * (newPIDsettings.difTimeCstAdjustSteps - centerPointStep);

    newPIDsettings.TTTintTimeCst = (newPIDsettings.intTimeCst * (1 + newPIDsettings.difTimeCst / newPIDsettings.intTimeCst));               // TTT integrator time constant
    newPIDsettings.TTTdifTimeCst = (newPIDsettings.difTimeCst / (1 + newPIDsettings.difTimeCst / newPIDsettings.intTimeCst));               // TTT differentiator time constant

    newPIDsettings.TTTgain = (long)(newPIDsettings.gain * (1. + newPIDsettings.difTimeCst / newPIDsettings.intTimeCst) * (1L << gain_BinaryFractionDigits));     // TTT gain
    newPIDsettings.TTTintFactor = (long)(samplingPeriod / newPIDsettings.TTTintTimeCst * (1L << TTTintFactor_BinaryFractionDigits));
    newPIDsettings.TTTdifFactor = (long)(newPIDsettings.TTTdifTimeCst / samplingPeriod * (1L << TTTdifFactor_BinaryFractionDigits));

    newPIDsettings.maxTTTallTerms = LONG_MAX / 2 / newPIDsettings.TTTgain;    // for check to prevent overflow after multiplication (factor 1/2: keep 1 extra bit for safety)

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        pidSettings = newPIDsettings;          // critical section: reader in other context (ISR)
    }
}


// ========== set a specific rotation time ==========

void setRotationTime(int attributeValue)
{
    long  targetStTim, slowDown_maxGlRotTim, speedUp_minGlRotTim, autoLock_minGlRotTim, autoLock_maxGlRotTim;

    long newTargetGlobeRotationTime = pgm_read_word(globeMetrics_valueListsPointers[attributeIndex_rotTimes] + attributeValue);
    if (newTargetGlobeRotationTime == targetGlobeRotationTime) { return; }

    targetStTim = newTargetGlobeRotationTime / stepCount;
    const int speedIndex = (newTargetGlobeRotationTime >= 3000) ? 1 : 0;

    // slow down and speed up: OUTSIDE a range of rotation times -> max, min globe rotation times, respectively
    slowDown_maxGlRotTim = newTargetGlobeRotationTime * speedAdjustCenterRange_low[speedIndex];   // if current globe rotation time is smaller than this value (speed is higher), slow down
    speedUp_minGlRotTim = newTargetGlobeRotationTime * speedAdjustCenterRange_high[speedIndex];

    // autolock: INSIDE a range of rotation times -> min, max globe rotation times, respectively
    autoLock_minGlRotTim = newTargetGlobeRotationTime * autoLockRange_low[speedIndex];            // if globe rotation time is within this range, rotation will try to lock on to rotating magnetic field
    autoLock_maxGlRotTim = newTargetGlobeRotationTime * autoLockRange_high[speedIndex];

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        // adapt magnetic field rotation now
        targetGlobeRotationTime = newTargetGlobeRotationTime;
        targetStepTime = targetStTim;

        slowDown_maxGlobeRotationTime = slowDown_maxGlRotTim;
        speedUp_minGlobeRotationTime = speedUp_minGlRotTim;
        autoLock_minGlobeRotationTime = autoLock_minGlRotTim;
        autoLock_maxGlobeRotationTime = autoLock_maxGlRotTim;

        // change of rotation speed: no position sync yet; waiting to start measuring
        rotationStatus = rotNoPosSync;                                   // rotationStatus: also written in other context (ISR)                                     
        stepTimeNewRotation = targetStTim;                               // stepTimeNewRotation: also written in other context (ISR)
        rotationTimerSamplePeriod = (int)targetStTim;                    // rotationTimerSamplePeriod: also written in other context (ISR)
    }
}


// ========== set a specific color cycle ==========

void setColorCycle(uint8_t newColorCycle, uint8_t newColorTiming, bool initColorCycle /* = false */)
{
    // led strip timing is only relevant for non-cst led strip cycles
    // very fast: every 2.5 minute resp. 3 minutes; slow: every 10 resp. 15 minutes (depends on led strip cycle); 
    // slow and very slow cycles: choose cycle times such that cycle will be moved 1/2 cycle (two-color cycles) or 1/6 cycle (three-color cycles) every 24 hours 
    // slow: number of complete cycles: 48 two-color cycles in 23 hours 45 minutes, or 24 three-color cycles in 23 hours 50 minutes, respectively, giving a time shift of either 15 or 10 minutes per day
    // very slow: number of complete cycles: 12 two-color cycles in 23 hours, or 6 three-color cycles in 23 hours 20 minutes, respectively, giving a time shift of either 30 or 40 minutes per day

    constexpr long ledstripTimings[2][4] = { { 150 * 1000L, 600 * 1000L, 1781 * 1000L + 250L, 6900 * 1000L },
        { 180 * 1000L, 900 * 1000L, 3575 * 1000L, 14000 * 1000L } }; // in seconds

    bool updateLedSettings = initColorCycle || (newColorCycle != ledStripSettings.ledEffect) || (newColorTiming != ledStripSettings.ledCycleSpeed);
    if (!updateLedSettings) { return; }

    LedStripCtrl lsCtrl{};
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        lsCtrl = ledStripCtrl;
    }

    lsCtrl.LStransitionStops = (newColorCycle <= cWhiteBlue) ? 2L : 6L;                         // no of 'frozen brightness' stops within a brightness cycle: MUST be > 0 => set LSbrightnessFreezeTime = 0 if no transition stops desired
    int8_t cycleType = (newColorCycle <= cWhiteBlue) ? 0 : 1;
    lsCtrl.LSbrightnessTransitionTime = ledstripTimings[cycleType][newColorTiming];             // total brightness transition time (in a complete color cycle), in milliseconds - excludes 'frozen brightness' times                                           
    lsCtrl.LSlongTimeUnit = lsCtrl.LSbrightnessTransitionTime >= 3600 * 1000L;                  // prevent overflow LSscaledDelay variable for long cycle times: time unit is now 128 milliseconds instead of 1 ms
    if (lsCtrl.LSlongTimeUnit) { lsCtrl.LSbrightnessTransitionTime >>= 7; }                     // will introduce small cumulative timing error if led strip cycle time not a multiple of 128 ms

    lsCtrl.LSbrightnessFreezeTime = ((newColorCycle <= cWhiteBlue) ? 0L : 0L) * 1000L;          // total 'frozen brightness' time (summed up constant brightness time between all transitions), in milliseconds (minimum = 0)
    lsCtrl.LSbrightnessCycleTime = lsCtrl.LSbrightnessFreezeTime + lsCtrl.LSbrightnessTransitionTime;                    // COMPLETE color cycle in milliseconds

    lsCtrl.LSminBrightnessTime = (newColorCycle <= cWhiteBlue) ? 0 : lsCtrl.LSbrightnessTransitionTime / 3;        // if 3 colors: 1/3 of cycle time (only two primary colors at the same time - no white)
    lsCtrl.LSmaxBrightnessTime = 0.6 * lsCtrl.LSbrightnessTransitionTime / ((newColorCycle <= cWhiteBlue) ? 2 : 3);// min 0: primary stronger than CMY), max 1/(no of colors) of cycle time (CMY stronger than primary) 
    lsCtrl.LSbrightnessDelay = lsCtrl.LSbrightnessTransitionTime / ((newColorCycle <= cWhiteBlue) ? 2 : 3);        // delay between brightness cycles (here: between to or three brightness values)

    // number of brightness steps, including steps of min / max brightness (but excluding 'frozen brightness' time)
    long LSbrightnessUpDownSteps = (LSmaxBrightnessLevel - LSminBrightnessLevel) * 2;
    lsCtrl.LSbrightnessMinLvlSteps = (LSbrightnessUpDownSteps * lsCtrl.LSminBrightnessTime) / (lsCtrl.LSbrightnessTransitionTime - lsCtrl.LSminBrightnessTime - lsCtrl.LSmaxBrightnessTime);
    lsCtrl.LSbrightnessMaxLvlSteps = (LSbrightnessUpDownSteps * lsCtrl.LSmaxBrightnessTime) / (lsCtrl.LSbrightnessTransitionTime - lsCtrl.LSminBrightnessTime - lsCtrl.LSmaxBrightnessTime);
    lsCtrl.LSbrightnessTransitionSteps = (LSbrightnessUpDownSteps + lsCtrl.LSbrightnessMinLvlSteps + lsCtrl.LSbrightnessMaxLvlSteps);

    long LSscaledDelay = lsCtrl.LSbrightnessDelay * lsCtrl.LSbrightnessTransitionSteps;                                 // delay between brightness cycles, scaled by total no of brightness steps

    lsCtrl.LSbrightnessFreezeTimer = -lsCtrl.LSbrightnessCycleTime - 0 * lsCtrl.LSbrightnessTransitionTime;             // optional: skip first 'frozen brightness' step if a brightness is still missing (if starting from 'all brightness values OFF')

    for (uint8_t i = 0; i < LSbrightnessItemCount; i++) {
        lsCtrl.LScolor[i] = ((i == 0) && (newColorCycle > cLedstripOff)) ? LSmaxBrightnessLevel : LSminBrightnessLevel; // initial brightness levels (not yet assigned to specific colors or leds)
        lsCtrl.LSminBrightnessStepNo[i] = 0;
        lsCtrl.LSmaxBrightnessStepNo[i] = (i == 0) ? lsCtrl.LSbrightnessMaxLvlSteps >> 1 : 0;
        // initial values per brightness step timer: step size and delay between brightness cycle, scaled by total no of brightness steps (step size x no of brightness steps = total transition time)
        lsCtrl.LSbrightnessStepTimer[i] = -lsCtrl.LSbrightnessTransitionTime - ((i == 2) ? LSscaledDelay : 0);
    }

    lsCtrl.LSup = B111;                                         // flags for each color (RGB): color brightness up/down, update color now, min & max color reached flags         
    lsCtrl.LSupdate = B111;
    lsCtrl.LSminReached = B000;
    lsCtrl.LSmaxReached = B000;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        ledStripSettings.ledEffect = newColorCycle;             // color cycle
        ledStripSettings.ledCycleSpeed = newColorTiming;        // color cycle timing
        ledStripCtrl = lsCtrl;
    }

    // initial color settings are READ from eeprom 
    eeprom_update_byte((uint8_t*)eepromByteIndex_ledStripSetting, (uint8_t)(newColorCycle | (newColorTiming << 4)));    // eeprom write can take longer than 1 mS (with no interrupts), but lifting magnet will hold        
}

// =====================================================================================
// Timer 1 overflow interrupt service routine (ISR)
// =====================================================================================

// reset hardware watchdog if requested by main loop
// initiate ADC conversion hall sensor value (vertical position measurement) -> will be read in 'ADC conversion complete' ISR
// read and debounce switches & buttons, read Greenwich position sensor
// count time

SIGNAL(TIMER1_OVF_vect) {

    uint8_t holdPortBduringInt = PORTB;                                                     // hold current PORT B value (led strip could have changed PORT B I/O selection bits at the time this ISR occurs) 
    uint8_t holdPortDduringInt = PORTD;                                                     // hold current PORT D value (LCD driver can be updating PORT D in main loop at the time this ISR occurs) 

#if !WITH_WIRE_COMM
    static uint8_t prevButtonStates{ (uint8_t)pinD_keyBits };
#endif
    static uint16_t keyDownTimer{ 0 };                                                      // milliseconds - on-board cancel key only

    // if instructed by main loop, reset hardware watchdog
    // for testing purposes, this indicates the occurrence of the timer 1 overflow event as well

    if (resetHWwatchDog) {                                                                  // HW watchdog is reset by square wave generated
        portDbuffer = portDbuffer | portD_interruptInProgressBit;                           // this signals occurrence of the timer 1 overflow event as well (for testing purposes)
    }
    else { portDbuffer = portDbuffer & ~portD_interruptInProgressBit; }                     // watchdog not reset (indicates software or hardware issue)
    resetHWwatchDog = false;
    PORTD = portDbuffer;

    PORTB = ((PORTB & ~portB_IOchannelSelectBitMask) | portB_auxFlipFlopSelect);            // PORT B: select aux flip flops
    PORTC = (PORTC & ~portC_IOdisableBit);                                                  // clock signal for aux flip flops LOW then HIGH
    PORTC = (PORTC | portC_IOdisableBit);


    // flag that an ISR has run: only needed for idle time counting (signal that ISR duration must be deducted from idle time)
    ISRoccurred = true;

    // measure vertical position: initiate ADC conversion hall sensor value (always at the same time relative to timer 1 overflow: do it now)
    // NOTE: ISR should start at timer 1 overflow, but can be slightly delayed (< 10 microseconds) because of idle loop ...
    // ... and other places where interrupts are briefly disabled
    ADMUX = (B01 << REFS0) | (B0000 << MUX0);                                               // internal Nano 5 Volt reference, port A0
    ADCSRA |= (1 << ADEN) | (1 << ADSC) | (1 << ADIE) | (B111 << ADPS0);                    // enable ADC, start conversion, enable interrupt at completion, prescaler factor 128
    ADCisTemp = false;                                                                      // indicate this is a hall sensor measurement (not a temperature measurement)


    // read switches and Greenwich position sensor
    PORTD = PORTD | B11111100;                                                              // PORT D pins 2 to 7: prepare to enable pull ups   
    DDRD = DDRD & B00000011;                                                                // PORT D pins 2 to 7: inputs (pins 0 and 1: serial I/O)

    PORTB = ((PORTB & ~portB_IOchannelSelectBitMask) | portB_switchesBufferSelect);         // PORT B: select DIP switch buffers
    PORTC = (PORTC & ~portC_IOdisableBit);                                                  // enable DIP switch buffers

    dataInBuffer = PIND;                                                                    // read switches twice (stall) - allow for setup time (see Atmel data sheet)
    dataInBuffer = PIND; // (read twice)

    PORTC = (PORTC | portC_IOdisableBit);                                                   // disable switch buffers

    DDRD = DDRD | B11111100;                                                                // PORT D pins 2 to 7: outputs (pins 0 and 1: serial I/O)

    PORTB = holdPortBduringInt;                                                             // restore port B contents
    PORTD = holdPortDduringInt;                                                             // restore port D contents

    /*
    trigger onboard LED each time a wire message is received, switching it ON for a fixed time.

    NOTE: nano pin D13 (port PB5) controls TWO things, from TWO contexts:
    - onboard LED: from ISR context (here)
    - spinning globe DotStar ledstrip (board version 101): from main context.
      See procedure LSout() for more info about how the ledstrip is accessed.

    Refreshing the ledstrip takes approx. 350 micros, and there is a chance the ISR might fire in the middle of it,
    potentially corrupting ledstip data.
    To prevent that, updating the onboard LED (here) is prevented while a ledstrip refresh is taking place.
    */

    // blink led briefly each time a trigger occurs
    static uint32_t wireCommStartTime{};
    uint32_t now = millis();
    if (triggerWireCommLed) { wireCommStartTime = now; triggerWireCommLed = false; }
    if (!ledstripBusy) {
        uint32_t elapsed = now - wireCommStartTime;
        // NOT: 'if ((elapsed < n) && !(millis16bits & 0xf)) ...' because the driving event is already synced with the same clock
        if ((elapsed < 1)) { PORTB |= portB_D13ledSelect; }
        else { PORTB &= ~portB_D13ledSelect; }
    }

    // debounce switches / keys and produce (1) switch states and (2) key codes for pressed / released keys
    if ((millis16bits & B1111) == 0) {                                                      // 16 mS debounce time
        switchStates = dataInBuffer & pinD_switchStateBits;                                 // debounced
#if !WITH_WIRE_COMM
        if (!programMode) {                                                                   // interpret signals SW3 to SW0 as buttons ? (corresponding 4 switches should all remain in the OFF (= high) position)
            // produce key code for last pushbutton pressed (+) or released (-)
            uint8_t keyNumber = 0;
            uint8_t buttonsActioned = ((switchStates ^ prevButtonStates) & pinD_keyBits);   // new button press / release detected ?
            uint8_t buttonsPressed = ((~switchStates) & prevButtonStates & pinD_keyBits);   // button press only (no release)
            while (buttonsActioned) {                                                       // press or release detected - safety (should always break)
                keyNumber++;
                if (buttonsActioned & pinD_firstKeyBit) {
                    int8_t keyPressed = (buttonsPressed & pinD_firstKeyBit) ? keyNumber : -keyNumber;
                    if (keyPressed > 0) { keyDownTimer = 1; }                               // key press: (re-)start counting (even if currently other key down)
                    else {                                                                  // key release: determine key press duration and stop counting (even if currently other key down)
                        if (keyDownTimer > 700) { keyPressed -= (int8_t)0x40; }             // clear bit 6
                        if (keyDownTimer > 2000) { keyPressed -= (int8_t)0x20; }            // clear bit 5 as well
                        keyDownTimer = 0;                                                   // disable counting
                    }
                    if (keysAvailable < keyBufferLength) {                                  // key press ignored if buffer full
                        keyBuffer[keysAvailable] = keyPressed;
                        keysAvailable++;                                                    // available for read
                    }
                    break;
                }
                buttonsActioned = buttonsActioned >> 1;                                     // buttons pressed or released
                buttonsPressed = buttonsPressed >> 1;                                       // buttons pressed
            }
        }
        prevButtonStates = switchStates;
#endif
    }

    if ((keyDownTimer > 0) && (keyDownTimer <= 2000)) { keyDownTimer++; }

    // time counting (we don't use Arduino time functions based on timer 0)
    globeTime.incrementMillis999();
    millis16bits++;                                                                         // let it overflow

}


// =====================================================================================
// ADC conversion complete interrupt (ISR)
// =====================================================================================

// Normally, the 'ADC complete' ISR runs every millisecond, as soon as the hall sensor ADC conversion initiated by the timer 1 overflow event (which occurs every mS) is available
// Every 128 mS, this 'ADC complete' event itself initiates a second ADC conversion (temperature), which triggers an 'extra' ADC complete event in the same millisecond ...
// ... which will only store this temperature measurement and exit immediately
// the next 'regular' 'ADC complete' event (after the next timer 1 overflow event) will then pick up that temp. value to pass it on to main, together with other values

// 'ADC complete' ISR flow:
// read previously converted ADC value (can be vertical position hall sensor or temperature sensor) 
// -> if it was a temp. measurement, store it and RETURN
// -> if it was a hall sensor measurement, store it and CONTINUE :
// control globe vertical position (PID controller)
// control rotation
// handle safety (dropped globe, sticky globe, high temp, high magnet duty cycle)
// every 128 mS: initiate ADC conversion temp. sensor
// communicate with main loop: events
// measure ISR duration (also check for passing 0.5 mS)

SIGNAL(ADC_vect) {

    // for ISR speed, use long variables instead of floats where possible -> add accuracy by adding extra digits as binary fraction
    // divisions take much longer than multiplications and need to be avoided (e.g. division by cst 5 equals multiplication with cst (1/5 * 2^8) and then shifting bits right 8 bits   
    // extra digits must be carefully chosen because this decreases most significant bits leading to overflow
    // example: TTTgain is less than 1, which is too small for integer * and /, so we add 8 binary digits, representing binary fraction

    constexpr int PIDcalculation_BinaryFractionDigits{ 14 };                                    // added accuracy (binary fraction digits) in PID controller calculations
    constexpr int PIDcalc_preliminaryDivisionDigits{ 4 };                                       // to prevent overflow after multiplication (factor 1/2: keep 1 extra bit for safety)


    // PID controller
    // --------------

#if HIGH_ANALOG_GAIN                                                                            // compensate for higher analog gain
    constexpr long hallRange_ADCsteps{ (300 * (long)analogGain) / 10 };                         // maximum deviation from hall reference (set point) used in calculations to prevent integer variable overflow, in ADC steps
    constexpr long floatingGlobeHallRange_ADCsteps{ (100 * (long)analogGain) / 10 };            // maximum deviation from hall reference (set point) to check for 'non-floating' condition, in ADC steps
#else
    constexpr long hallRange_ADCsteps{ 300 };                                                   // maximum deviation from hall reference (set point) used in calculations to prevent integer variable overflow, in ADC steps
    constexpr long floatingGlobeHallRange_ADCsteps{ 100 };                                      // maximum deviation from hall reference (set point) to check for 'non-floating' condition, in ADC steps
#endif

    constexpr int contrOutSteps{ timer1Top };                                                   // 16 bit timer1: value for 1 millisecond
    constexpr int disabledMagnetOnCycles{ 0 };                                                  // magnet disabled during error condition
    constexpr int minMagnetOnCycles{ 7 };                                                       // ensure electromagnet is always on (stable) during hall sensor reading
    constexpr int maxMagnetOnCycles{ contrOutSteps - 8 };                                       // leave a small spike for test purposes (visible on scope)

    static long hallReading_ADCsteps{};
    static long errorSignal{ 0 }, errorSignalPrev{ 0 };                                         // error signal, previous error signal 
    static long TTTintTerm{ 0 }, TTTdifTerm{ 0 };                                               // true three term PID controller integrator and differentiator term
    static long sumErrSignalMagnitude{ 0 };                                                     // measure for stability vertical position

    bool isGreenwich{ false };
    int TTTcontrOut{ 0 };                                                                       // controller out (value between minMagnetOnCycles and minMagnetOnCycles)


    // globe rotation controller
    // -------------------------

    constexpr long defaultGreenwichDebounceTime{ 800L };                                        // debounce time for globe rotation position sensor, milliseconds
    constexpr long maxGlobeRotationTime{ 20000 };                                               // in milliseconds

    static bool GreenwichPositionSync{ false };
    static uint8_t lastTurnsInAutoLockRangeCount{ 0 };
    static uint8_t holdRotationStatus{ rotNoPosSync }, holdErrorCondition{ errNoError };
    static int stepNo{ 0 };                                                                     // current period of software (slow) timer (in sample periods)
    static int greenwichBounceTimer{ 0 };                                                       // position sensor reading (true = sync)
    static long globeRotationTimeCount{ 0 };
    static long lockedRotations{ 0 }, lockedSecond{ 0 }, liftingSecond{ 0 };
    static long globeBehindCoilField_time{ 0 };
    static long globeRotationTime{ 0 }, rotationOutOfSyncTime{ 0 };

    // safety and associated readings
    // ------------------------------

    constexpr long maxTemp = { 6500L };                                                         // SAFETY: maximum allowed lifting magnet temperature (degrees x 100)
    constexpr long allowedDroppedOrStickyGlobePeriod{ 5000L };                                  // SAFETY: maximum allowed dropped or sticky globe time, in milliseconds
    constexpr long allowedNonFloatingGlobePeriod{ 250L };                                       // maximum non-floating globe time before setting 'non-floating' status, in milliseconds
    constexpr long enforcedMinDutyCyclePeriod{ 300L };                                          // SAFETY: minimum period with enforced minimum lifting magnet duty cycle, in milliseconds

    static bool liftingMagnetEnabled{ true }, requestEnableMagnet{ false };                     // SAFETY: lifting magnet enabled or disabled
    static bool isFloating{ false }, holdIsFloating{ false };
    static long sumADCtemp{ 0 };
    static long minMagnetEnablingDelay{ -2 };                                                   // -2: wait for upward globe movement in lifting magnet re-enabling sequence
    static long droppedGlobePeriodCount{ 0 };                                                   // SAFETY: measured dropped globe time, in milliseconds 
    static long stickyGlobePeriodCount{ 0 };                                                    // SAFETY: measured sticky globe time, in milliseconds 
    static long lockedMilliSecond{ 0 }, liftingMilliSecond{ 0 }, errorLedSequence{ 0 };
    static long sumIdleLoopMicros{ 0 }, sumMagnetOnCycles{ 0 }, sumISRdurations{ 0 };


    // on board led and dimming 
    // ------------------------

    bool blueLedOn{ false }, greenLedOn{ false }, redLedOn{ false };


    // ========== start execution ==========

    // measure time between T1 clock overflow and ISR start 
    // only relevant if ISR in response to 'hall sensor conversion complete'
    int ISRstart = TCNT1;                                                                       // safe to assume that timer 1 is counting up and not yet counting down (just started counting)                                                                                              

    // only for idle time counting (signal that ISR duration must be deducted from idle time)
    ISRoccurred = true;

    // read previously converted ADC value (can be vertical position hall sensor or temperature sensor)
    uint8_t ADlow = ADCL;
    uint8_t ADChigh = ADCH;
    unsigned int ADCfull = (ADChigh << 8) | ADlow;

    // second ADC conversion complete interrupt after timer 1 interrupt: store temperature value for further processing

    long prevHallReading_ADCsteps;

    if (ADCisTemp) {                                                                            // converted ADC value is temperature
        // ISR time is not measured here
        sumADCtemp = ADCfull;
        return;                                                                                 // nothing more to do
    }
    else {                                                                                      // converted ADC value is lifting hall-sensor value
        prevHallReading_ADCsteps = hallReading_ADCsteps;
        hallReading_ADCsteps = ADCfull;
    }


    // ========== hall sensor value read: continue with normal flow (lift & rotation control, safety, events, ...) ==========

    uint8_t holdPortBduringInt = PORTB;                                                         // hold current PORT B value (led strip could have changed PORT B I/O selection bits at the time this ISR occurs) 
    uint8_t holdPortDduringInt = PORTD;                                                         // hold current PORT D value (LCD driver can be updating PORT D in main loop at the time this ISR occurs) 

    if (printPIDtimeCounter > printPIDperiod) {                                                 // no step response test being conducted: normal behavior
        if ((hallRef_ADCsteps != targetHallRef_ADCsteps) && ((millis16bits & B111111) == 0)) {  // vertical position: slowly adapt controller reference to a changed target reference (one step every 64 mS)  
            (hallRef_ADCsteps < targetHallRef_ADCsteps) ? hallRef_ADCsteps++ : hallRef_ADCsteps--;
        }
    }
    else if (printPIDtimeCounter == PIDstepTime) {                                              // counted from data logging start 
        if (applyStep) { hallRef_ADCsteps = targetHallRef_ADCsteps + 41; }                      // +200 mV
    }

    if (hallReading_ADCsteps < hallRef_ADCsteps - hallRange_ADCsteps) { hallReading_ADCsteps = hallRef_ADCsteps - hallRange_ADCsteps; } // bring measured position within range, because integer calc. with limited accuracy
    else if (hallReading_ADCsteps > hallRef_ADCsteps + hallRange_ADCsteps) { hallReading_ADCsteps = hallRef_ADCsteps + hallRange_ADCsteps; }


    // ========== control globe vertical position and rotation ==========

    // lifting magnet status is enabled ? control globe levitation and rotation
    if (liftingMagnetEnabled) {

        // (1): Control system for lifting magnet (PID)
        // --------------------------------------------
        errorSignalPrev = errorSignal;                                                                          // remember previous value of error signal 
        errorSignal = -((hallRef_ADCsteps - hallReading_ADCsteps) << PIDcalculation_BinaryFractionDigits);      // new error signal in ADC steps

        TTTintTerm = TTTintTerm + ((pidSettings.TTTintFactor * errorSignal) >> TTTintFactor_BinaryFractionDigits);          // integrator term
        TTTintTerm = max(TTTintTerm, 0L);                                                                       // limit values: positive
        TTTintTerm = min(TTTintTerm, maxTTTintTerm << PIDcalculation_BinaryFractionDigits);                     // (disturbance = weight of object always acts in same direction = downwards)

        TTTdifTerm = (pidSettings.TTTdifFactor * (errorSignal - errorSignalPrev)) >> TTTdifFactor_BinaryFractionDigits;     // differentiator term

        // controller output becomes magnet duty cycle (0 = magnet completely OFF)
        long TTTallTerms = errorSignal + TTTintTerm + TTTdifTerm;                                               // after multiplying with TTTgain, result can be > LONG_MAX: 

        if (abs(TTTallTerms) > pidSettings.maxTTTallTerms) {                                                    // prevent overflow after multiplication (factor 1/2: keep 1 extra bit for safety)
            TTTallTerms = TTTallTerms >> PIDcalc_preliminaryDivisionDigits;                                     // get rid of accuracy in two steps 
            TTTcontrOut = (int)((pidSettings.TTTgain * TTTallTerms) >> (gain_BinaryFractionDigits + PIDcalculation_BinaryFractionDigits - PIDcalc_preliminaryDivisionDigits));      // TTT controller output
        }
        else {
            TTTcontrOut = (int)((pidSettings.TTTgain * TTTallTerms) >> (gain_BinaryFractionDigits + PIDcalculation_BinaryFractionDigits));  // TTT controller output
        }
        TTTcontrOut = max(TTTcontrOut, minMagnetOnCycles);                                                      // limit duty cycle to values within 0 - 100% 
        TTTcontrOut = min(TTTcontrOut, maxMagnetOnCycles);

        OCR1A = TTTcontrOut;

        // (2): control system for rotating magnetic field
        // -----------------------------------------------
        // - within 'auto locking' range(close to set rotation time) the system is SELF-controlling and LOCKING to the rotating magnetic field (NO slip)
        // - outside this range, adjust the phase of the rotating magnetic field to the phase (fixed value) appearing during auto-locking (ACTIVE controlling)
        // - outside an even wider range, adjust magnetic field phase AND rotation time. This changes rotation time faster to setpoint and ...
        // ... eliminates risk of locking to a rotation speed 3 times faster than the set rotation time (which is also a stable, but undesired, situation)

        if (targetGlobeRotationTime > 0) {

            bool fastSpeed = globeRotationTime < 2000L;                                     // 1 rotation faster than 2 seconds ?
            long greenwichDebounceTime = fastSpeed ? (defaultGreenwichDebounceTime >> 1) : defaultGreenwichDebounceTime;

            greenwichBounceTimer++;                                                         // measure globe rotation time
            if (greenwichBounceTimer > greenwichDebounceTime) { greenwichBounceTimer = greenwichDebounceTime; }

            bool g = (dataInBuffer & pinD_greenwichBit) == pinD_greenwichBit;               // 1 if fixed globe position (magnet) is currently passing sensor 
            isGreenwich = g && (!GreenwichPositionSync) &&
                (greenwichBounceTimer >= greenwichDebounceTime);                            // fixed globe position (magnet) just STARTED passing sensor (position sync) ?
            if (g != GreenwichPositionSync) { greenwichBounceTimer = 0; }                   // debounce: reset timer on both edges (XOR)
            GreenwichPositionSync = g;                                                      // remember


            // is this a globe position sync ?
            // -------------------------------
            if (isGreenwich) {                                                              // is a globe position sync (magnet just STARTED passing sensor)

                // switch: test status of completed turn and, if condition is met, set status for next turn
                switch (rotationStatus) {

                case rotNoPosSync:                                                          // no position sync since a while
                case rotFreeRunning:                                                        // NOT USED                        
                {
                    lastTurnsInAutoLockRangeCount = 0;                                      // reset counter
                    globeRotationTimeCount = 0;                                             // start counting time of current globe rotation
                    rotationStatus = rotMeasuring;                                          // measure time of first rotation
                } break;

                // last turn was only measuring time
                case rotMeasuring:
                    rotationStatus = rotUnlocked;                                           // unlock
                    // no break here: continue

                // last turn was unlocked 
                case rotUnlocked:
                {
                    globeRotationTime = globeRotationTimeCount + 1;                         // time of last full globe rotation, in sampling periods
                    globeRotationTimeCount = 0;                                             // start counting time of current globe rotation

                    // set magnetic field rotation time (coils)
                    // ----------------------------------------
                    // if globe rotation time is outside a calculated 'band', adapt magnetic field rotation time:
                    // if globe rotation time is much too slow ( time >  threshold > target rotation time), than set a higher magnetic field rotation time
                    // if globe rotation time is much too fast ( time <  threshold < target rotation time), than set a lower magnetic field rotation time
                    // if in center speed range, set target rotation time

                    const long stepTimeCurrentRotation = globeRotationTime / stepCount;                     // current globe rotation time, in milliseconds        
                    const bool forceSlowDown = (globeRotationTime <= slowDown_maxGlobeRotationTime);        // set a target rotation time slightly higher than measured (slowing down)
                    const bool forceSpeedUp = (globeRotationTime >= speedUp_minGlobeRotationTime);          // set a target rotation time slightly lower than measured (speeding up)

                    stepTimeNewRotation = targetStepTime;                                                   // init
                    if (forceSlowDown || forceSpeedUp) {
                        const int index{ forceSlowDown ? 0 : 1 };
                        float slope = (speedRatioSlowTurns[index] - speedRatioFastTurns[index]) / (12000. - 1000.);
                        float speedRatio = speedRatioFastTurns[index] + slope * (globeRotationTime - 1000.);
                        stepTimeNewRotation = stepTimeCurrentRotation / speedRatio;
                    }

                    // if globe rotation time is inside a calculated 'band' (narrower than the band used to change magnetic field rotation time), flag this rotation as 'in autolock range' (but not yet locked)
                    else {
                        bool thisTurnInAutoLockRange = (globeRotationTime > autoLock_minGlobeRotationTime) && (globeRotationTime < autoLock_maxGlobeRotationTime); // check if in auto locking range
                        uint8_t requiredTurnsInAutoLockRange{ (targetGlobeRotationTime >= 3000) ? (uint8_t)4 : (uint8_t)10 };
                        lastTurnsInAutoLockRangeCount = thisTurnInAutoLockRange ? min(lastTurnsInAutoLockRangeCount + 1, requiredTurnsInAutoLockRange) : 0;

                        // determine lock status and calculate sync error (when locked)
                        if (lastTurnsInAutoLockRangeCount >= requiredTurnsInAutoLockRange) {    // minimum number of globe rotations in autolock range ?
                            lockedRotations = 0;
                            rotationOutOfSyncTime = 0;
                            globeBehindCoilField_time = 0;                                     // name CHANGED v2.00                                               
                            rotationStatus = rotLocked;
                            break;
                        }
                    }

                    // -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
                    // adjust the phase angle between the rotating globe and the rotating magnetic field generated by the six coils on each rotation.
                    // the phase angle sets the starting angle of the rotating magnetic field (0 to 359 degrees), each time the reference meridian (the meridian where the 'Greenwich' magnet is located...
                    // ...on the rotating globe) is detected by the hall sensor - WHICH IS NOW.

                    // the phase angle is defined (in code, user adjustable) separately for lower and higher rotation speeds, and for speeding up / slowing down (4 defined values, in degrees).
                    // note: the phase angle to be set depends on the position of the hall sensor detecting the reference ('Greenwich') meridian.
                    //       if the hall sensor is moved in the direction of the rotation, the phase angle will decrease, and vice versa.
                    //       a phase adjustment setting is available for the user to correct for the position of the hall sensor.
                    //
                    // the set phase angle is converted to stepNo (0 to 11) and rotationTimerSamplePeriod (fraction of a step) and counting starts again from there.
                    // rotationTimerSamplePeriod value equals the required number of milliseconds (timer interrupts)
                    // the actual orientation of the coil pairs magnetic fields is only changed when a full 'next' step is reached, per implementation (at the latest after 1/12 of one rotation, or 30 degrees).

                    // NOTE: when unlocked, the phase lag is ALWAYS calculated and set at every turn of the globe, irrespective of the current globe rotation time.

                    // example: a phase angle lag of 140 degrees is calculated. This is translated to 4.67 steps (140 * 12 / 360: one rotation corresponds to 12 steps).
                    //          when the 'Greenwich' meridian passes the hall detector, the magnetic field should be set to 4.77 steps and counting up should be continue from there.
                    //          in reality, the orientation of the magnetic field is set at the next full step, as per implementation (step 5 in this example).
                    // -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

                    // calculated phase to set (degrees) = first degree term * rotation speed (rotations / second) + constant term (degrees)
                    const int index = (globeRotationTime < targetGlobeRotationTime) ? 0 : 1;
                    const long firstDegreeTerm = globeRotationLag_slope[index];      // slope    
                    const long constantTerm = globeRotationLag_1s[index];      // offset    

                    // phaseAdjustSteps: 0 to 179: angle in 2-degree units (1: 2 degrees, ... 179: 358 degrees = -2 degrees)
                    long phaseToSet = (firstDegreeTerm * 1000L) / globeRotationTime + constantTerm + ((((long)phaseAdjustSteps) << 1) % 360);      // degrees 
                    stepNo = phaseToSet * stepCount / 360;                                                                                  // integer division: 0 to step count - 1
                    rotationTimerSamplePeriod = (phaseToSet * stepTimeNewRotation * stepCount) / 360 - stepNo * stepTimeNewRotation;        // integer division: accuracy !
                }
                break;


                // last turn was locked: keep track of sync error and unlock if above limit
                case rotLocked:
                {
                    lockedRotations++;
                    globeRotationTime = globeRotationTimeCount + 1;                         // time of last full globe rotation, in sampling periods
                    globeRotationTimeCount = 0;                                             // start counting time of current globe rotation

                    /*
                    ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
                    when rotation is locked to the clock, the magnetic field generated by the 6 coils rotates at a fixed pace. This is the reference.
                    The rotation time of each successive 360-degrees turn of the globe (displayed as 'actual rotation time') will slowly converge to the
                    rotation time of this magnetic field, oscillating around it with a decreasing amplitude.
                    This time of the last full globe rotation is measured  using a hall detector registering the time of each pass of the globe's 'ANTI_Greenwich'
                    magnet (placed at the equator of the globe at 180 degrees longitude).

                    Calculating the globe 'slip'
                    ----------------------------
                    If the coil is not slipping (and not ahead of the rotating magnetic field):
                    The placement of the coils and the hall detector with respect to each other is such that at the start of one rotation of the magnetic field (t=0),
                    the globe's anti-meridian (180 degrees longitude) is still 90 degrees away from the hall detector and approaching.
                    The Greenwich meridian is then already 90 degrees past the hall detector (counterclockwise rotation).
                    So, the hall detector pulse comes 1/4 of a turn too late: t(pulse) is 1/4 T (T: time of one turn of the coil's magnetic field rotation) if
                    the globe is not slipping.

                    => Without correction, it would seem that the globe is 90 degrees behind the magnetic field generated by the coils.
                       We must subtract that time (1/4  T) to calculate the correct start time of the turn with reference to the coil rotation start time.

                    If the globe is slipping, the calculated angle will be a bit greater than zero, if the globe is ahead the angle will be a bit less than 90 degrees.

                    Convergence
                    -----------
                    Once the globe rotation time has converged to the set rotation time (coils magnetic field), ideally, the globe's two 'rotation' magnets will reside more or less in the center point...
                    ...of the two poles of the rotating magnetic field. If the globe rotates a little too fast/too slow, the magnets will slow down/speed up globe rotation (and vice versa).
                    But there's also the air resistance, which increases quadratically with the globe's rotation speed. The resulting force needs to be counteracted to get an equilibrium again:
                    for higher speeds, the globe's rotation will lag a little more behind (resulting in a slightly higher force pushing the globe forward).

                    Empirically the relationship between speed and globe rotation lag is found to be linear:
                    globe rotation lag (degrees) = 51.167 x rotation speed (full rotations / second) + 3.078 degrees

                    Just like the actual globe rotation time, the globe rotation lag is measured at each passing of the globe's 'Greenwich' magnet.

                    Globe rotation lag (in degrees) can be useful as a starting point when defining the 'speed up' and 'slow down' phase adjust constants.
                    ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
                    */

                    // change v2.00: globe lead (-) /lag (+) with respect to rotating magnetic field (coils), in seconds
                    // subtract a quarter turn because of hall sensor placement with respect to 't=0' position of coil magnetic field (see comment above)
                    globeBehindCoilField_time = (stepNo * targetStepTime) + rotationTimerSamplePeriod - (targetGlobeRotationTime >> 2);   // converted to, and displayed in degrees in main loop

                    // total globe lag (slip) or lead less than 1 / 4 rotation(targetStepTime * steps equals 1 rotation) ?
                    bool withinTolerance = (4L * abs(globeBehindCoilField_time) <= (targetGlobeRotationTime));
                    if (globeRotationTime >= 13200) { withinTolerance = false; }                                        // protection against globe stalling (12s (slowest rot. time) x 1.1) 
                    if (!withinTolerance) { rotationStatus = rotUnlocked; lastTurnsInAutoLockRangeCount = 0; break; }

                    rotationOutOfSyncTime = rotationOutOfSyncTime + (targetGlobeRotationTime - globeRotationTime);
                }
                break;
                }
            }
            // is NOT a globe position sync 
            // ----------------------------
            else {
                if ((rotationStatus == rotMeasuring) || (rotationStatus == rotUnlocked) || (rotationStatus == rotLocked)) {
                    if (globeRotationTimeCount <= (maxGlobeRotationTime)) {                     // check for time out since last globe position sync
                        globeRotationTimeCount++;                                               // no time out yet: continue counting time of current globe rotation 

                        if (rotationStatus == rotLocked) {
                            // time of current locked rotation still within limits ? yes if time since last Greenwich detect is smaller than 1.25 turns 
                            bool withinTolerance = (globeRotationTimeCount << 2) < ((targetGlobeRotationTime << 2) + targetGlobeRotationTime);
                            if (globeRotationTimeCount >= 13200) { withinTolerance = false; }                                        // protection against globe stalling (12s (slowest rot. time) x 1.1) 
                            if (!withinTolerance) {                                             // only when moving from locked --> unlocked
                                lastTurnsInAutoLockRangeCount = 0;                              // for next globe position sync timer event
                                rotationStatus = rotUnlocked;                                   // rotation NOT in sync with clock any more
                            }
                        }
                    }

                    // no globe position sync since quite some time (time out) ? set free-running mode
                    else { rotationStatus = rotNoPosSync; }
                }
            }


            // set coil pair magnetic field states
            // -----------------------------------
            if (rotationTimerSamplePeriod >= stepTimeNewRotation) {                             // >= : safety (timer should never be greater than step time)
                rotationTimerSamplePeriod = 0;

                stepNo++;
                if (stepNo >= stepCount) { stepNo = 0; }                                        // >= : safety (step no should never be greater than stepCount)

                bool coilOnSouth, coilOnNorth;                                                  // 3 coil pairs can be set individually to N-S, S-N or not engaged
                uint8_t coils{ 0 };

                for (int coilNo = 0; coilNo < 3; coilNo++) {                                    // south means attracting / pointing to a magnet's north pole

                    uint8_t coilStep = (2 * (uint8_t)coilNo + (uint8_t)stepNo);
                    if (coilStep >= stepCount) { coilStep = coilStep - stepCount; }             // avoid modulo operator (needing division - speed)

                    // NNNSSS, rotating field, smooth transition for coils switching poles
                    coilOnNorth = (coilStep >= 6) && (coilStep <= 11);                          // last parameter 10 if intermediate stepNo with 2 coils off  
                    coilOnSouth = (coilStep >= 0) && (coilStep <= 5);                           // last parameter 4 if intermediate stepNo with 2 coils off

                    if (coilOnNorth) { coils = coils | _BV(3 + 2 * coilNo); }
                    if (coilOnSouth) { coils = coils | _BV(2 + 2 * coilNo); }
                }

                coils = ~coils;                                                                 // negative logic
                portDbuffer = (portDbuffer & B00000011) | (coils & B11111100);                  // prepare coil on / off information

                PORTD = portDbuffer;                                                            // port D bits 765432 = coil wires 2B (bit 7), 2A, 1B, 1A, 0B, 0A (bit 2) - see schematic 


                PORTB = ((PORTB & ~portB_IOchannelSelectBitMask) | portB_coilFlipFlopSelect);   // PORT B: select coils flip flops
                PORTC = (PORTC & ~portC_IOdisableBit);                                          // clock signal for coil flip flops LOW then HIGH
                PORTC = (PORTC | portC_IOdisableBit);
            }

            rotationTimerSamplePeriod++;
        }

        // determine RGB status led state while not in error mode
        // ------------------------------------------------------

        bool stepTick = ((rotationTimerSamplePeriod < 20) && !(stepNo & B1));                   // signals new step (rotating magnetic field)
        bool greenwichTick = (globeRotationTimeCount < 60L);                                    // magnet passes sensor
        bool dimmed = (millis16bits & B111) == B0000;                                           // dimmed, 1/8 on

        switch (rotationStatus) {
        case rotNoPosSync:                                                                  // no position sync since a while
            // green led is either ON or flashing (period = 256 mS, 1/4 on), depending floating status
            greenLedOn = isFloating ? (targetGlobeRotationTime != 0) || (liftingSecond <= 5) : (millis16bits & 0b11111111) < 0b111111;  // not floating: green led flashes, period = 256 mS, 1/4 on
            break;
        case rotFreeRunning:                                                                    // NOT USED
            greenLedOn = !stepTick;
            break;
        case rotMeasuring:                                                                      // measuring
            // measuring: green led flickers, period = 64 mS, 3/4 on
            greenLedOn = (millis16bits & B111111) >= B010000;
            break;
        case rotUnlocked:                                                                       // not locked
            // blue led signals step ticks; green led signals magnet passing sensor ('Greenwich' event)
            blueLedOn = (dimmed || stepTick) && !greenwichTick;
            greenLedOn = greenwichTick;
            break;
        case rotLocked:                                                                         // locked
            // LED OFF
            break;
        }
    }


    // lifting magnet status is disabled: process error condition

    else {                                                                                      // error condition: lifting magnet not enabled                                                              
        TTTcontrOut = disabledMagnetOnCycles;
        OCR1A = disabledMagnetOnCycles;                                                         // init: set minimum duty cycle for magnet

        blueLedOn = (globeTime.getMillis() < 500);
        if (globeTime.getMillis() == 0L) {
            errorLedSequence++;
            if (errorLedSequence >= errorCondition + 1) { errorLedSequence = 0; }               // pause blue led flash after No of flashes indicating error type
        }

        if (errorLedSequence == 0) { blueLedOn = false; }
        redLedOn = greenLedOn = false;

        // enable lifting magnet again, after a short delay, when hall detector has sensed main globe magnet (globe upward movement passing specific point, then downward movement passing other point further down)
        switch (minMagnetEnablingDelay) {
        case -2:
            if ((prevHallReading_ADCsteps >= hallRef_ADCsteps - floatingGlobeHallRange_ADCsteps) && (hallReading_ADCsteps < hallRef_ADCsteps - floatingGlobeHallRange_ADCsteps)) { minMagnetEnablingDelay = -1; }   // upward globe movement ?
            break;
        case -1:
            if ((prevHallReading_ADCsteps <= hallRef_ADCsteps + floatingGlobeHallRange_ADCsteps) && (hallReading_ADCsteps > hallRef_ADCsteps + floatingGlobeHallRange_ADCsteps)) { minMagnetEnablingDelay = 0; }    // downward globe movement ?
            break;
        default:
            minMagnetEnablingDelay++;
            break;
        }
        if (minMagnetEnablingDelay > enforcedMinDutyCyclePeriod) { minMagnetEnablingDelay = enforcedMinDutyCyclePeriod; }
        requestEnableMagnet = (minMagnetEnablingDelay == enforcedMinDutyCyclePeriod);
        if (requestEnableMagnet) { minMagnetEnablingDelay = -2; }                                       // re-initialize
    }


    // ========== led strip led dimming ==========

    // check whether it's time to increase / decrease brightness values
    // brightness values are assigned to leds / colors in main loop, and led strip is written to in main loop as well (because time consuming)

    if ((LSminBrightnessLevel < LSmaxBrightnessLevel) && (ledStripSettings.ledEffect >= cWhiteBlue)) {  // brightness changing over time ?
        if ((!ledStripCtrl.LSlongTimeUnit) || ((millis16bits & 0b1111111) == 0)) {
            // handle 'brightness freeze' time

            ledStripCtrl.LSbrightnessFreezeTimer += ledStripCtrl.LStransitionStops;                                               // count brightness freeze time, scaled by no of freeze intervals in a cycle 
            if (ledStripCtrl.LSbrightnessFreezeTimer >= 0) { ledStripCtrl.LSbrightnessFreezeTimer -= ledStripCtrl.LSbrightnessCycleTime; }     // reset timer (LSbrightnessCycleTime = dim/freeze cycle time scaled by no of freeze intervals in a cycle) 
            bool LSdimStopped = (ledStripCtrl.LSbrightnessFreezeTimer >= -ledStripCtrl.LSbrightnessFreezeTime);                   // dimming currently stopped ? (brightness freeze)
            if (!LSdimStopped) {

                // brightness step timer triggers move to a next brightness step
                // brightness can increase, decrease or stay constant (min. and max. brightness levels) when moving to a new step

                // algorithm prevents divisions by scaling the time counted by the number of brightness steps 
                // Note - transition time and transition steps : includes constant brightness time and steps as well

                // brightness step no = current time x total number of transition steps / total transition time (linear relation between step and time)
                // => brightness step x  total transition time = current time x total number of transition steps (up, down, cst brightness)
                // => we do not count the time, but the time scaled by total number of transition steps
                // if result > 1 x transition time: brightness step = 1
                // if result > n x transition time: brightness step = n
                // each time we move to the next brightness step, we reset the brightness step timer (subtract 1 x transition time, which is the step time x the number of transition steps)
                // => if result > 0 : move to the next brightness step

                for (uint8_t i = 0; i < LSbrightnessItemCount; i++) {
                    if ((ledStripSettings.ledEffect == cWhiteBlue) && (i > 0)) { continue; }                                // brightness values either fixed or adapted outside this loop ? skip 

                    ledStripCtrl.LSbrightnessStepTimer[i] += ledStripCtrl.LSbrightnessTransitionSteps;                      // count step time, scaled by no of brightness steps 
                    if (ledStripCtrl.LSbrightnessStepTimer[i] > 0) {                                                        // time to start next brightness step ?
                        ledStripCtrl.LSbrightnessStepTimer[i] -= ledStripCtrl.LSbrightnessTransitionTime;                   // reset step timer (transition time = brightness step time scaled by total no of brightness steps)

                        if ((ledStripCtrl.LScolor[i] == LSminBrightnessLevel) && !(ledStripCtrl.LSup & (1 << i))) {         // min. brightness and counting down ?
                            if (ledStripCtrl.LSminBrightnessStepNo[i]++ == ledStripCtrl.LSbrightnessMinLvlSteps) {          // if specified, keep this brightness cst for a number of brightness steps
                                ledStripCtrl.LSminBrightnessStepNo[i] = 0;                                                  // min. brightness period reached: reset constant brightness step counter
                                ledStripCtrl.LSup = ledStripCtrl.LSup | (1 << i);                                           // now counting up again
                                ledStripCtrl.LSminReached = ledStripCtrl.LSminReached | (1 << i);                           // adjust flag for this color
                            }
                        }
                        else if ((ledStripCtrl.LScolor[i] == LSmaxBrightnessLevel) && (ledStripCtrl.LSup & (1 << i))) {     // max. brightness and counting up ?
                            if (ledStripCtrl.LSmaxBrightnessStepNo[i]++ == ledStripCtrl.LSbrightnessMaxLvlSteps) {          // if specified, keep this brightness cst for a number of brightness steps
                                ledStripCtrl.LSmaxBrightnessStepNo[i] = 0;                                                  // max. brightness period reached: reset constant brightness step counter
                                ledStripCtrl.LSup = ledStripCtrl.LSup & ~(1 << i);                                          // now counting down again
                                ledStripCtrl.LSmaxReached = ledStripCtrl.LSmaxReached | (1 << i);                           // adjust flag for this color
                            }
                        }

                        if ((ledStripCtrl.LSminBrightnessStepNo[i] == 0) && (ledStripCtrl.LSmaxBrightnessStepNo[i] == 0)) { // not in a period of constant (min or max) brightness
                            (ledStripCtrl.LSup & (1 << i)) ? ledStripCtrl.LScolor[i]++ : ledStripCtrl.LScolor[i]--;         // increase or decrease brightness ?
                            ledStripCtrl.LSupdate = ledStripCtrl.LSupdate | (1 << i);                                       // flag that a brightness is changed: leds need to be re-written
                        }
                    }
                }
            }
        }
    }

    // ========== safety checks ==========

    // sticky globe 
    if ((hallReading_ADCsteps <= hallRef_ADCsteps - floatingGlobeHallRange_ADCsteps)) {
        stickyGlobePeriodCount++;
        if (stickyGlobePeriodCount > allowedDroppedOrStickyGlobePeriod) { stickyGlobePeriodCount = allowedDroppedOrStickyGlobePeriod; }
    }
    else { stickyGlobePeriodCount = 0; }

    // check 'dropped globe' condition (hall detector reading = max, OR lifting magnet is max. duty cycle)
    if ((hallReading_ADCsteps >= hallRef_ADCsteps + floatingGlobeHallRange_ADCsteps)) {
        droppedGlobePeriodCount++;                                                                      // allow a minimum period with maximum duty cycle to allow handling the globe
        if (droppedGlobePeriodCount > allowedDroppedOrStickyGlobePeriod) { droppedGlobePeriodCount = allowedDroppedOrStickyGlobePeriod; }
    }
    else { droppedGlobePeriodCount = 0; }

    // calculate current error condition
    uint8_t currentErrorCondition{ errNoError };
    if (droppedGlobePeriodCount == allowedDroppedOrStickyGlobePeriod) { currentErrorCondition = errDroppedGlobe; }
    else if (stickyGlobePeriodCount == allowedDroppedOrStickyGlobePeriod) { currentErrorCondition = errStickyGlobe; }
    else if (highLoad) { currentErrorCondition = errMagnetLoad; }
    else if (tempSmooth > (maxTemp - (liftingMagnetEnabled ? 0 : 200))) { currentErrorCondition = errTemp; }    // hysteresis 2 degrees

    // decide which action to take
    bool disableNow = (liftingMagnetEnabled && (currentErrorCondition != errNoError));
    bool enableNow = (!liftingMagnetEnabled && (currentErrorCondition == errNoError) && requestEnableMagnet);
    bool cannotEnable = (!liftingMagnetEnabled && (currentErrorCondition != errNoError) && requestEnableMagnet);
    requestEnableMagnet = false;                                                                // reset

    // take action to enter or exit error condition
    if (enableSafety) {
        if (disableNow) {
            rotationStatus = rotNoPosSync;                                                      // init (rotating field OFF) 
            liftingMagnetEnabled = false;                                                       // will take effect in next cycle   
            errorCondition = currentErrorCondition;
            errorLedSequence = 0;
        }

        else if (enableNow) {
            rotationStatus = rotNoPosSync;                                                      // no position sync yet (rotating field OFF)
            TTTintTerm = initialTTTintTerm << PIDcalculation_BinaryFractionDigits;              // reset integrator term to initial value for easier globe handling

            liftingMagnetEnabled = true;                                                        // if it was disabled by overload condition
            errorCondition = errNoError;                                                        // attempt to enable magnets again
        }

        else if (cannotEnable) {
            // nothing to do
        }
    }


    // ========== do some housekeeping ==========

    // is globe floating at this time ? 
    isFloating = ((droppedGlobePeriodCount < allowedNonFloatingGlobePeriod) && (stickyGlobePeriodCount < allowedNonFloatingGlobePeriod) && (errorCondition == errNoError));

    if (isFloating) {                                                                           // globe is currently floating ?
        liftingMilliSecond++;                                                                   // counts to 1 second
        if (liftingMilliSecond == oneSecondCount) {
            liftingMilliSecond = 0;                                                             // init only
            liftingSecond++;
        }
        sumErrSignalMagnitude += abs(errorSignal);                                              // add up current error signal magnitude to total (with standard accuracy = ADC reading)
    }
    else {
        liftingMilliSecond = 0;                                                                 // not floating: keep lifting time at zero
        liftingSecond = 0;
        sumErrSignalMagnitude = 0;                                                              // do not measure average vertical position error (keep at zero)
        TTTintTerm = initialTTTintTerm << PIDcalculation_BinaryFractionDigits;                  // reset integrator term to initial value for easier globe handling
        rotationStatus = rotNoPosSync;                                                          // init rotation status (rotating field OFF)
        hallRef_ADCsteps = targetHallRef_ADCsteps;                                              // no need for smoothening transition as magnet is not lifting)
        if (printPIDtimeCounter <= printPIDperiod) { printPIDtimeCounter = printPIDperiod; }    // prepare for last print (when printPIDtimeCounter = printPIDperiod + 1)                               
    }

    if (rotationStatus == rotLocked) {
        lockedMilliSecond++;                                                                    // counts to 1 second
        if (lockedMilliSecond == oneSecondCount) {
            lockedMilliSecond = 0;
            lockedSecond++;
        }
    }
    else {
        lockedMilliSecond = 0;
        lockedSecond = 0;
    }

    // keep track of magnet ON cycles
    sumMagnetOnCycles += TTTcontrOut;

    // measure processor idle time
    sumIdleLoopMicros += (long)(idleLoopNanos500 >> 1);
    idleLoopNanos500 = 0;                                                                       // integer for speed in idle loop: reset every millisecond to prevent overflow

    // remember previous status
    bool statusChanged = (rotationStatus != holdRotationStatus) || (errorCondition != holdErrorCondition) || (isFloating != holdIsFloating);
    holdRotationStatus = rotationStatus;                                                        // remember previous status
    holdErrorCondition = errorCondition;
    holdIsFloating = isFloating;


    // ========== communicate with main: events ==========

    // several event types can be triggered 
    // events are maintained by a FIFO event message buffer 

    uint8_t* messagePtr{ nullptr };

    // events happening at regular intervals at a relatively fast rate (multiple times per second), NOT synchronized with fixed parts of a second  
    if ((millis16bits & (fastDataRateSamplingPeriods - 1)) == 0) {
        if (globeEvents.addChunk(eFastRateData, sizeof(FastRateData), &messagePtr)) {
            ((FastRateData*)messagePtr)->eventMillis = millis16bits;
            ((FastRateData*)messagePtr)->sumIdleLoopMicros = sumIdleLoopMicros;
            ((FastRateData*)messagePtr)->sumISRdurations = sumISRdurations;
            ((FastRateData*)messagePtr)->sumMagnetOnCycles = sumMagnetOnCycles;
            ((FastRateData*)messagePtr)->sumADCtemp = sumADCtemp;
            ((FastRateData*)messagePtr)->sumErrSignalMagnitude = sumErrSignalMagnitude >> PIDcalculation_BinaryFractionDigits;  // remove extra digits again (coming from error signal) 
            sumIdleLoopMicros = 0;                                                              // reset (note that sumADCtemp is a single meas. every 128 mS and does not need to be reset)
            sumISRdurations = 0;
            sumMagnetOnCycles = 0;
            sumErrSignalMagnitude = 0;
        }
    }

    // second event
    if (globeTime.getMillis() == 0L) {
        if (globeEvents.addChunk(eSecond, sizeof(SecondData), &messagePtr)) {
            ((SecondData*)messagePtr)->eventSecond = globeTime.getSecond();
            ((SecondData*)messagePtr)->liftingSecond = liftingSecond;
            ((SecondData*)messagePtr)->lockedSecond = lockedSecond;
            ((SecondData*)messagePtr)->realTTTintegrationTerm = (TTTintTerm >> PIDcalculation_BinaryFractionDigits);    // 1 sample every second (slow moving)
        }
    }

    // time cues: events synchronized with fixed parts of a second, without any data to be transferred
    bool blink = (globeTime.getMillis() == blinkTimeCount);
    bool spareEvent = false;                                                                    // disabled -> if needed, you can create more time cues, for example: bool spareEvent = (milliSecond == spareTimeCount);
    if (blink || spareEvent) {                                                                  // only one event can occur at the same time
        globeEvents.addChunk(blink ? eBlink : eSpareNoDataEvent1, 0, &messagePtr);              // cue only, no data
    }

    // status change event 
    if (statusChanged || forceStatusEvent) {
        if (globeEvents.addChunk(eStatusChange, sizeof(StatusData), &messagePtr)) {
            ((StatusData*)messagePtr)->eventMilliSecond = globeTime.getMillis();
            ((StatusData*)messagePtr)->eventSecond = globeTime.getSecond();
            ((StatusData*)messagePtr)->rotationStatus = rotationStatus;
            ((StatusData*)messagePtr)->errorCondition = errorCondition;
            ((StatusData*)messagePtr)->isFloating = isFloating;
            ((StatusData*)messagePtr)->isGreenwich = isGreenwich;

            forceStatusEvent = false;                                                           // 'not floating', 'no position sync' and 'rotation OFF' share same status, so force status re-write
        }
    }

    // globe position sync event: log AFTER status event
    if (isGreenwich) {
        if (globeEvents.addChunk(eGreenwich, sizeof(GreenwichData), &messagePtr)) {
            ((GreenwichData*)messagePtr)->eventMilliSecond = globeTime.getMillis();
            ((GreenwichData*)messagePtr)->eventSecond = globeTime.getSecond();
            ((GreenwichData*)messagePtr)->globeRotationTime = globeRotationTime;
            ((GreenwichData*)messagePtr)->lockedRotations = lockedRotations;
            ((GreenwichData*)messagePtr)->rotationOutOfSyncTime = rotationOutOfSyncTime;        // drift since first locked rotations (v2.00: not used any more)
            ((GreenwichData*)messagePtr)->globeBehindCoilField_time = globeBehindCoilField_time;// globe rotation start versus magnetic field rotation start (coils)
        }
    }

    // led strip brightness change events
    if (ledStripCtrl.LSupdate) {
        if (globeEvents.addChunk(eLedstripData, sizeof(LedstripData), &messagePtr)) {
            ((LedstripData*)messagePtr)->LSupdate = ledStripCtrl.LSupdate;
            ((LedstripData*)messagePtr)->LSminReached = ledStripCtrl.LSminReached;
            ((LedstripData*)messagePtr)->LSmaxReached = ledStripCtrl.LSmaxReached;
            for (uint8_t i = 0; i <= 2; i++) { ((LedstripData*)messagePtr)->LScolor[i] = ledStripCtrl.LScolor[i]; }

            ledStripCtrl.LSupdate = B000;                            // reset flags for each color (RGB): update color now, min & max color reached flags  
            ledStripCtrl.LSminReached = B000;
            ledStripCtrl.LSmaxReached = B000;
        }
    }

    // measure (with or w/o step response)
    if (printPIDtimeCounter <= printPIDperiod) {
        printPIDtimeCounter++;
        if (globeEvents.addChunk(eStepResponseData, sizeof(StepResponseData), &messagePtr)) {
            ((StepResponseData*)messagePtr)->count = (uint16_t)printPIDtimeCounter;
            ((StepResponseData*)messagePtr)->hallReading_ADCsteps = (uint16_t)hallReading_ADCsteps;
            ((StepResponseData*)messagePtr)->TTTcontrOut = (uint16_t)TTTcontrOut;
            if (printPIDtimeCounter == 1) { firstFullAccIntTerm = (uint32_t)TTTintTerm; }       // only first value needed: do not waste message buffer space
        }
    }


    // ========== set auxiliary flip flops ==========

    // set leds on/off, switch rotating magnetic field on/off, signal end of ISR (is signal was set at ISR start to reset hardware watchdog)
    bool enableMotor = !((rotationStatus == rotNoPosSync) || (rotationStatus == rotMeasuring) || (errorCondition != errNoError));

    // set auxiliary flip flop bits
    portDbuffer = portDbuffer & ~portD_interruptInProgressBit;                                  // signal end of interrupt routine (e.g. for test purposes)

    if (enableMotor) { portDbuffer = portDbuffer | portD_enableMotorBit; }
    else { portDbuffer = portDbuffer & ~portD_enableMotorBit; }

    if (blueLedOn) { portDbuffer = portDbuffer | portD_blueStatusLedBit; }                      // led on when voltage low
    else { portDbuffer = portDbuffer & ~portD_blueStatusLedBit; }

    if (greenLedOn) { portDbuffer = portDbuffer | portD_greenStatusLedBit; }
    else { portDbuffer = portDbuffer & ~portD_greenStatusLedBit; }

#if (BOARD_VERSION == 101)                                                                      // no red led prior to board version 101
    if (redLedOn) { portDbuffer = portDbuffer & ~portD_redStatusLedbit; }                       // red led: negative logic
    else { portDbuffer = portDbuffer | portD_redStatusLedbit; }
#endif

    PORTD = portDbuffer;

    PORTB = ((PORTB & ~portB_IOchannelSelectBitMask) | portB_auxFlipFlopSelect);                // PORT B: select aux flip flops
    PORTC = (PORTC & ~portC_IOdisableBit);                                                      // clock signal for aux flip flops LOW then HIGH
    PORTC = (PORTC | portC_IOdisableBit);

    PORTB = holdPortBduringInt;                                                                 // restore port B contents
    PORTD = holdPortDduringInt;                                                                 // restore port D contents


    // ========== regularly initiate ADC conversion temp. sensor ==========

    // one mS before fast rate data event, so that it will be available by then

    if ((millis16bits & (fastDataRateSamplingPeriods - 1)) == (fastDataRateSamplingPeriods - 1)) {    // initiate ADC conversion temp sensor value
        ADMUX = (B01 << REFS0) | (B0001 << MUX0);
        ADCSRA |= (1 << ADEN) | (1 << ADSC) | (1 << ADIE) | (B111 << ADPS0);
        ADCisTemp = true;                                                                       // indicate this is a temp. measurement (not a hall sensor measurment)
    }


    // ========== measure ISR duration (also check for passing 0.5 mS) ==========

    int intServDurationInitial = TCNT1, singleISRduration;
    do {
        singleISRduration = TCNT1;
    } while (intServDurationInitial == singleISRduration);
    if (intServDurationInitial > singleISRduration) { singleISRduration = 2 * timer1Top - singleISRduration; }  // 2000 steps in 1 mS
    singleISRduration = ((singleISRduration - ISRstart) >> 1);                                  // in microseconds
    sumISRdurations += (long)singleISRduration;                                                 // add  

}

