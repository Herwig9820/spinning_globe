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
An Arduino nano esp32, acting as a bridge, will control the spinning globe (changing settings, checking states)
over WiFi, e.g. using MQTT.

Note that, if the program is compiled with this option enabled, hardware buttons and LCD (connector SV2)...
...will be inoperable (switches are still functioning). USB terminal is not used except for a welcome message.

===============================================================================================
*/


/*
===============================================================================
    send and receive FIFO buffers
===============================================================================

Send and receive queues are implemented as ring buffers (FIFO), accessed from
the main loop only: no synchronization (SPSC, ...) needed

Note on AVR MCU's
-----------------
- the Wire master library does not call any user functions (no callbacks) during
  the execution of Wire library ISRs (the Wire slave library does).

===============================================================================
*/

#include "master_context.h"        // must come first: defines WITH_WIRE_COMM

#define BLINK_LED_ON_WIRE_COMM 0

#if !defined(WITH_WIRE_COMM)
#error "WITH_WIRE_COMM is not defined - check master_context.h is included"
#endif

// This guard is NOT about the code below: -ffunction-sections plus --gc-sections
// already discard every unreferenced function, so an unused TransportMaster costs
// nothing. The guard exists solely to suppress the #include <Wire.h>.
//
// Including it makes the builder compile the Wire library, and twi.c contains
// ISR(TWI_vect). Interrupt vectors are KEEP-anchored in the linker script, so an
// unused TWI ISR can never be collected - it is reachable from hardware, not from
// code. The function bodies are inside the guard only because they cannot compile
// without the header.
//
// Measured on Nano/atmega328p: 962 bytes of flash (566 of which is the ISR itself)
// and 113 bytes of RAM (the three 32-byte twi buffers plus state variables).


#if WITH_WIRE_COMM

#include <Wire.h>

#include "master_transport.h"
using namespace WireTransport;

// All TransportMaster methods run in the main loop only (no ISR access): no barriers or atomic blocks needed.

TransportMaster::TransportMaster(volatile bool& triggerWireCommLed) : _triggerWireCommLed(triggerWireCommLed) {
}

TransportMaster::~TransportMaster() {
}

void TransportMaster::begin() {
    recoverBus();                       // free the bus if a slave still holds SDA low
    Wire.begin();
    Wire.setClock(I2C_CLOCK);
    Wire.setWireTimeout(10000, true);   // 10 ms; on timeout, abort the transaction and reset the I2C hardware
}

// A slave interrupted in the middle of a byte (e.g. master reset during a read) can hold SDA low.
// Clock SCL until the slave releases SDA (at most 9 pulses), then generate a STOP.
// Open drain: a line is driven LOW or released (pull-up), never driven HIGH.
void TransportMaster::recoverBus() {
    pinMode(SDA, INPUT_PULLUP);
    pinMode(SCL, INPUT_PULLUP);
    delayMicroseconds(5);

    for (uint8_t i = 0; (i < 9) && (digitalRead(SDA) == LOW); ++i) {
        digitalWrite(SCL, LOW); pinMode(SCL, OUTPUT);       // SCL low (write LOW first: never drive high)
        delayMicroseconds(5);
        pinMode(SCL, INPUT_PULLUP);                         // release SCL
        delayMicroseconds(5);
    }

    // STOP: SDA goes from low to high while SCL is high
    digitalWrite(SDA, LOW); pinMode(SDA, OUTPUT);
    delayMicroseconds(5);
    pinMode(SDA, INPUT_PULLUP);
    delayMicroseconds(5);
}


/*
===============================================================================
RING BUFFER IMPLEMENTATION
===============================================================================
*/

//  ========== Tx queue full ? empty ? ==========

bool TransportMaster::TxFull() {
    uint8_t next = (txHead + 1) % TX_QUEUE_SIZE;
    return (next == txTail);                                        // tx queue full ?
}

bool TransportMaster::TxEmpty() {
    return (txHead == txTail);                                      // tx queue empty ?
}


//  ========== enqueueTx: safe from ISR. Returns true if enqueued, false if queue full ==========

bool TransportMaster::enqueueTx(uint8_t msgType, uint8_t payloadSize, const void* payload, uint8_t expReplyMsgType, uint8_t expReplyPayloadSize) {

    if (!resyncFlags.synced_wireCommEnabled) { return false; }

    uint8_t next = (txHead + 1) % TX_QUEUE_SIZE;
    if (next == txTail) {                                           // tx queue full ?
        masterSendStats.E_stats_tx_full++;
        return false;
    }

    // seq num must be added here and stored in txQueue because it's included in the crc which is calculated here
    txQueue[txHead][WireFrame::OFFSET_MSG_TYPE] = msgType;
    txQueue[txHead][WireFrame::OFFSET_PAYLOAD_SIZE] = payloadSize;
    txQueue[txHead][WireFrame::OFFSET_SEQ_NUM] = msgSeqNum;
    txQueue[txHead][WireFrame::OFFSET_MSG_PARAM] = MSG_PARAM_NONE;
    ++msgSeqNum;        // not earlier

    for (uint8_t i = 0; i < payloadSize; ++i) {                     // payload must be in txQueue BEFORE the crc is calculated
        txQueue[txHead][HEADER_SIZE + i] = ((const uint8_t*)payload)[i];
    }

    txQueue[txHead][HEADER_SIZE + payloadSize] = wireCrc8OfBuffer(&txQueue[txHead][0], HEADER_SIZE + payloadSize);
    // remember REPLY MESSAGE SIZE, in queue: THIS will decide if data is requested from a slave. 0xff if no reply expected
    txExpReplyMsgType[txHead] = expReplyMsgType;
    txExpReplyMsgSize[txHead] = (expReplyPayloadSize == 0xff) ? 0xff : HEADER_SIZE + expReplyPayloadSize + 1;

#if DEBUG_WIRE_MASTER
    Serial.print(F(" -- enq slot ")); Serial.println(txHead);
#endif
    txHead = next;
    return true;        // enqueued (but not yet sent)
};


// ========== dequeueRx: safe from ISR. Returns true if enqueued, false if queue empty ==========

bool TransportMaster::dequeueRx(uint8_t& msgType, uint8_t& payloadSize, void* payload) {

    if (!resyncFlags.synced_wireCommEnabled) { return false; }

    if (rxHead == rxTail) { return false; }                         // rx queue empty ?
    msgType = rxQueue[rxTail][WireFrame::OFFSET_MSG_TYPE];
    payloadSize = rxQueue[rxTail][WireFrame::OFFSET_PAYLOAD_SIZE];
    if (payloadSize > SLAVE_PAYLOAD_MAX) payloadSize = 0;
    for (uint8_t i = 0; i < payloadSize; ++i) {
        ((uint8_t*)payload)[i] = rxQueue[rxTail][HEADER_SIZE + i];
    }
    rxTail = (rxTail + 1) % RX_QUEUE_SIZE;
    return true;            // message dequeued
};


// ========== PROCESS: SEND TX QUEUES AND RECEIVE RX QUEUES ==========

// must be frequently called from within main loop 

TransportMaster::returnCode TransportMaster::sendAndReceiveMessage(bool& msgHandled, bool& appMsgReplyOK) {
    static uint8_t expReplyMsgType, expReplyMsgSize{}, expReplySeqNumber{};

    static uint8_t sendRetryCount = 0;

    msgHandled = appMsgReplyOK = false;                             // init

    unsigned long now_micros = micros();
    unsigned long timePassed{};

    static unsigned long lastTaskTime_micros = now_micros;          // delay scheduling
    static unsigned long lastPollTime_micros = now_micros;


    /* ---------- supervisor: sign of life timeout ? Try starting with a resync cycle */

    if (millis() - supervisorCheckTime > SUPERVISOR_TO) {
        supervisorCheckTime = millis();
        resyncFlags.requestResync = 1;
        resyncReason = ResyncReason::RR_SUPERVISOR_TIMEOUT;
        state = MasterState::MS_IDLE;
#if DEBUG_WIRE_MASTER
        Serial.print(millis()); Serial.println(F(" ! sign of life time out"));
#endif
    }

    /* ---------- state machine: MS_IDLE: enqueue message if available ---------- */

    if (state == MasterState::MS_IDLE) {
        // bus idle but SDA held low: a slave is stuck in the middle of a byte. Free the bus and restart Wire
        if (digitalRead(SDA) == LOW) {
#if DEBUG_WIRE_MASTER
            Serial.print(millis()); Serial.println(F(" ! SDA stuck low: bus recovery"));
#endif
            Wire.end();
            begin();                        // recoverBus(), then Wire.begin(), clock and timeout
        }

        // unsynced (e.g. after startup) and the last attempt got no valid reply: try again (a version mismatch waits for the sign-of-life timeout)
        if (!resyncFlags.synced_wireCommEnabled && !versionMismatch) {
            resyncFlags.requestResync = 1;
            supervisorCheckTime = millis();      // retries handle recovery while unsynced: keep the sign-of-life timeout out of it
        }

        if (resyncFlags.requestResync) {
            versionMismatch = false;                                // init
            resyncFlags.requestResync = 0;                          // trigger noted; resync reason stored 
            resyncFlags.synced_wireCommEnabled = 0;                 // app messages disabled; transport level sync message flow instead
            txHead = txTail = rxHead = rxTail = 0;                  // empty Rx and Tx queues
            msgSeqNum = 0;

#if DEBUG_WIRE_MASTER
            Serial.print(millis()); Serial.print(F(" ====>>>> sync out, reason = ")); Serial.println(resyncReason);
#endif
            copyResyncMsgToOut(txOutBuffer, resyncReason, expReplyMsgType, expReplyMsgSize, expReplySeqNumber);
        }
        else {
            // If RX queue is full, we can't accept a reply, so don't send
            uint8_t next = (rxHead + 1) % RX_QUEUE_SIZE;
            if (next == rxTail) { return returnCode::I_rx_backPressure; }   // wait for rx consumer (do not set msgHandled: message was never sent and is still in txQueue)

            // message available in tx queue ? Copy to out buffer
            if (!copyTXqueueTailToOut(txOutBuffer, expReplyMsgType, expReplyMsgSize, expReplySeqNumber)) { return returnCode::I_idle; }
        }
        sendRetryCount = 0;
        state = MasterState::MS_SEND;                               // change status to MS_SEND 
    }


    /* ---------- state machine: MS_SEND: send message to slave (respect inter-message spacing) ---------- */

    if (state == MasterState::MS_SEND) {
        // Respect scheduling (backoff time)

        // check inter-message spacing (non-blocking)
        timePassed = (now_micros - lastTaskTime_micros);            // unsigned integer subtraction: modulo 2^32
        if (timePassed < MIN_CYCLE_PERIOD_MICROS) { return returnCode::I_waitForCue; }

        // transmit; in case of error, retry a few times (non-blocking) 
        bool ok = i2cWriteMessage(txOutBuffer);                     // Wire write

        lastTaskTime_micros = now_micros;

        if (!ok) {                                                  // Wire library sendAndReceiveMessage error 
            // manage retries: if exceeded MAX_RETRIES, drop the packet (advance tail)
            if (++sendRetryCount < MAX_TRIES_PER_PACKET) {          // max. retries was reached before ?
                // stay in SEND state: max. tries not yet attempted
                masterSendStats.W_stats_tx_retrying++;              // warning only: count retries
                return returnCode::W_tx_retrying;
            }

            // write retries exhausted: advance txTail (pop the packet), increment error counter and go back to idle
            if (resyncFlags.synced_wireCommEnabled) { txTail = (txTail + 1) % TX_QUEUE_SIZE; }    // advance tx tail (even with 8-bit length, operation  is not atomic)
            masterSendStats.E_stats_tx_wireXmitError++;             // after max retries: error
            msgHandled = true;
            state = MasterState::MS_IDLE;
            return returnCode::E_tx_wireXmitError;
        }


        // success
        masterSendStats.I_stats_tx_sent++;
        if (resyncFlags.synced_wireCommEnabled) {
            // advance txTail (pop the packet), increment counter and move state to 'wait before polling'
            txTail = (txTail + 1) % TX_QUEUE_SIZE;                  // (even with 8-bit length, operation  is not atomic)
        }
        state = MasterState::MS_WAIT_BEFORE_POLLING;
    }


    /* ---------- state machine: MS_WAIT_BEFORE_POLLING ---------- */

    // wait a fixed time (the minimum cycle time) before starting polling
    if (state == MasterState::MS_WAIT_BEFORE_POLLING) {
        timePassed = (now_micros - lastTaskTime_micros);            // unsigned integer subtraction: modulo 2^32
        if (timePassed < MIN_CYCLE_PERIOD_MICROS) { return returnCode::I_waitForCue; }  // Respect scheduling (holdoff)

        lastTaskTime_micros = lastPollTime_micros = now_micros;     // init
        while (Wire.available()) { (void)Wire.read(); }             // drain any stale bytes
        state = MasterState::MS_POLL_UNTIL_SLAVE_READY;
    }


    /* ---------- state machine: poll until slave ready or timeout (non-blocking) ---------- */

    if (state == MasterState::MS_POLL_UNTIL_SLAVE_READY) {
        timePassed = (now_micros - lastTaskTime_micros);            // unsigned integer subtraction: modulo 2^32
        if (timePassed > MAX_WAIT_FOR_SLAVE_READY_MICROS) {
            masterReceiveStats.E_stats_rx_timeOut++;
            state = MasterState::MS_IDLE;
            msgHandled = true;
            return returnCode::E_rx_timeOut;                        // reply did not arrive in time
        }

        // poll once every 'SLAVE_POLL_INTERVAL_MICROS'
        timePassed = now_micros - lastPollTime_micros;              // unsigned integer subtraction: modulo 2^32
        if (timePassed < SLAVE_POLL_INTERVAL_MICROS) { return returnCode::I_waitForCue; }
        lastPollTime_micros = now_micros;

        // start polling
        constexpr uint8_t request = WireTransport::M_CTRL_POLL;
        // default reply if Wire.write error: BUSY(or WAIT FOR HELLO)
        const uint8_t defaultReply = WireTransport::S_CTRL_BUSY;
        Wire.beginTransmission(I2C_SLAVE_ADDR);
        Wire.write(&request, 1);                                    // request 1 byte from slave
        uint8_t err = Wire.endTransmission();                       // 0 == success

        uint8_t reply = defaultReply;

        if (err == 0) {
#if DEBUG_WIRE_MASTER
            Serial.print(millis()); Serial.print(F(" > write poll : ")); Serial.println(reply, HEX);
#endif
            // 1 byte received ? 
            if (i2cReadMessage(&reply, 1)) {
                // Any poll result other than READY is treated as BUSY by design
                if ((reply != WireTransport::S_CTRL_READY)          // an erroneous reply byte is captured here (although nothing is done with it) 
                    && (reply != WireTransport::S_CTRL_BUSY) && (reply != WireTransport::S_CTRL_WAIT_SYNC) && (reply != WireTransport::S_CTRL_APP_LAYER_DOWN)) {
                    reply = defaultReply;
                }
            }

            // nothing received
            else { reply = defaultReply; }     // reading BUSY (or WAIT FOR HELLO)/READY reply timeout error (although nothing is done with it)

            if (reply != WireTransport::S_CTRL_READY) {
#if DEBUG_WIRE_MASTER
                Serial.print(millis()); Serial.print(F(" < poll reply: ")); Serial.println(reply, HEX);
#endif        
            }
        }

        // slave requests the master to send a 'M_CTRL_MSG_RESYNC' message (starting a resync message exchange))
        // note: when the master sent a resync message that is properly received by the slave, the slave will answer polls with 'S_CTRL_READY'
        if (reply == WireTransport::S_CTRL_WAIT_SYNC) {
#if DEBUG_WIRE_MASTER
            Serial.println(F("PR_SYN"));
#endif
            resyncFlags.requestResync = 1;
            resyncReason = ResyncReason::RR_SLAVE_REQUESTS_RESYNC;

            txHead = txTail = rxHead = rxTail = 0;                  // resync first    
            msgHandled = true;
            state = MasterState::MS_IDLE;
            return returnCode::I_slaveRequestsVersion;
        }

        // slave answers poll indicating the app layer is currently down  
        else if (reply == WireTransport::S_CTRL_APP_LAYER_DOWN) {
#if DEBUG_WIRE_MASTER
            Serial.println(F("PR_APD"));
#endif
            txHead = txTail = rxHead = rxTail = 0;                  // slave app layer is down: reset Tx and Rx buffers
            supervisorCheckTime = millis();                         // the slave answered: it is alive, only its app layer is not up yet
            msgHandled = true;
            state = MasterState::MS_IDLE;                           // slave will not send a reply msg after a S_CTRL_APP_LAYER_DOWN byte; no need to drain
            return returnCode::I_slaveAppLayerDown;
        }

        else if (reply == WireTransport::S_CTRL_READY) {
            state = MasterState::MS_RECEIVE;                        // and continue
        }

        else { return returnCode::I_waitForCue; }                   // BUSY (or no valid reply): keep polling    }
    }


    /* ---------- state machine: receive slave message  ---------- */

    // RECEIVE state: attempt read if expected by protocol
    // NOTE: one message out results in one message in (1:1)

    if (state == MasterState::MS_RECEIVE) {
        timePassed = now_micros - lastTaskTime_micros;                                  // unsigned integer subtraction: modulo 2^32
        if (timePassed < MIN_CYCLE_PERIOD_MICROS) { return returnCode::I_waitForCue; }  // Respect scheduling (holdoff)

        bool ok = i2cReadMessage(rxInBuffer, expReplyMsgSize);      // size needed to read correct number of bytes from buffer
        lastTaskTime_micros = now_micros;                           // init
        if (!ok) {
            masterReceiveStats.E_stats_rx_timeOut++; // do NOT re-enqueue; we drop/ignore reply
            msgHandled = true;
            state = MasterState::MS_POST_RX_ERROR_HOLDOFF;
            return returnCode::E_rx_timeOut;
        }

        // if not commented out: blink on-board led once each time a message is read
        #if BLINK_LED_ON_WIRE_COMM
        _triggerWireCommLed = true;                                 // 'message received' signal - handled in timer interrupt
        #endif

        // note: if a resync sequence is underway, the actual copy to the Rx queue is skipped
        returnCode wireStatus = copyInToRXqueueHead(rxInBuffer, expReplyMsgType, expReplyMsgSize, expReplySeqNumber);

        if (wireStatus == returnCode::E_rx_seqMismatch) {
            resyncFlags.requestResync = 1;
            resyncReason = ResyncReason::RR_SEQ_MISMATCH;
        }

        state = (wireStatus == returnCode::I_xmitOK) ? MasterState::MS_IDLE : MasterState::MS_POST_RX_ERROR_HOLDOFF;    // crc, msg sequence, msg type error

        msgHandled = true;
        appMsgReplyOK = (wireStatus == returnCode::I_xmitOK) && (rxInBuffer[WireFrame::OFFSET_MSG_TYPE] != WireTransport::S_CTRL_MSG_RESYNC);
        return wireStatus;
    }


    /* ---------- state machine: MS_POST_RX_ERROR_HOLDOFF: extra hold off time after rx error ---------- */

    if (state == MasterState::MS_POST_RX_ERROR_HOLDOFF) {
        timePassed = now_micros - lastTaskTime_micros;
        if (timePassed < POST_ERROR_HOLDOFF_MICROS) { return returnCode::I_waitForCue; }

        state = MasterState::MS_IDLE;
        return returnCode::I_idle;
    }

    return returnCode::I_waitForCue;                                // safety (control doesn't pass here)
}


// ========== request a wire message resync /get wire comm enabled flag ==========

bool TransportMaster::applCommEnabled() { return resyncFlags.synced_wireCommEnabled; }

// ========== GET master send and receive stats ==========

void TransportMaster::getAndClearSendStats(I2C_m_masterSendStats& sendStatSnapshot) {
    // constant cast needed because it removes 'volatile' implicitly (can not assign volatile to non-volatile)
    sendStatSnapshot = const_cast<const I2C_m_masterSendStats&>(masterSendStats);
    masterSendStats.zeroMembers();
}

void TransportMaster::getAndClearReceiveStats(I2C_m_masterReceiveStats& receiveStatSnapshot) {
    // constant cast needed because it removes 'volatile' implicitly (can not assign volatile to non-volatile)
    receiveStatSnapshot = const_cast<const I2C_m_masterReceiveStats&>(masterReceiveStats);
    masterReceiveStats.zeroMembers();
}


// ================= HELPERS: SEND TX QUEUE TAIL  =================

bool TransportMaster::copyTXqueueTailToOut(uint8_t* const out, uint8_t& expReplyMsgType, uint8_t& expReplyMsgSize, uint8_t& expReplySeqNum) {
    uint8_t head, tail;
    head = txHead;
    tail = txTail;

    if (head == tail) { return false; }                             // empty

#if DEBUG_WIRE_MASTER
    Serial.print(millis()); Serial.print(F(">>  ")); Serial.println(txQueue[tail][0]);
#endif

    uint8_t msgLength = HEADER_SIZE + txQueue[tail][WireFrame::OFFSET_PAYLOAD_SIZE] + 1;         // message ID, payload length, crc
    memcpy(out, (uint8_t*)txQueue[tail], msgLength);                // copy struct
    expReplyMsgType = txExpReplyMsgType[tail];                      // remember message type  
    expReplyMsgSize = txExpReplyMsgSize[tail];                      // remember message size (0xff: no reply expected)
    expReplySeqNum = txQueue[tail][WireFrame::OFFSET_SEQ_NUM];      // remember message sequence number
    return true;
}


void TransportMaster::copyResyncMsgToOut(uint8_t* const out, uint8_t resyncReason, uint8_t& expReplyMsgType, uint8_t& expReplyMsgSize, uint8_t& expReplySeqNum) {
    // prepare 'hello' message (signals start of resync sequence to slave)
    out[WireFrame::OFFSET_MSG_TYPE] = WireTransport::M_CTRL_MSG_RESYNC;
    out[WireFrame::OFFSET_PAYLOAD_SIZE] = 0;                        // PAYLOAD size                                 
    out[WireFrame::OFFSET_SEQ_NUM] = WIRE_TRANSPORT_PROTOCOL_VERSION;           // replaces sequence number during resync
    out[WireFrame::OFFSET_MSG_PARAM] = resyncReason & 0x0f;         // keep high nibble zero
    out[HEADER_SIZE] = wireCrc8OfBuffer(out, HEADER_SIZE);         // CRC over the 4 header bytes

    expReplyMsgType = WireTransport::S_CTRL_MSG_RESYNC;             // expected reply message type  
    expReplyMsgSize = HEADER_SIZE + 1;                              // expected reply MESSAGE size: no payload, only header and crc
    expReplySeqNum = 0;                                             // not important; slave will return slave version number instead of a version number
}


bool TransportMaster::i2cWriteMessage(const uint8_t* out) {
    uint8_t msgLength = HEADER_SIZE + out[WireFrame::OFFSET_PAYLOAD_SIZE] + 1;   // message ID, payload length, crc
    bool ok{ false };
    Wire.beginTransmission(I2C_SLAVE_ADDR);                         // prepare (nothing is sent yet)
    Wire.write(out, msgLength);                                     // copy message to internal tx buffer (max. 32 bytes)
    uint8_t err = Wire.endTransmission();                           // only now: send 'START' condition, 7-bit slave address + 'write' bit, queued bytes, 'STOP' condition
    ok = (err == 0);

    return ok;
}


// ========== HELPERS: RECEIVE RX QUEUE HEAD ===========

bool TransportMaster::i2cReadMessage(uint8_t* in, uint8_t expReplyMsgSize) {
    /*  On AVR, Wire.requestFrom() only returns when all bytes were read into its internal buffer or on timeout;
        returns 0 if the slave doesn't answer its address, or on timeout. A slave that sends too few bytes
        can't be detected here (the master clocks in 0xFF for the missing ones): the crc check catches that.
    */

    // send 'START' condition, 7-bit slave address + 'read' bit
    // clock in 'expReplyMsgSize' bytes (master generates clock pulses on SCL), followed by ACK (bit 9 = 0) or, after the last byte, NACK (bit 9 = 1)  
    // send 'STOP' condition
    if (Wire.requestFrom(I2C_SLAVE_ADDR, expReplyMsgSize) != expReplyMsgSize) { return false; }

    // store the received bytes in the internal rxBuffer in RAM and returns the actual number of bytes received
    for (uint8_t i = 0; i < expReplyMsgSize; ++i) { in[i] = Wire.read(); }
    return true;
}


TransportMaster::returnCode TransportMaster::copyInToRXqueueHead(uint8_t* const in, uint8_t expReplyMsgType, uint8_t expReplyMsgSize, uint8_t expReplySeqNumber) {
    // compute next head index in ring buffer
    uint8_t head = rxHead;
    uint8_t next = (head + 1) % RX_QUEUE_SIZE;

    if (resyncFlags.synced_wireCommEnabled) {
        if (next == rxTail) {                                       // Buffer full -> drop packet
            masterReceiveStats.E_stats_rx_full++;                   // message dropped (32-bit stats_ variable increment must be atomic
#if DEBUG_WIRE_MASTER
            Serial.print(millis()); Serial.println(F(" --rx full !!!"));
#endif
            return returnCode::E_rx_full;                           // not considered a sign of life, because further checks not done
        }

#if DEBUG_WIRE_MASTER
        Serial.print(millis()); Serial.print(F("   << ")); Serial.println(in[0]);
#endif
        for (uint8_t i = 0; i < expReplyMsgSize; ++i) {             // header, payload and, as the last byte, the received CRC
            rxQueue[head][i] = in[i];
        }
    }
    // resync flow: do not copy slave reply (queues are disabled) 

    // check CRC, message type and sequence number
    uint8_t calculatedCrc = wireCrc8OfBuffer(in, expReplyMsgSize - 1);   // CRC over header and payload, received CRC excluded
    if (calculatedCrc != in[expReplyMsgSize - 1]) {                 // CRC correct ?
        masterReceiveStats.E_stats_rx_checksum++;                   // message dropped (32-bit stats_ variable increment must be atomic
#if DEBUG_WIRE_MASTER
        Serial.print(millis()); Serial.println(F(" --rx checksum !!!"));
#endif
        return returnCode::E_rx_checksum;
    };

    // normal message flow: check message sequence number before message type (lockstep desync))
    if (resyncFlags.synced_wireCommEnabled) {
        if (in[WireFrame::OFFSET_SEQ_NUM] != expReplySeqNumber) {
            masterReceiveStats.E_stats_rx_seqMismatch++;
#if DEBUG_WIRE_MASTER
            Serial.print(millis()); Serial.println(F(" --seq mismatch !!!"));
#endif
            return returnCode::E_rx_seqMismatch;
        }
    }

    // always test (also during resync cycle - reply msg type will then be S_CTRL_MSG_RESYNC)
    if (in[WireFrame::OFFSET_MSG_TYPE] != expReplyMsgType) {
        masterReceiveStats.E_stats_rx_typeOrLength++;
#if DEBUG_WIRE_MASTER
        Serial.print(millis()); Serial.println(F(" --msg type mismatch !!!"));
#endif
        return returnCode::E_rx_typeMismatch;
    }

    // payload length byte must match the expected reply size (fixed per reply type)
    if (in[WireFrame::OFFSET_PAYLOAD_SIZE] != expReplyMsgSize - HEADER_SIZE - 1) {
        masterReceiveStats.E_stats_rx_typeOrLength++;               // shared counter: payload is full
#if DEBUG_WIRE_MASTER
        Serial.print(millis()); Serial.println(F(" --msg length mismatch !!!"));
#endif
        return returnCode::E_rx_msgLength;
    }

    // resync flow: ctrl messages do not carry a sequence number but a version number
    if (!resyncFlags.synced_wireCommEnabled) {
#if DEBUG_WIRE_MASTER
        Serial.print(millis()); Serial.print(F("     <<<<<==== sync in ")); Serial.println(in[0]);
#endif
        // reply is S_CTRL_MSG_RESYNC message without payload and a valid CRC (tested above)
        // but do wire versions correspond ?
        versionMismatch = (in[WireFrame::OFFSET_SEQ_NUM] != WIRE_TRANSPORT_PROTOCOL_VERSION);
        if (!versionMismatch) {
            msgSeqNum = 0;                                          // reset original message sequence counter
            resyncFlags.synced_wireCommEnabled = 1;                 // enable wire comm.: ONLY after receiving 'versions agree' message
#if DEBUG_WIRE_MASTER
            Serial.print(millis()); Serial.println(F(" --enabling wire comm"));
#endif
        }
        // compare master and slave versions now (version occupies sequence number byte in message header)
        // even if versions disagree: message itself was verifiably correct
        supervisorCheckTime = millis();                             // time of last valid (resync) message received                                    
        return returnCode::I_xmitOK;
    }

    // AVR: strongly ordered, no hardware fences needed BUT memory fence added to keep code generic.

    // not a resync flow ? (during a resync cycle, RX and Tx queues are set 'full' and are not used)
    if (resyncFlags.synced_wireCommEnabled) { rxHead = next; }      // head position written: move head 1 position                      

    masterReceiveStats.I_stats_rx_received++;

    supervisorCheckTime = millis();                                 // time of last valid message received
    return returnCode::I_xmitOK;
}

#endif


