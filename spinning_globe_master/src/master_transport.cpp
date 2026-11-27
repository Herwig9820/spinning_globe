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

===============================================================================================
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
    send and receive SPSC queues
===============================================================================

Send and receive queues are implemented as SPSC (single producer single consumer)
ring buffers:
the same queue element is never read and written concurrently => NO LOCKS
(no atomic blocks) while ISR safe
-> txHead, rxHead = indexes for WRITING to tx, rx queues: ONLY WRITTEN TO DURING ENQUEUING
-> txTail, rxTail = indexes for READING to tx, rx queues: ONLY READ FROM DURING ENQUEUING
-> if head and tail are equal, the queue is either full (write attempt will fail)
or empty (nothing to read)

Memory fences:
- writing the queue: DATA must be visible before updating the head index :
  use a memory fence to force ordered memory operations
- reading the queue: tail index must be visible before reading the DATA  : idem

Single-writer operations (e.g. on counters) do not need protection -
corresponding read operations that can be interrupted by a write operation
must be protected however.

Note on AVR MCU's
-----------------
- the Wire master library does not call any user functions (no callbacks) during
  the execution of Wire library ISRs (the Wire slave library does).
- AVR memory operations are strongly ordered: no hardware fences needed, but added
  to make code generic.

===============================================================================
*/

#include "master_context.h"        // must come first: defines WITH_WIRE_COMM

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

#define release_barrier() asm volatile ("" ::: "memory")
#define acquire_barrier() asm volatile ("" ::: "memory")

TransportMaster::TransportMaster(volatile bool& triggerWireCommLed) : _triggerWireCommLed(triggerWireCommLed) {
    Wire.begin(); // join I2C bus (address optional for master)
    Wire.setClock(I2C_CLOCK);
}

TransportMaster::~TransportMaster() {
}


/*
===============================================================================
RING BUFFER IMPLEMENTATION
===============================================================================
*/

//  ========== Tx queue full ? empty ? ==========

bool TransportMaster::TxFull() {
    uint8_t next = (txHead + 1) % TX_QUEUE_SIZE;
    return (next == txTail);                                       // queue full ?
}

bool TransportMaster::TxEmpty() {
    return (txHead == txTail);                                       // queue full ?
}


//  ========== enqueueTx: safe from ISR. Returns true if enqueued, false if queue full ==========

bool TransportMaster::enqueueTx(uint8_t msgType, uint8_t payloadSize, const void* payload, uint8_t expReplyMsgType, uint8_t expReplyPayloadSize) {

    if (!resyncFlags.synced_wireCommEnabled) { return false; }

    uint8_t next = (txHead + 1) % TX_QUEUE_SIZE;
    if (next == txTail) {                                           // queue full ?
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { masterSendStats.E_stats_tx_full++; }
        return false;
    }

    // seq num must be added here and stored in txQueue because it's included in the checksum which is calculated here
    txQueue[txHead][WireFrame::OFFSET_MSG_TYPE] = msgType;
    txQueue[txHead][WireFrame::OFFSET_PAYLOAD_SIZE] = payloadSize;
    txQueue[txHead][WireFrame::OFFSET_SEQ_NUM] = msgSeqNum;
    txQueue[txHead][WireFrame::OFFSET_MSG_PARAM] = MSG_PARAM_NONE;

    uint8_t sum = msgType ^ payloadSize ^ msgSeqNum ^ MSG_PARAM_NONE;
    for (uint8_t i = 0; i < payloadSize; ++i) {
        txQueue[txHead][HEADER_SIZE + i] = ((uint8_t*)payload)[i];
        sum ^= ((uint8_t*)payload)[i];
    }
    ++msgSeqNum;

    txQueue[txHead][HEADER_SIZE + payloadSize] = sum;
    // remember REPLY MESSAGE SIZE, in queue: THIS will decide if data is requested from a slave. 0xff if no reply expected
    txExpReplyMsgType[txHead] = expReplyMsgType;
    txExpReplyMsgSize[txHead] = (expReplyPayloadSize == 0xff) ? 0xff : HEADER_SIZE + expReplyPayloadSize + 1;

    // AVR: strongly ordered, no hardware fences needed BUT memory fence added to keep code generic.
    release_barrier();                                              // ensure data is visible before updating head
    Serial.print(" -- enq slot "); Serial.println(txHead);
    txHead = next;
    return true;
};


// ========== dequeueRx: safe from ISR. Returns true if enqueued, false if queue empty ==========

bool TransportMaster::dequeueRx(uint8_t& msgType, uint8_t& payloadSize, void* payload) {

    if (!resyncFlags.synced_wireCommEnabled) { return false; }

    // 8-bit index: atomic access by nature
    if (rxHead == rxTail) { return false; }                         // rx queue empty ?

    // AVR: strongly ordered, no hardware fences needed BUT memory fence added to keep code generic.
    acquire_barrier();                                              // ensure we see latest tail before reading data

    msgType = rxQueue[rxTail][WireFrame::OFFSET_MSG_TYPE];
    payloadSize = rxQueue[rxTail][WireFrame::OFFSET_PAYLOAD_SIZE];
    if (payloadSize > SLAVE_PAYLOAD_MAX) payloadSize = 0;
    for (uint8_t i = 0; i < payloadSize; ++i) {
        ((uint8_t*)payload)[i] = rxQueue[rxTail][HEADER_SIZE + i];
    }

    rxTail = (rxTail + 1) % RX_QUEUE_SIZE;
    return true;
};


// ========== PROCESS: SEND TX QUEUES AND RECEIVE RX QUEUES ==========

// must be frequently called from within main loop 

TransportMaster::returnCode TransportMaster::sendAndReceiveMessage() {
    static uint8_t expReplyMsgType, expReplyMsgSize{}, expReplySeqNumber{};

    static uint8_t sendRetryCount = 0;

    unsigned long now_micros = micros();
    unsigned long timePassed{};

    static unsigned long lastTaskTime_micros = now_micros;                   // delay scheduling
    static unsigned long lastPollTime_micros = now_micros;

    // sign of life timeout ? Try starting with a resync cycle
    if (millis() - lastSignOfLife > SIGN_OF_LIFE_TO) {
        lastSignOfLife = millis();
        resyncFlags.requestResync = 1;
        resyncReason = ResyncReason::RR_SIGN_OF_LIFE_TIMEOUT;
        state = MasterState::MS_IDLE;
    }

    /* ---------- state machine: MS_IDLE: enqueue message if available ---------- */

    if (state == MasterState::MS_IDLE) {                            // not sending or receiving ?
        if (resyncFlags.requestResync) {
            resyncFlags.requestResync = 0;                          // trigger noted; resync reason stored 
            resyncFlags.synced_wireCommEnabled = 0;
            txHead = txTail = rxHead = rxTail = 0;                      // empty Rx and Tx queues
            msgSeqNum = 0;

            Serial.print(millis()); Serial.print(" ====>>>> resync msg out, reason = "); Serial.println(resyncReason);
            copyResyncMsgToOut(txOutBuffer, resyncReason, expReplyMsgType, expReplyMsgSize, expReplySeqNumber);
        }
        else {
            // If RX queue is full, we can't accept a reply, so don't send
            uint8_t next = (rxHead + 1) % RX_QUEUE_SIZE;
            if (next == rxTail) { return returnCode::I_rx_backPressure; }   // wait for rx consumer

            // message available in tx queue ? Copy to out buffer
            if (!copyTXqueueTailToOut(txOutBuffer, expReplyMsgType, expReplyMsgSize, expReplySeqNumber)) { return returnCode::I_idle; }
        }
        sendRetryCount = 0;
        state = MasterState::MS_SEND;                                           // change status to MS_SEND 
    }

    /* ---------- state machine: MS_SEND: send message to slave (respect inter-message spacing) ---------- */

    if (state == MasterState::MS_SEND) {
        // Respect scheduling (backoff time)

        // check inter-message spacing (non-blocking)
        timePassed = (now_micros - lastTaskTime_micros);                        // unsigned integer subtraction: modulo 2^32
        if (timePassed < MIN_CYCLE_PERIOD_MICROS) { return returnCode::I_waitForCue; }

        // transmit; in case of error, retry a few times (non-blocking) 
        bool ok = i2cWriteMessage(txOutBuffer);                                 // Wire write
#if TEST_LOG_TX_SEQ
        if ((txOutBuffer[WireFrame::OFFSET_MSG_TYPE] != WireTransport::M_CTRL_MSG_RESYNC)    // byte 2 is the master WIRE VERSION in a CTRL frame, not a sequence number
            && (txOutBuffer[WireFrame::OFFSET_SEQ_NUM] != expReplySeqNumber)) {
            Serial.print(F("TX mismatch out=")); Serial.print(txOutBuffer[WireFrame::OFFSET_SEQ_NUM]);
            Serial.print(F(" exp=")); Serial.print(expReplySeqNumber);
            Serial.print(F(" type=")); Serial.println(txOutBuffer[WireFrame::OFFSET_MSG_TYPE], HEX);
        }
#endif

        lastTaskTime_micros = now_micros;

        if (!ok) {                                                              // Wire library sendAndReceiveMessage error 
            // manage retries: if exceeded MAX_RETRIES, drop the packet (advance tail)
            if (++sendRetryCount < MAX_TRIES_PER_PACKET) {                      // max. retries was reached before ?
                // stay in SEND state: max. tries not yet attempted
                ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { masterSendStats.W_stats_tx_retrying++; } // warning only: count retries
                return returnCode::W_tx_retrying;
            }

            // write retries exhausted: advance txTail (pop the packet), increment error counter and go back to idle
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
                if (resyncFlags.synced_wireCommEnabled) { txTail = (txTail + 1) % TX_QUEUE_SIZE; }    // advance tx tail (even with 8-bit length, operation  is not atomic)
                masterSendStats.E_stats_tx_wireXmitError++;                     // after max retries: error
            }
            state = MasterState::MS_IDLE;
            return returnCode::E_tx_wireXmitError;
        }


        // success
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { masterSendStats.I_stats_tx_sent++; }
        if (resyncFlags.synced_wireCommEnabled) {
            // advance txTail (pop the packet), increment counter and move state to 'wait before polling'
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { txTail = (txTail + 1) % TX_QUEUE_SIZE; } // (even with 8-bit length, operation  is not atomic)
        }
        state = MasterState::MS_WAIT_BEFORE_POLLING;
    }


    /* ---------- state machine: MS_WAIT_BEFORE_POLLING ---------- */

    // wait a fixed time (the minimum cycle time) before starting polling
    if (state == MasterState::MS_WAIT_BEFORE_POLLING) {
        timePassed = (now_micros - lastTaskTime_micros);                        // unsigned integer subtraction: modulo 2^32
        if (timePassed < MIN_CYCLE_PERIOD_MICROS) { return returnCode::I_waitForCue; }  // Respect scheduling (holdoff)

        lastTaskTime_micros = lastPollTime_micros = now_micros;                 // init
        while (Wire.available()) { (void)Wire.read(); }                         // drain any stale bytes
        state = MasterState::MS_POLL_UNTIL_SLAVE_READY;
    }


    /* ---------- state machine: poll until slave ready or timeout (non-blocking) ---------- */

    if (state == MasterState::MS_POLL_UNTIL_SLAVE_READY) {
        timePassed = (now_micros - lastTaskTime_micros);                        // unsigned integer subtraction: modulo 2^32
        if (timePassed > MAX_WAIT_FOR_SLAVE_READY_MICROS) {
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { masterReceiveStats.E_stats_rx_timeOut++; }
            state = MasterState::MS_IDLE;
            return returnCode::E_rx_timeOut;                                    // reply did not arrive in time
        }

        // poll once every 'SLAVE_POLL_INTERVAL_MICROS'
        timePassed = now_micros - lastPollTime_micros;         // unsigned integer subtraction: modulo 2^32
        if (timePassed < SLAVE_POLL_INTERVAL_MICROS) { return returnCode::I_waitForCue; }
        lastPollTime_micros = now_micros;

        // start polling
        constexpr uint8_t request = WireTransport::M_CTRL_POLL;
        // default reply if Wire.write error: BUSY(or WAIT FOR HELLO)
        const uint8_t defaultReply = WireTransport::S_CTRL_BUSY;
        uint8_t reply = defaultReply;
        Wire.beginTransmission(I2C_SLAVE_ADDR);
        Wire.write(&request, 1);                                                // request 1 byte from slave
        uint8_t err = Wire.endTransmission();                                   // 0 == success

        if (err == 0) {
            Serial.print(millis()); Serial.print(" > write poll : "); Serial.println(reply, HEX);
            if (i2cReadMessage(&reply, 1)) {
                // Any poll result other than READY is treated as BUSY (or WAIT FOR HELLO) by design
                if ((reply != WireTransport::S_CTRL_READY)            // an erroneous reply byte is captured here (although nothing is done with it) 
                    && (reply != WireTransport::S_CTRL_BUSY) && (reply != WireTransport::S_CTRL_WAIT_SYNC)) {
                    reply = defaultReply;
                }
            }
            else { reply = defaultReply; }     // reading BUSY (or WAIT FOR HELLO)/READY reply timeout error (although nothing is done with it)
            /*if (reply != WireTransport::S_CTRL_READY)*/ { Serial.print(millis()); Serial.print(" < poll reply: "); Serial.println(reply, HEX); }////
        }

        // note: when the master sent a resync message that is properly received by the slave, the slave will answer polls with 'S_CTRL_BUSY' to prevent
        // an endless retrigger loop
        if (reply == WireTransport::S_CTRL_WAIT_SYNC) {
            resyncFlags.requestResync = 1;
            resyncReason = ResyncReason::RR_SLAVE_REQUESTS_RESYNC;
            state = MasterState::MS_IDLE;
            return returnCode::I_slaveRequestsVersion;
        }

        if (reply == WireTransport::S_CTRL_READY) {
            state = MasterState::MS_RECEIVE;
        }
    }


    /* ---------- state machine: receive slave message  ---------- */

    // RECEIVE state: attempt read if expected by protocol
    // NOTE: one message out results in one message in (1:1)

    if (state == MasterState::MS_RECEIVE) {
        timePassed = now_micros - lastTaskTime_micros;                                  // unsigned integer subtraction: modulo 2^32
        if (timePassed < MIN_CYCLE_PERIOD_MICROS) { return returnCode::I_waitForCue; }  // Respect scheduling (holdoff)

        bool ok = i2cReadMessage(rxInBuffer, expReplyMsgSize);                  // size needed to read correct number of bytes from buffer
        lastTaskTime_micros = now_micros;                                       // init
        if (!ok) {
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { masterReceiveStats.E_stats_rx_timeOut++; } // do NOT re-enqueue; we drop/ignore reply
            state = MasterState::MS_POST_RX_ERROR_HOLDOFF;
            return returnCode::E_rx_timeOut;
        }

        _triggerWireCommLed = true;                                             // 'message received' signal - handled in timer interrupt

        // note: if a resync sequence is underway, the actual copy to the Rx queue is skipped
        returnCode wireStatus = copyInToRXqueueHead(rxInBuffer, expReplyMsgType, expReplyMsgSize, expReplySeqNumber);

        if (wireStatus == returnCode::E_rx_seqMismatch) {
            resyncFlags.requestResync = 1;
            resyncReason = ResyncReason::RR_SEQ_MISMATCH;
        }

        state = ((wireStatus == returnCode::I_xmitOK) || (wireStatus == returnCode::E_rx_full)) ? MasterState::MS_IDLE :
            MasterState::MS_POST_RX_ERROR_HOLDOFF;                              // checksum, msg sequence, msg type error

        return wireStatus;
    }


    /* ---------- state machine: MS_POST_RX_ERROR_HOLDOFF: extra hold off time after rx error ---------- */

    if (state == MasterState::MS_POST_RX_ERROR_HOLDOFF) {
        timePassed = now_micros - lastTaskTime_micros;
        if (timePassed < POST_ERROR_HOLDOFF_MICROS) { return returnCode::I_waitForCue; }

        state = MasterState::MS_IDLE;
        return returnCode::I_idle;                                                  // safety (control doesn't pass here)
    }

    return returnCode::I_idle;                                                      // safety (control doesn't pass here)
}


// ========== request a wire message resync /get wire comm enabled flag ==========

bool TransportMaster::applCommEnabled() { return resyncFlags.synced_wireCommEnabled; }

// ========== GET master send and receive stats ==========

void TransportMaster::getAndClearSendStats(I2C_m_masterSendStats& sendStatSnapshot) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        // constant cast needed because it removes 'volatile' implicitly (can not assign volatile to non-volatile)
        sendStatSnapshot = const_cast<const I2C_m_masterSendStats&>(masterSendStats);
        masterSendStats.zeroMembers();
    }
}

void TransportMaster::getAndClearReceiveStats(I2C_m_masterReceiveStats& receiveStatSnapshot) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        // constant cast needed because it removes 'volatile' implicitly (can not assign volatile to non-volatile)
        receiveStatSnapshot = const_cast<const I2C_m_masterReceiveStats&>(masterReceiveStats);
        masterReceiveStats.zeroMembers();
    }
}


// ================= HELPERS: SEND TX QUEUE TAIL  =================

bool TransportMaster::copyTXqueueTailToOut(uint8_t* const out, uint8_t& expReplyMsgType, uint8_t& expReplyMsgSize, uint8_t& expReplySeqNum) {
    uint8_t head, tail;
    head = txHead;
    tail = txTail;

    if (head == tail) { return false; }                             // empty

    Serial.print(millis()); Serial.print(" -->> send msg "); Serial.print(txQueue[tail][0]);Serial.print(", slot "); Serial.println(tail);
    // AVR: strongly ordered, no hardware fences needed BUT memory fence added to keep code generic.
    acquire_barrier();                                              // ensure we see latest tail before reading data

    uint8_t msgLength = HEADER_SIZE + txQueue[tail][WireFrame::OFFSET_PAYLOAD_SIZE] + 1;         // message ID, payload length, checksum
    memcpy(out, (uint8_t*)txQueue[tail], msgLength);                // copy struct
    expReplyMsgType = txExpReplyMsgType[tail];                      // remember message type  
    expReplyMsgSize = txExpReplyMsgSize[tail];                      // remember message size (0xff: no reply expected)
    expReplySeqNum = txQueue[tail][WireFrame::OFFSET_SEQ_NUM];      // remember message sequence number
    return true;
}


void TransportMaster::copyResyncMsgToOut(uint8_t* const out, uint8_t resyncReason, uint8_t& expReplyMsgType, uint8_t& expReplyMsgSize, uint8_t& expReplySeqNum) {
    // prepare 'hello' message (signals start of resync sequence to slave)
    out[WireFrame::OFFSET_MSG_TYPE] = WireTransport::M_CTRL_MSG_RESYNC;
    out[WireFrame::OFFSET_PAYLOAD_SIZE] = 0;                                             // PAYLOAD size                                 
    out[WireFrame::OFFSET_SEQ_NUM] = WIRE_MASTER_VERSION;                           // replaces sequence number during resync
    out[WireFrame::OFFSET_MSG_PARAM] = resyncReason & 0x0f;                           // keep high nibble zero
    out[HEADER_SIZE] = out[0] ^ out[1] ^ out[2] ^ out[3];

    expReplyMsgType = WireTransport::S_CTRL_MSG_RESYNC;                              // expected reply message type  
    expReplyMsgSize = HEADER_SIZE + 1;                              // expected reply MESSAGE size: no payload, only header and checksum
    expReplySeqNum = 0;                                             // not important; slave will return slave version number instead of a version number
}


bool TransportMaster::i2cWriteMessage(const uint8_t* out) {
    uint8_t msgLength = HEADER_SIZE + out[WireFrame::OFFSET_PAYLOAD_SIZE] + 1;                   // message ID, payload length, checksum
    bool ok{ false };
    Wire.beginTransmission(I2C_SLAVE_ADDR);                         // prepare (nothing is sent yet)
    Wire.write(out, msgLength);                                     // copy message to internal tx buffer (max. 32 bytes)
    uint8_t err = Wire.endTransmission();                           // only now: send 'START' condition, 7-bit slave address + 'write' bit, queued bytes, 'STOP' condition
    ok = (err == 0);

    return ok;
}


// ========== HELPERS: RECEIVE RX QUEUE HEAD ===========

bool TransportMaster::i2cReadMessage(uint8_t* in, uint8_t expReplyMsgSize) {
    // if the slave sends less  bytes than expected, the Wire master will pad with 0xFF bytes. Extra bytes sent are simply discarded 

    // calculation of blocking time out value: at 100 kHz, sending one byte takes approx. 100 microseconds
    // per byte 50% extra time is added to the (blocking !) time out value. Example: 10 byte msg => time out = 250 + 10 * 50 = 750 micros
    const uint32_t timeoutValue = 250 + 50 * expReplyMsgSize;       // microseconds; allowed timeout depends on message size  


    // send 'START' condition, 7-bit slave address + 'read' bit
    // clock in 'expReplyMsgSize' bytes (master generates clock pulses on SCL), followed by ACK (bit 9 = 0) or, after the last byte, NACK (bit 9 = 1)  
    // send 'STOP' condition
    // store the received bytes in the internal rxBuffer in RAM and returns the actual number of bytes received
    Wire.requestFrom(I2C_SLAVE_ADDR, (uint8_t)expReplyMsgSize);

    unsigned long start_micros = micros();
    uint8_t idx = 0;
    bool ok{ false };

    // while loop: must execute fast to free internal Wire buffer
    while (idx < expReplyMsgSize) {
        if (Wire.available()) {
            in[idx++] = Wire.read();
        }
        else {
            if ((micros() - start_micros) > timeoutValue) { break; } // blocking operation: timeout (message only partially received)
        }
    }

    ok = (idx == expReplyMsgSize);

    return ok;
}


TransportMaster::returnCode TransportMaster::copyInToRXqueueHead(uint8_t* const in, uint8_t expReplyMsgType, uint8_t expReplyMsgSize, uint8_t expReplySeqNumber) {
    // compute next head index in standard SPSC ring-buffer
    uint8_t head = rxHead;
    uint8_t next = (head + 1) % RX_QUEUE_SIZE;

    uint8_t sum = 0;

    if (resyncFlags.synced_wireCommEnabled) {
        Serial.print(millis()); Serial.print(" <<-- receive msg "); Serial.print(in[0]); Serial.print(", wire comm = "); Serial.println(resyncFlags.synced_wireCommEnabled);
        if (next == rxTail) {    // Buffer full -> drop packet
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { masterReceiveStats.E_stats_rx_full++; }     // message dropped (32-bit stats_ variable increment must be atomic
            Serial.print(millis()); Serial.println(" --rx full !!!");
            return returnCode::E_rx_full;                                                   // not considered a sign of life, because further checks not done
        }

        for (uint8_t i = 0; i < expReplyMsgSize - 1; ++i) {                         // includes header and payload, excludes received checksum from checksum calculation
            rxQueue[head][i] = in[i];
            sum ^= in[i];
        }
        rxQueue[head][expReplyMsgSize - 1] = in[expReplyMsgSize - 1];               // checksum 
    }
    // resync flow: do not copy slave reply (queues are disabled) 
    else {

        for (uint8_t i = 0; i < expReplyMsgSize - 1; ++i) { sum ^= in[i]; }       // includes header and payload, excludes received checksum from checksum calculation
    }

    // check checksum, message type and sequence number
    if (sum != in[expReplyMsgSize - 1]) {                            // checksum correct ?
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { masterReceiveStats.E_stats_rx_checksum++; }// message dropped (32-bit stats_ variable increment must be atomic
        Serial.print(millis()); Serial.println(" --rx checksum !!!");
        return returnCode::E_rx_checksum;
    };

    // normal message flow: check message sequence number before message type (lockstep desync))
    if (resyncFlags.synced_wireCommEnabled) {
        if (in[WireFrame::OFFSET_SEQ_NUM] != expReplySeqNumber) {
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { masterReceiveStats.E_stats_rx_seqMismatch++; }
#if TEST_LOG_SEQ_MISMATCH
            Serial.print(F("SEQ exp=")); Serial.print(expReplySeqNumber);
            Serial.print(F(" got=")); Serial.print(in[WireFrame::OFFSET_SEQ_NUM]);
            Serial.print(F(" type=")); Serial.println(in[WireFrame::OFFSET_MSG_TYPE], HEX);

            Serial.print(F(" seqNum=")); Serial.print(msgSeqNum);
            Serial.print(F(" synced=")); Serial.print(resyncFlags.synced_wireCommEnabled);
            Serial.print(F(" timeOuts=")); Serial.println(masterReceiveStats.E_stats_rx_timeOut);
#endif            
            Serial.print(millis()); Serial.println(" --seq mismatch !!!");
            return returnCode::E_rx_seqMismatch;
        }
    }

    // always test (also during resync cycle - reply msg type will then be S_CTRL_MSG_RESYNC)
    if (in[WireFrame::OFFSET_MSG_TYPE] != expReplyMsgType) {
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { masterReceiveStats.E_stats_rx_typeMismatch++; }
        Serial.print(millis()); Serial.println(" --msg type mismatch !!!");
        return returnCode::E_rx_typeMismatch;
    }

    // resync flow: ctrl messages do not carry a sequence number but a version number
    if (!resyncFlags.synced_wireCommEnabled) {
        Serial.print(millis()); Serial.print(" <<<<<==== resync msg in "); Serial.println(in[0]);
        // reply is S_CTRL_MSG_RESYNC message without payload and a valid checksum (tested above)
        // but do wire versions correspond ?
        if (in[WireFrame::OFFSET_SEQ_NUM] == WIRE_MASTER_VERSION) {
            msgSeqNum = 0;                                              // reset original message sequence counter
            resyncFlags.synced_wireCommEnabled = 1;                     // enable wire comm.: ONLY after receiving 'versions agree' message
            Serial.print(millis()); Serial.println(" --enabling wire comm");
        }
        // compare master and slave versions now (version occupies sequence number byte in message header)
        lastSignOfLife = millis();                                      // even if versions disagree: message itself was verifiably correct
        return returnCode::I_xmitOK;
    }

    // AVR: strongly ordered, no hardware fences needed BUT memory fence added to keep code generic.
    release_barrier();                                                          // ensure data is visible before updating head

    // (during a resync cycle, RX and Tx queues are set 'full' and are not used)
    if (resyncFlags.synced_wireCommEnabled) { rxHead = next; }                                        // head position written: move head 1 position                      

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { masterReceiveStats.I_stats_rx_received++; }

    lastSignOfLife = millis();
    return returnCode::I_xmitOK;
}

#endif


