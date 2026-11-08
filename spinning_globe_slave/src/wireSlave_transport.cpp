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


#include "wireSlave_transport.h"

#include <Wire.h>


// ================================================================================================
// CONCURRENCY RULES — WireSlave
// ================================================================================================
//
// Execution contexts:
//   - I2C task : onReceive / onRequest callbacks (pushIncomingWireMsg, pop outgoing msg).
//                Runs in the Arduino core's i2c_slave_task, NOT in an ISR.
//   - loop task: loop() and everything called from it (popIncomingWireMsg, pushOutgoingWireMsg,
//                stats evaluation, MQTT).
//   Both tasks may run on DIFFERENT CORES, truly in parallel. Never assume one cannot
//   interrupt the other.
//
// Only TWO mechanisms may cross the boundary between these tasks:
//
// 1. Single-slot SPSC handoff (rxQueue/rxEmpty, txQueue/txEmpty)
//      Each flag has exactly ONE writer per state transition, alternating via the flag itself.
//      Producer: read flag (slot free?) -> ACQUIRE_BARRIER -> write data -> RELEASE_BARRIER -> set flag
//      Consumer: read flag (slot full?) -> ACQUIRE_BARRIER -> read data  -> RELEASE_BARRIER -> clear flag
//      All packet bytes, header (incl. length) included, are accessed ONLY between the barriers.
//      Packets are fully validated (length, checksum, header/length consistency) BEFORE publishing.
//
// 2. Single-writer statistics counters (wireSlaveCommStats)
//      Each counter is written by exactly ONE task, and only ever incremented.
//      Readers NEVER reset counters: evaluate using deltas vs. the previous reading
//      (wrap-safe unsigned subtraction). Counters are aligned 32-bit: reads are atomic.
//
// Everything else is owned by ONE task only. In particular:
//   - No library calls (MQTT, WiFi, Serial-heavy logging, ...) from the I2C task:
//     the I2C side only fills/drains the slots and increments its own counters.
//   - No variable or bitfield written from both tasks. If one is ever needed, protect
//     all accesses (reads AND writes, both sides) with the same portMUX:
//     portENTER_CRITICAL(&wireMux);
//     portEXIT_CRITICAL(&wireMux);
//
//   - Nothing wider than 32 bits, and no multi-field struct, shared outside rule 1.
//
// ACQUIRE_BARRIER / RELEASE_BARRIER must be real memory fences on ESP32 (cross-core),
// currently both map to __sync_synchronize() (full fence, memw on Xtensa) — see transport.h.
//
// Any new data crossing the task boundary MUST follow rule 1 or rule 2, or be documented here.
// ================================================================================================

WireSlave* WireSlave::instance = nullptr;

WireSlave::WireSlave() {
    instance = this;
    Wire.begin(9);
    Wire.onReceive(wireReceiveEvent);
    Wire.onRequest(wireRequestEvent);
}

WireSlave::~WireSlave() {
};

void WireSlave::wireReceiveEvent(int byteCount) {
    if (instance) instance->pushIncomingWireMsg(byteCount);
}

void WireSlave::wireRequestEvent() {
    if (instance) instance->popOutgoingWireMsg();
}

// ========== enqueue message out to wire master: producer ==========

bool WireSlave::pushOutgoingWireMsg(uint8_t messageType, void* payload, uint8_t payloadSize, uint8_t msgSequenceNumber) {
    // Lockstep SPSC with acquire / release fences

    bool empty = txEmpty;                   // atomic read (8 bit)

    if (!empty) {
        wireSlaveCommStats.E_stats_tx_full++;   // single writer
        return false;
    }
    
    if (payloadSize > SLAVE_PAYLOAD_MAX) {          
        wireSlaveCommStats.E_stats_tx_msgLength++;    
        return false;
    }

    ACQUIRE_BARRIER();
    txQueue[WireFrame::OFFSET_MSG_TYPE] = messageType;               // struct copy
    txQueue[WireFrame::OFFSET_PAYLOAD_SIZE] = payloadSize;
    txQueue[WireFrame::OFFSET_SEQ_NUM] = msgSequenceNumber;
    txQueue[WireFrame::OFFSET_RESERVED] = RESERVED_DEFAULT;
    uint8_t sum = messageType ^ payloadSize ^ msgSequenceNumber ^ RESERVED_DEFAULT;
    for (uint8_t i = 0; i < payloadSize; ++i) {
        txQueue[HEADER_SIZE + i] = ((uint8_t*)payload)[i];
        sum ^= ((uint8_t*)payload)[i];
    }
    txQueue[HEADER_SIZE + payloadSize] = sum;
    RELEASE_BARRIER();                      // Ensure packet bytes are visible BEFORE publishing

    txEmpty = false;
    return true;
}


// ========== dequeue message in from wire master: consumer ==========

bool WireSlave::popIncomingWireMsg(uint8_t& messageType, void* payload, uint8_t& payloadSize, uint8_t&msgSequenceNumber) {

    // Lockstep SPSC with acquire / release fences

    bool empty = rxEmpty;                   // atomic read

    if (empty) { return false; }            // queue empty

    ACQUIRE_BARRIER();                      // Ensure we see fully published packet
    // payloadSize is already validated in pushIncomingWireMsg() 
    messageType = rxQueue[WireFrame::OFFSET_MSG_TYPE];
    payloadSize = rxQueue[WireFrame::OFFSET_PAYLOAD_SIZE];
    msgSequenceNumber = rxQueue[WireFrame::OFFSET_SEQ_NUM];
    memcpy((uint8_t*)payload, ((uint8_t*)(rxQueue)+HEADER_SIZE), payloadSize);
    RELEASE_BARRIER();
    Serial.println(messageType, HEX);////
    rxEmpty = true;
    return true;
}


// ========== Interrupt Service Routines ==========

// ---------- ISR: handle (enqueue) message in from wire master: producer ----------

void WireSlave::pushIncomingWireMsg(int byteCount) {

    //---------- 1. Test for valid packet lengths and for WireTransport::M_CTRL_POLL control messages ---------- 

    if (byteCount == 1) {                                           // receive one byte only ? must be a WireTransport::M_CTRL_POLL control message 
        if (Wire.read() == (uint8_t)WireTransport::M_CTRL_POLL) {
            waitState = SS_WAIT_FOR_POLL_REPLY_REQUEST;             // new state: wait for request (from master) to send poll reply ctrl message            
        }
        else {
            while (Wire.available()) { Wire.read(); }               // not a M_CTRL_POLL message: invalid message, flush
            wireSlaveCommStats.E_stats_rx_invalidCtrl++;
        }
        return;
    }

    if ((byteCount < HEADER_SIZE + 1) || (byteCount > PACKET_IN_MAX)) {            // within message boundaries ? 
        while (Wire.available()) { Wire.read(); }                                   // flush
        wireSlaveCommStats.E_stats_rx_msgLength++;
        return;
    }


    // ---------- 2. Get the Wire data and store in a temporary buffer (do this fast - test data later) ----------

    static uint8_t tmp[PACKET_IN_MAX];
    uint8_t sum = 0;
    for (size_t i = 0; i < (size_t)byteCount - 1; i++) {
        tmp[i] = Wire.read();
        sum ^= tmp[i];
    }
    tmp[byteCount - 1] = Wire.read();           // received checksum

    if (tmp[byteCount - 1] != sum) {
        wireSlaveCommStats.E_stats_rx_checksum++;
        return;                                 // invalid message
    }

    if (tmp[WireFrame::OFFSET_PAYLOAD_SIZE] + HEADER_SIZE + 1 != byteCount) {
        wireSlaveCommStats.E_stats_rx_msgLength++;  // // indicated payload length + header length + 1 disagrees with received length
        return;
    }

    // ---------- 3. Lockstep SPSC with release fence ----------

    bool empty = rxEmpty;
    if (!empty) {                               // Buffer full -> drop packet
        wireSlaveCommStats.E_stats_rx_full++;
        Serial.write('E');
        return;
    }

    ACQUIRE_BARRIER();
    for (int i = 0; i < byteCount; i++) { rxQueue[i] = tmp[i]; }
    RELEASE_BARRIER();                          // Ensure packet bytes are visible BEFORE publishing
    wireSlaveCommStats.I_stats_received++;

    rxEmpty = false;                            // publish 'buffer full' state
    return;
}


// ---------- ISR: handle (dequeue) message out to wire master: consumer ----------

void WireSlave::popOutgoingWireMsg() {

    // Lockstep SPSC with acquire fence

    bool empty = txEmpty;

    // ---------- master is requesting buffer status ? Answer 'ready' as soon as buffer is full
    if (waitState == SS_WAIT_FOR_POLL_REPLY_REQUEST) {
        uint8_t reply = (empty ? (uint8_t)WireTransport::S_CTRL_BUSY : (uint8_t)WireTransport::S_CTRL_READY);
        Wire.write(reply);
        waitState = SS_WAIT_FOR_REPLY_REQUEST;
        return;
    }

    if (empty) { return; }                      // buffer is empty

    ACQUIRE_BARRIER();                          // Ensure we see fully published packet
    uint8_t msgSize = txQueue[WireFrame::OFFSET_PAYLOAD_SIZE] + HEADER_SIZE + 1;   
    Wire.write((uint8_t*)(txQueue), msgSize);
    RELEASE_BARRIER();
    wireSlaveCommStats.I_stats_sent++;

    txEmpty = true;
    return;
}


// ========== GET wire slave comm. stats within measuring period; then clear all stats ==========

float WireSlave::calculateTxQualityInPeriod() {
    // Counters are never cleared (single writer each); quality is computed from deltas vs. previous call
    static uint32_t prevSent = 0, prevTxFull = 0, prevTxLen = 0;

    uint32_t sent = wireSlaveCommStats.I_stats_sent;
    uint32_t txFull = wireSlaveCommStats.E_stats_tx_full;
    uint32_t txLen = wireSlaveCommStats.E_stats_tx_msgLength;

    uint32_t dSent = sent - prevSent;                                   // wrap-safe
    uint32_t dFail = (txFull - prevTxFull) + (txLen - prevTxLen);
    prevSent = sent;  prevTxFull = txFull;  prevTxLen = txLen;

    uint32_t total = dSent + dFail;
    return (total > 0) ? (float)dSent / (float)total : 0.f;
}
