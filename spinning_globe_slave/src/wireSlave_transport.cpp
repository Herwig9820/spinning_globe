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

// SINGLE global spinlock used by both ISR and main code
static portMUX_TYPE wireMux = portMUX_INITIALIZER_UNLOCKED;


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

    messageType = rxQueue[WireFrame::OFFSET_MSG_TYPE];
    payloadSize = rxQueue[WireFrame::OFFSET_PAYLOAD_SIZE];
    msgSequenceNumber = rxQueue[WireFrame::OFFSET_SEQ_NUM];
    // Make sure payloadSize is sane before memcpy
    if (payloadSize > MASTER_PAYLOAD_MAX) payloadSize = 0;
    if (payloadSize > 0) {
        memcpy((uint8_t*)payload, ((uint8_t*)(rxQueue)+HEADER_SIZE), payloadSize);
    }

    rxEmpty = true;
    return true;
}


// ========== ISR: handle (enqueue) message in from wire master: producer ==========

void WireSlave::pushIncomingWireMsg(int byteCount) {

    //---------- 1. Test for valid packet lengths and for WireTransport::M_CTRL_POLL control messages ---------- 

    if (byteCount == 1) {                                           // receive one byte only ? must be a WireTransport::M_CTRL_POLL control message 
        if (Wire.read() == (uint8_t)WireTransport::M_CTRL_POLL) {
            waitState = SS_WAIT_FOR_POLL_REPLY_REQUEST;             // new state: wait for request (from master) to send poll reply ctrl message            
        }
        else {
            while (Wire.available()) { Wire.read(); }               // not a M_CTRL_POLL message: invalid message
        }
        return;
    }

    if (byteCount <= 0 || byteCount > PACKET_IN_MAX) {              // within message boundaries ? 
        while (Wire.available()) { Wire.read(); }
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
        // increment stats_errors atomically
        wireSlaveCommStats.E_stats_rx_checksum++;
        return;                                 // invalid message
    }

    // ---------- 3. Lockstep SPSC with release fence ----------

    bool empty = rxEmpty;
    if (!empty) {                               // Buffer full -> drop packet
        wireSlaveCommStats.E_stats_rx_full++;
        return;
    }

    for (int i = 0; i < byteCount; i++) { rxQueue[i] = tmp[i]; }

    wireSlaveCommStats.I_stats_received++;

    RELEASE_BARRIER();                          // Ensure packet bytes are visible BEFORE publishing

    rxEmpty = false;                            // publish 'buffer full' state
}


// ========== ISR: handle (dequeue) message out to wire master: consumer ==========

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

    wireSlaveCommStats.I_stats_sent++;

    txEmpty = true;

    return;
}


// ========== GET slave send and receive stats ==========

float WireSlave::calculateTxQualityInPeriod() {
    portENTER_CRITICAL(&wireMux);
    float tx_quality = 0.;   // init
    if(wireSlaveCommStats.I_stats_sent > 0){tx_quality =  wireSlaveCommStats.I_stats_sent / (wireSlaveCommStats.I_stats_sent + wireSlaveCommStats.E_stats_tx_full);}
    
    // clear
    wireSlaveCommStats.I_stats_received = wireSlaveCommStats.I_stats_sent = 
        wireSlaveCommStats.E_stats_rx_checksum = wireSlaveCommStats.E_stats_rx_full = wireSlaveCommStats.E_stats_tx_full = 0;
    portEXIT_CRITICAL(&wireMux);
    return tx_quality;
}
