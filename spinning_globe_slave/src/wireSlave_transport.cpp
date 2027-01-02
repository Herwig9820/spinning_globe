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
// Only the mechanisms below may cross the boundary between these tasks:
//
// 1. Single-slot SPSC handoff (rxQueue/rxEmpty, txQueue/txEmpty)
//      Each flag has exactly ONE writer per state transition, alternating via the flag itself.
//      Producer: read flag (slot free?) -> ACQUIRE_BARRIER -> write data -> RELEASE_BARRIER -> set flag
//      Consumer: read flag (slot full?) -> ACQUIRE_BARRIER -> read data  -> RELEASE_BARRIER -> clear flag
//      All packet bytes, header (incl. length) included, are accessed ONLY between the barriers.
//      Packets are fully validated (length, CRC, header/length consistency) BEFORE publishing.
//      A resync breaks the alternation (see rule 4) - that is the ONLY exception.
//
// 2. Single-writer statistics counters (wireSlaveCommStats)
//      Each counter is written by exactly ONE task, and only ever incremented.
//      Readers NEVER reset counters: evaluate using deltas vs. the previous reading
//      (wrap-safe unsigned subtraction). Counters are aligned 32-bit: reads are atomic.
//
// 3. Single-writer values (lastWireActivityTime, rxFilledTime)
//      Written by exactly ONE task - the I2C task - and read by the other. A single aligned
//      32-bit access is indivisible, so readers never see a torn value.
//      NOTE: this gives atomicity only, NOT instruction ordering. Such a value must never be
//      used to publish other data - use rule 1 for that.
//      'slaveIsSynced' used to live here. superviseWire() in the loop task now writes it too,
//      so it has moved to rule 4: EVERY access to it goes through wireMux.
//
// 4. Resync invalidation (wireMux + syncEpoch)
//      A resync empties BOTH slots, possibly at a moment when the loop task is halfway
//      through filling or draining one. That write is out of turn and therefore breaks the
//      alternation rule 1 relies on: the loop task would finish and set its flag afterwards,
//      undoing the reset and publishing (or consuming) a packet that belongs to the exchange
//      before the resync.
//      'slaveIsSynced' cannot detect this: a SUCCESSFUL resync leaves it unchanged, so
//      "am I still synced" is not a usable test. 'syncEpoch' is bumped by the I2C task on
//      EVERY resync. The loop task samples it when it claims a slot and re-checks it before
//      publishing or consuming; on a change it abandons the operation and leaves the flag
//      exactly as the resync set it.
//      Every access to txEmpty / rxEmpty / slaveIsSynced / syncEpoch that must be seen as one
//      consistent set is inside portENTER_CRITICAL(&wireMux) / portEXIT_CRITICAL(&wireMux).
//      The packet bytes themselves stay OUTSIDE the critical section: ownership of the slot is
//      what protects them. No library call (Wire, MQTT, ...) is ever made while holding wireMux.
//      popOutgoingWireMsg needs no lock: it runs only when txEmpty is false and
//      pushOutgoingWireMsg only when it is true, and both are in the I2C task's own context
//      with respect to the resync clear.
//      superviseWire() (loop task) performs the same clear-and-bump when it re-initialises a
//      wedged I2C peripheral. That is why slaveIsSynced has TWO writers, and why both of them
//      go through wireMux.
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
// Any new data crossing the task boundary MUST follow rule 1, 2, 3 or 4, or be documented here.
// ================================================================================================


#define TEST_INJECT_SEQ_ERROR 0                                 // 1: for testing only

// Full memory fence for ESP32 / GCC
#define MEMORY_BARRIER() __sync_synchronize()

#define RELEASE_BARRIER() MEMORY_BARRIER()
#define ACQUIRE_BARRIER() MEMORY_BARRIER()


WireSlave* WireSlave::instance = nullptr;

// Slave resync reply message: the four header bytes are compile-time constants.
// The CRC byte is calculated once, in the WireSlave constructor, before Wire is started.
// It has its OWN buffer on purpose: txQueue may be in use by the loop task at the moment the
// master requests this reply, and two tasks writing one buffer would corrupt both messages.
static uint8_t syncReply[HEADER_SIZE + 1] = {
    (uint8_t)WireTransport::S_CTRL_MSG_RESYNC,
    (uint8_t)0,                                                 // no payload
    (uint8_t)WIRE_TRANSPORT_PROTOCOL_VERSION,                   // NOT a sequence number here
    (uint8_t)MSG_PARAM_NONE,
    (uint8_t)0                                                  // CRC: filled in by the WireSlave constructor
};


WireSlave::WireSlave() {
    instance = this;
    syncReply[HEADER_SIZE] = wireCrc8OfBuffer(syncReply, HEADER_SIZE);  // CRC over the 4 header bytes; before Wire.begin()
    lastWireActivityTime = millis();        // start the activity clock at boot, not at zero
    Wire.begin(I2C_SLAVE_ADDR);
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

void WireSlave::appLayerUp() { appLayerRunning = true; };


// ========== enqueue message out to wire master: producer ==========

bool WireSlave::pushOutgoingWireMsg(uint8_t messageType, void* payload, uint8_t payloadSize, uint8_t msgSequenceNumber) {

    if (payloadSize > SLAVE_PAYLOAD_MAX) {
        wireSlaveCommStats.E_stats_tx_msgLength++;
        return false;
    }

    // Lockstep SPSC with acquire / release fences; resync invalidation per rule 4

    // claim the slot and remember which resync epoch we are filling it in
    portENTER_CRITICAL(&wireMux);
    bool isSynced = slaveIsSynced;                              // needed for the stats counter update test
    bool slotFree = isSynced && txEmpty;
    uint32_t epochAtStart = syncEpoch;
    portEXIT_CRITICAL(&wireMux);

    if (!slotFree) {
        if (isSynced) { wireSlaveCommStats.E_stats_tx_full++; } // single writer; unsynced is not a 'full' error
        return false;
    }

#if TEST_INJECT_SEQ_ERROR    
    static uint32_t previous{ millis() };
    uint32_t now = millis();
    if (now - previous > 50000) { ++msgSequenceNumber; previous = millis(); }  // inject Wrong sequence
#endif

    ACQUIRE_BARRIER();
    txQueue[WireFrame::OFFSET_MSG_TYPE] = messageType;          // struct copy
    txQueue[WireFrame::OFFSET_PAYLOAD_SIZE] = payloadSize;
    txQueue[WireFrame::OFFSET_SEQ_NUM] = msgSequenceNumber;
    txQueue[WireFrame::OFFSET_MSG_PARAM] = MSG_PARAM_NONE;
    for (uint8_t i = 0; i < payloadSize; ++i) {
        txQueue[HEADER_SIZE + i] = ((uint8_t*)payload)[i];
    }
    txQueue[HEADER_SIZE + payloadSize] = wireCrc8OfBuffer(txQueue, HEADER_SIZE + payloadSize);   // CRC over header and payload
    RELEASE_BARRIER();                                          // Ensure packet bytes are visible BEFORE publishing

    // publish ONLY if no resync happened while the packet was being written: if one did, this
    // reply answers a request the master has since abandoned, and txEmpty must stay as the
    // resync left it
    portENTER_CRITICAL(&wireMux);
    bool published = slaveIsSynced && (syncEpoch == epochAtStart);
    if (published) { txEmpty = false; }
    portEXIT_CRITICAL(&wireMux);

    return published;
}


// ========== dequeue message in from wire master: consumer ==========

bool WireSlave::popIncomingWireMsg(uint8_t& messageType, void* payload, uint8_t& payloadSize, uint8_t& msgSequenceNumber) {

    // Lockstep SPSC with acquire / release fences; resync invalidation per rule 4

    // claim the slot and remember which resync epoch we are draining it in
    portENTER_CRITICAL(&wireMux);
    bool slotFull = slaveIsSynced && !rxEmpty;
    uint32_t epochAtStart = syncEpoch;
    portEXIT_CRITICAL(&wireMux);

    if (!slotFull) { return false; }                            // not synced, or queue empty

    // Did THIS task sit on the message ? That happens during WiFi / MQTT bring-up, where the loop
    // task can stall for seconds while the I2C task keeps accepting. The wire master gave up on it
    // long ago: serving it now would put a stale sequence number on the wire and cost a needless
    // resync. Discard it instead - the master sees one more timeout, which it already handles, and
    // the link recovers by itself as soon as this task is running normally again.
    if ((millis() - rxFilledTime) > RX_STALE_TIMEOUT) {
        wireSlaveCommStats.W_stats_rx_stale++;                  // single writer (loop task)
        portENTER_CRITICAL(&wireMux);
        if (syncEpoch == epochAtStart) { rxEmpty = true; }      // a resync in the meantime already emptied it
        portEXIT_CRITICAL(&wireMux);
        return false;
    }

    ACQUIRE_BARRIER();                                          // Ensure we see fully published packet
    // payloadSize is already validated in pushIncomingWireMsg()
    messageType = rxQueue[WireFrame::OFFSET_MSG_TYPE];
    payloadSize = rxQueue[WireFrame::OFFSET_PAYLOAD_SIZE];
    msgSequenceNumber = rxQueue[WireFrame::OFFSET_SEQ_NUM];
    memcpy((uint8_t*)payload, ((uint8_t*)(rxQueue)+HEADER_SIZE), payloadSize);
    RELEASE_BARRIER();

    // accept ONLY if no resync happened while the packet was being read: if one did, this
    // message belongs to the exchange before the resync and the caller must discard it.
    // rxEmpty is NOT touched then - the resync clear already emptied the slot
    portENTER_CRITICAL(&wireMux);
    bool valid = slaveIsSynced && (syncEpoch == epochAtStart);
    if (valid) { rxEmpty = true; }
    portEXIT_CRITICAL(&wireMux);

    return valid;
}


// ========== Deferred Interrupt Processing (DIP) ==========

// ---------- DIP: handle (enqueue) message in from wire master to buffer: producer ----------

void WireSlave::pushIncomingWireMsg(int byteCount) {

    lastWireActivityTime = millis();     // any callback at all proves the peripheral is alive

    // 1. Test for valid packet lengths and for WireTransport::M_CTRL_POLL control messages
    // ------------------------------------------------------------------------------------

    // receive one byte only ? must be a WireTransport::M_CTRL_POLL control message
    if (byteCount == 1) {
        /*============================================================
        == std flow step 2 : read master CONTROL signal M_CTRL_POLL ==
        ============================================================*/
        if (Wire.read() == (uint8_t)WireTransport::M_CTRL_POLL) {
            nextSend_isPollReply = true;                                // new state: wait for wire master request to send poll reply ctrl message
        }
        else {
            while (Wire.available()) { Wire.read(); }                   // not a M_CTRL_POLL message: invalid message, flush
            wireSlaveCommStats.E_stats_rx_invalidCtrl++;
        }
        return;
    }

    if ((byteCount < HEADER_SIZE + 1) || (byteCount > PACKET_IN_MAX)) { // within message boundaries ?
        while (Wire.available()) { Wire.read(); }                       // flush
        wireSlaveCommStats.E_stats_rx_msgLength++;
        return;
    }


    // 2. Get the Wire data and store in a temporary buffer (do this fast - test data later)
    // -------------------------------------------------------------------------------------

    static uint8_t tmp[PACKET_IN_MAX];
    for (size_t i = 0; i < (size_t)byteCount; i++) {
        tmp[i] = Wire.read();                   // header, payload and, as the last byte, the received CRC
    }

    uint8_t calculatedCrc = wireCrc8OfBuffer(tmp, byteCount - 1);  // CRC over header and payload, received CRC excluded
    if (tmp[byteCount - 1] != calculatedCrc) {
        wireSlaveCommStats.E_stats_rx_checksum++;
        return;                                 // invalid message
    }

    if (tmp[WireFrame::OFFSET_PAYLOAD_SIZE] + HEADER_SIZE + 1 != byteCount) {
        wireSlaveCommStats.E_stats_rx_msgLength++;  // indicated payload length + header length + 1 disagrees with received length
        return;
    }


    // 3. Lockstep SPSC with release fence
    // -----------------------------------

    // is the message received a resync handshake message ?
    isSyncHandshake = (tmp[WireFrame::OFFSET_MSG_TYPE] == WireTransport::M_CTRL_MSG_RESYNC);

    /*===============================================================================
    == std flow step 1 option A : read handshake CONTROL MESSAGE M_CTRL_MSG_RESYNC ==
    ===============================================================================*/
    if (isSyncHandshake) {
        // always allowed (even before the slave app layer is running - all it does is transport level master & slave sync)
        wireSlaveCommStats.W_stats_syncHandshake++;

        // one consistent set (rule 4): the version verdict, both slots emptied, and the epoch
        // bump that tells the loop task any slot work in progress is now worthless
        portENTER_CRITICAL(&wireMux);
        slaveIsSynced = (tmp[WireFrame::OFFSET_SEQ_NUM] == WIRE_TRANSPORT_PROTOCOL_VERSION);
        txEmpty = rxEmpty = true;                           // reset wire buffers to empty
        ++syncEpoch;                                        // invalidate loop task work in progress
        resyncReason = tmp[WireFrame::OFFSET_MSG_PARAM];    // received from master
        portEXIT_CRITICAL(&wireMux);

        return;             // do not copy in rx buffer
    }

    /*===================================================================================================================
    == std flow step 1 option B : discard master APPLICATION wire message (app not running or master/slave not synced) ==
    ===================================================================================================================*/
    // not synced: after reset or slave after a previous S_CTRL_MSG_RESYNC message indicating wire versions disagree
    else if (!appLayerRunning || !slaveIsSynced) {
        portENTER_CRITICAL(&wireMux);
        txEmpty = rxEmpty = true;                           // reset wire buffers to empty
        ++syncEpoch;                                        // invalidate loop task work in progress
        portEXIT_CRITICAL(&wireMux);
        return;
    }


    /*============================================================================
    == std flow step 1 option C : read master APPLICATION wire message (synced) ==
    ============================================================================*/
    // if rx buffer taken, silently drop message
    if (!rxEmpty) { wireSlaveCommStats.E_stats_rx_full++; return; }   // only application messages need the slot

    ACQUIRE_BARRIER();
    for (int i = 0; i < byteCount; i++) { rxQueue[i] = tmp[i]; }
    RELEASE_BARRIER();                          // Ensure packet bytes are visible BEFORE publishing
    wireSlaveCommStats.I_stats_received++;

    rxFilledTime = millis();                    // for the stale-message test in popIncomingWireMsg
    rxEmpty = false;                            // publish 'buffer full' state
    return;
}


// ---------- DIP: handle (dequeue) message out from buffer to wire master: consumer ----------

void WireSlave::popOutgoingWireMsg() {

    // Lockstep SPSC with acquire fence

    bool empty = txEmpty;

    // ---------- master is requesting buffer status ? Answer 'ready' as soon as buffer is full
    if (nextSend_isPollReply) {
        /*==============================================================
        == std flow step 3 : reply to master poll with CONTROL signal ==
        ==============================================================*/

        /*
        reply to master polling: truth table
        ------------------------------------
        isSyncHandshake | app layer up  | slaveIsSynced | tx buffer empty | reply                 | comment
        --------------- | ------------- | ------------- | --------------- | ----------------      | -------------------------------------------------------
        1               | x             | x             | x               | S_CTRL_READY          | whether sync handshake result is 'synced' or 'unsynced'
        0               | 0             | x             | x               | S_CTRL_APP_LAYER_DOWN | app layer is not running yet
        0               | 1             | 0             | x               | S_CTRL_WAIT_SYNC      | currently unsynced, waiting for a sync handshake
        0               | 1             | 1             | 1               | S_CTRL_BUSY           | no data available for wire master
        0               | 1             | 1             | 0               | S_CTRL_READY          | data available for wire master

        The resync reply is built from constants, so it is ALWAYS ready to send. Answering
        anything else on a version mismatch would stop the master from ever reading the reply,
        and with it the slave version - leaving a version mismatch indistinguishable from a dead
        slave. The slave reverts to S_CTRL_WAIT_SYNC from the NEXT poll on.
        */

        uint8_t reply{};
        if (isSyncHandshake) { reply = (uint8_t)WireTransport::S_CTRL_READY; }                  // does not indicate that app layer is runing
        else if (!appLayerRunning) { reply = (uint8_t)WireTransport::S_CTRL_APP_LAYER_DOWN; }
        else if (!slaveIsSynced) { reply = (uint8_t)WireTransport::S_CTRL_WAIT_SYNC; }          // waiting for a sync handshake
        else { reply = empty ? (uint8_t)WireTransport::S_CTRL_BUSY : (uint8_t)WireTransport::S_CTRL_READY; }
        Wire.write(reply);                                                                      // send poll reply (1 byte)

        nextSend_isPollReply = false;
        return;
    }


    // ---------- master is requesting a message ? ----------
    if (isSyncHandshake) {
        /*===========================================================
        == std flow step 4 option A: write slave RESYNC reply msg  ==
        ===========================================================*/
        // from its own constant buffer: txQueue may be in use by the loop task right now
        Wire.write(syncReply, sizeof(syncReply));
        wireSlaveCommStats.I_stats_sent++;
        isSyncHandshake = false;
        return;
    }

    if (empty) {
        // safety (buffer should not be empty). If a reply message was expected and not a poll reply, S_CTRL_BUSY will be followed by padding and the CRC check will fail
        Wire.write((uint8_t)WireTransport::S_CTRL_BUSY);  return;
    }

    /*==================================================================
    == std flow step 4 option B: reply with slave APPLICATION MESSAGE ==
    ==================================================================*/
    ACQUIRE_BARRIER();                          // Ensure we see fully published packet
    uint8_t msgSize = txQueue[WireFrame::OFFSET_PAYLOAD_SIZE] + HEADER_SIZE + 1;
    Wire.write((uint8_t*)(txQueue), msgSize);
    RELEASE_BARRIER();
    wireSlaveCommStats.I_stats_sent++;

    txEmpty = true;
    return;
}


// ========== wire peripheral supervision: call regularly from the loop task ==========

bool WireSlave::superviseWire() {

    // Read the activity time FIRST and the clock AFTER it. The I2C task can stamp
    // 'lastWireActivityTime' at any moment: with the clock read first, the stamp can be 1 ms later
    // than 'now', and the unsigned subtraction then gives a huge number instead of -1.
    uint32_t lastActivity = lastWireActivityTime;
    uint32_t now = millis();

    // Nothing received AT ALL for a long time. Two causes the slave cannot tell apart: the wire
    // master is down or unsynced (normal - it keeps retrying its handshake every 30s), or OUR
    // I2C peripheral has wedged and no callback will ever fire again. Re-initialising is harmless
    // in the first case and the only cure in the second.
    //
    // Deliberately NOT triggered by corrupt frames: garbage proves the peripheral IS receiving.
    // A re-init cannot fix noise, wiring, or a late callback, and it would interrupt a line that
    // is still passing bytes. Those faults belong in E_stats_rx_checksum (electrical) and
    // E_stats_rx_msgLength (our own callback latency / FIFO overrun) instead.
    if ((now - lastActivity) < WIRE_ACTIVITY_TIMEOUT) { return false; }
    if ((now - lastWireReinitTime) < WIRE_ACTIVITY_TIMEOUT) { return false; }   // one attempt per period

    // 'lastWireActivityTime' is deliberately NOT stamped here: that would give it a second writer
    // and break rule 3. The test above is what prevents a retry on every loop pass; once real
    // traffic resumes, the I2C task stamps it and the first test starts passing again.
    lastWireReinitTime = now;
    wireSlaveCommStats.W_stats_wireReinit++;

    // Drop out of sync BEFORE the peripheral comes back. The slave then answers S_CTRL_WAIT_SYNC
    // to the wire master's next poll, the master starts a handshake, and lockstep is re-established
    // through the normal path - no separate recovery logic needed. Buffers are emptied and the
    // epoch bumped exactly as on a received resync (rule 4).
    portENTER_CRITICAL(&wireMux);
    slaveIsSynced = false;
    txEmpty = rxEmpty = true;
    ++syncEpoch;
    portEXIT_CRITICAL(&wireMux);

    Wire.end();

    // Wire.begin() fails if the bus happens to be busy at that moment: try a few times.
    // If all attempts fail, the next supervision period tries again.
    constexpr uint8_t MAX_BEGIN_ATTEMPTS = 5;
    bool wireStarted = false;
    for (uint8_t attempt = 0; (attempt < MAX_BEGIN_ATTEMPTS) && !wireStarted; ++attempt) {
        delay(10);                              // let the driver settle, or the bus become free
        wireStarted = Wire.begin(I2C_SLAVE_ADDR);
    }
    Wire.onReceive(wireReceiveEvent);           // re-attach after begin() re-registers the driver
    Wire.onRequest(wireRequestEvent);

    return true;                                // caller can publish this to node-red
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
