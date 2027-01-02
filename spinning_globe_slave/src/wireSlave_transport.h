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


/*
===============================================================================
Wire Slave State Machine
===============================================================================

Current State	    Event	                    Action	        Next State
-------------       -----                       ------          ----------
IDLE	            Receive normal message	    Enqueue RX	    PROCESS
IDLE	            Receive POLL	            Respond BUSY	IDLE
PROCESS	            Application consumes RX	    Prepare reply	READY
READY	            Receive POLL	            Respond READY	WAIT_REPLY_REQUEST
WAIT_REPLY_REQUEST	onRequest()	                Send reply	    IDLE

===============================================================================
Slave-side design invariants
===============================================================================

Single logical RX and TX slot
- The slave processes at most one master request at a time.
- At most one reply is pending at any time.

Receive-before-reply
- A reply is prepared only after a full, valid request has been received and verified.

Reply persistence
- Once prepared, a reply remains stable until successfully sent to the master.

No overwrite without consumption
- RX or TX buffers are never overwritten until their contents have been consumed.

Key invariant:
- The slave sends exactly ONE reply per received request.

===============================================================================
Polling / readiness invariants (if polling is used)
===============================================================================

READY is authoritative
- READY means the reply is fully prepared and immutable.
BUSY is non-destructive
- BUSY does not change slave state and does not discard data.
Polling does not advance protocol state
- Only the actual reply read completes a transaction.

===============================================================================
*/

#ifndef FG_SLAVE_TRANSPORT_h
#define FG_SLAVE_TRANSPORT_h

#include <wire_transport_protocol.h>		                                // in library folder spinning_globe_shared

#include <arduino.h>

class  WireSlave {

    /* ================= constants ================= */

    static constexpr  uint8_t I2C_SLAVE_ADDR = 9;

    struct I2C_wireSlaveCommStats {
        uint32_t I_stats_sent = 0;              // send: msg from tx queue -> wire out
        uint32_t E_stats_tx_full = 0;           // send: tx queue full (enqueue failed)
        uint32_t E_stats_tx_msgLength = 0;      // send: msg is too long (enqueue failed)

        uint32_t I_stats_received = 0;          // receive: msg from wire in -> rx queue
        uint32_t E_stats_rx_full = 0;           // receive: rx queue full (copy from wire failed)
        uint32_t E_stats_rx_msgLength = 0;      // receive: msg either too long, too short or msg length byte disagrees with wire length
        uint32_t E_stats_rx_invalidCtrl = 0;    // this is not a valid ctrl message
        uint32_t E_stats_rx_checksum = 0;       // receive: CRC error

        uint32_t W_stats_syncHandshake = 0;     // resync handshakes received from the wire master
        uint32_t W_stats_wireReinit = 0;        // supervise: I2C peripheral re-initialised after no activity
        uint32_t W_stats_rx_stale = 0;          // receive: msg discarded unserved (loop task did not drain the slot in time)
    };

public:
    // Lockstep SPSC (single producer single consumer) single-slot buffer with time-phased reading & writing 
    static constexpr uint8_t PACKET_IN_MAX = HEADER_SIZE + MASTER_PAYLOAD_MAX + 1;      // header + payload + CRC: length max. 32
    static constexpr uint8_t PACKET_OUT_MAX = HEADER_SIZE + SLAVE_PAYLOAD_MAX + 1;      // header + payload + CRC: length max. 32


    /* ================= Lockstep SPSC with acquire / release fences ================= */

private:
    portMUX_TYPE wireMux = portMUX_INITIALIZER_UNLOCKED;
    volatile uint32_t syncEpoch{ 0 };                               // bumped on every resync; single writer (I2C task)
    volatile uint32_t lastWireActivityTime{};                       // I2C task writes, loop task reads (rule 3)

    // wire peripheral supervision. The timeout is much longer than any normal silence on the wire (the
    // master sends a message at least every 128 ms) and shorter than the master's 30 s supervisor timeout.
    // While the master is silent for longer (powered off, for instance), the slave re-initializes its
    // peripheral once per timeout period: this is harmless (see superviseWire())
    static constexpr uint32_t WIRE_ACTIVITY_TIMEOUT = 10000;        // milliseconds
    uint32_t lastWireReinitTime{ 0 };                               // loop task only

    // A received message the loop task does not drain within this is discarded UNSERVED: the wire
    // master timed out on it long ago, so replying now would put a stale sequence number on the wire.
    // Keep it comfortably under the master's MAX_WAIT_FOR_SLAVE_READY plus one cycle period.
    static constexpr uint32_t RX_STALE_TIMEOUT = 35;                // milliseconds
    volatile uint32_t rxFilledTime{ 0 };                            // I2C task writes, loop task reads (rule 3)

    // SPSC buffers (single producer single consumer)
    uint8_t rxQueue[HEADER_SIZE + MASTER_PAYLOAD_MAX + 1];          // header + payload + CRC
    uint8_t txQueue[HEADER_SIZE + SLAVE_PAYLOAD_MAX + 1];           // header + payload + CRC

    volatile bool rxEmpty = true;
    volatile bool txEmpty = true;

    volatile bool nextSend_isPollReply{ false };                    // slave received a poll message (M_CTRL_POLL byte) and must send a poll reply

    // master-slave message sync control
    volatile bool slaveIsSynced{ false };               // slave is synced ONLY if last sync handshake showed master and slave wire versions match 
    volatile bool isSyncHandshake{ false };             // within a master-slave resync msg exchange
    volatile uint8_t resyncReason{};                    // reporting only

    bool appLayerRunning{ false };

    volatile I2C_wireSlaveCommStats wireSlaveCommStats{};

    static WireSlave* instance;   // global pointer to object


    /* ================= METHODS ================= */

public:
    WireSlave();
    ~WireSlave();

    void appLayerUp();

    static void wireReceiveEvent(int byteCount);
    static void wireRequestEvent();

    void pushIncomingWireMsg(int byteCount);
    void popOutgoingWireMsg();

    bool popIncomingWireMsg(uint8_t& msgType, void* payload, uint8_t& payloadSize, uint8_t& msgSequenceNumber);
    bool pushOutgoingWireMsg(uint8_t messageType, void* payload, uint8_t payloadSize, uint8_t msgSequenceNumber);
    float calculateTxQualityInPeriod();

    bool superviseWire();                                           // call regularly from the loop task
};

#endif
