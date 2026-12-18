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
Wire master transport layer (class TransportMaster)
===============================================================================

Role
----
Sends application requests to the wire slave and receives the replies, following
the protocol contract in wire_protocol.h (strict lockstep: one request in flight,
exactly one reply per request). Also runs the resync handshake and supervises the link.

Execution context
-----------------
All methods run in the main loop only (no ISR access): no memory barriers or atomic
blocks are needed. The only variable shared with an ISR is the 'wire message received'
LED trigger: a single byte, set here, read and cleared in the timer 1 ISR.

Application interface
---------------------
- enqueueTx()               put a request in the send queue
                            (refused while unsynced or when the queue is full)
- sendAndReceiveMessage()   advances the state machine: call on every main loop pass.
                            Reports, per call:
                            - msgHandled: a transaction was completed (valid reply, error,
                              or abandoned); reported once per transaction
                            - appMsgReplyOK: that transaction delivered a valid
                              application reply (a resync reply does not count)
- dequeueRx()               take the oldest reply from the receive queue
                            (nothing while unsynced)
- applCommEnabled()         true while synced: application messages allowed

Queues
------
Send and receive queues are ring buffers (FIFO), 4 slots each (3 usable).
- The send queue absorbs application jitter; requests leave it strictly one at a
  time, in FIFO order.
- A request is removed from the send queue as soon as it was written successfully,
  or after the last write attempt failed. Requests are never retransmitted.
- No request is sent while the receive queue is full (back pressure).
- A resync, a WAIT_SYNC and an APP_LAYER_DOWN poll answer empty both queues.

===============================================================================
State machine
===============================================================================

State                       Event                                   Action                              Next state
-----                       -----                                   ------                              ----------
(any state)                 supervisor timeout                      request resync                      MS_IDLE

MS_IDLE                     unsynced, no version mismatch           request resync (retry)              -
                            resync requested                        empty queues, sequence nr = 0,
                                                                    resync message -> out buffer        MS_SEND
                            receive queue full                      wait                                MS_IDLE
                            request in send queue                   request -> out buffer               MS_SEND
                            send queue empty                        -                                   MS_IDLE

MS_SEND                     MIN_CYCLE_PERIOD not elapsed            wait                                MS_SEND
                            write error, attempts left              retry (same bytes)                  MS_SEND
                            write error, no attempts left           drop request                        MS_IDLE
                            write OK                                remove request from send queue
                                                                    (resync message: not queued)        MS_WAIT_BEFORE_POLLING

MS_WAIT_BEFORE_POLLING      MIN_CYCLE_PERIOD not elapsed            wait                                MS_WAIT_BEFORE_POLLING
                            MIN_CYCLE_PERIOD elapsed                start polling                       MS_POLL_UNTIL_SLAVE_READY

MS_POLL_UNTIL_SLAVE_READY   MAX_WAIT_FOR_SLAVE_READY exceeded       timeout: drop request               MS_IDLE
                            SLAVE_POLL_INTERVAL not elapsed         wait                                MS_POLL_UNTIL_SLAVE_READY
                            BUSY (or no valid poll answer)          wait                                MS_POLL_UNTIL_SLAVE_READY
                            WAIT_SYNC                               empty queues, request resync        MS_IDLE
                            APP_LAYER_DOWN                          empty queues, refresh supervisor    MS_IDLE
                            READY                                   -                                   MS_RECEIVE

MS_RECEIVE                  MIN_CYCLE_PERIOD not elapsed            wait                                MS_RECEIVE
                            valid application reply                 reply -> receive queue              MS_IDLE
                            valid resync reply                      enable application messages
                                                                    if wire versions are equal          MS_IDLE
                            read error, CRC error,
                            wrong reply type, receive queue full    drop reply                          MS_POST_RX_ERROR_HOLDOFF
                            sequence number mismatch                drop reply, request resync          MS_POST_RX_ERROR_HOLDOFF

MS_POST_RX_ERROR_HOLDOFF    POST_ERROR_HOLDOFF not elapsed          wait                                MS_POST_RX_ERROR_HOLDOFF
                            POST_ERROR_HOLDOFF elapsed              -                                   MS_IDLE

===============================================================================
Timing
===============================================================================

All waits are non-blocking (the state machine returns and continues on a later call);
all time comparisons use unsigned, wrap-safe subtraction. The master controls all timing.

MIN_CYCLE_PERIOD            minimum spacing: previous bus operation -> write request,
                            write -> start polling, start polling -> read reply
SLAVE_POLL_INTERVAL         spacing between two polls
MAX_WAIT_FOR_SLAVE_READY    maximum polling time (from start of polling); then timeout
POST_ERROR_HOLDOFF          extra pause after a receive error
MAX_TRIES_PER_PACKET        write attempts per message
Wire timeout (10 ms)        limits every Wire call (the only blocking parts); on timeout
                            the Wire call returns an error and the I2C hardware is reset

===============================================================================
Resync and supervision
===============================================================================

A resync is requested on: master reset (at startup), sequence number mismatch, WAIT_SYNC
poll answer, or supervisor timeout. The resync message carries the master wire version
and the resync reason. Application messages are enabled only after a valid resync reply
with an equal slave wire version.

While unsynced, a failed resync (no valid reply) is retried right away, at the pace of
the transaction timing above. After a valid reply with a different wire version, the
master stays unsynced and retries only at the next supervisor timeout.

Supervisor timer (supervisorCheckTime, timeout SUPERVISOR_TO)
- refreshed by: a valid reply (application or resync), an APP_LAYER_DOWN poll answer,
  and every resync retry while unsynced
- on timeout: any transaction in progress is abandoned and a resync is started
  (reason RR_SUPERVISOR_TO)
- in practice it fires when the link is synced but no valid reply arrives, and it paces
  the resync retries after a version mismatch

===============================================================================
Relied on from the slave
===============================================================================

- READY is authoritative: the reply is complete and will not change before it is read.
- BUSY is non-destructive: it does not change the slave state or discard data.
- Polling does not advance the protocol: only reading the reply completes a transaction.

===============================================================================
*/

#ifndef FG_MASTER_TRANSPORT_h
#define FG_MASTER_TRANSPORT_h

#include "arduino.h"
#include <util/atomic.h>                                            // atomic operations
#include <wire_transport_protocol.h>                                // library folder spinning_globe_shared

class  TransportMaster {

    /* ================= CONSTANTS, STRUCTURES ================= */

private:
    static constexpr  uint8_t I2C_SLAVE_ADDR = 9;
    static constexpr uint32_t I2C_CLOCK = 100000UL;                 // 100 or 400 kHz

    static constexpr uint8_t TX_QUEUE_SIZE = 4;                     // Tx and Rx ring buffer ('FIFO queue') depths     
    static constexpr uint8_t RX_QUEUE_SIZE = 4;

    static constexpr uint32_t SLAVE_DRAIN_INTERVAL_MICROS = 1500;   // time between two drain operations
    static constexpr uint32_t SLAVE_POLL_INTERVAL_MICROS = 2000;    // time between two poll operations

    // minimum spacing between operations: end of send => start polling; start polling => start receive; between end receive => start next send
    static constexpr uint32_t MIN_CYCLE_PERIOD_MICROS = 10000;
    static constexpr uint32_t POST_ERROR_HOLDOFF_MICROS = 20000;    // applied before next send only if coming out from a receive error
    static constexpr uint32_t MAX_WAIT_FOR_SLAVE_READY_MICROS =  30000; // MAXIMUM time waiting for a slave reply (from start of polling to slave ready to reply)

    static constexpr uint32_t SUPERVISOR_TO = 30000;                //  30 seconds    

    // Retries
    static constexpr uint8_t MAX_TRIES_PER_PACKET = 3;              // max. retries allowed per message (send)

    struct ReSyncFlags {
        uint8_t requestResync : 1;
        uint8_t synced_wireCommEnabled : 1 ;
    
        ReSyncFlags() : requestResync(1), synced_wireCommEnabled(0){};
    };

    uint8_t resyncReason{ ResyncReason::RR_MASTER_RESET };
    bool versionMismatch{ false };                       // last resync got a valid reply with a different wire version

    uint8_t msgSeqNum{ 0 };                                         // 8-bit sequence number, wraps 255 -> 0 (only compared for equality: wrap is harmless)


    /* ================= TX: RING BUFFER, RX: RING BUFFER ================= */

    volatile uint8_t txQueue[TX_QUEUE_SIZE][HEADER_SIZE + MASTER_PAYLOAD_MAX + 1];  // message header + payload + CRC
    volatile uint8_t txExpReplyMsgType[TX_QUEUE_SIZE];              // paired with txQueue slot index
    volatile uint8_t txExpReplyMsgSize[TX_QUEUE_SIZE];              // paired with txQueue slot index

    volatile uint8_t rxQueue[RX_QUEUE_SIZE][HEADER_SIZE + SLAVE_PAYLOAD_MAX + 1];   // message header + payload + CRC

    // producer owned
    volatile uint8_t rxHead = 0;                                    // next free slot
    volatile uint8_t txHead = 0;                                    // next free slot

    // consumer owned
    volatile uint8_t txTail = 0;                                    // oldest queued (main reads here)
    volatile uint8_t rxTail = 0;                                    // oldest queued (main reads here)


    /* ================= STATE + WORKING COPIES ================= */

    enum MasterState :uint8_t { MS_IDLE, MS_POST_RX_ERROR_HOLDOFF, MS_SEND, MS_WAIT_BEFORE_POLLING, MS_POLL_UNTIL_SLAVE_READY, MS_RECEIVE };
    MasterState state = MasterState::MS_IDLE;

    uint8_t rxInBuffer[HEADER_SIZE + SLAVE_PAYLOAD_MAX + 1];        // message header + payload + CRC
    uint8_t txOutBuffer[HEADER_SIZE + MASTER_PAYLOAD_MAX + 1];

public:
    // state returned to the calling program
    enum class returnCode : uint8_t {
        I_idle = 0,
        I_waitForCue,                                               // counting time until next cue
        I_xmitOK,                                                   // sent/receive went OK
 
        I_rx_backPressure,                                          // wait with pushing a new msg in *tx* buffer until *rx* buffer isn't full any more
        I_slaveRequestsVersion,        
        I_slaveAppLayerDown,           

        W_tx_retrying=10, 
        
        ErrorRange = 20, 
        E_tx_wireXmitError= ErrorRange,
        E_rx_checksum,
        E_rx_typeMismatch,
        E_rx_msgLength,
        E_rx_timeOut,                  
        E_rx_seqMismatch,
        E_rx_full
    };

    void begin();

private:
    volatile bool& _triggerWireCommLed;

    void recoverBus();

    uint32_t supervisorCheckTime{};                 

    ReSyncFlags resyncFlags;

    I2C_m_masterSendStats masterSendStats;
    I2C_m_masterReceiveStats masterReceiveStats;

public:


    /* ========== METHODS ========== */

    TransportMaster(volatile bool& triggerWireCommLed);
    ~TransportMaster();

    bool TxFull();
    bool TxEmpty();
    bool enqueueTx(uint8_t msgType, uint8_t payloadSize, const void* payload, uint8_t expReplyMsgType, uint8_t expReplyPayloadSize);
    bool dequeueRx(uint8_t& msgType, uint8_t& payloadSize, void* payload);

    // should be called frequently from application main loop
    TransportMaster::returnCode sendAndReceiveMessage(bool& msgHandled, bool& lockstepReplyOK);

    bool applCommEnabled();

    void getAndClearSendStats(I2C_m_masterSendStats& sendStatSnapshot);
    void getAndClearReceiveStats(I2C_m_masterReceiveStats& receiveStatSnapshot);

    // helpers: called from sendAndReceiveMessage()
    bool copyTXqueueTailToOut(uint8_t* const out, uint8_t& expReplyMsgType, uint8_t& expReplyMsgSize, uint8_t& expReplySeqNum);
    void copyResyncMsgToOut(uint8_t* const out, uint8_t reason, uint8_t& expReplyMsgType, uint8_t& expReplyMsgSize, uint8_t& expReplySeqNum);
    bool i2cWriteMessage(const uint8_t* p);
    bool i2cReadMessage(uint8_t* p, uint8_t expReplyMsgSize);
    TransportMaster::returnCode copyInToRXqueueHead(uint8_t* const in, uint8_t expReplyMsgType, uint8_t expReplyMsgSize, uint8_t expReplySeqNumber);
};

#endif

