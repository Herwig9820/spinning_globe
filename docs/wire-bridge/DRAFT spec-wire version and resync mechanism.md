# Spinning globe wire version and resync mechanism

## Introduction
***Sequence numbers***  
Master and slave exchange messages using a simple lockstep mechanism. For each message the master (Arduino nano) sends, it must receive  
a slave reply before it can send a next message.  
To detect wire message desync (slave reply lagging behind and received by the master after the master sent the next message),  
the master will include an incremental sequence number as part of every message header. The slave will simply copy that sequence number  
in the message header of its reply.  

If the master detects a desync, it will initiate a resync cycle, exchanging ctrl messages with the slave.

***Wire messaging library version***  
It is a prerequisite that wire master and slave are flashed with corresponding (equal) wire message versions.  
To verify that both sides are using the same wire message version, version numbers are exchanged as part of every resync cycle.

## Resync trigger

A resync trigger occurs: 
- on wire master reset
- after a sequence mismatch between master message and slave reply
- last sign of life from slave (last slave message received) timeout
- any non-CTRL slave message received indicating the slave requests the master to start a resync cycle (after a wire slave reset)

A resync trigger is discarded if a resync is already underway.

When a resync trigger occurs:
- set global flag 'resync in progress' 
- clear global flag 'wire comm enabled' (this disables enqueueing and dequeueing and changes the MasterState state flow)
- clear the receive and transmit queues: HEAD=TAIL=0 (messages in transmit buffer have a wrong sequence number now anyway)
- Reset 'msgSeqNum' to zero (message desync detection)

The lock step resync sequence is then entirely governed by the wire transport layer.

## Messages: sequence number and 'slave resync request' bit
Master and slave will each include a sequence number in every message header (exception: control messages, see below).  

Master and slave 4-byte message header structure (non-CTRL messages):
- Header byte 0: master / slave message type 
- Header byte 1: message length
- Header byte 2: 
- - b6-b0: 7-bit sequence number (the slave simply echoes the sequence number it finds in the master message)
- - b7: zero (master), resync cycle request (slave)
- Header byte 3: reserved

## New ctrl message types (00-1F range)
- M_CTRL_RESYNC_START: master signals a resync sequence start
- S_CTRL_RESYNC_DONE: slave signals it completed its internal resync cycle 

Within resync CTRL messages:
- 7-bit sequence number (message header byte 2 b6-b0) is replaced by the 7-bit (master / slave) wire message version. 
- message header byte 2 b7 is zero

## Stats
To be completed later


# Resync cycle: master side

## Wire master SW timers
- T1 time stamp: records the start time of draining within a resync sequence (state machine entering state 'MS_DRAIN').  
- T2 time stamp: records the start time of draining (same as T1) and then records the time each time a character is drained.  
  This timer is used to determine whether draining ended in time when T1 times out (see state 'MS_DRAIN')  
- 'last sign of life' time stamp (ms): records the time (ms) of 
  - the last wire slave sign of life: receiving a slave reply without errors. This includes slave replies signaling sequence mismatches and slave CTRL messages
  - the last test of wire slave sign of life

  In the application main loop, the time stamp is tested. If it times out and a resync sequence is not currently underway ('resync in progress' flag):
  - trigger a resync sequence (see above)
  - set the stamp to the current time (hold off a next sign of life test until a new timeout occurs)

  This mechanism effectively launches periodic connection retries in case the slave stopped replying (connection is dead, wire versions disagree, ...).

Time out settings: sign of life timeout 10000ms, T1 10ms, T2 1000µs (we have plenty of time here).  
'last sign of life' timeout >>> T1 timeout > T2 timeout.

## Wire master flags
- 'request resync': a request to start a resync cycle is pending
- 'resync in progress': the state machine is now executing the resync flow 
- 'wire comm enabled': enable enqueueing master messages and dequeueing slave messages

## New MasterState states (wire transport state machine)
- State 'MS_DRAIN' 

## Resync cycle - master side

**State 'MS_IDLE'** (global flag 'resync in progress' set)
- copy a 'M_CTRL_RESYNC_START' CTRL message to txOutBuffer.  
  This message consists of the 4-byte message header and a checksum. The 'sequence number' byte is replaced by the master wire version. No payload, so in total 5 bytes.
- set state `'MS_SEND'`.

**State 'MS_SEND'**
- send the 'M_CTRL_RESYNC_START' CTRL message (5 bytes)
- save time stamp in T1 and T2 (record start of draining)
- set (new) state `'MS_DRAIN'`(in the standard flow, state would be set to 'MS_POLL_UNTIL_SLAVE_READY')

**State 'MS_DRAIN'** ('new state, replaces state 'MS_POLL_UNTIL_SLAVE_READY' when in a resync sequence)
- incoming characters are drained. When the wire slave has no more characters to send, it will send 'S_CTRL_READY' characters each time a character is requested
- The time of the last incoming slave character is recorded in T2. Exception: 'S_CTRL_READY' characters (slave simply signaled 'no more characters to drain')
>Maximum length of slave messages is 9 bytes (max payload 4 bytes).  
 Assuming that the 4 message header bytes, the 4 payload bytes and the checksum byte can contain any value, including 'S_CTRL_READY' characters,  
 T2 timeout must be large enough to cover a sequence of 9 'S_CTRL_READY' characters without timing out 
 (even if the chances that all bytes have this exact value is very close to, if not, zero).  
 The wire clock is 100 kHz. Approximately, bytes are transmitted at a rate of 10 kHz: T(byte) is around 100 µs and the set timeout of 1000 µs is largely enough.  

When T1 timed out (current time - T1 timestamp > T1 timeout), T2 will determine the next machine state: 
- T2 timed out earlier (current time - T2 timestamp > T2 timeout): draining stopped in time, set state `'MS_POLL_UNTIL_SLAVE_READY'`.
- T2 did not time out yet: characters are still coming in when draining should have ended: restart the sequence //// ???
- - clear 'resync in progress' flag
- - DO NOT set the last 'sign of life' time stamp to the current time (maybe it's just noise picked up)
- - set state `'MS_IDLE'`
Note that T2 timeout is only checked at the moment T1 timeout occurs. 

**State 'MS_POLL_UNTIL_SLAVE_READY'**
- standard flow - no change
- when the slave signals that it's READY, set state `'MS_RECEIVE'`

**State 'MS_RECEIVE'**
- read the slave 'S_CTRL_RESYNC_DONE' message (saving it in rxInBuffer, which is standard functionality)
- interpret the message (no payload) immediately instead of copying it then into the Rx queue:
  This message consists of the 4-byte message header and a checksum (5 bytes). The 'sequence number' byte is replaced by the slave wire version.
- if error: set state to `'MS_POST_RX_ERROR_HOLDOFF'`
- if no receive error, correct msg type and size, checksum OK:
- - version byte corresponds to the master version: set global flag 'wire comm enabled' (this enables dequeueing and enqueueing)
- - versions disagree: leave global 'wire comm enabled' false (as set at the beginning of the resync sequence)
- clear 'resync in progress' flag
- set the last 'sign of life' time stamp to the current time
- set state `'MS_IDLE'`

**State 'MS_POST_RX_ERROR_HOLDOFF'**
- hold off the state change to 'MS_IDLE' for a short time (20000 µs)
- clear 'resync in progress' flag
- DO NOT set the last 'sign of life' time stamp to the current time
- set state `'MS_IDLE'`

## State table — resync path

| State | Entry actions | Condition | Next state | Exit actions |
|---|---|---|---|---|
| `MS_IDLE` | — | 'resync in progress' set | `MS_SEND` | copy `M_CTRL_RESYNC_START` (5 bytes, version in header byte 2) to txOutBuffer |
| `MS_SEND` | — | message sent | `MS_DRAIN` | stamp T1 and T2 |
| `MS_DRAIN` | — | T1 timed out, T2 timed out earlier | `MS_POLL_UNTIL_SLAVE_READY` | — |
| `MS_DRAIN` | — | T1 timed out, T2 still running | `MS_IDLE` | clear 'resync in progress'; do NOT stamp sign of life |
| `MS_POLL_UNTIL_SLAVE_READY` | — | slave signals READY | `MS_RECEIVE` | — |
| `MS_RECEIVE` | — | `S_CTRL_RESYNC_DONE` valid, version matches | `MS_IDLE` | set 'wire comm enabled'; clear 'resync in progress'; stamp sign of life |
| `MS_RECEIVE` | — | `S_CTRL_RESYNC_DONE` valid, version differs | `MS_IDLE` | leave 'wire comm enabled' false; clear 'resync in progress'; stamp sign of life |
| `MS_RECEIVE` | — | receive error (type, size or checksum) | `MS_POST_RX_ERROR_HOLDOFF` | — |
| `MS_POST_RX_ERROR_HOLDOFF` | — | holdoff elapsed (20000 µs) | `MS_IDLE` | clear 'resync in progress'; do NOT stamp sign of life |

Standard-flow transitions are not shown. 

# Resync cycle: slave side

To be completed
