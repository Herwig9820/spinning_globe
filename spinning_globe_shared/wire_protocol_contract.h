/*
===============================================================================
I2C MASTER-SLAVE DESIGN CONTRACT (Lockstep, Robust, Minimal)
===============================================================================

Revision: 2026-11-12

Scope
-----
This contract defines the behavioral guarantees and responsibilities between
an I2C master and a single I2C slave. It is intentionally simple, deterministic,
and suitable for small MCUs (AVR, ESP32).

It describes WHAT each side guarantees, not HOW either side implements it.
State names, timer names and timeout values are implementation detail and
deliberately absent: they live in the source, where they can change without
invalidating this contract.

Core Principle
--------------
WIRE PROTOCOL: STRICT LOCKSTEP REQUEST-RESPONSE.
Master application interface: buffered, jitter-tolerant

- At most ONE outstanding master request exists at any time.
- Each master request results in EXACTLY ONE slave reply.
- The master MUST receive (or time out) the reply before sending the next request.
- The slave NEVER sends unsolicited data.

This guarantees:
- No queue buildup
- No message reordering
- No buffer overwrite
- No flow-control ambiguity

-------------------------------------------------------------------------------

Two kinds of traffic on the bus
-------------------------------
CONTROL BYTES   Single bytes, no header, no checksum. Type values 0x00-0x1F.
                Used for polling and readiness signalling only.

FRAMED MESSAGES 4-byte header + payload + checksum. Type values 0x20 and above.
                Everything else, including the version handshake.

These two never overlap and are distinguished by transfer length, not by value.
A framed message type SHALL NEVER be allocated below 0x20.

-------------------------------------------------------------------------------

Message Structure (framed messages)
-----------------------------------
    byte
    ----
    [0]      Message type (uint8_t)
    [1]      Payload length (uint8_t)
    [2]      Message sequence number, EXCEPT in the version handshake,
             where it carries the sender's wire protocol version
    [3]      Reserved, SHALL be zero
    [4..]    N payload bytes (N >= 0; N is fixed by message type)
    [4+N]    Checksum (XOR over all preceding bytes)

-------------------------------------------------------------------------------

Message Type Ranges
-------------------
Message type ranges are frozen and MUST NOT overlap.
See the tables in code for individual message types.

0x00 - 0x1F : Control bytes (transport only, never framed)
0x20 - 0x3F : Master -> Slave application messages (M_*)
0x40 - 0x5F : not used
0x60 - 0x7F : Slave -> Master application replies (S_*)
0x80 - 0xFE : not used
0xFF        : MSG_ERROR (reserved placeholder)

-------------------------------------------------------------------------------

Master Responsibilities
-----------------------
1. The master MAY enqueue outgoing messages locally.
2. The master SHALL send a new message ONLY when:
       - no previous message is outstanding, OR
       - the previous transaction ended with a terminal error.
3. If a reply is expected:
       - wait at least the minimum cycle time
       - poll the slave
       - on READY, read exactly ONE reply message
4. The master SHALL enforce minimum cycle time, maximum receive timeout,
   and retry limits on transmit errors.
5. A message is removed from the TX buffer ONLY AFTER it was successfully sent,
   or retries/timeouts are exhausted.
6. The master is the ONLY side that may initiate recovery.

-------------------------------------------------------------------------------

Slave Responsibilities
----------------------
1. The slave SHALL process at most ONE request at a time.
2. Upon receiving a master message: validate checksum and size, prepare
   exactly ONE reply.
3. Until the reply is ready, respond to a poll with BUSY.
4. When the reply is ready, respond to a poll with READY, and send the reply
   ONCE upon request.
5. After sending the reply, return to idle and await the next master request.

The slave MUST NOT:
- send unsolicited messages
- queue multiple outgoing replies
- overwrite a reply before it is sent

-------------------------------------------------------------------------------

Error Handling
--------------
- Checksum error               -> message dropped, no reply published
- Reply message type mismatch  -> message dropped
- Message size mismatch        -> message dropped
- Timeout                      -> transaction aborted
- Errors are TERMINAL for the current transaction
- Recovery is always initiated by the master

-------------------------------------------------------------------------------

Slave-Initiated Data
--------------------
If the slave has data to send:
- if the data is small, it travels in the payload of the slave's reply
- otherwise the slave advertises it in the payload of its NEXT reply: the
  payload names the master request message type required to fetch it
- the master then explicitly requests that data in a following transaction

No spontaneous slave transmission is permitted.

===============================================================================
Synchronisation and version agreement
===============================================================================

Why this exists
---------------
Two conditions break the link and cannot be repaired by ordinary error handling:

 1. LOCKSTEP DESYNC. A reply arrives too late and lands in the receive window of
    the master's NEXT request. It is a well-formed frame of the expected type
    with a valid checksum - simply the answer to the wrong question. Without
    detection, the master accepts stale data silently and every exchange from
    then on is one request behind, with no error ever reported.

 2. VERSION DISAGREEMENT. Master and slave are flashed with different wire
    protocol versions. Both sides MUST be running the same version; there is no
    forward or backward compatibility. The link is point to point inside one
    enclosure, so requiring equal versions is a system requirement, not a
    limitation.

Both are resolved by the same mechanism: the master restarts the conversation
from a known baseline and both sides confirm their version.

Synced and unsynced
-------------------
The slave is in one of two states.

UNSYNCED   It serves no application traffic. It answers EVERY poll with
           WAIT_HELLO. It enters this state on reset, and on receiving a hello
           carrying a version it does not accept. It leaves it only by
           receiving an acceptable hello.

SYNCED     Normal operation per the responsibilities above.

The slave's refusal to serve while unsynced is what makes reset detectable at
all. Because the slave echoes the master's sequence number rather than keeping
a counter of its own, a freshly reset slave would otherwise answer just as
correctly as a synced one, and nothing would be observably wrong.

    INVARIANT: a reset slave SHALL NOT serve application traffic until it has
    received an acceptable hello. Relaxing this for convenience breaks reset
    detection silently, with no visible symptom.

The version handshake
---------------------
    master -> slave   M_MSG_HELLO, no payload, master version in header byte 2
    slave  -> master  S_MSG_HELLO, no payload, slave version in header byte 2

The handshake is transport-owned: the application on neither side sees it,
although its type values live in the framed-message range.

Sequence numbers do not apply to the handshake. They are meaningless at the
moment the handshake runs - that is what it exists to repair - so byte 2 carries
the version instead.

Ordering rules the slave SHALL observe:
- Answer the hello BEFORE reverting to unsynced on a version mismatch. The reply
  carries the slave's version, and it is the only way the master can tell a
  version mismatch from a dead slave.
- Become synced only when the reply is actually ready to serve, not on receipt
  of the hello. Flipping early opens a window where the master polls, is told
  READY, and reads nothing.

Master triggers
---------------
The master starts a handshake on any of:
- its own reset
- a sequence number mismatch
- no sign of life from the slave within the timeout
- WAIT_HELLO received in answer to a poll

The first three are evidence that coherence is lost. The fourth is the slave
telling the master directly, which is why a reset slave is detected within one
message rather than at the next sign-of-life timeout.

While a handshake is underway, further triggers are discarded.

Master behaviour during a handshake
-----------------------------------
- Application enqueue and dequeue are disabled.
- TX and RX queues are cleared. Anything queued carries sequence numbers that
  are about to become meaningless.
- The sequence counter is reset.
- Before accepting the slave's reply, the master satisfies itself that nothing
  stale remains in the pipe. Any in-flight bytes left from before the handshake
  must be consumed first.
- Application traffic resumes ONLY after a hello reply with a matching version.

    INVARIANT: the master SHALL NOT enable application traffic on any path that
    has not verified version agreement. Error and timeout paths leave it
    disabled.

Version mismatch
----------------
Both sides hold both versions once the handshake completes, so both reach the
same conclusion independently. Neither assumes the other noticed.

- The slave reverts to unsynced and answers WAIT_HELLO.
- The master leaves application traffic disabled and retries the handshake on
  its sign-of-life cadence.

This is a terminal state requiring human intervention: one side must be
reflashed. The periodic retry exists so that recovery is automatic the moment
that happens - no reboot of either side is needed.

Sign of life
------------
The master keeps one timestamp meaning "last sign of life from the slave, or
last test for it, whichever came later". It is refreshed by any valid slave
reply, and by the test itself when it expires - the self-refresh is deliberate
and is what paces the retry rather than letting it run continuously.

Error and timeout paths do NOT refresh it. A link that is failing must be
allowed to look like one.

It is used for this single purpose. It is not a liveness figure for display.

Frozen across all protocol versions
-----------------------------------
A version mismatch must still be diagnosable, so the fields needed to find,
verify and interpret the handshake cannot themselves be versioned:

- byte 0 is the message type
- byte 1 is the payload length
- the checksum is the XOR of all preceding bytes, stored last
- the type values of M_MSG_HELLO and S_MSG_HELLO
- the version occupies header byte 2 of both
- the value of WAIT_HELLO
- the 0x00-0x1F control byte range

Everything else - payload layouts, other message types, the meaning of the
reserved byte - may change between versions.

===============================================================================
Failure modes
===============================================================================

Slave reset
    Slave answers WAIT_HELLO to every poll. Master sees it on the next poll and
    starts a handshake. Recovery within one message cycle.

Slave dead or bus broken
    No reply at all. Master times out, sign of life expires, handshake is
    attempted and fails. Retried indefinitely on the sign-of-life cadence.

Version mismatch
    Handshake completes, versions differ. Application traffic stays disabled on
    the master, slave reverts to unsynced. Retried on the sign-of-life cadence.
    Clears automatically once one side is reflashed.

Lockstep desync
    Sequence mismatch detected by the master. Handshake restores the baseline.

Noisy line
    Stale or spurious bytes prevent the handshake from completing cleanly. The
    attempt is abandoned and retried. Persistent failure to complete is itself
    the diagnosis.

Master reset
    Handshake issued before any application traffic. The slave, if already
    synced, simply re-syncs.

===============================================================================
Global protocol invariants (master + slave)
===============================================================================

Strict lockstep on the wire
- At most one application-level request is in flight at any time.
- A new request SHALL NOT be sent until the previous one completed with a valid
  reply or a terminal error.

One request -> at most one reply
- The slave produces at most one reply per valid master request.
- Replies are never unsolicited.

Slave speaks only when asked
- The slave transmits only during a master-initiated read.

Protocol-level determinism
- For a given request type, the expected reply type and length are known in
  advance.

Recovery is the master's alone
- The slave may signal that it needs a handshake. It never starts one.

===============================================================================
Design Intent
===============================================================================

This protocol favours:
- determinism over throughput
- explicit control over implicit buffering
- simplicity over speculative optimisation

It is NOT intended to support:
- multiple outstanding transactions
- broadcast or multi-slave arbitration
- automatic retransmission of application-level data
- interoperation between differing protocol versions

===============================================================================
*/
