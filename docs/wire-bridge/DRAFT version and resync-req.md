Here's a focused summary for the new chat:

---

# Wire protocol — context for protocol versioning and seq-based desync detection

## Project

Point-to-point I²C lockstep messaging between an Arduino Nano (master) and an Arduino Nano ESP32 (slave/bridge). Aim: industry-grade robustness. C++ on both sides.

## Current wire frame

Fixed 4-byte header + payload + 1-byte checksum:

```
[0] msg_type
[1] payload_size
[2] seq_num          (8-bit, wraps 0..255)
[3] reserved         (currently 0x00, included in checksum)
[4..N] payload
[N+1] checksum       (XOR of all preceding bytes)
```

`wire_protocol.h` is shared between master and slave. `HEADER_SIZE` is a compile-time constant.

## Transport-layer validation order (in `copyInToRXqueueHead`)

1. RX queue full → drop, back to `MS_IDLE` (flow-control, not a wire issue)
2. Checksum → integrity gate before interpreting anything
3. Message type match
4. Sequence number match

Each mismatch increments its own stats counter (checksum, type, seq, timeout, queue-full).

## Error recovery

- Wire/protocol errors (timeout, checksum, type mismatch, seq mismatch) → `MS_POST_RX_ERROR_HOLDOFF` state → return to `MS_IDLE`
- Drain of `Wire` RX buffer happens once, at entry to `MS_WAIT_FOR_SLAVE_READY` (last moment before polling reads begin)
- Queue-full errors bypass the holdoff (no wire issue to recover from)

## Sequence number mechanism (already implemented)

- Master's `enqueueTx()` assigns the next seq from a static `msgSeqNum` counter, includes it in the checksum
- Expected reply seq is stored in the TX queue alongside msg type / size
- Slave echoes the same seq in its reply
- Master verifies on receive; mismatch → holdoff + stats increment

This catches the specific desync scenario "late reply from previous request lands during current request's receive window" — which type-only checking would miss when consecutive requests have the same type.

## Slave-initiated messages

Master polls 7× per 1024 ms (every 128 ms) between status messages. Each poll is an opportunity for the slave to signal "I have something." Short payloads (≤3 bytes) piggyback on the ack reply. Distinguished from "no event" by a status byte in the ack, and the piggybacked payload is checksummed and seq-validated like main-stream messages.

## Open topics for the new chat

**1. Protocol versioning**

Two candidate designs:

- **A: Put version in the reserved byte** (`OFFSET_VERSION = 3`), keep seq as full 8-bit. Cleanest, each field one purpose, uses the reserved byte for what reserved bytes are typically for.
- **B: Split seq byte** into top nibble = version, bottom nibble = seq (wraps 0..15). Keeps reserved byte truly reserved for future use, but conflates two unrelated concepts and reduces seq margin.

Leaning toward A but not committed.

Behavior on version mismatch: to be designed. Options include hard reject with error counter, log-and-continue, or trigger a resync sequence.

**2. Resync mechanism**

After N consecutive seq mismatches, master should send a special control frame that resets both sides' sequence counters. Currently no recovery from persistent desync — protocol just keeps rejecting messages until something reboots.

Needs design:
- Threshold N for triggering resync
- Frame format for the resync control message (must be distinguishable from a normal frame even when seqs are out of sync)
- Slave-side handling: reset its expected-seq counter, ack the resync
- Interaction with the sequence field width (relevant if we go with option B above)

## Constraints / preferences

- AVR Nano on master side — RAM is tight, code should stay compact
- Explicit stats counters for every error class (observability is a priority)
- One-purpose-per-field over bit-packing when a whole byte is available
- Prefer boring, readable code over clever code
- Transport layer owns integrity checks; application layer only sees validated messages

---

That's the essential context. The new chat can dive straight into designing the version-check behavior and the resync frame/state machine.