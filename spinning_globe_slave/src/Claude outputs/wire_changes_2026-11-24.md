# Wire protocol changes applied 24 Nov 2026

Non-test changes Claude wrote to disk, from the point the resync-reason test showed
`RR_SLAVE_REQUESTS_RESYNC` never firing. Test hooks are listed separately at the end.

**Master side: no functional changes.** Only diagnostic prints were added there.


## 1. Wire liveness supervision (slave)

Purpose: the slave had no way to detect or recover from its own I2C peripheral wedging.
The master can recover from a dead slave; the slave could not recover from a dead bus,
because every piece of wire state it holds is only updated by callbacks that have stopped.

`wireSlave_transport.h`

- `WIRE_ACTIVITY_TIMEOUT = 90000` ms. Deliberately well clear of the master's 30 s
  sign-of-life retry, so a merely absent master does not make the slave churn its own
  peripheral. **If the master's sign-of-life timeout changes, this must move with it.**
- `lastWireReinitTime` (loop task only)
- `superviseWire()` declaration

`wireSlave_transport.cpp`

- Constructor now stamps `lastWireActivityTime = millis()` so the activity clock starts at
  boot rather than at zero, and uses `I2C_SLAVE_ADDR` instead of the literal 9.
- `superviseWire()` added. Two guards (no activity for the timeout, and no re-init attempt
  within the timeout), then the clear-and-bump under `wireMux`, then `Wire.end()` /
  `Wire.begin()` with both callbacks re-attached. Returns true when it re-initialised.
- It deliberately does NOT stamp `lastWireActivityTime` — that would give the value a second
  writer and break rule 3. The second guard is what prevents a retry on every loop pass.
- It deliberately does NOT trigger on corrupt frames. Garbage proves the peripheral is
  receiving; a re-init cannot fix noise, wiring or callback latency, and would interrupt a
  line that is still passing bytes. Those faults belong in `E_stats_rx_checksum` (electrical)
  and `E_stats_rx_msgLength` (own callback latency / FIFO overrun).
- Concurrency rules block: rule 3 added for single-writer values; `slaveIsSynced` moved from
  rule 3 to rule 4, because `superviseWire()` in the loop task now writes it too, so it has
  two writers and every access goes through `wireMux`. Rule 4 records that second writer.

Call site: `WireSlaveMessages::loop()`, ahead of any early return.


## 2. Stale received message discarded unserved (slave)

Purpose: fixes the `SEQ exp=68 got=0` fault. The slave's loop task stalls for seconds during
WiFi and MQTT bring-up while the I2C task keeps accepting. The oldest message sat in the
single-slot `rxQueue`, every later one was dropped as `E_stats_rx_full`, and when the loop task
resumed it replied to the parked message — 68 exchanges after the master had given up on it.

`bridge_context.h`

- `W_stats_rx_stale` added to `I2C_wireSlaveCommStats`. Written by the loop task only.

`wireSlave_transport.h`

- `RX_STALE_TIMEOUT = 35` ms. Chosen to sit just under the master's give-up point:
  `MIN_CYCLE_PERIOD_MICROS` (10 ms) before polling starts, plus
  `MAX_WAIT_FOR_SLAVE_READY_MICROS` (30 ms) of polling, so the master abandons a message
  roughly 40 ms after sending it. **Started at 100 ms and was lowered to 35 ms**, because at
  100 ms the slave would still serve a message the master had already abandoned, and that
  reply lands one behind.
- `volatile uint32_t rxFilledTime` — I2C task writes, loop task reads (rule 3).

`wireSlave_transport.cpp`

- `pushIncomingWireMsg()` stamps `rxFilledTime = millis()` immediately before publishing the
  slot (`rxEmpty = false`).
- `popIncomingWireMsg()` discards anything older than `RX_STALE_TIMEOUT` before reading it:
  counts `W_stats_rx_stale`, clears the slot under `wireMux` only if `syncEpoch` is unchanged
  (so it never clears a slot a resync has already emptied), and returns false without a reply.
  The master then sees one more timeout, which it already handles, and the link recovers by
  itself as soon as the loop task is running normally again.
- Rule 3's heading now names both `lastWireActivityTime` and `rxFilledTime`.


## 3. Housekeeping

`bridge_context.h` — removed a stray `};` left inside the `W_stats_syncHandshake` comment,
a leftover from the missing-brace build failure earlier the same day. Comment text only.


## Test hooks to strip before shipping

| Flag | File | What it does |
| --- | --- | --- |
| `TEST_INJECT_SEQ_ERROR` | `wireSlave_transport.h` / `.cpp` | slave increments one reply's seq to provoke a desync |
| `TEST_LOG_RX_SEQ` | `wireSlave_messages.cpp` | logs received sequence numbers |
| `TEST_LOG_SEQ_MISMATCH` | `master_transport.h` / `.cpp` | logs exp / got / type / seqNum / synced / timeOuts |
| `TEST_LOG_TX_SEQ` | `master_transport.h` / `.cpp` | logs an outgoing frame whose seq disagrees with the expectation; skips `M_CTRL_MSG_RESYNC`, where byte 2 is the wire version rather than a sequence number |


## Still open

- The one-behind mismatch (`exp=30 got=29`) has not recurred since the threshold came down to
  35 ms, but it was intermittent before. Needs five or six slave-reset runs to call fixed.
- `W_stats_syncHandshake`, `W_stats_wireReinit` and `W_stats_rx_stale` exist but nothing
  reports them. Publishing them with the periodic quality score would confirm by evidence
  what is currently inferred — in particular that `RR_SLAVE_REQUESTS_RESYNC` now fires on a
  slave reset, early enough that its serial print is lost while the USB monitor reattaches.
- A master-side consecutive-timeout resync trigger was considered and **not** added. With the
  stale discard in place the master recovers on its own; the trigger would instead make it
  churn roughly 40 resyncs through a 6-second slave bring-up.
