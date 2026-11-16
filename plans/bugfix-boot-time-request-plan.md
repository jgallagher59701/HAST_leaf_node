# Bugfix Plan: Boot-time time request silently dropped by the main node as a duplicate

**Bug:** BUG-006
**Status:** Draft
**Created:** 2026-11-15

## Summary

After a reboot, the leaf's first LoRa message always has RadioHead header ID 1. If
the main node's last accepted message from this leaf was also ID 1, it drops the
new one as a duplicate without replying. This fix retries the boot-time time
request once when no reply comes back. The retry carries ID 2, which can't be a
duplicate.

## Root cause

See BUG-006 in `docs/bugs/BUG-LOG.md` for the full trace. In short:

- `RHReliableDatagram::sendtoWait()` uses `++_lastSequenceNumber`, which starts at
  0 on every boot. So the `setup()` time request (`src/leaf_node.cc:1391-1393`)
  always has ID 1.
- The main node's `recvfromAck()` drops any message whose ID equals
  `_seenIds[from]` (`RH_ENABLE_EXPLICIT_RETRY_DEDUP` is hard-coded to 0 in
  RadioHead 1.120's header). It doesn't reply, log the drop, or ACK, because the
  request is a broadcast.
- This happens when the leaf restarts before sending anything from `loop()`, so
  that the last ID the main node saw was the previous boot's 1.
- Only the first message after a boot can collide. Once one message is accepted,
  `_seenIds[leaf]` holds that ID and the next message carries ID + 1.

Still open: the user hasn't yet confirmed the main-node-log signature (`Current
time:` with no `Received length:`) for a failed boot. Verification step 1 below
does that, before any code changes.

## Related requirements

- FR-005: the leaf should set its clock from the main node. At boot it doesn't,
  after a quick restart.
- UC-001 step 6: the time request/response exchange.
- FR-003 / NFR-005: not violated, but this is a delivery failure that the
  reliable-datagram layer itself causes and never reports.
- The requirements don't say whether the boot-time sync must succeed on the first
  attempt or how long boot may take. This plan assumes one extra 5 s wait at boot
  is acceptable. Boot isn't inside a FR-011/FR-012 transmit slot. Confirm during
  review.

## Fix approach

**Leaf-side, narrow: retry the boot-time time request once on no reply.**

1. Add an Arduino-free helper to the logic layer (`include/leaf_node_logic.h`,
   `src/leaf_node_logic.cc`) that runs an exchange up to `max_attempts` times and
   stops at the first success. For example:
   ```cpp
   /// Run exchange() up to max_attempts times, stopping at the first success.
   /// Returns the 1-based attempt that succeeded, or 0 if every attempt failed.
   uint8_t attempt_exchange(bool (*exchange)(void *ctx), void *ctx, uint8_t max_attempts);
   ```
   A function pointer plus a context pointer, so no allocation and no
   `std::function` (IC-001, CLAUDE.md). (FR-005, IC-001)
2. In `setup()`, move the current send/receive/parse block into a static
   `boot_time_exchange()` adapter that returns true on a parsed `time_response`.
   Call it through `attempt_exchange(..., BOOT_TIME_REQUEST_ATTEMPTS)` with
   `BOOT_TIME_REQUEST_ATTEMPTS` set to 2 (an `#ifndef`-guarded define next to
   `TIME_REQUEST_SAMPLE_PERIOD`). (FR-005)
3. Clear `RFM95_NO_REPLY` when a later attempt succeeds. Otherwise the boot status
   byte reports a failure that recovered. Print one diagnostic line on each failed
   attempt, e.g. `Time request attempt 1: no reply (retrying)`. The current
   `Unexpected response type: error` line then appears only when every attempt
   fails, and it should be reworded to say "no reply". (FR-005)
4. Leave the in-loop time request (`src/leaf_node.cc:1500-1530`) unchanged. It
   can't hit this bug (its ID is always ≥ 2), and its time is capped by the slot
   budget (`TIME_REQUEST_BUDGET_MS`, FR-011).

**Why two attempts are enough:** the main node remembers one ID per sender, so at
most one of IDs 1 and 2 can collide. The rare reverse case (a freshly booted leaf
dropping a main-node reply with ID 0) is also covered. The retry gets a new reply
with a different ID.

**Why not a broader fix (out of scope for this plan):**
- *Turn on `RH_ENABLE_EXPLICIT_RETRY_DEDUP` on the main node.* RadioHead added this
  for exactly this case: a sender that reboots and reuses IDs. But the header
  `#define`s it to 0 unconditionally, so a `-D` flag can't override it. Turning it on
  means forking or patching RadioHead in `HAST_lora_main`. That would be the real
  protocol fix, and it would also protect any future first-after-boot data message.
  It belongs in the main-node repo, as its own TASK or BUG there.
- *Seed the leaf's starting sequence number.* `_lastSequenceNumber` is private and
  has no setter, and `sendtoWait()` isn't virtual. This also needs a library patch.
- *Send a throwaway message first.* It costs airtime and battery on every boot to
  avoid a 5 s wait that happens only sometimes.

## Regression risk

- **Boot time** grows by about 5 s (`WAIT_AVAILABLE`) plus one send, and only when
  the first attempt fails, including when the main node is really unreachable.
  Boot is followed by a 10 s `BOOT_SAFETY_DELAY` / `READER_DETECT_WINDOW`, which is
  computed from `tries` and not from elapsed time, so the windows don't shrink.
  The upload/reader window (FR-014) is unaffected.
- **Status byte:** clearing `RFM95_NO_REPLY` after a recovered retry changes what
  the first data message reports. That's the intent, but it means a recovered boot
  failure won't show up in `status`. The serial diagnostic line is the only record.
- **BUG-001 interaction:** once BUG-001 makes these sends unicast, the main node
  will ACK the duplicate (re-ack) and still drop it, so `sendtoWait()` returns true
  and the receive still times out. The retry still works. The fixes don't conflict.
- **Existing tests:** no native test covers the boot time request. Logic-layer
  tests in `test/test_native_leaf_node_logic/` must still pass.

## Verification

1. **Confirm the root cause before coding** (reproduction steps from BUG-006):
   reset the leaf right after a successful boot time sync, before the first
   `loop()` data message. Confirm that the leaf prints `Unexpected response type:
   error` and that the main node logs `Current time:` with no `Received length:`.
   If the main node *does* log `Received length:` / `Time request:` for the failed
   attempt, the cause is something else. Stop and revisit BUG-006.
2. **Native regression test** (`test/test_native_leaf_node_logic/`): a fake
   exchange that fails on the first call and succeeds on the second (the duplicate
   case).
   - `attempt_exchange(fake, ctx, 2)` returns 2.
   - With `max_attempts = 1` (the current behavior) it returns 0, which shows the
     test fails without the retry.
   - Also cover: success on the first try returns 1 and doesn't call the fake
     again; always-fail returns 0 after exactly `max_attempts` calls;
     `max_attempts = 0` returns 0 without calling the fake.
   - `pio test -e native` passes.
3. **On hardware:** repeat step 1 with the fix flashed. The leaf prints
   `Time request attempt 1: no reply (retrying)` and then "Updated Date, Time from
   main node". The main node shows one dropped request followed by a received
   `Time request:` with ID 2.
4. **Normal boot:** a leaf that sent data before its reset syncs on the first
   attempt and prints no retry line.
5. **Main node off:** both attempts fail, the leaf prints the "no reply" line, sets
   `RFM95_NO_REPLY`, finishes boot about 5 s later than before, and enters `loop()`
   normally.
6. `pio run -e zeroUSB` (and the flash-build env) compile warning-clean, and
   `pio check` stays clean.

## Out of scope

- The main-node or RadioHead fix (`RH_ENABLE_EXPLICIT_RETRY_DEDUP`, or a patched
  `recvfromAck()`) in `HAST_lora_main`. Recommended as a follow-up there.
- Making the main node log dropped duplicates. Today a silent drop is
  indistinguishable from radio noise in its log. That's a main-node change.
- BUG-001 (broadcast vs. unicast addressing). It has its own plan.
- Retrying the in-loop time request. It isn't affected and is bound by the slot
  budget.

## Work Log

**2026-11-15 20:18** — "/fix-bug When the leaf node boots, it sends a time request
message to the main node. many times (most, but I have no data), the message
resultsin ghte leaf node reporting: Unexpected response type: error. ..." (then
"The tree is clean")
Traced the failure to RadioHead's duplicate filter on the main node. Every leaf
boot reuses ID 1 for its first message, and the main node drops it when the
previous boot ended before the leaf sent anything else. I chose a leaf-side
single retry: two consecutive IDs can't both collide with one remembered ID.
The proper protocol fix needs a RadioHead patch in `HAST_lora_main`, so it's out
of scope. Verification step 1 checks the main-node-log signature before any code
is written.
