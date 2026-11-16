# Bugfix Plan: Flash build hangs on the second cycle — flash chip doesn't answer after waking from standby

**Bug:** BUG-005
**Status:** Fixed (verified on the bench 2026-11-15)
**Created:** 2026-11-15

## Summary

In the flash build (`LOG_STORAGE_FLASH=1`), the node hangs on its second cycle. The
flash chip sometimes stays in deep power-down after `sleep_node()` wakes the MCU, and
the flash library then waits forever for a busy flag that never clears. This fix
checks that the chip really woke, retries the wake, and puts a time limit on every
wait for the chip. If the chip still won't answer, the node reports a storage error
and keeps sampling and sending. A diagnostic step first tests whether the fitted SD
card is what makes the wake fail.

## Root cause

Established on the bench and in the code (details and evidence in BUG-005):

1. **Why it hangs (confirmed).** After the wake in `sleep_node()`
   (`src/leaf_node.cc:1081`) the chip's JEDEC ID reads all 0xFF, so it is still in
   deep power-down. In that state the W25Q16JV ignores every command but ABh,
   including Read Status (datasheet Rev G, `docs/datasheets/W25Q16JV.txt`).
   MISO keeps the pull-up `setup()` gave it, so the silent chip reads as status
   0xFF, which means BUSY=1.
   - `flash_log_record()` writes, which sets SerialFlash's `busy`, then reads back.
     The read calls `SerialFlashChip::wait()`, which loops until BUSY clears and has
     no time limit (`.pio/libdeps/zeroUSB/SerialFlash/SerialFlashChip.cpp:51-78`).
   - So the node never reaches `sleep_node()` again.
2. **Why the firmware can't recover (confirmed).** Nothing checks that the wake
   worked, and nothing bounds a wait on the chip. So a single lost wake turns into a
   permanent hang rather than one missing record.
3. **Why the wake is lost (confirmed 2026-11-15: the fitted SD card).** Without the
   card the node ran 21 cycles normally; with it refitted it hung again. The exact
   electrical path is not measured. The analysis before that test:
   - *Ruled out:* the wake delay (30 µs against tRES1 = 3 µs max), standby itself,
     and the SPI peripheral (the radio works on the same bus in cycle 2).
   - *Unexplained:* the same wake works in `setup()`; sending it twice in
     `sleep_node()` works; and in that double-wake build even the first wake passed
     its ID check.
   - *Leading suspect:* the fitted SD card. The flash build cuts its power
     (`SD_PWR` LOW, `src/leaf_node.cc:1132`) but still drives `SD_CS` HIGH (`:1141`).
     That can partly power the card through its input protection and leave it in an
     undefined state on the shared bus. Untested.

Items 1 and 2 are the bug this plan fixes. Item 3 was settled by step 1 below; it
decides step 5.

## Related requirements

- **FR-002** — no reading after the first one is stored.
- **FR-003** — no reading after the second one is sent.
- **FR-015** — its intent is that a flash problem never stops LoRa sends. It names
  only "file full", so a dead or asleep chip isn't written down anywhere.
- **NFR-001** — a node that hangs after one cycle can't run unserviced for a year.
- **FR-010** — the fix reports the failure over LoRa (`LORA_ERROR_REPORT`), as
  FR-010 already requires for storage errors.

Gap worth closing: no requirement says the node must keep sampling and sending when
local storage stops responding (as opposed to being full). Consider
`/new-requirement` to widen FR-015, or add an FR for it.

## Fix approach

**Step 1 — Diagnose the lost wake (bench, no code to keep).** Use a single-wake
build (the committed code) and run at least 60 once-a-minute cycles.
- *Card removed:* if it never hangs, the SD card is the cause; go to step 5.
- *Still hangs without the card:* capture CS, SCK, MOSI and MISO on a logic analyzer
  during the failing wake (trigger on FLASH_CS falling after STATE_4). Record what
  you find in BUG-005.

Either way, steps 2–4 go ahead.

**Step 2 — Verified wake with retry** (`src/leaf_node.cc`, hardware layer).
- New `flash_wake_verified()`: send ABh with the existing `flash_wakeup()`, then check
  the chip answers. `flash_wakeup()` itself is unchanged, so `flash_log_init()`
  behaves as before.
- The check must not use any SerialFlash call that waits without a limit. First poll
  `SerialFlash.ready()` (one status read per call) until a deadline, which clears the
  library's `busy` flag left by an earlier timed-out write. `ready()` returns at once
  when `busy` is already clear. Then `SerialFlash.readID()` is safe.
- Accept the ID only if it is not all 0xFF and not all 0x00.
- Retry the whole wake up to `FLASH_WAKE_TRIES` (3) times.
- In `sleep_node()`, a failed wake sets a file-scope `flash_available = false` and
  `status |= STORAGE_WAKEUP_ERROR` (0x08, already defined, transient).
- The LoRa report ("Flash not answering", FR-010) is sent from `flash_log_record()`,
  inside the node's transmit slot. `sleep_node()` runs right after the wake, outside
  the slot.
- The next cycle tries the wake again; the flag is reset on every successful wake.
- A failed `flash_log_init()` also sets `flash_available = false`, so `flash_sleep()`
  no longer waits on a chip that never started.

**Step 3 — Time limit on every wait for the chip in the loop path.**
- In `flash_log_record()`, return early if `!flash_available`.
- After `flash_file.write()`, poll `SerialFlash.ready()` until a deadline of
  `FLASH_PROGRAM_TIMEOUT_MS` (10 ms; tPP max is 3 ms). On timeout: set
  `STORAGE_WRITE_ERROR`, set `flash_available = false`, skip the read-back, report
  over LoRa, and return.
- In `flash_sleep()`, replace the unbounded `SerialFlash.wait()` with the same
  bounded poll, and skip `SerialFlash.sleep()` when `!flash_available`. `sleep()`
  itself calls `wait()` whenever `busy` is set, so it must never run with a busy chip
  that isn't answering.

Effect: the node can't hang on a silent chip anywhere in `loop()`. The worst case is
one missing record, a storage-error status bit and a LoRa error report.

**Step 4 — Pure logic and tests** (IC-001 split, `src/leaf_node_logic.cc`).
- Add `flash_id_valid(const uint8_t *id)`: false for all 0xFF or all 0x00.
- Add `deadline_passed(start_ms, now_ms, timeout_ms)`: wrap-safe.
- Native tests for both, including `millis()` wrap-around. These are the parts that
  can be tested off the board.

**Step 5 — SD card in the flash build (step 1 confirmed the card; decided
2026-11-15).**
- New constraint IC-009: flash-build nodes ship with no SD card.
- In the flash build, leave `SD_CS` as `INPUT` with no pull-up instead of driving it
  HIGH, so a card fitted by mistake is fed less current. MOSI and SCK still reach it,
  so this lowers the risk but doesn't remove it; steps 2–3 keep the node running
  regardless.

**Step 6 — 32-byte slots so no record crosses a flash page (ADR-002; added
2026-11-15 after verification step 5 hung).**
- Found in step 5: `SerialFlashChip::write()` splits a write at each 256-byte page
  and calls its unbounded `wait()` before every page after the first. With 24-byte
  slots about one slot in eleven crosses a page, so a chip that stops answering
  mid-record still hangs the node inside `flash_file.write()`, before step 3's
  bounded wait can run.
- Store each record in a 32-byte slot: the 24-byte `data_message_t` unchanged, then
  8 reserved bytes written as `0x00`. The header slot is 32 bytes too.
  `FLASH_LOG_FORMAT_VERSION` goes to 2.
- Build-time checks: the record fits in a slot, and the slot size divides the 256-byte
  page. Boot-time check: the data file starts on a page boundary; if not, init fails
  (`STORAGE_INIT_ERROR`) rather than risk the hang.
- Logic layer: a helper that builds a slot from a record (copy, zero the rest), with
  native tests.
- Reader (`tools/reader`, FR-013): accept 32-byte slots and format version 2, decode
  the first 24 bytes of each slot and discard the reserved bytes; update its tests.
- Existing version-1 files are refused at boot ("different format"), so each flash
  node is downloaded and erased once.

**Why this scope.** The retry in step 2 alone would cover this one symptom. The
untimed waits in step 3 are the design gap that turns any flash fault into a dead
node (NFR-001), whatever the cause, so they are fixed here too. Root-causing the lost
wake (step 1) matters but must not block making the node robust.

## Regression risk

- **SD build.** All changes are inside `#if FLASH_LOG` blocks. Check: the SD build is
  the same size before and after (it was 64,856 B flash, 6,752 B RAM at `1b4514a`).
- **`flash_log_init()`** calls `flash_wakeup()`, which is unchanged. Its first
  `begin()` failing after a reset with the chip asleep is still expected.
- **`SD_CS`** changes only in the flash build; the SD build still drives it HIGH.
- **The reader path** (`reader_send_dump()`) runs from `setup()` with the chip awake;
  it isn't changed.
- **Status bits.** `STORAGE_WAKEUP_ERROR` and `STORAGE_WRITE_ERROR` already exist and
  are cleared each cycle by `clear_transient_status()`. No new bits.
- **Timing.** The bounded polls add at most `FLASH_PROGRAM_TIMEOUT_MS` per cycle, and
  only when the chip is misbehaving.
- **Existing tests.** The native suite (52 tests) covers the logic layer only, not
  `leaf_node.cc`. It must still pass.

## Verification

1. **Native.** `pio test -e native`: the new `flash_id_valid` and `deadline_passed`
   tests pass, along with the existing 52.
2. **Builds.** `pio run -e zeroUSB` passes in both configurations; SD build size is
   unchanged. `pio check` shows no new findings.
3. **Original reproduction, now passing.** The BUG-005 steps, card removed (IC-009):
   the node runs at least 60 cycles with STATE_5 set every cycle, and a reader
   download shows one record per cycle.
3a. **Card fitted by mistake.** Same build with the card in: the node must never
   hang. Any cycle whose wake fails sends status 0x08 and a "Flash not answering"
   report, and its record is missing from the download.
4. **Fault injection: wake fails.** Temporarily skip the wake command entirely (or hold
   the chip asleep). Expected: the node keeps sending every cycle with status 0x08
   set and an error message at the main node, and never hangs.
5. **Fault injection: write never finishes.** Temporarily put the chip to sleep just
   before `flash_file.write()`. Expected: 0x04 set, a LoRa report, no hang, and the
   next cycle's wake succeeds and logging resumes.
5a. **Slot format (step 6).** Erase the flash, run the normal build for a few cycles,
   and download with the updated reader: records decode, none skipped. Then repeat
   step 5 (fault injection on every third record) for at least 30 cycles, so several
   injected records fall where a 24-byte slot would have crossed a page. Expected:
   no hang. Also: `pytest tools/reader` passes.
6. **Regression guard.** The native tests cover the pure helpers. The hang itself
   can only be caught on hardware, so verification steps 3–5 are the regression
   check; record their results in BUG-005.

## Open questions

1. ~~How to handle the SD card if it causes the lost wake.~~ Decided 2026-11-15: ship
   flash nodes with no card (IC-009), and also leave `SD_CS` as an input.
2. Should FR-015 be widened (or a new FR added) to cover local storage that stops
   responding, not just a full file? See Related requirements.
3. Should the flash build stop putting the chip into deep power-down altogether, if
   step 1 can't find the cause? That would draw 10 µA typical (50 µA max) instead of
   1 µA (15 µA max) (datasheet Rev G, ICC1/ICC2), against NFR-001. This plan keeps
   deep power-down.

## Out of scope

- Making `flash_log_init()` in `setup()` time-limited as well. It runs once with the
  chip just woken, and a hang there still leaves the 10 s upload window intact. It
  could be added later.
- Patching or pinning SerialFlash (its unbounded `wait()`, unpinned version). That
  belongs in a separate `/plan-task`.
- The "Unexpected response type: error" seen in the boot-time time request on the
  bench. It's unrelated to flash.
- Reader improvement: report why the serial port can't be opened instead of
  retrying silently. Separate, small.

## Work Log

**2026-11-15 11:20** — /fix-bug: flash build hangs on the second wake cycle (bench
findings from tests 1–3, the double-wake test, and the datasheet).
Drafted from BUG-005's bench evidence. The hang mechanism and the missing
safeguards are confirmed; the reason the wake is lost is not. So the plan makes the
node unable to hang on a silent chip whatever the cause (verified wake with retry;
time-limited waits), and adds a bench step to test the fitted-SD-card suspect, with
the card-handling decision left as an open question.

**2026-11-15 12:40** — "Without the SD card it ran for 21 cycles. With the card, it
hangs (it has hung)."
Step 1 is done and identifies the fitted SD card as the cause of the lost wake.
Updated Root cause item 3. Step 5 now applies; how to handle the card is still Open
question 1 and needs the user's decision before implementation.

**2026-11-15 13:00** — "Yes, do those things" (add IC-009 and implement steps 2–5).
Added IC-009 (no SD card in flash-build nodes) and recorded the decision on Open
question 1. Revised step 2 while implementing: a new `flash_wake_verified()` instead
of changing `flash_wakeup()`'s return, so `flash_log_init()` is unaffected, and the
LoRa report moved into `flash_log_record()` so it is sent inside the node's slot.

**2026-11-15 16:15** — "Yes, do that. Keep the current record at 24 bytes, but in
ADR-002, pad it out to 32 and note those are reserved ... Update BUG-005 and then make
the change - you can just pad the bytes written. ... The reader will need updating,
too. It should discard the padded data."
Verification step 5 hung: SerialFlash waits without a limit between the two page
programs of a record that crosses a page. Recorded ADR-002 (32-byte slots, 8
reserved bytes) and added step 6 and verification step 5a. Padding was chosen over
splitting the write in the firmware because it also leaves room to grow the record;
growing it is a separate feature.

**2026-11-15 17:00** — "There are no other nodes that have this code. The pattern of
0x04 error codes is now correct (30+ samples have been recorded). No hang." Reader:
35 records, 24 written, 11 skipped.
Verification steps 5 and 5a pass: 11 injected faults out of 35 cycles match the 11
skipped slots exactly. Steps 3, 4, 5 and 5a now pass. Step 3a has no final result.
Implementation is complete pending the user's call on BUG-005's status.

**2026-11-15 17:20** — "step 3a Passed; Set BUG-005 to Fixed; ... I want to keep the
FLASH_ERASE_BUILD compile-time switch. Commit"
Every verification step has passed. The user set BUG-005 to Fixed, so this plan is
marked Fixed too. `FLASH_ERASE_BUILD` is kept as a bench switch at the user's request.
It isn't part of this plan's scope, and it stands in for UC-002's erase program
until that has a requirement.
