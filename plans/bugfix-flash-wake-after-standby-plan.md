# Bugfix Plan: Flash build hangs on the second cycle — flash chip doesn't answer after waking from standby

**Bug:** BUG-005
**Status:** Draft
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
3. **Why the wake is lost (open).**
   - *Ruled out:* the wake delay (30 µs against tRES1 = 3 µs max), standby itself,
     and the SPI peripheral (the radio works on the same bus in cycle 2).
   - *Unexplained:* the same wake works in `setup()`; sending it twice in
     `sleep_node()` works; and in that double-wake build even the first wake passed
     its ID check.
   - *Leading suspect:* the fitted SD card. The flash build cuts its power
     (`SD_PWR` LOW, `src/leaf_node.cc:1132`) but still drives `SD_CS` HIGH (`:1141`).
     That can partly power the card through its input protection and leave it in an
     undefined state on the shared bus. Untested.

Items 1 and 2 are the bug this plan fixes. Item 3 is investigated in step 1 below,
but the fix doesn't depend on its answer.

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
- `flash_wakeup()` returns `bool`: send ABh, wait `FLASH_WAKEUP_DELAY_US`, then check
  the chip answers.
- The check must not use any SerialFlash call that waits without a limit. Poll
  `SerialFlash.ready()` (one status read per call) until a deadline. Only after it
  returns true is `busy` clear, so `SerialFlash.readID()` is then safe.
- Read the ID and accept it only if it is not all 0xFF and not all 0x00.
- Retry the whole wake up to `FLASH_WAKE_TRIES` (3) times.
- In `sleep_node()`, a failed wake sets a file-scope `flash_available = false` and
  `status |= STORAGE_WAKEUP_ERROR` (0x08, already defined, transient). It also sends
  "Flash wake failed" to the main node, as `flash_log_record()` already does for
  write errors (FR-010).
- The next cycle tries the wake again; the flag is reset on every successful wake.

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

**Step 5 — SD card on an unpowered slot (only if step 1 points at the card).**
- Stop driving `SD_CS` HIGH in the flash build; make it `INPUT`, no pull-up.
- MOSI and SCK still reach an unpowered card, so this may not be enough. If step 1
  implicates the card, the other options are (a) flash-build nodes ship without a
  card, written down as a constraint, or (b) a hardware change. That choice is
  yours, not this plan's — see Open questions.

**Why this scope.** The retry in step 2 alone would cover this one symptom. The
untimed waits in step 3 are the design gap that turns any flash fault into a dead
node (NFR-001), whatever the cause, so they are fixed here too. Root-causing the lost
wake (step 1) matters but must not block making the node robust.

## Regression risk

- **SD build.** All changes are inside `#if FLASH_LOG` blocks. Check: the SD build is
  the same size before and after (it was 64,856 B flash, 6,752 B RAM at `1b4514a`).
- **`flash_log_init()`** also calls `flash_wakeup()`; the new `bool` return must
  still give the same behaviour after a reset with the chip asleep. Its first
  `begin()` failing is expected and must not be treated as an error.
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
3. **Original reproduction, now passing.** The BUG-005 steps with the single wake:
   the node runs at least 60 cycles with STATE_5 set every cycle, and a reader
   download shows one record per cycle.
4. **Fault injection: wake fails.** Temporarily skip the wake command entirely (or hold
   the chip asleep). Expected: the node keeps sending every cycle with status 0x08
   set and an error message at the main node, and never hangs.
5. **Fault injection: write never finishes.** Temporarily put the chip to sleep just
   before `flash_file.write()`. Expected: 0x04 set, a LoRa report, no hang, and the
   next cycle's wake succeeds and logging resumes.
6. **Regression guard.** The native tests cover the pure helpers. The hang itself
   can only be caught on hardware, so verification steps 3–5 are the regression
   check; record their results in BUG-005.

## Open questions

1. If step 1 shows the SD card causes the lost wake, which do you want: ship flash
   nodes without a card (and record that as an IC), stop driving `SD_CS` and accept
   the risk, or change the hardware?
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
