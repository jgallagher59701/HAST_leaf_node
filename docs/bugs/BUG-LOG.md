<!-- CONTRACT: deviations from intended behavior, tracked from report through root
     cause to fix. Not a duplicate of docs/requirements/ — a bug means something
     already documented (or implicitly assumed) isn't holding true in practice.
     Delete the BUG-EXAMPLE section once you've seen the shape. -->

# Bug Log

Convention: `BUG-###`, sequential, never renumbered. Status: `Open` → `Investigating`
→ `Fix Planned` → `Fixed` → (or `Won't Fix` / `Duplicate of BUG-0XX`). **Only the user
sets a bug to `Fixed`** — that's a claim about verified deployed behavior, not
something to self-report from having written a fix plan.

---

## BUG-001 — LoRa data/time messages sent as unacknowledged broadcasts instead of to the main node

**Severity:** Medium
**Status:** Fix Planned
**Reported:** 2026-09-19
**Related requirements:** FR-003 (violates the "reliable (acknowledged) datagram" part)
**Fix plan:** `plans/bugfix-lora-broadcast-address-plan.md`

**Reproduction steps:**
1. In `src/leaf_node.cc`, note `MAIN_NODE_ADDRESS` is defined as `0` (the main node's
   address), but every call to `send_message()` — the initial and periodic time
   requests, and the per-sample data message — passes `RH_BROADCAST_ADDRESS` as the
   destination instead.
2. In the vendored RadioHead library
   (`.pio/libdeps/zeroUSB/RadioHead/RHReliableDatagram.cpp:75-77`),
   `RHReliableDatagram::sendtoWait()` sends once and returns `true` unconditionally
   whenever `address == RH_BROADCAST_ADDRESS`, skipping the acknowledgment wait and
   retry loop entirely (`// Never wait for ACKS to broadcasts`).
3. Because of this, no LoRa transmission from the leaf node — whether or not it was
   actually received by the main node — will ever cause `sendtoWait()` to return
   `false`, so `send_message()` never sets `status |= RFM95_SEND_ERROR` for these
   sends, and `rf95_manager.setRetries(2)` has no effect on them.

**Expected behavior:** Per FR-003, the leaf node's readings should be delivered to
the main node using a reliable, acknowledged datagram — addressed to
`MAIN_NODE_ADDRESS`, retried on a missing ACK, with a detectable failure status when
delivery ultimately fails.

**Actual behavior:** Readings and time requests are sent as LoRa broadcasts: the
transmission is attempted exactly once, with no ACK wait and no retry, and the leaf
node has no way to detect a dropped transmission via `status`.

**Root cause:** `send_message()` (`src/leaf_node.cc:452-467`) and its callers in
`setup()` and `loop()` pass `RH_BROADCAST_ADDRESS` as the destination for both the
time-request and data-message sends, instead of the already-known `MAIN_NODE_ADDRESS`
constant. `RHReliableDatagram::sendtoWait()` explicitly special-cases broadcast
addresses to skip acknowledgment and retry (see reproduction step 2) — this is
documented, intentional RadioHead library behavior, not a library bug. The extra
`if (to == RH_BROADCAST_ADDRESS) { rf95_manager.waitPacketSent(...) }` block in
`send_message()` only waits for the packet to leave the radio, which is not the same
as confirming it was received. Confirmed via
`git log -S RH_BROADCAST_ADDRESS -- src/leaf_node.cc` that broadcast addressing has
been present since the initial commit — long-standing design, not a recent
regression. Full investigation: `docs/deep-dives/leaf-node-cc.md`.

---

## BUG-002 — `parse_join_response` checks for the wrong `MessageType`

**Severity:** Low
**Status:** Fixed
**Reported:** 2026-09-19
**Related requirements:** None found. No `FR`/`NFR`/`UC`/`IC` documents a join/handshake
process at all — the entire `SUPPORT_JOIN` feature (join request/response messages,
node registration by EUI) exists in `lib/soil_sensor_common` with no requirement ever
having been written for it, in either direction (not documented as planned, not
documented as deprecated).

**Reproduction steps:**
1. In `lib/soil_sensor_common/messages.cc:150-160`, `parse_join_response` is defined
   to unpack a `join_response_t` message.
2. Its guard on line 151 reads `if (data->type != join_request) return false;` — it
   checks the message against `join_request`, not `join_response`.
3. Call `parse_join_response()` with a `join_response_t` whose `type` field is
   correctly set to `join_response` (as `build_join_response()`, messages.cc:143-147,
   sets it): the guard's condition (`join_response != join_request`) is true, so the
   function returns `false` and refuses to parse a validly-typed join response.
   Conversely, a buffer mistakenly holding a `join_request_t` (type `join_request`)
   would pass this check and be misparsed as a join response.
4. This code path is currently unreachable in both `HAST_leaf_node` and
   `HAST_lora_main`: `messages.h:18` does `#undef SUPPORT_JOIN` unconditionally, and
   neither repo's `platformio.ini` redefines it, so none of the `#ifdef SUPPORT_JOIN`
   code compiles into either firmware today. It does, however, block
   `HAST_lora_main/test/native/test_messages/join_messages_test.cc` from compiling
   whenever that guard is lifted, since that test exercises the join API.

**Expected behavior:** `parse_join_response` should validate that the message it's
given is actually a `join_response_t` by checking `data->type != join_response`, and
return `true`/populate its out-parameters only for a correctly-typed join response.

**Actual behavior:** It checks against `join_request` instead, so it rejects valid
join responses and would silently accept a mistyped buffer holding a join request.

**Root cause:** Copy-paste from a sibling parse function (e.g. `parse_join_request`
or `parse_time_request`, which correctly check their own type) without updating the
enum value being compared against. Confirmed by direct code inspection
(`lib/soil_sensor_common/messages.cc:150-160`); no further investigation needed — this
is a narrow, single-line defect, not a subsystem-level issue. Full context on the
surrounding library: `docs/deep-dives/soil-sensor-common.md`.

**Fix plan:** `plans/bugfix-join-response-type-check-plan.md`

**Work Log**

**2026-10-11** — "BUG-002. But note that I made the one-line file on messages.cc line 151. You need to do the verification/tests part."
User applied the root-cause fix directly (`messages.cc:151`,
`data->type != join_request` -> `data->type != join_response`). Verification
needed real test coverage, not just inspection, which required fixing a second,
related issue: `messages.h:18`'s unconditional `#undef SUPPORT_JOIN` blocked
*any* way of enabling the join code, by build flag or local `#define` - the
same class of authoring slip as this bug itself. Confirmed with the user before
expanding scope to cover it; removed the line (default-undefined is already
correct) and added `-D SUPPORT_JOIN` to `HAST_leaf_node`'s `[env:native]` only
(not the shipped board environments) plus a new native test suite,
`test/test_native_messages_join/`, covering the exact reproduction-step-3
scenario plus a null-out-param case and a `parse_join_request` control case.
`pio test -e native` passes 29/29; `pio run -e zeroUSB`/`-e debugZeroUSB` and
`pio check -e zeroUSB` all stay clean. Incidentally surfaced 12 pre-existing
`-Wformat` warnings in `messages.cc`/`data_packet.cc` (first time that code has
ever compiled for the native host) - left alone, out of scope, flagged for a
possible future `TASK-###`. Status stays `Fix Planned`, not `Fixed` - only the
user confirms that.

---

## BUG-003 — SD card init failure is never reported to the main node over LoRa

**Severity:** Low
**Status:** Fix Planned
**Reported:** 2026-09-24
**Fix plan:** `plans/bugfix-sd-init-error-report-plan.md`
**Related requirements:** FR-010 ("Leaf node reports hardware/SD-card errors to the
main node over LoRa when they occur", status `Proposed`) — an SD init failure is
exactly this kind of hardware error, yet no dedicated LoRa report is ever sent for it.

**Reproduction steps:**
1. Cause `sd.begin(SD_CS)` to fail in `setup()` (e.g. disconnect/remove the SD card
   before power-on) — `src/leaf_node.cc:789-793` then runs `blink(STATUS_LED,
   SD_BEGIN_FAIL, ERROR_TIMES)` and sets `status |= SD_CARD_INIT_ERROR` (`0x20`).
2. Let the node continue running normally through `loop()`.
3. Observe the main node's radio traffic from this leaf node over several cycles.

**Expected behavior:** Per FR-010, a hardware/SD-card error like this should produce
a dedicated LoRa error-report message to the main node (via
`report_error_to_main_node()`).

**Actual behavior:** No dedicated error-report message is ever sent. The `0x20` bit
does show up in the main node's regular periodic data message (`build_data_message()`
→ `send_message()` in `loop()`, unconditional every cycle), but that's the ordinary
telemetry channel, not FR-010's error-report path — confirmed via hardware testing by
the user (2026-09-24): status byte arrives correctly, but the message
`report_error_to_main_node()` would send never shows up.

**Root cause:** `log_data()` (`src/leaf_node.cc:384-419`), called once per `loop()`
iteration, returns immediately at line 386-388 whenever `status & SD_CARD_INIT_ERROR`
is set — before ever reaching the `SD_FILE_ENTRY_WRITE_ERROR` branch (lines 406-414)
that calls `report_error_to_main_node()`. That branch is therefore only reachable for
a *write* failure on a card that initialized successfully (e.g. card removed
mid-run, card full) — never for the init failure itself, which is set once in
`setup()` at line 793.
Moving the report call to the SD-init-failure site itself isn't a drop-in fix: at
that point in `setup()` (line 789-793), `rf95_manager.init()` hasn't run yet — LoRa
init happens later, at line 808 — so the radio isn't up yet and
`report_error_to_main_node()` would call `sendtoWait()` on an uninitialized radio
manager. There's no existing point in `setup()`, before this bug, where both "SD
failed" and "LoRa is up" are simultaneously known.

---

## BUG-004 — Boot diagnostics after `USBDevice.detach()` are silently suppressed when `SERIAL_DIAG=1`

**Severity:** High
**Status:** Fixed
**Reported:** 2026-10-25
**Fix plan:** `plans/bugfix-serial-debug-after-usb-detach-plan.md`
**Related requirements:** FR-008 ("Leaf node supports a debug mode that can route
diagnostics over USB serial or over LoRa", status `Superseded by FR-009`) — this is
the exact USB-serial diagnostics mechanism (`SERIAL_DIAG` / the `IO()` macro in
`include/debug.h`) FR-008 describes. No requirement documents what should happen to
that mechanism once `USBDevice.detach()` runs, in either direction.

**Reproduction steps:**
1. Build `env:zeroUSB` (or `env:debugZeroUSB`) with the default
   `-D STANDBY_MODE=1` and `-D SERIAL_DIAG=1` (override the common
   `SERIAL_DIAG=0` flag in `platformio.ini`/`[common_env_data]`) to enable
   setup()-time USB serial diagnostics.
2. Flash the board and open a serial monitor during boot.
3. Observe `setup()` running in `src/leaf_node.cc`: diagnostics up through the LoRa
   init block (through line 915, "Initializing LORA... Done.") print normally.
4. At `src/leaf_node.cc:931`, `USBDevice.detach()` runs (guarded only by
   `#if STANDBY_MODE`, which is on by default) and the serial port goes away.
5. Immediately after, `setup()` sends the time request and still runs `IO()`-wrapped
   `Serial` calls at `src/leaf_node.cc:954-955` (unexpected time-response branch) and
   `:961` (`"Setup complete."`) — these compile in whenever `SERIAL_DIAG=1`,
   regardless of whether USB was just detached.

**Expected behavior:** When `SERIAL_DIAG=1`, all setup()-time diagnostic output
should reach the serial monitor, per FR-008's intent of routing diagnostics over USB
serial during debug mode.

**Actual behavior:** Diagnostics for the time-request/response exchange and the
final "Setup complete." message are silently dropped — the lines after
`USBDevice.detach()` write to a USB serial peripheral that's already been detached,
with no visible crash or hang on the board; they just vanish. This defeats the
specific purpose of turning `SERIAL_DIAG` on.

**Root cause:** `src/leaf_node.cc:926` guards `USBDevice.detach()` with `#if
STANDBY_MODE` only — the inline comment on that same line, `// !SERIAL_DIAG jhrg
6/17/23`, indicates the original intent was for the detach to also be skipped when
`SERIAL_DIAG` is on, but the actual preprocessor condition was never updated to say
`#if STANDBY_MODE && !SERIAL_DIAG`. Both shipped environments
(`env:zeroUSB`, `env:debugZeroUSB` in `platformio.ini`) default to `STANDBY_MODE=1`,
and `SERIAL_DIAG` is the flag developers flip to `1` specifically to get boot
diagnostics — so the one time a developer turns diagnostics on is exactly the time
`USBDevice.detach()` still fires and cuts them off mid-`setup()`. Confirmed by direct
inspection of `src/leaf_node.cc:926-961` and `include/debug.h`'s `IO()` macro
(compiles to a real `Serial` call whenever `SERIAL_DIAG` is non-zero, with no
awareness of USB attach state). This is a narrow, localized defect — no deep-dive
needed.

**Work Log**

**2026-10-25 00:00** — "During startup, when SERIAL_DEBUG is on, the call to
USBDevice.detach() turns off the serial port. However there is code that follows the
detach() call that uses the serial port when SERIAL_DEBUG is true."
Traced the report (user's "SERIAL_DEBUG" is actually `SERIAL_DIAG`) to
`src/leaf_node.cc:926`: `USBDevice.detach()` is guarded only by `#if STANDBY_MODE`,
while a stale trailing comment (`// !SERIAL_DIAG jhrg 6/17/23`) shows the condition
was originally meant to also exclude `SERIAL_DIAG`. Confirmed via code inspection
(no deep-dive needed — single, localized defect) that `IO()`-wrapped `Serial` calls
at lines 954-955 and 961 still compile in under `SERIAL_DIAG=1` and run after the
detach. User confirmed severity (High) and the observed symptom (some boot
diagnostics silently suppressed, no crash/hang) before logging. Related requirement:
FR-008 (superseded by FR-009 but still the live mechanism this bug affects). Wrote
fix plan to `plans/bugfix-serial-debug-after-usb-detach-plan.md`; status set to
`Fix Planned`.

**2026-10-25 18:10** — "Fixed and Committed. Please update tests for this if needed.
I don't think any tests will need to be changed since the edits are all in setup().
Also evaluate requirements, use cases, etc., in case this fix affect those (unlikely)."
User implemented the fix themselves (commit `159f84f`), taking a different approach
than the plan's draft: instead of adding a `SERIAL_DIAG`-aware macro, they reordered
`setup()` so `BOOT_SAFETY_DELAY`'s yield and the `#if STANDBY_MODE` `USBDevice.detach()`
block now run last, after all `IO(Serial...)` diagnostic calls (including a new one
printing the RTC date/time once updated from the main node) — detach is still
unconditional on `STANDBY_MODE` alone, it just now happens after diagnostics instead
of before them. Updated the plan's Regression risk/Verification/Out-of-scope sections
to match what was actually implemented (they still described the abandoned macro
approach). Confirmed no test changes needed: `pio test -e native` (29/29 pass,
unaffected — `leaf_node.cc` is excluded from `env:native`), `pio run`/`pio check` on
`zeroUSB`/`debugZeroUSB` clean under both `SERIAL_DIAG=0` (shipped default) and a
temporary `SERIAL_DIAG=1` override. Checked requirements/constraints docs: no FR/NFR/
UC/IC references `STANDBY_MODE` or `SERIAL_DIAG`, so none are affected; FR-008
(superseded) remains the only related requirement, and this fix only brings the code
closer to FR-008's original intent. Hardware verification (confirming the serial
monitor actually shows output end-to-end) is still open — noted in the plan as not
yet done. Status stays `Fix Planned`, not `Fixed` — only the user confirms that.

**2026-10-25 18:20** — "hardware verification complete - it works"
User confirmed on real hardware that `setup()`-time diagnostics (time-request/
response branch, "Setup complete.") now print over USB serial under `SERIAL_DIAG=1`
before `USBDevice.detach()` runs. Status set to `Fixed` per the user's confirmation;
plan's Verification section item 5 (hardware check) marked done.

---

## BUG-005 — Flash build hangs on the second cycle: flash chip doesn't answer after waking from standby

**Severity:** Critical
**Status:** Fixed
**Reported:** 2026-11-15
**Fix plan:** `plans/bugfix-flash-wake-after-standby-plan.md`
**Related requirements:** FR-002 (no reading after the first is stored), FR-003 (no
reading after the second is sent), FR-015 (its intent: a flash problem must not stop
LoRa sends), NFR-001 (a node that hangs after one cycle can't run unserviced).
Introduced by the flash-storage implementation (commit `1b4514a`, ADR-001); the SD
build is not affected.

**Reproduction steps:**
1. Build `env:zeroUSB` with `LOG_STORAGE_FLASH=1`, `DEBUG_LOG=0`,
   `STANDBY_MODE=1` and `SAMPLE_ONCE_PER_MINUTE=1`; node 12 on the bench, SD card
   fitted.
2. Flash the board and let it boot. Cycle 1 sends, logs to flash, and sleeps.
3. At the next `SAMPLE_SECOND` the node wakes and sends its second data message.
4. Watch the STATE pins: cycle 2 sets STATE_1, STATE_2 and STATE_4, never STATE_5.
   No further messages arrive at the main node.

**Expected behavior:** The node logs each reading to flash (FR-002), sends it
(FR-003) and goes back to sleep every cycle. If the flash ever fails, the node keeps
sending and reports the failure in its status byte (FR-010, FR-015).

**Actual behavior:** On cycle 2 the node never returns from `flash_log_record()`
and never sleeps again. Sampling and LoRa sends stop until the node is reset.

**Root cause:** Partly established. *Confirmed on the bench (2026-11-15):*
- The hang is in the read-back in `flash_log_record()`
  (`src/leaf_node.cc:660`): a STATE pin set after `flash_file.write()` goes high.
- After `flash_wakeup()` in `sleep_node()` (`src/leaf_node.cc:1081`) the chip's
  JEDEC ID reads all 0xFF, so the chip is still in deep power-down. In that mode the
  W25Q16JV ignores every command except Release Power-down (ABh), including Read
  Status (datasheet Rev G, Power-down section).
- MISO (pin 22) keeps the pull-up `setup()` gives it, so a silent chip reads 0xFF.
  SerialFlash takes that as BUSY=1, and its busy-wait (`SerialFlashChip::wait()`)
  has no time limit, so it never returns.
- Without deep power-down (`flash_sleep()` removed) the loop runs normally; the SD
  build runs normally.
- The same wake command works in `setup()`: after a reset with the chip asleep, the
  first `SerialFlash.begin()` fails and the one after `flash_wakeup()` succeeds.
- Sending the wake twice in `sleep_node()` makes the loop work. In that build the ID
  check after the *first* wake also passes, which is not explained.

*Ruled out:* the wake delay (code waits 30 µs; tRES1 is 3 µs max). Standby itself,
and SPI in general (the radio works on cycle 2). The first-transaction-after-
`SPI.begin()` idea (every `beginTransaction()` in this core resets the SERCOM, so no
transaction is special).

*Confirmed 2026-11-15 (see work log):* the fitted SD card makes the wake fail. With
the card removed the node ran 21 cycles normally; with it refitted, it hung again.
The original note on the suspect follows. The flash build cuts its power (`SD_PWR` LOW, `src/leaf_node.cc:1132`) but
still drives `SD_CS` HIGH (`:1141`), which can partly power the card through its
input protection and leave it in an undefined state on the shared SPI bus. Not yet
tested by removing the card. A logic-analyzer capture of the failing wake would
settle it.

*Found 2026-11-15 in fault test 2 (see work log):* a second unbounded wait.
`SerialFlashChip::write()` splits any write that crosses a 256-byte page into one
program per page and calls `wait()` before each page after the first. With 24-byte
slots about one in eleven crosses a page, so a chip that stops answering mid-record
hangs the node inside `flash_file.write()`. Fixed by 32-byte slots (ADR-002, plan
step 6).

**Work Log**

**2026-11-15 11:20** — /fix-bug: flash build hangs on the second wake cycle (bench
findings from tests 1–3, the double-wake test, and the datasheet).
Logged from the bench session. The hang mechanism is confirmed: a chip still in deep
power-down, a pulled-up MISO reading as permanently busy, and an untimed library
busy-wait. Why the wake is lost is not confirmed, so the plan fixes the hang
whatever the cause (verify the wake and retry; never wait on the chip without a time
limit). It also stops driving `SD_CS` into an unpowered card, and keeps the card test
as a diagnostic step. User set severity Critical, confirmed an SD card is fitted, and
chose FR-002, FR-003, FR-015 and NFR-001 as related requirements.

**2026-11-15 12:10** — "without the SD card, the code as committed works - it sends
one sample per minute. I downloaded the data and the flash was used correctly. I will
put the SD card back in and restart the node."
Plan step 1 result: with the card removed, the single-wake build (`92bd766`) runs
normally, and the reader download shows the records written correctly. That points
strongly at the fitted, unpowered SD card as what makes the wake fail. It isn't
confirmed until the hang comes back with the card refitted (the user's next run).
Number of cycles run without the card: 21.

**2026-11-15 12:40** — "Without the SD card it ran for 21 cycles. With the card, it
hangs (it has hung)."
Control run done: with the card refitted, the same build hangs again. Root cause
item "why the wake is lost" is now confirmed as the fitted SD card, which the flash
build leaves unpowered while driving `SD_CS` HIGH. The exact electrical mechanism
(back-powering through CS and/or the shared MOSI/SCK lines) is not measured. Plan
steps 2–4 still apply; step 5 now applies and waits on Open question 1.

**2026-11-15 13:00** — "Yes, do those things" (add IC-009 and implement plan steps
2–5).
Added IC-009 (flash-build nodes ship with no SD card). Implemented the fix,
uncommitted on `jhrg/flash-wake-after-standby`:
- a wake that checks the chip's ID and retries 3 times;
- a 10 ms limit on every wait for the chip in the loop path;
- skipping the flash for a cycle (with 0x08 and a LoRa report) when it doesn't
  answer;
- `SD_CS` left as an input in the flash build.
Native tests 58/58 (6 new). SD build is the same size; the flash build has no new
warnings or `pio check` findings. Bench verification (plan steps 3, 3a, 4 and 5) is
not done, so the status stays `Fix Planned`.

**2026-11-15 14:30** — Bench checks: "1. Worked - 60+ samples, all handled correctly.
2. Test in progress - 5 samples so far and it seems OK. No error codes 3. Can you
explain what you mean - Some temporary change of the code?"
Plan verification step 3 (no card, at least 60 cycles) passes. Step 3a (card fitted)
is running: 5 cycles, no hang, no error bits. With `SD_CS` now an input, the card
may no longer block the wake at all. Explained the temporary code changes for the
fault-injection steps 4 and 5. Noted a side effect for step 5: a write the chip
ignores leaves an erased slot in the middle of the file. If the node then resets,
the boot-time search can resume at that gap. Status stays `Fix Planned`.

**2026-11-15 15:00** — "The first fault test had the expected result. For the second,
how do I erase the flash?"
Plan verification step 4 (wake fails) passes. The firmware has no erase path:
UC-002 leaves erasing to a separate erase program with no requirement yet. Gave a
temporary one-boot erase (`SerialFlash.eraseAll()` in `flash_log_init()`) to use
after step 5. Status stays `Fix Planned`.

**2026-11-15 15:45** — "for fault 2, the test does not behave as expected. The node
starts and reports values until the third send, which sends data to the main node
with a status of 0x04. It continues to send data but the 0x04 status remains. Then
after 9-10 samples, the node hangs. STATE_4 is set but STATE_5 is not set."
Plan verification step 5 fails. Found one more unbounded wait the fix missed:
`SerialFlashChip::write()` splits a write at each 256-byte page and calls `wait()`
before every page after the first. Records are 24 bytes, so about one slot in eleven
crosses a page boundary. If the chip is asleep when such a slot is written, the
second page waits forever inside `flash_file.write()`. That matches a hang between
STATE_4 and STATE_5 on an injected cycle. Proposed fix: write each page part
separately, with a bounded `flash_wait_ready()` between them. Why 0x04 shows on
every cycle is not explained yet. The data message carries the previous cycle's
status, so the text of the main node's error reports is needed. Status stays `Fix
Planned`.

**2026-11-15 16:00** — "Instead of making the page split, could we increase the record
size to 32 bytes and avoid crossing the page boundary? ... We could reserve those
extra four bytes for more information."
Yes. 256 is a multiple of 32, and the data file starts on a block boundary, so a
32-byte slot never crosses a page and SerialFlash's write is always one program.
Records are 24 bytes (not 28 as first stated here), so a 32-byte slot leaves 8 spare
bytes. Capacity falls from 84,649 to 63,487 hourly records (9.7 to 7.2 years; the
file is 2 MB less one 64 KB block). This changes the on-flash format: format version
2, a reader update, and an erase of existing data files. ADR-001 records 28-byte
records, so the new layout should get its own ADR. Waiting for the user's go-ahead.

**2026-11-15 16:15** — "Yes, do that. Keep the current record at 24 bytes, but in
ADR-002, pad it out to 32 and note those are reserved ... Update BUG-005 and then make
the change - you can just pad the bytes written. ... The reader will need updating,
too. It should discard the padded data."
Recorded ADR-002 (Accepted) and added the second unbounded wait to Root cause. Added
plan step 6 and verification step 5a. Implementing 32-byte slots in the firmware
and the reader; the record itself stays 24 bytes. Status stays `Fix Planned`.

**2026-11-15 17:00** — "There are no other nodes that have this code. The pattern of
0x04 error codes is now correct (30+ samples have been recorded). No hang." Reader:
35 records stored, 24 written, 11 invalid slots skipped.
With 32-byte slots, plan verification steps 5 and 5a pass. A fault on every third
record over 35 cycles gives 11 faults, which matches the 11 skipped slots exactly;
the other 24 records decode. The earlier "0x04 on every cycle" didn't recur. It was
seen only with 24-byte slots and stays unexplained. No other node runs this firmware,
so there is no version-1 data to save. Steps 3, 4, 5 and 5a pass. Step 3a (card
fitted) had 5 clean cycles when last reported and has no final result. Status stays
`Fix Planned` until the user sets it.

**2026-11-15 17:20** — "step 3a Passed; Set BUG-005 to Fixed; I removed the bench test
code in flash_log_record(); I want to keep the FLASH_ERASE_BUILD compile-time switch.
Commit"
Every verification step in the plan has passed (3, 3a, 4, 5, 5a), so the user set the
status to `Fixed`. The erase block stays as a documented `FLASH_ERASE_BUILD` switch
(default 0, flash build only), as the user asked. It stands in for UC-002's erase
program, which has no requirement yet.

---

## BUG-006 — Boot-time time request silently dropped by the main node as a duplicate

**Severity:** Medium
**Status:** Fix Planned
**Reported:** 2026-11-15
**Fix plan:** `plans/bugfix-boot-time-request-plan.md`
**Related requirements:** FR-005 (the boot-time clock sync fails; a later in-loop
request makes up for it), UC-001 step 6. Also touches FR-003/NFR-005: the drop is a
side effect of RadioHead's duplicate filter, which the reliable-datagram exchange
depends on.

**Reproduction steps:** (from the root-cause analysis; the user hasn't yet confirmed
them against a main-node log)
1. Boot the leaf node (any build with `LORA=1`) with the main node running. The boot
   time request in `setup()` gets a reply and the leaf prints "Updated Date, Time
   from main node".
2. Reset or reflash the leaf **before** it sends its first data message from
   `loop()`.
3. On this boot the leaf waits about 5 s and prints `Unexpected response type: error`.
4. On the main node's serial log, this request shows as a `Current time:` line with
   **no** following `Received length:` line.
5. Repeat step 2 and the failure repeats on every such boot. Once the leaf sends any
   message from `loop()`, the next boot works again.

**Expected behavior:** Per FR-005, the leaf sets its clock from the main node at
boot whenever the main node is reachable.

**Actual behavior:** The main node drops the boot-time request without replying.
`receive_message()` times out after `WAIT_AVAILABLE` (5 s) and returns `nullptr`,
`get_message_type(nullptr)` returns `error`, and the leaf prints `Unexpected
response type: error` and sets `RFM95_NO_REPLY`. The clock stays at its
compile-time seed until the first in-loop time request (every
`TIME_REQUEST_SAMPLE_PERIOD` cycles).

**Root cause:** RadioHead's duplicate filter (RadioHead 1.120,
`RHReliableDatagram.cpp`).
- `RHReliableDatagram` sets `_lastSequenceNumber = 0` in its constructor, and
  `sendtoWait()` uses `++_lastSequenceNumber` as the header ID. So the first message
  after every leaf boot, which is the `setup()` time request
  (`src/leaf_node.cc:1391-1393`), always has ID 1.
- The main node (`HAST_lora_main/src/main-node.cc:437`) receives with
  `recvfromAck()`. That returns false, with no reply and no error, when
  `_id == _seenIds[_from]`, because `RH_ENABLE_EXPLICIT_RETRY_DEDUP` is
  unconditionally `#define`d to 0 in `RHReliableDatagram.h`. The main node doesn't
  log the drop. It prints `Current time:` after `available()` and then nothing.
- The request is a broadcast (BUG-001), so the main node doesn't ACK even the
  duplicate. The leaf's `sendtoWait()` returns true either way.
- So when the last message the main node accepted from this leaf was the previous
  boot's ID‑1 time request, the new boot's ID‑1 request looks like a duplicate.
  That happens whenever the leaf restarts before it sends anything from `loop()`,
  which is common during bench work (reflash, reset, USB replug).
- Only the first message after a boot is at risk. Once a message is accepted,
  `_seenIds` moves to its ID, and IDs then go up by one. So the in-loop requests
  (ID ≥ 2) always work, which matches the user's report.
- The same filter runs the other way. A freshly booted leaf has `_seenIds[main] =
  0`, so it would drop a main-node reply that happens to carry ID 0 (about 1 in 256,
  depending on the main node's counter). This is rarer and has a different trigger.
  The planned fix covers it too.
- Checked the in-loop path (`src/leaf_node.cc:1500-1530`). It uses the same
  `send_message()`/`receive_message()` helpers and the same timeouts, so it differs
  from the boot path only in the header ID. No radio-timing race: the leaf enters RX
  inside `waitAvailableTimeout()` microseconds after TX, long before the main node
  can turn around a reply.

**Work Log**

**2026-11-15 20:18** — "/fix-bug When the leaf node boots, it sends a time request
message to the main node. many times (most, but I have no data), the message
resultsin ghte leaf node reporting: Unexpected response type: error. It works
sometimes. ..." (then "The tree is clean")
`error` comes from `get_message_type(nullptr)`, which means a receive timeout. It
doesn't mean a bad reply. Followed the request into RadioHead and the main node
(`HAST_lora_main`). After a reboot the leaf's first message ID is always 1, and the
main node silently drops it if its last accepted message from this leaf was also
ID 1. The user rated it Medium and accepted the reproduction steps as plausible,
pending a check of the main-node log. Fix planned on the leaf side: a single retry
of the boot time request (see the plan). A main-node or library change is noted as
out of scope.

---

<!-- Add new bugs via /fix-bug, or by hand — keep the section format: metadata lines,
     then Reproduction / Expected / Actual / Root Cause. A bug with no reproduction
     steps yet is a symptom report, not a bug entry — get concrete steps before
     assigning an ID if at all possible. -->
