# Plan: Replace SD card with onboard flash memory

**Status:** Draft
**Created:** 2026-10-29

## Summary

Replace the leaf node's removable SD card (`SdFat`, `src/leaf_node.cc`) with the
RocketScream Mini Ultra Pro V3's onboard 2 MB SPI flash chip (`FLASH_CS`, pin 4,
already wired and partially initialized but dormant — `SerialFlash.begin()`/
`.sleep()` run in `setup()` today under the comment "RocketScream's built-in flash
not used") as the medium for both the per-cycle sensor-data log (FR-002) and the
debug log (FR-009), including the storage-error reporting path (FR-010).

This is a medium swap plus one deliberate encoding change: the per-cycle
sensor-data log switches from today's ASCII CSV text (`data_message_to_string()`)
to a raw binary dump of `data_message_t` — the "naive raw struct dump" variant
measured in `docs/deep-dives/flash-sample-capacity.md` ("Binary — two variants"),
28 bytes/record including the `type` field and compiler alignment padding, decided
2026-10-31. The debug log (FR-009, free-text diagnostics) is unaffected and stays
textual — a fixed-size binary record doesn't apply to arbitrary diagnostic
messages.

## Requirements traced

- FR-002 — Leaf node logs each reading locally to the SD card
- FR-009 — Leaf node writes debug diagnostics to a log file on the SD card when
  debug mode is enabled
- FR-010 — Leaf node reports hardware/SD-card errors to the main node over LoRa
  when they occur
- UC-001 — main flow step 4 (local logging), the "LoRa transmission is not
  acknowledged" alternate flow (reading remains on local storage), and the
  "Debug mode enabled" alternate flow are all touched
- NFR-001 / NFR-002 — not directly satisfied by this plan, but relevant context:
  removing the SD card's physical power-switch sequencing (`SD_PWR`,
  `SD_POWER_ON_DELAY` = 200 ms, `SD_CARD_WAIT` = 2 s settle-sleep before power-off)
  in favor of the flash chip's SPI `sleep()`/`wakeup()` commands plausibly reduces
  per-cycle awake time, which bears on these targets — not quantified here, not
  claimed as satisfied

### Requirement wording needs updating — flagged, not applied

FR-002, FR-009, FR-010, and UC-001 all name "the SD card" specifically in their
requirement text, not just as an implementation detail someone chose once — the
medium is written into the requirement itself. Per `CLAUDE.md`'s core discipline,
I'm not silently rewriting requirement text. The underlying capability each
describes (log locally, write a debug log locally, report local-storage hardware
errors) is unchanged by this plan — only the medium is. Proposed replacement text,
for your review (Phase 1 below applies it only on your go-ahead, via
`/new-requirement` or a direct edit — your call):

| ID | Current text | Proposed text |
|---|---|---|
| FR-002 | "...logs each reading locally to the SD card" | "...logs each reading locally to onboard flash memory" |
| FR-009 | "...writes debug diagnostics to a log file on the SD card..." | "...writes debug diagnostics to a log file on onboard flash memory..." |
| FR-010 | "...reports hardware/SD-card errors to the main node..." | "...reports hardware/flash-storage errors to the main node..." |
| UC-001 | Preconditions: "...with SD card and LoRa transceiver present..."; main flow step 4: "...logs the reading to the SD card..."; alternate flow: "...reading remains on the SD card..." | "...with onboard flash storage and LoRa transceiver present..."; "...logs the reading to onboard flash memory..."; "...reading remains in onboard flash storage..." |

These are wording corrections to keep existing IDs accurate, not new
requirements — no new `FR-###`/`UC-###` is proposed, and none should be marked
`Superseded` (the capability isn't dropped, only its medium is named differently).

## Constraints considered

- **IC-001** (SAMD21, ~32 KB RAM, no dynamic allocation after `setup()`,
  `Arduino.h`-free logic layer / thin hardware-adapter split): the new flash I/O
  path must use fixed-size buffers exactly like today's SD path
  (`error_info[256]`, the 320-byte `debug_log()` line buffer) — no `String`, no
  `new`/`malloc`. Per `TASK-001`'s established split, the pure bookkeeping pieces
  (write-offset tracking, capacity checks, filename selection) belong in
  `leaf_node_logic.cc`/`.h` so they get native test coverage; the actual
  `SerialFlash` calls stay in `leaf_node.cc` as the hardware-adapter layer,
  mirroring how `bump_log_file_name()` is already split out.
- **IC-003** (battery-only, unattended field deployment; drives the
  standby/sleep design): the flash chip's `sleep()`/`wakeup()` SPI commands
  replace the SD card's GPIO power-switch + settle-wait sequence. This plan
  must confirm (Open Questions) that `wakeup()` needs no equivalent settle delay
  before the chip is read/write-ready — not assumed.
- **IC-004** (no radio besides LoRa): not directly affected — this plan doesn't
  touch the LoRa path beyond renaming constants in Phase 5.
- **IC-005** (≤15 leaf nodes, main-node wake-window budget): not affected — local
  storage is independent of the LoRa slot schedule.
- **IC-007** (enclosure/cable glands must stay IP68): not a conflict, and
  plausibly a secondary benefit — removing a physically-accessible, removable SD
  card slot removes one enclosure penetration that today must be sealed. Not
  claimed as a requirement this plan satisfies; flagged for whoever owns the
  enclosure design to consider.
- **IC-008** (BOM cost < $100/unit): plausibly a secondary benefit — the flash
  chip is already part of the RocketScream board's cost; removing a discrete SD
  card + holder is a BOM reduction, not an addition. Not quantified here.

No constraint is violated by this plan. IC-003's power-budget intent is the one
constraint whose satisfaction genuinely depends on an unverified assumption
(flash wake timing) — flagged above and in Open Questions rather than assumed.

## Phases

### Phase 1 — Apply the requirement wording updates (pending your approval above)

**Goal:** FR-002, FR-009, FR-010, and UC-001 describe the storage medium
accurately once this plan lands.
**Satisfies:** FR-002, FR-009, FR-010, UC-001

Steps:
1. Apply the proposed text from the table above to
   `docs/requirements/functional-requirements.md` and
   `docs/requirements/use-cases.md` — only after you confirm the wording (or
   supply different wording).

**Risks:** None — documentation only. Deliberately sequenced first so the rest of
this plan's phase citations point at accurate requirement text.

### Phase 2 — Flash chip sleep/wake lifecycle, replacing the SD power sequence

**Goal:** `flash_sleep()`/`flash_wakeup()` functions take over the role
`shutdown_sd_card()`/`wake_up_sd_card()` play today in the standby loop
(`src/leaf_node.cc:694-743`), using the SPI commands `SerialFlash.sleep()`/
`.wakeup()` — already called once, dormantly, in `setup()` today
(`src/leaf_node.cc:796-797`).
**Satisfies:** FR-002 (storage lifecycle, no behavior change to what's logged)

Steps:
1. Add `flash_sleep()`: call `SerialFlash.wait()` (blocks until any in-flight
   write/erase completes) then `SerialFlash.sleep()`, replacing
   `shutdown_sd_card()`'s RTC-alarm-driven 2 s settle-sleep + `SD_PWR` power-cut.
2. Add `flash_wakeup()`: call `SerialFlash.wakeup()`, replacing
   `wake_up_sd_card()`'s `SD_PWR` power-on + 200 ms settle delay + `sd.begin()`.
3. Remove `SD_PWR`, `SD_POWER_ON_DELAY`, `SD_CARD_WAIT`, and the SD-specific
   `#define SD_CS 10` pin assignment; the flash chip has no removable-media power
   line to switch and is already selected via the existing `FLASH_CS` pin.
4. Replace the existing `#define SD 1` / `#if SD` conditional-compilation axis
   (already used at 7 sites: `src/leaf_node.cc:86,357,400,694,698,735,741,857`)
   with an equivalent `#define FLASH_STORAGE 1` / `#if FLASH_STORAGE` — the
   codebase already has this exact "is local storage present" axis built in;
   this reuses it rather than inventing a new one.
5. Update the SPI-bus CS-deselect block (`src/leaf_node.cc:804-812`) to deselect
   `FLASH_CS` alongside `RFM95_CS`; drop the `SD_CS` deselect.

**Risks:** Needs the onboard chip's actual part number/datasheet confirmed to
know whether `wakeup()` requires any minimum delay before the first read/write
(SD required 200 ms; flash chips typically need much less, but "much less" isn't
"none" — don't assume zero). See Open Questions.

### Phase 3 — Data log: store `data_message_t` as a raw binary record on flash

**Goal:** `get_new_log_filename()`/`get_log_filename()` still select a new
numbered file once per boot (same rollover behavior as today), but the per-cycle
record written to it is now a fixed 28-byte raw dump of `data_message_t`
(the "naive raw struct dump" from `docs/deep-dives/flash-sample-capacity.md`)
instead of an ASCII CSV line — replacing `write_header()`/`log_data()`'s text
output and, necessarily, their `const char *` API (see step 2).
**Satisfies:** FR-002

Steps:
1. Reuse `bump_log_file_name()` (`leaf_node_logic.cc`, already Arduino-free and
   unit-tested) unchanged for the next-unused-name search, but against
   `SerialFlash::exists()` instead of `sd.exists()`. Rename the file-naming
   scheme's extension away from `.csv` (`FILE_BASE_NAME "00.csv"` at
   `src/leaf_node.cc:307`) since the content is no longer text — e.g.
   `DataNN.bin`.
2. **API correction, not just a library swap:** today's `log_data(const char
   *file_name, const char *data)` (`src/leaf_node.cc:399-434`) writes a
   null-terminated string and relies on `strlen`-style semantics implicitly
   (via `file.write(data)` writing up to the embedded `'\0'`). A raw
   `data_message_t` dump routinely contains embedded zero bytes — `status` is
   `0x00` in most of the real sample data (`node_test_data_1.2026`), and the
   high bytes of `message`/`time`/`battery` are zero early in a deployment —
   so this signature is unusable for binary records as-is. Add a
   separate write path taking an explicit length, e.g. `log_data_record(const
   char *file_name, const void *data, size_t len)`, used only for this binary
   record; the existing `const char *` `log_data()` stays as-is for the debug
   log (Phase 4, still textual).
3. Replace `file.open(name, O_WRONLY|O_CREAT|O_APPEND)` with
   `SerialFlash.create(name, MAX_FILE_SIZE)` (once, when the name doesn't exist
   yet) followed by `SerialFlash.open(name)` — `SerialFlash` preallocates a fixed
   capacity at creation time; it has no `O_APPEND` concept.
4. Track the current write offset for the open file in a RAM variable, set once
   when the file is created/opened in `setup()` and advanced by `sizeof
   (data_message_t)` after each successful `write()`. Sound specifically because
   the file is never reopened after a reset (new file every boot, confirmed by
   reading `src/leaf_node.cc:321-434`, `862-875`) — RAM persists across
   `rtc.standbyMode()` (not a reset) for the life of one boot session.
5. Decide whether `write_header()`'s role survives at all: its current content
   (`"# Start Log\n"`, a human-readable text marker) doesn't mean anything in a
   fixed-record binary stream. Options — drop it entirely (the per-prompt
   framing in the capacity deep-dive already assumes a reader program supplies
   context/metadata), or replace it with a small fixed-size binary header
   (e.g. a magic number/version byte) so a reader can distinguish this format
   from a stray/corrupt file. Not decided here — see Open Questions.
6. Define what happens when a file's preallocated capacity is exhausted mid-boot
   — `SerialFlashFile::write()` silently returns fewer bytes than requested once
   full, rather than erroring. No existing SD-based behavior to carry over here;
   see Open Questions (now with concrete sizing from the capacity deep-dive —
   28 bytes/record, ~74,898 records for the full 2 MiB chip, ~8.6 years at the
   hourly default — to reason about a per-file budget against).
7. Replace `sd.sdErrorCode()`-based error messages in `log_data_record()` with
   whatever failure signal `SerialFlash` actually exposes — its public header
   has no per-operation error code beyond `ready()`; needs a look at
   `SerialFlashChip.cpp` at implementation time. See Open Questions.
8. Extract the pure parts (offset bookkeeping, "does this write fit" check,
   next-name selection) into `leaf_node_logic.cc`/`.h` per IC-001/TASK-001's
   established split, each backed by a native Unity test; leave the
   `SerialFlash.create/open/write` calls themselves in `leaf_node.cc`.

**Risks:** Largest, highest-risk phase — a real data-model change (grow-by-append
text → fixed-capacity-at-creation binary), not a mechanical library swap. No
native test exists for this path today (same gap BUG-003's fix plan already
flagged: `setup()` lives in the `Arduino.h`-including monolith) — this phase's
extraction step (8) is what makes a regression test possible at all. A partial/
truncated write (e.g. power loss mid-record) leaves a corrupt fixed-size struct
for that one record rather than a still-mostly-readable truncated text line, the
way today's ASCII log degrades — a reader program needs to tolerate a possibly-
truncated final record, worth calling out since it's a real behavior change from
today's format, not just smaller files.

### Phase 4 — Debug log: cross-reboot append on flash

**Goal:** `debug_log()` / `DEBUG_LOG_FILE_NAME` keeps today's behavior — one
fixed-name file, appended across every reboot for the life of the device, not
just one boot session (confirmed in `plans/sd-debug-log-plan.md` and by
`get_new_log_filename()` never being called for this file).
**Satisfies:** FR-009

This is the one place in scope needing genuine cross-reset append, unlike Phase
3's per-boot file: `SerialFlash.open()` returns a file positioned at offset 0
with no record of how much was previously written, so Phase 3's "track offset in
RAM" approach doesn't carry over here — a reset loses that RAM state.

Steps:
1. `SerialFlash.create(DEBUG_LOG_FILE_NAME, SIZE)` once, guarded by `exists()` so
   later boots don't recreate (and implicitly erase) it.
2. At boot, before the first `debug_log()` write, determine where prior data
   actually ends within the preallocated file. No committed approach — see Open
   Questions; candidates include scanning for the first erased-byte run or
   persisting a small separate offset record, each with its own correctness and
   flash-wear tradeoffs that need investigation, not a guess, before committing.
3. Confirmed from `node_test_data_1.2026` sample data: the debug log accumulates
   roughly 4x faster than the data-sample log over the same period (one sample
   pair: 58 KB vs 13.8 KB), and the checked-in `platformio.ini` currently builds
   with `DEBUG_LOG=1` by default (not off) — so this path is active in the
   current field-trial configuration, not a rarely-exercised corner. Size the
   preallocated capacity (and the capacity-exhaustion behavior, shared with
   Phase 3's open question) accordingly.

**Risks:** The cross-reset offset-recovery design (step 2) is unresolved and is
this phase's real risk — flagged explicitly rather than picking an approach here.

### Phase 5 — Rename storage-related status bits and error strings (FR-010)

**Goal:** `SD_CARD_INIT_ERROR`, `SD_CARD_WAKEUP_ERROR`, `SD_FILE_ENTRY_WRITE_ERROR`,
`SD_NO_MORE_NAMES`, `SD_BEGIN_FAIL`, `SD_WRITE_HEADER_FAIL`,
`SD_LOG_FILE_NAME_FAIL` get flash-appropriate names; the `status` byte's bit
*positions* and the wire format sent to the main node are unchanged.
**Satisfies:** FR-010

Confirmed via `HAST_lora_main/src/main-node.cc`: the main node treats the leaf
node's `status` byte as an opaque field (it has its own, unrelated
`sd_card_status` for its own local SD logging) — no cross-repo coupling to these
constant names or to the error strings `report_error_to_main_node()` sends, so
this rename needs no corresponding change in `HAST_lora_main`.

Steps:
1. Rename the constants and the literal strings passed to
   `report_error_to_main_node()` (e.g. `"SD_BEGIN_FAIL"` → `"FLASH_BEGIN_FAIL"`).
2. **Flag:** `plans/bugfix-sd-init-error-report-plan.md` (BUG-003, Status: Draft,
   not yet implemented) adds a call keyed off `SD_CARD_INIT_ERROR` by that exact
   name. If this plan lands first, that bugfix plan needs to be re-read and its
   constant name updated before it's implemented — not resolved here, out of
   this plan's scope.

**Risks:** Low — naming only, no bit-layout change, no cross-repo change.

### Phase 6 — Remove the SD card dependency

**Goal:** Delete `SdFat`/`SD.*` usage entirely once Phases 1-5 are hardware-
verified.
**Satisfies:** FR-002, FR-009 (cleanup, no new capability)

Steps:
1. Remove `greiman/SdFat@^2.1.2` from `platformio.ini`'s `lib_deps_external`
   (also remove the two stray dead comment lines `; RTCZero` / `;SerialFlash`
   directly below it while touching that block).
2. Remove `#include "SdFat.h"`, the `SdFat sd;` singleton, and the now-dead
   `SD_CS`/`SD_PWR` `#define`s from `src/leaf_node.cc`.
3. Update/remove the now-inaccurate "RocketScream's built-in flash not used"
   comment at `src/leaf_node.cc:795`.

**Risks:** Low, mechanical — sequenced last deliberately, so Phases 2-5 can be
built, reviewed, and hardware-tested independently with the SD path still
present as a fallback if something in the flash path doesn't work during
bring-up.

## Open questions

- **Max preallocated size per numbered data-log file, and the overflow
  behavior** (Phase 3): no existing NFR sets a retention/capacity target to
  derive this from. `docs/deep-dives/flash-sample-capacity.md` gives concrete
  numbers to reason against — 28 bytes/record (naive struct dump), ~74,898
  records for the *entire* 2 MiB chip, ~8.6 years at the hourly default — but
  doesn't itself decide a per-file budget (vs. the numbered-rollover-per-boot
  scheme splitting that budget across many smaller files). Options include a
  generous fixed size with an auto-roll to the next numbered name when
  exhausted, or treating exhaustion as a new persistent error state
  (`SD_NO_MORE_NAMES`'s flash equivalent). Blocks Phase 3 step 6.
- **Confirm `sizeof(data_message_t)` on the actual target compiler** (Phase 3):
  the 28-byte figure was measured with host `g++ -std=c++14`
  (`MessageType` landed as a 4-byte enum, giving 3 bytes of trailing struct
  padding), not `arm-none-eabi-g++` — the compiler that actually builds
  `env:zeroUSB`. Needs a `static_assert(sizeof(data_message_t) == N, ...)` or
  a one-time `Serial.println(sizeof(data_message_t))` check against the real
  target before `MAX_FILE_SIZE` sizing (above) is trusted. Blocks Phase 3
  steps 3 and 6.
- **Does the binary data log need a header/magic-number record at all**
  (Phase 3 step 5)? Today's `"# Start Log\n"` text marker doesn't translate
  to a fixed-record binary format. Not deciding here whether a reader can
  simply assume "every file matching `DataNN.bin` is a sequence of raw
  `data_message_t` dumps" with no in-file marker, or whether a small fixed
  binary header is worth the added complexity. Blocks Phase 3 step 5.
- **Cross-reset offset recovery for the debug log** (Phase 4): `SerialFlash`
  doesn't track how much of a file was actually written versus its preallocated
  capacity. Needs investigation into whether scanning for erased bytes is sound
  for this chip, or whether a separate small persisted offset record is the
  better approach. Blocks Phase 4 step 2.
- **Exact onboard flash part number and wake-timing requirement** (Phase 2):
  confirm against the RocketScream schematic/chip datasheet whether
  `SerialFlash.wakeup()` needs any settle delay before the first transaction.
  Blocks Phase 2 step 2's "no delay needed" assumption.
- **Whether `SerialFlashChip::remove()` reclaims space for reuse** on this
  chip/library version: if not, repeated file creation across many power
  cycles over a >1yr/>2yr field deployment (NFR-001/NFR-002) could exhaust the
  2 MB chip well before the device's service life ends. Needs checking against
  `.pio/libdeps/zeroUSB/SerialFlash/SerialFlashChip.cpp` and/or the library's
  own documentation before Phase 3 can be considered low-risk long-term.
- **Requirement wording** (see table above): do you want the proposed FR-002/
  FR-009/FR-010/UC-001 text as-is, different wording, or to run
  `/new-requirement` separately instead of a direct edit? Blocks Phase 1.

## Out of scope

- Any change to `HAST_lora_main` — confirmed no coupling to the renamed
  status-bit constants or error strings; its own SD-card-based local logging is
  untouched.
- A runtime or build-time choice between SD and flash (a dual-mode system) —
  the feature as requested is a straight replacement; no requirement asks for
  medium configurability, so none is introduced.
- Implementing BUG-003's fix — flagged in Phase 5 as needing rework once this
  plan lands, not implemented here.
- Changing the `status` byte's bit positions or the data-packet wire format —
  only C constant names and human-readable error strings change.
- Adding a new NFR for local-storage retention/capacity — the gap is noted in
  Open Questions, not filled with an invented target.
- Enclosure/cable-gland redesign to take advantage of IC-007's secondary
  benefit (no removable-media slot to seal) — noted as a possible follow-on,
  not part of this plan.

## Work Log

**2026-10-29 10:00** — In the HAST leaf node, plan a feature that will replace
the SD card with the RocketScream's builtin flash memory.
Read all requirement/constraint docs; FR-002, FR-009, FR-010, and UC-001 back the
underlying "log locally" capability but hardcode "SD card" in their text, so
proposed wording updates are flagged for approval rather than silently applied.
Traced the existing SD lifecycle in `src/leaf_node.cc` in full (power sequencing,
file I/O, error/status bits, the already-present-but-dormant `SerialFlash`
init) and the vendored `SerialFlash` library's actual API
(`.pio/libdeps/zeroUSB/SerialFlash/SerialFlash.h`) to ground the plan in real
constraints — notably that `SerialFlash` preallocates fixed-size files at
creation instead of SD's grow-via-append model, which is the plan's core design
risk (Phase 3/4). Confirmed via `HAST_lora_main/src/main-node.cc` that the main
node treats the leaf node's status byte as opaque, so no cross-repo change is
needed for Phase 5's renaming. Left capacity sizing, cross-reset debug-log offset
recovery, and exact flash-chip wake timing as open questions rather than guessed
values.

**2026-10-31** — modify @HAST_leaf_node/plans/flash-storage-plan.md to store the
binary record (the data_message_t as described in `Naive raw struct dump` under
section `Binary — two variants` in @HAST_leaf_node/docs/deep-dives/
flash-sample-capacity.md. When done, run the compress command.
Rewrote Phase 3 to store a raw 28-byte `data_message_t` dump per record instead
of the ASCII CSV line, per the user's explicit choice of the deep-dive's "naive
raw struct dump" variant. Caught and flagged a real API incompatibility this
forces: `log_data()`'s `const char *` signature assumes a null-terminated
string, but a raw struct dump routinely contains embedded zero bytes (`status`
is `0x00` in most real sample data) — added a length-taking write path as a
plan step rather than silently keeping the broken signature. Folded the
deep-dive's concrete capacity numbers (28 B/record, ~74,898 records/~8.6 years
for the full chip) into the existing "max file size" open question, and added
two new open questions: confirming `sizeof(data_message_t)` on the actual
`arm-none-eabi-g++` target (the 28-byte figure was host-compiler-measured) and
whether the binary log needs any in-file header now that `"# Start Log"`'s text
marker no longer applies.
