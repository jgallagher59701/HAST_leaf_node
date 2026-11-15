# Plan: Onboard flash storage as a compile-time alternative to the SD card

**Status:** In Progress (Phases 1–8 implemented 2026-11-14; Phase 9 partly verified 2026-11-15 — flash build hangs after the first standby wake, tracked as a separate bug)
**Created:** 2026-10-29 (revised 2026-11-14 against ADR-001, FR-013–015, UC-002)

## Summary

Add the RocketScream Mini Ultra Pro V3's onboard 2 MB SPI flash chip (`FLASH_CS`,
pin 4, already wired and initialized-then-slept in `setup()` today) as a second
local-storage medium, selected at compile time next to the existing SD card path
(ADR-001). The SD build keeps its current behavior, including the SD debug log.
The flash build stores each reading as a fixed-size binary record (a raw
`data_message_t` dump, 24 bytes on the target) in one preallocated file, has no
debug log, and stops writing when the file is full while it keeps reporting over
LoRa (FR-015). Reading the data back needs boot code that detects a desktop
reader program without breaking firmware upload (FR-014), and the reader program
itself (FR-013, UC-002).

Revision note: the 2026-10-29/10-31 draft planned a straight SD → flash
replacement with the debug log moved to flash and per-boot numbered files.
ADR-001 changed all three, so this revision replaces that plan rather than
patching it. See the Work Log.

## Requirements traced

- **ADR-001** — the decision this plan implements: flash as a compile-time
  alternative to SD, binary records in one fixed-size file, no debug log in the
  flash build, stop-writing-when-full.
- FR-002 — log each reading locally (today: "to the SD card"; wording change
  proposed in Phase 1)
- FR-009 — SD debug log; kept as-is in the SD build, absent in the flash build
- FR-010 — report storage/hardware errors to the main node; storage error
  constants must cover both builds
- FR-013 — desktop reader program downloads stored records over USB
- FR-014 — boot-time reader detection; normal boot and firmware upload unaffected
- FR-015 — flash full: stop writing, keep sending over LoRa, set a status bit
- UC-001 — main flow step 4 and the "LoRa not acknowledged" alternate flow
  (reading kept in local storage)
- UC-002 — operator downloads stored measurements
- FR-003, NFR-005 — context for FR-015: once flash is full, LoRa delivery is the
  only copy of a reading
- FR-005, FR-011, NFR-006 — context only: the `# SLOT` and `# SYNC` diagnostic
  lines that `loop()` and `update_time()` now write to the data log come from
  this work, and have no home in a binary record file (Open questions)
- NFR-001 / NFR-002 — context: flash `sleep()`/`wakeup()` replaces the SD power
  cycle (200 ms power-on delay + 2 s settle-sleep), which plausibly shortens each
  wake cycle. Not quantified, not claimed as satisfied.

## Constraints considered

- **IC-001** (SAMD21, ~32 KB RAM, no dynamic allocation after `setup()`,
  Arduino-free logic layer): every flash path uses fixed-size buffers (one
  record-sized read buffer for end-of-data recovery, a fixed transfer buffer for
  the reader protocol), with no `String` and no `new`/`malloc`. The pure pieces
  (record-offset math, end-of-data search, fits-in-file check, reader-protocol
  parsing and framing) go into `leaf_node_logic.cc`/`.h` with native tests,
  following TASK-001's split. `SerialFlash` and `SerialUSB` calls stay in
  `leaf_node.cc`.
- **IC-003** (battery only): two power impacts. (a) Flash sleep/wake replaces the
  SD power sequence (Phase 3); whether `wakeup()` needs a settle delay is still
  unconfirmed (Open questions). (b) FR-014's detection window adds awake time to
  every boot. `setup()` already stays awake for `BOOT_SAFETY_DELAY` (10 s,
  `src/leaf_node.cc:198`, `:960`) so firmware upload remains possible. Detecting
  the reader inside that existing window adds no awake time, but the window
  length is still TBD in FR-014. It happens once per boot, not once per wake.
- **IC-004** (no radio besides LoRa): USB is a wired link to a computer, not a
  radio and not a path to the main node, so there's no conflict. Kept as a
  citation, as in UC-002.
- **IC-005** (≤ 15 nodes, slot budget): not affected. Reader detection happens in
  `setup()` before the first slot, and local storage doesn't touch the LoRa
  schedule.
- **IC-007** (IP68 enclosure): no change. The SD build keeps the card slot, so
  the earlier draft's "one fewer penetration" benefit applies only if a future
  hardware revision drops SD.
- **IC-008** (BOM < $100): flash-build units could leave out the SD card. That's
  a benefit, not a risk, and isn't quantified here.
- **IC-002** (US ISM band): not affected.

No constraint is violated.

## Phases

### Phase 1 — Requirement wording for the two builds (pending approval)

**Goal:** FR-002, FR-009, FR-010 and UC-001 stop naming the SD card as the only
medium, consistent with ADR-001.
**Satisfies:** FR-002, FR-009, FR-010, UC-001 (ADR-001 Consequences)

Proposed wording. Nothing is applied until you confirm it, either by direct edit
or with `/new-requirement`:

| ID | Current | Proposed |
|---|---|---|
| FR-002 | "...logs each reading locally to the SD card" | "...logs each reading to local storage (SD card or onboard flash, selected at compile time — ADR-001)" |
| FR-009 | "...writes debug diagnostics to a log file on the SD card when debug mode is enabled" | Unchanged text, with "(SD build only — ADR-001)" added |
| FR-010 | "...reports hardware/SD-card errors..." | "...reports hardware/local-storage errors..." |
| UC-001 | Preconditions, step 4 and the alternate flow say "SD card"; FR-015 is missing from Related | "local storage (SD card or onboard flash)"; add an alternate flow "Flash full → reading is not stored locally, still transmitted, status bit set (FR-015)"; add FR-015 to Related |

These are rewordings, not new requirements: no capability is dropped, so nothing
is marked Superseded.

**Risks:** None. Documentation only.

### Phase 2 — Compile-time storage selection

**Goal:** One build flag chooses SD or flash; the SD build is byte-for-byte
unchanged in behavior.
**Satisfies:** ADR-001, FR-002

Steps:
1. Replace the hard-coded `#define SD 1` (`src/leaf_node.cc:86`) with a build flag
   set in `platformio.ini`'s `[common_env_data]`, e.g. `-D LOG_STORAGE_FLASH=0|1`.
   Derive `SD` (and a `FLASH_LOG` macro) from it so the existing `#if SD` sites
   (`:357, :400, :694, :698, :735, :741, :857`) keep working for the SD build.
2. Add `#error`s for combinations that don't make sense: `LOG_STORAGE_FLASH=1`
   with `DEBUG_LOG=1` (the flash build has no debug log, per ADR-001). The
   checked-in `platformio.ini` sets `DEBUG_LOG=1` today, so the flash build must
   set it to 0 explicitly.
3. In the flash build, if the board still has an SD socket fitted, hold `SD_PWR`
   low (card unpowered) and `SD_CS` high (deselected) from `setup()` on, so an
   unused card neither draws power nor drives the SPI bus.
4. Confirm both configurations compile cleanly with `-Wall -Wextra`, and that
   `pio check` stays clean.

**Risks:** Low. The main risk is a `#if` site missed so that the SD build's
behavior changes; step 4's dual build and Phase 9's SD regression run catch it.

### Phase 3 — Flash sleep/wake lifecycle (flash build)

**Goal:** `flash_sleep()`/`flash_wakeup()` take the place of
`shutdown_sd_card()`/`wake_up_sd_card()` in `sleep_node()`
(`src/leaf_node.cc:694-743`) when the flash build is selected.
**Satisfies:** FR-002, IC-003

Steps:
1. `flash_sleep()`: `SerialFlash.wait()` (lets any in-flight program/erase
   finish), then `SerialFlash.sleep()`.
2. `flash_wakeup()`: `SerialFlash.wakeup()`, plus whatever settle delay the
   chip's datasheet requires (Open questions; no delay is assumed).
3. Replace the dormant `SerialFlash.begin()`/`.sleep()` pair in `setup()`
   (`:795-798`, "built-in flash not used") with a real initialization in the
   flash build. If `SerialFlash.begin(FLASH_CS)` fails, set the existing storage
   init bit (Phase 6) and blink, mirroring `SD_BEGIN_FAIL`.
4. Deselect `FLASH_CS` in the SPI-bus CS block (`:804-812`) next to `RFM95_CS`.

**Risks:** Wake timing is unconfirmed until the chip's part number is known
(`SerialFlash.readID()` can report it on the bench).

### Phase 4 — Flash data log: one preallocated file of binary records

**Goal:** Each reading is appended as one fixed-size raw `data_message_t` record
to a single preallocated file, and the write position survives resets.
**Satisfies:** FR-002, UC-001 step 4, ADR-001

Steps:
1. `static_assert(sizeof(data_message_t) == N)` with N measured on the
   `arm-none-eabi-g++` target. The 28 bytes in
   `docs/deep-dives/flash-sample-capacity.md` were measured with the host compiler.
   The record layout is the on-flash format, and the reader (Phase 8) depends on
   it.
2. At boot, if the data file doesn't exist, create it once with
   `SerialFlash.createErasable(name, size)`. `createErasable` aligns the file to
   erase blocks, which the future erase program will need to clear the file
   without `eraseAll()`. The size is the largest whole number of records that
   fits the chip (Open questions). Never recreate an existing file.
3. **End-of-data recovery** (this replaces the earlier draft's "new file every
   boot, offset kept in RAM", which no longer holds because the file now lives
   across resets): erased flash reads `0xFF`, and a valid record's `type` field
   is never `0xFFFFFFFF`. Records are written strictly in order, so the first
   erased record slot can be found by binary search over record indices, about
   17 one-record reads for ~75 k slots. Put the search in `leaf_node_logic` as a
   pure function over a "read record i" callback, with native tests: empty,
   full, single record, and a torn last record.
4. Add `log_data_record(const void *data, size_t len)`. `log_data()` takes a
   `const char *` and can't write records that contain zero bytes. Write at the
   current offset, then advance it in RAM.
5. **Torn writes:** if power is lost mid-record, the last slot may be partly
   written. The recovery in step 3 treats any slot that isn't fully erased as
   used, so the next record starts after it. The reader (Phase 8) must recognize
   and skip a corrupt record.
6. Header or magic number: decide in light of FR-013 (Open questions). A version
   field would let the reader handle future format changes, at the cost of one
   record slot.
7. `# SLOT` / `# SYNC` diagnostic lines (`:1068-1071`, `:643-647`): don't write
   them in the flash build until the open question is answered. They are text,
   and the file holds fixed-size `data_message_t` records only.

**Risks:** This is the highest-risk phase: the data model changes from text
appended to a growing file to a fixed-capacity binary file, and the write
position has to be recovered at every boot. Step 3's native tests are what make
it reviewable. A wrong end-of-data search either overwrites good data or skips
space.

### Phase 5 — Flash full (FR-015)

**Goal:** When the next record doesn't fit, the node stops writing to flash,
keeps sending over LoRa, and reports "flash full" in its status byte.
**Satisfies:** FR-015, UC-001 (new alternate flow, Phase 1), FR-003 and NFR-005
(context)

Steps:
1. A pure `record_fits(offset, record_size, file_size)` check in
   `leaf_node_logic`, with native tests at the boundary.
2. When the check fails, skip the flash write, set the flash-full bit, and leave
   the LoRa send path untouched. The bit is persistent, like the boot-time bits
   (`0x10`–`0x80`), not cleared by `clear_transient_status()`.
3. On boot, Phase 4's recovery finds the file full and sets the bit again, so
   the condition survives resets without any extra stored state.
4. Choosing the bit: all 8 bits of `status` are in use
   (`src/leaf_node.cc:230-242`). Open questions has the options. This step is
   blocked until one is picked.

**Risks:** Low once the bit is chosen. The main node treats `status` as opaque
(confirmed 2026-10-29 in `HAST_lora_main/src/main-node.cc`), so nothing breaks,
but a person reading status values must know which build a node runs if a bit's
meaning differs between builds.

### Phase 6 — Storage error constants and strings for both builds

**Goal:** Storage-related status bits and error strings make sense in both
builds; bit positions and the wire format don't change.
**Satisfies:** FR-010

Steps:
1. Rename the medium-specific constants (`SD_CARD_INIT_ERROR`,
   `SD_CARD_WAKEUP_ERROR`, `SD_FILE_ENTRY_WRITE_ERROR`, `SD_BEGIN_FAIL`,
   `SD_WRITE_HEADER_FAIL`, `SD_LOG_FILE_NAME_FAIL`) to medium-neutral names,
   e.g. `STORAGE_INIT_ERROR`, keeping the values. Do the same for the
   human-readable strings sent through `report_error_to_main_node()`.
2. The flash build's write-error path reports what `SerialFlash` actually
   exposes. It has no per-operation error code beyond `ready()`, so `write()`'s
   short-count return is the signal.
3. **Flag:** `plans/bugfix-sd-init-error-report-plan.md` (BUG-003, Fix Planned)
   adds code keyed to `SD_CARD_INIT_ERROR` by name. Whichever lands second must
   update the name. That isn't resolved here.

**Risks:** Low. Naming only.

### Phase 7 — Boot-time reader detection and data-transfer mode (FR-014)

**Goal:** In the flash build, a reader connected at boot is detected and served,
normal boot continues when there's no reader, and firmware upload works in both
cases.
**Satisfies:** FR-014, UC-002 (main flow 1–2, both upload/no-reader alternate
flows), IC-003

Steps:
1. In the flash build, start `SerialUSB` unconditionally in `setup()`. Today it's
   started only under `SERIAL_DIAG` via `IO()`.
2. During the existing `BOOT_SAFETY_DELAY` window (`:960`), which is already
   awake with USB attached for upload safety, poll `SerialUSB` for a handshake
   sequence from the reader instead of plain `yield()`ing. The window length is
   FR-014's TBD (Open questions).
3. On a valid handshake, enter data-transfer mode: stay awake, never call
   `USBDevice.detach()` or `standbyMode()`, and serve the reader's commands
   (Phase 8 defines them). What happens on exit is TBD (UC-002 step 5).
4. With no handshake, continue exactly as today: `USBDevice.detach()` and then
   `loop()`.
5. **Upload safety:** the SAMD core's USB CDC resets into the bootloader when
   the host opens the port at 1200 baud, which is what PlatformIO's upload does.
   That works whenever USB is attached and the MCU isn't in standby, which holds
   both in the detection window and in transfer mode. The handshake must not use
   1200 baud. Verify on hardware: upload during the detection window, upload
   during transfer mode, and upload after a normal boot (which needs the
   existing reset/upload procedure, unchanged).
6. Put the handshake parsing and command framing in `leaf_node_logic` with
   native tests, including garbage and partial input. The protocol must let the
   reader skip any non-protocol bytes, because `SERIAL_DIAG=1` builds print
   `setup()` diagnostics on the same port.

**Risks:** Medium. Getting this wrong is how a node becomes impossible to
reprogram. Hardware verification of step 5 is required before any field use.

### Phase 8 — Desktop reader program (FR-013)

**Goal:** A desktop program that performs the UC-002 download and writes the
records out.
**Satisfies:** FR-013, UC-002 (main flow 3–4, postcondition "flash unchanged")

Steps:
1. Location and language are TBD (Open questions). The likely options are a
   `tools/reader/` directory in this repo, so it is versioned with the record
   layout, or a separate repo.
2. Protocol: the handshake (Phase 7), a request for the record count and the
   records, and an end marker. Commands are read-only, and the reader never
   erases (UC-002: erasing is a separate future program).
3. Decode records by explicit byte offsets and endianness that match the target
   layout (Phase 4 step 1), never by casting into a host struct. Host and target
   padding can differ, which is exactly what the 28-byte caveat is about.
4. Skip corrupt or torn records (Phase 4 step 5), and say how many were skipped.
5. Write in FR-013's output format (TBD).
6. Test decoding against fixture byte strings produced from the target layout.

**Risks:** Mostly unknowns: the output format, language and transfer-interruption
behavior are all TBD.

### Phase 9 — Hardware verification of both builds

**Goal:** Both configurations work on real hardware, and the SD build hasn't
regressed.
**Satisfies:** ADR-001, FR-002, FR-009, FR-013, FR-014, FR-015

Steps:
1. SD build: a full wake cycle logs CSV, the debug log and `# SLOT`/`# SYNC`
   lines as today.
2. Flash build: records survive a reset (Phase 4 recovery), a small test-size
   file fills and triggers FR-015, a reader download matches what was sent over
   LoRa, and the three upload scenarios in Phase 7 step 5 all work.

**Risks:** None beyond the bench time it takes.

## Implementation notes (2026-11-14)

What was built, and where it differs from the phases above:

- **Record size is 24 bytes, not 28.** Measured with `arm-none-eabi-g++`:
  `MessageType` is one byte on this target. Offsets: type 0, node 1, message 4,
  time 8, battery 12, last_tx_duration 14, temp 16, humidity 18, status 20.
  `leaf_node.cc` has `static_assert(sizeof(data_message_t) == 24)`. The data
  file is 2,031,616 bytes, i.e. 84,650 slots (84,649 records), or about 9.7
  years at hourly sampling. `docs/deep-dives/flash-sample-capacity.md` still
  says 28 bytes and was not edited.
- **The flash chip must be woken before `SerialFlash.begin()`.** A reset doesn't
  power-cycle the chip, and every run ends with it in deep power-down, so
  `begin()`'s ID read fails. `flash_log_init()` calls `begin()` (to set up CS),
  then `wakeup()`, then `begin()` again. This wasn't in Phase 3.
- **`SerialFlash` `sleep()`/`wakeup()` never end their SPI transaction.**
  `flash_sleep()`/`flash_wakeup()` call `SPI.endTransaction()` afterwards, so
  any RFM95 interrupt masking is lifted.
- **The wake delay is 30 µs**, ten times the W25Q16JV's tRES1 of 3 µs as
  recalled. It hasn't been checked against `docs/datasheets/W25Q16JV.pdf`,
  because no PDF tool was available in the session.
- **Header and magic number:** slot 0 holds `"HSTF"`, format version 1, slot
  size, node address, then zeros. A non-erased slot 0 with a different header
  sets `STORAGE_INIT_ERROR` and nothing is written.
- **Write failures** are detected by reading the record back, because
  `SerialFlashFile::write()` can't report them. A failure sets
  `STORAGE_WRITE_ERROR` and is reported over LoRa (FR-010).
- **Status bits (Phase 6):** `SD_*` constants were renamed to `STORAGE_*` with
  the same values. `STORAGE_FULL` (`0x10`, formerly `SD_NO_MORE_NAMES`) means
  "flash file full" in the flash build (FR-015), as decided in Open questions.
  `bugfix-sd-init-error-report-plan.md` (BUG-003) still uses the old name
  `SD_CARD_INIT_ERROR`.
- **Reader detection (Phase 7):** the flash build listens for 10 s (the existing
  `BOOT_SAFETY_DELAY`) and always starts `SerialUSB`. In transfer mode,
  **unplugging** is detected by USB start-of-frame packets stopping, because a
  physical unplug doesn't clear DTR. Unplugging calls `NVIC_SystemReset()`, so
  the node reboots into normal operation. Closing the port keeps the node in
  transfer mode, so another download can follow.
- **`# SLOT` / `# SYNC` records** are written only in SD builds, as decided
  on 2026-11-14.
- **The SD-only functions** (`get_new_log_filename` … `wake_up_sd_card`) are now
  inside `#if SD`, so the flash build doesn't compile them. The SD build is
  unaffected: its firmware is the same size as before (64,856 bytes flash,
  6,752 bytes RAM).
- **The reader (Phase 8)** is `tools/reader/hast_reader.py` (Python 3,
  pyserial). It writes CSV with a header row and the SD build's column
  formatting, verifies the CRC-32, and skips slots whose type byte isn't
  `data_message`.
- **The build switch** is `-D LOG_STORAGE_FLASH=0|1` in
  `[common_env_data]`. The flash build also needs `DEBUG_LOG=0`, which an
  `#error` enforces.

Verified off-hardware: `pio test -e native` (52 tests, 23 new), the reader's
unit tests (11), both configurations build without new warnings, and
`pio check` shows no new findings in the SD configuration. The flash
configuration adds only `sample_time` unread, which applies to any
`DEBUG_LOG=0` build. **Phase 9 (hardware) has not been done.**

## Open questions

- **FR-014 detection-window length** (Phase 7 step 2). Reusing the existing
  10 s `BOOT_SAFETY_DELAY` costs no extra awake time (IC-003). Longer means more
  battery per boot. Blocks Phase 7. **Decision** Longer is OK. Cap this at one minute.
- **UC-002: is the reader started before or after the node is reset?** If after,
  the reader can miss the detection window. Blocks the Phase 7 handshake design. 
  **Decision** The reader is started before the reset. The sequence is: USB connected, 
  reader starts, reset on the leaf node.
- **UC-002 step 5 and interrupted transfers:** what the node does when a
  transfer ends or is cut off: reboot, return to normal operation, or stay in
  transfer mode until unplugged. Blocks Phase 7 step 3. **Decision** Stay in 
  transfer mode until unplugged or reset.
- **FR-013: output format, language, and where the reader lives.** Blocks
  Phase 8. **Decision** In this repo in a subdirectory. Written in Python.
- **Which status bit means "flash full"** (Phase 5 step 4). Options: (a) reuse
  `0x10` (`SD_NO_MORE_NAMES`). It's already persistent, and the flash build has
  no numbered-file rollover, but its meaning would then differ by build.
  (b) Reassign another bit for both builds. (c) Widen `status`, which changes
  the wire format and the main node. Blocks Phase 5. **Decision** use SD_NO_MORE_NAMES
- **`# SLOT` / `# SYNC` diagnostic lines in the flash build** (Phase 4 step 7).
  The node-time-slots work uses them to size guard bands (FR-011, NFR-006).
  Options: (a) record them only in SD builds, which fits ADR-001's "SD is easier
  during development"; (b) add tagged record types to the flash file. Note that
  `data_message_t`'s `type` field is already a tag, so this is possible, but it
  makes the reader and the file sizing more complex. Blocks Phase 4 step 7.
- **Flash part number, exact capacity, and wake timing** (Phases 3 and 4). Read
  `SerialFlash.readID()` / `capacity()` on the bench and check the datasheet.
  This blocks the file size in Phase 4 step 2 and the delay in Phase 3 step 2.
  **Decision** Part number Winbond W25Q16JV. Datasheet in repo.
- **`sizeof(data_message_t)` on the target compiler** (Phase 4 step 1). Blocks
  the file-size calculation and the reader's decoder.
- **Header or magic-number record** (Phase 4 step 6). Now a reader-compatibility
  question. Blocks Phase 4 step 6 and Phase 8 step 3.
  **Decision** Magic number.
- **Requirement wording** (Phase 1). Blocks Phase 1.
- Dropped from the earlier draft: "does `remove()` reclaim space" and
  "cross-reset debug-log offset recovery". The flash build no longer creates
  files repeatedly and has no debug log. Cross-reset recovery is still needed,
  but for the data file, and Phase 4 step 3 covers it.
  **Decision** The new wording is approved.

## Out of scope

- **The erase program** (UC-002 mentions it; there's no FR yet). Phase 4 uses
  `createErasable` so it can be built later without reformatting the chip.
- **Removing the SD code path.** ADR-001 keeps it.
- **A debug log in the flash build.** ADR-001 rules it out. Debug flash builds
  use a hardware probe.
- **Any change to `HAST_lora_main`.** The status byte stays 8 bits and opaque
  there. Option (c) in Open questions would bring the main node into scope.
- **Pinning `paulstoffregen/SerialFlash` to an exact version in
  `platformio.ini`.** It's unpinned today, against CLAUDE.md's convention. That's
  maintenance work, not FR work, so it belongs in a separate `/plan-task`.
- **An NFR for local-storage retention or capacity.** The gap is noted, not
  filled with an invented target.
- **Enclosure changes (IC-007).**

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

**2026-11-14 16:24** — /audit-plan @plans/flash-storage-plan.md
Audit only, no changes. All 14 cited IDs exist, but the plan predated ADR-001,
FR-013–015 and UC-002 and contradicted ADR-001 in five places: debug log moved
to flash, `#if SD` replaced, SD code deleted, a build-time SD/flash choice
declared out of scope, and per-boot numbered files. It also had no phases for
FR-013/014/015. Recommended a full revision through `/plan-feature`.

**2026-11-14 16:24** — /plan-feature revise @plans/flash-storage-plan.md against
ADR-001, FR-013–015 and UC-002.
Rewrote the plan around ADR-001: SD and flash builds selected by one flag, no
debug log in the flash build (enforced with `#error`), one `createErasable`
file whose write position is recovered at boot by binary search for the first
erased record slot, and new phases for FR-015 (flash full), FR-014 (reader
detection inside the existing 10 s `BOOT_SAFETY_DELAY` upload-safety window, so
no extra awake time) and FR-013 (reader). Found from the code that the data log
now also carries `# SLOT`/`# SYNC` text lines from the time-slots work, which
ADR-001 didn't consider, and that all 8 status bits are taken. Both are open
questions rather than decisions. Unpinned SerialFlash is flagged as a separate
task.

**2026-11-14 17:42** — Implement @plans/flash-storage-plan.md
Applied the decisions recorded in Open questions and the four answered during
this session (10 s detection window, CSV with a header row, SLOT/SYNC in SD
builds only, datasheet moved to `docs/datasheets/`), including the approved
Phase 1 wording and filling the FR-013, FR-014 and UC-002 TBDs. Implemented
Phases 2–8. Measuring the struct with the target compiler gave 24 bytes, not
28. Reading the SerialFlash source exposed two hazards the plan missed: the
chip has to be woken before `begin()` after a reset, and `sleep()`/`wakeup()`
leave an SPI transaction open. Both are handled. A physical unplug is detected
from USB start-of-frame packets, because the DTR state survives an unplug.
The SD build's firmware is the same size as before; native tests (52), reader
tests (11) and both builds pass, and `pio check` shows no new SD findings.
Phase 9 hardware verification is not done, and the 30 µs wake delay has not
been checked against the datasheet.

**2026-11-15 11:05** — yes to both (commit the flash-storage work without the
debug edits; log the wake bug with /fix-bug on `jhrg/flash-wake-after-standby`)
Bench testing (Phase 9, partial) showed the flash build hangs on the second
cycle: after waking from standby the flash chip doesn't answer, and
SerialFlash's busy-wait has no time limit. That is a bug against this
implementation, so it gets its own BUG entry and branch, not more phases here.
The reader downloaded 60 records end to end. The 3 µs wake time is now checked
against the datasheet (Rev G). `platformio.ini` is committed with SD-build
defaults; the bench settings stay local only.
