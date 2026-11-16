<!-- CONTRACT: WHY things are the way they are. Never a log of what happened (that's
     git history / plans/) — only calls that could plausibly have gone another way,
     with the reasoning captured so it isn't re-litigated from scratch in six months. -->

# Decisions

Convention: `ADR-###`, sequential, never renumbered. A superseded decision stays in
the file with `Status: Superseded by ADR-0XX` — the reasoning that led somewhere wrong
is often as useful later as the reasoning that led somewhere right.

---

## ADR-EXAMPLE — Use a time-limited link, not a one-time code, for password reset

*(delete this section once you've seen the shape)*

**Date:** YYYY-MM-DD
**Status:** Accepted

**Context:** Password reset needed a mechanism that works from any device, including
one the user isn't currently signed in on.

**Decision:** Emailed link with a signed, expiring token, rather than a numeric code
entered back into the original device.

**Alternatives considered:**
- Numeric code — simpler to implement, but assumes the user is on the same device
  they requested from, which broke for a chunk of support tickets historically.

**Consequences:** Reset flow now depends on transactional email deliverability, which
becomes a new failure mode to monitor (see IC-EXAMPLE if a related constraint exists).

**Related:** FR-001, UC-EXAMPLE

---

## ADR-001 — Store measurements in onboard flash as binary records, with SD card kept as a compile-time alternative

**Date:** 2026-11-14
**Status:** Proposed

**Context:** The leaf node stores each reading locally as a backup in case LoRa
delivery to the main node fails (FR-002, UC-001). That backup has been an SD card,
which has proven error-prone and adds cost (IC-008). The RocketScream Mini Ultra Pro
V3 has a 2 MB SPI flash chip on board (`FLASH_CS`), already wired but unused.
`docs/deep-dives/flash-sample-capacity.md` shows 2 MB holds ~8.6 years of hourly
readings as 28-byte binary records, but only ~3.9–5.2 years as today's CSV text.

**Decision:** Add onboard flash as a local storage medium, selected at compile time
alongside the existing SD card path (generalizing the current `#if SD` switch in
`src/leaf_node.cc`). In the flash build:
- Readings are stored as fixed-size binary records (a raw `data_message_t` dump,
  28 bytes, per `plans/flash-storage-plan.md`) in a single fixed-size, preallocated
  file.
- There is no debug log; on-device debugging uses a hardware probe instead.
- When the file is full, the node stops writing to flash, keeps sending readings to
  the main node, and sets a "flash full" status code.

The SD build keeps its current behavior, including the SD debug log (FR-009).

**Alternatives considered:**
- Keep SD only (status quo) — SD cards are error-prone and expensive.
- Flash only, removing the SD code — SD is easier to work with during development
  (cards can be pulled and read directly), and abandoning SD cards entirely isn't a
  settled call yet.
- CSV text on flash — ~3.9 yr worst case vs ~8.6 yr for binary; binary chosen to
  save space.
- Keep the debug log on flash — the debug log grows ~4× faster than the CSV data log
  (58 KB vs 13.8 KB in field-trial data); data plus debug would fill 2 MB in about
  1 year, short of NFR-002. A probe is preferred for debugging.

**Consequences:**
- Flash data can't be read by pulling a card; it needs a desktop reader program and
  boot code that detects the reader without breaking firmware upload (new FRs TBD).
- Two storage paths to build and test, with different on-device formats (binary on
  flash, CSV on SD).
- FR-002, FR-009 and FR-010 name the SD card and need rewording, superseding, or
  scoping to the SD build.
- Once flash is full, local backup stops; readings the main node doesn't acknowledge
  after that point are lost. The status bit and reporting path are TBD (FR-010).
- `plans/flash-storage-plan.md` needs revising: Phase 2 replaces `#if SD` rather
  than keeping both, and Phase 4 keeps a debug log on flash — both conflict with
  this decision.

**Related:** FR-002, FR-009, FR-010, UC-001, NFR-001, NFR-002, IC-001, IC-008,
`plans/flash-storage-plan.md`, `docs/deep-dives/flash-sample-capacity.md`

---

## ADR-002 — Store each flash record in a 32-byte slot, with the bytes past the 24-byte record reserved

**Date:** 2026-11-15
**Status:** Accepted

**Context:** The flash build stores each reading as a raw 24-byte `data_message_t`
dump, one per slot, so slot size equals record size (ADR-001 gives 28 bytes; the
record is actually 24). The W25Q16JV programs in 256-byte pages, and 256 is not a
multiple of 24, so about one slot in eleven crosses a page boundary. SerialFlash
writes such a slot as two page programs and, between them, waits on the chip with no
time limit. A chip that stops answering mid-record (BUG-005 fault test, 2026-11-15)
then hangs the node. Separately, it seems likely the node will measure and record
more per reading than today's record holds.

**Decision:** Each record occupies a 32-byte slot. The record itself stays 24 bytes,
unchanged; the remaining 8 bytes of each slot are reserved, written as `0x00`, and
ignored by the reader. The header slot is 32 bytes too, and the flash data file
format version goes to 2. Because 32 divides 256 and the data file starts on a
block boundary, no slot crosses a page, so every record is written in a single page
program. Using the reserved bytes needs a new record definition, brought in with its
own feature and requirement; this decision only reserves the space.

**Alternatives considered:**
- Keep 24-byte slots and split each write at the page boundary in the firmware, with
  a time-limited wait between the parts — fixes the hang and keeps capacity, but
  leaves no room to grow the record and keeps the split logic in the write path.
- Patch or replace SerialFlash's write so it never waits without a limit — touches a
  third-party library (unpinned, separate task) and still leaves no room to grow.
- A larger slot (64 bytes) — more growth room but halves capacity to ~3.6 years,
  near NFR-002's > 2 years stretch target with no stated need for that much space.

**Consequences:**
- Capacity falls from 84,649 to 63,487 hourly records (about 9.7 to 7.2 years; the
  file is 2 MB less one 64 KB block). Still well beyond battery life (NFR-001,
  NFR-002).
- On-flash format changes: a node with a version-1 file refuses to append to it, so
  each flash node must have its data downloaded and its flash erased once.
- The reader must accept 32-byte slots, decode the first 24 bytes, and discard the
  reserved bytes.
- The firmware must keep the no-straddle property: slot size must divide the page
  size, and the data file must start on a page boundary (checked at build time and
  at boot).
- Adding data to the record later means a new record definition, format version,
  and reader update.

**Related:** ADR-001, BUG-005, FR-002, FR-013, NFR-001, NFR-002,
`plans/bugfix-flash-wake-after-standby-plan.md`

---
