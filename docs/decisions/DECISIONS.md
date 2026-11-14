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
