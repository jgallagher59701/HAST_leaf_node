<!-- CONTRACT: what the system must DO. One row per requirement. IDs are permanent —
     never renumbered or reused. Dropped requirements get Status: Deprecated /
     Superseded, not deleted. Delete the _EXAMPLE_ row once you've seen the shape. -->

# Functional Requirements

Convention: `FR-###`, zero-padded, assigned sequentially by next-highest-number.
Priority: `Must` / `Should` / `Could` (MoSCoW). Status: `Proposed` / `Approved` /
`Implemented` / `Deprecated` / `Superseded by FR-0XX`.

| ID | Requirement | Priority | Related Use Cases | Status |
|---|---|---|---|---|
| FR-001 | Leaf node reads temperature and humidity from the SHT30/31 sensor each wake cycle | Must | UC-001 | Implemented |
| FR-002 | Leaf node logs each reading to local storage (SD card or onboard flash, selected at compile time — ADR-001) | Must | UC-001 | Implemented |
| FR-003 | Leaf node transmits each reading to the main node over LoRa using a reliable (acknowledged) datagram | Must | UC-001 | Implemented |
| FR-004 | Leaf node wakes on a scheduled interval via RTC standby/sleep (default: top of the hour; a once-per-minute mode exists for testing) | Must | UC-001 | Implemented |
| FR-005 | Leaf node synchronizes its clock from the main node via a time request/response exchange | Should | UC-001 | Implemented |
| FR-006 | Leaf node reports battery voltage alongside sensor data | Should | UC-001 | Implemented |
| FR-007 | Each leaf node has a unique, compile-time node address distinguishing it from other leaf nodes and from the main node | Must | UC-001 | Implemented |
| FR-008 | Leaf node supports a debug mode that can route diagnostics over USB serial or over LoRa | Could | | Superseded by FR-009 |
| FR-009 | Leaf node writes debug diagnostics to a log file on the SD card when debug mode is enabled (SD build only — ADR-001) | Must | UC-001 | Implemented |
| FR-010 | Leaf node reports hardware/local-storage errors to the main node over LoRa when they occur | Should | UC-001 | Proposed |
| FR-011 | Leaf node N (NODE_ADDRESS 1–15) performs its hourly LoRa exchange with the main node within a 5 s slot starting at minute N−1, second 0 of the hour (staggered schedule) | Should | UC-001 | Proposed |
| FR-012 | Leaf node N (NODE_ADDRESS 1–15) performs its hourly LoRa exchange with the main node within a 5 s slot starting 5·(N−1) s after a common start time in the hour, so all 15 slots fall within one 75 s window (grouped schedule) | TBD | UC-001 | Proposed |
| FR-013 | A desktop reader program, running on a laptop/desktop connected to the leaf node over USB, downloads the stored measurement records from the leaf node's flash and writes them out as CSV with one header row naming the columns (ADR-001) | Must | UC-002 | Proposed |
| FR-014 | At boot, the leaf node detects a connected reader program within 10 seconds and enters a data-transfer mode; if no reader is detected it continues normal boot, and firmware upload via PlatformIO works in either case (ADR-001) | Must | UC-002 | Proposed |
| FR-015 | When the flash data file is full, the leaf node stops writing records to flash, continues sending readings to the main node over LoRa, and sets a "flash full" bit in the status byte it sends (ADR-001) | Must | UC-001 | Proposed |

<!-- Add new rows via /new-requirement, or by hand — keep the table format. Each
     requirement should be a single testable statement, not a paragraph. If it needs
     a paragraph, it's probably a use case (docs/requirements/use-cases.md) with this
     as one of its acceptance criteria. -->
