<!-- CONTRACT: actor-driven flows through the system. Each use case is what ties
     functional requirements together into something a real user actually does.
     Delete the _EXAMPLE_ use case once you've seen the shape. -->

# Use Cases

Convention: `UC-###`. Each use case follows the template below. Link related `FR-###`
/ `NFR-###` IDs at the bottom so `/trace` can find them in both directions.

---

## UC-001 — Leaf node completes a scheduled measurement and report cycle

**Actor(s):** Leaf node (autonomous, unattended); Main node (receiver)

**Trigger:** RTC standby timer wakes the leaf node at its configured schedule (default:
top of the hour; once-per-minute in test mode)

**Preconditions:** Leaf node is deployed in the field, powered by battery, with local
storage (SD card or onboard flash, per build — ADR-001) and LoRa transceiver present
and functioning; main node is reachable over LoRa

**Main flow:**
1. Leaf node wakes from standby (FR-004)
2. Leaf node reads temperature and humidity from the sensor (FR-001)
3. Leaf node reads its battery voltage (FR-006)
4. Leaf node logs the reading to local storage (FR-002)
5. Leaf node transmits the reading to the main node as a reliable LoRa datagram
   (FR-003), tagged with its node address (FR-007), within the transmit slot
   assigned by its node address (FR-011 staggered schedule; FR-012 grouped
   schedule once adopted)
6. Leaf node periodically synchronizes its clock from the main node via a time
   request/response exchange (FR-005), inside the same transmit slot (FR-011,
   FR-012)
7. Leaf node returns to standby until the next scheduled wake

**Alternate / exception flows:**
- LoRa transmission is not acknowledged → reading remains in local storage
  (FR-002 already satisfied independent of delivery); node proceeds to standby per
  NFR-005's dropped-transmission allowance
- Debug mode enabled → diagnostics are additionally routed over USB serial or LoRa
  (FR-008) instead of, or alongside, normal operation
- Flash build, flash data file full → reading is not stored locally, is still
  transmitted to the main node, and the "storage full" status bit is set (FR-015)

**Postconditions:** Reading exists in local storage (unless flash is full, FR-015);
reading has been transmitted to the main node (subject to the delivery-reliability
target); leaf node is back in standby, drawing minimal power until the next wake

**Related requirements:** FR-001, FR-002, FR-003, FR-004, FR-005, FR-006, FR-007,
FR-008, FR-011, FR-012, FR-015, NFR-001, NFR-002, NFR-003, NFR-004, NFR-005, NFR-006,
IC-001, IC-002, IC-003, IC-004, IC-005

---

## UC-002 — Operator downloads stored measurements from a leaf node

**Actor(s):** Operator (person with a laptop/desktop); Reader program (FR-013); Leaf
node

**Trigger:** Operator connects the leaf node to a laptop/desktop over USB, starts the
reader program, then resets the leaf node (in that order)

**Preconditions:** Leaf node is running a flash-storage build (ADR-001); node has
either been brought in from the field or is being read on site with a laptop; reader
program is installed on the computer

**Main flow:**
1. Leaf node boots and detects the reader program (FR-014)
2. Leaf node enters data-transfer mode (FR-014)
3. Reader program requests and receives the stored records from flash (FR-013)
4. Reader program writes the records out as CSV with a header row (FR-013)
5. Leaf node stays in data-transfer mode until it is unplugged or reset

**Alternate / exception flows:**
- No reader detected at boot → node continues normal boot (FR-014)
- Operator uploads new firmware instead → upload proceeds normally (FR-014)
- Transfer is interrupted (e.g. cable pulled) → leaf node leaves data-transfer mode
  and reboots into normal operation; operator repeats the download
- Flash was full (FR-015) → records are downloaded as usual; erasing the flash is
  done by a separate erase program, not the reader (no requirement yet)

**Postconditions:** Operator has the records on the computer; flash contents are
unchanged by the reader; leaf node is in data-transfer mode until unplugged or
reset, then resumes normal operation

**Related requirements:** FR-013, FR-014, FR-015, IC-001, IC-003, IC-004, ADR-001

---

<!-- Copy the template above for each new use case. Sequential UC-### heading,
     same subsection order, so /trace can parse it. -->
