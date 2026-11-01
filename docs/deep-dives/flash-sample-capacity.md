# Deep Dive: Temperature/humidity sample capacity on the onboard flash chip

**Date:** 2026-10-31

**Question:** How many temperature & humidity samples could be stored in the
RocketScream's onboard flash memory, assuming no debug information is stored
there? Compare plain ASCII, binary, and bit-packed ("compressed") encodings.
Temperature range: -100°C to +100°C. Humidity range: 0-99%. Storage doesn't
need to encode metadata (timestamp, node ID, etc.) — that's a reader program's
job, developed elsewhere.

This is a standalone capacity analysis, not a design decision — it doesn't
change any code or requirement, and doesn't commit to an encoding. It's meant
to inform the open "max file size / overflow behavior" question in
`plans/flash-storage-plan.md` (Phase 3).

## Capacity assumption

`src/leaf_node.cc:93` comments `FLASH_CS` as "CS for 2MB onboard flash on the
SPI bus." NOR flash chips are specified in binary units, so this analysis
assumes **2,097,152 bytes (2 MiB = 2²¹ bytes)** — the capacity of a standard
16 Mbit part (e.g. a W25Q16-class chip), not confirmed against an actual
datasheet (same gap already flagged in `plans/flash-storage-plan.md`'s Open
Questions). If the chip is actually sized in decimal MB (2,000,000 bytes), all
figures below shrink by ~4.6% — not enough to change any conclusion.

Per the prompt, these figures are **raw payload bytes only** — no filesystem/
directory overhead is subtracted. In a real implementation, `SerialFlash`'s own
directory entries and whatever fixed-offset addressing scheme is chosen would
consume some of this budget; that's a separate, much smaller cost (bytes, not
a meaningful fraction of 2 MiB) and is out of scope here.

## Scope note: this is a narrower record than the leaf node logs today

The current on-SD log line (`log_data()` output, e.g. `"5, 1, 1791589285, 334,
0, 1866, 3648, 0x00"`) carries node, message count, epoch time, temp,
humidity, battery, tx duration, and status — matching `packet_t`
(`lib/soil_sensor_common/data_packet.h`). This analysis is explicitly narrower,
per the prompt: temperature + humidity only, no timestamp, no sequence number,
no status. That's a deliberately different (more minimal) data model than
what's written today, not a description of current behavior.

**Practical implication worth flagging:** without a per-record timestamp or
sequence number, a reader can only assign wall-clock times to samples by
assuming a fixed sample interval (FR-004's hourly default) from some anchor
point (e.g., file-creation time) and assuming no dropped/missed samples in
between. That assumption-dependent reconstruction is a real cost of leaving
metadata out, not a free simplification — worth keeping in mind if this scheme
is ever actually implemented, though resolving it is outside this deep dive.

## Encoding schemes compared

### 1. Plain ASCII (text, comma-separated, newline-terminated)

- **Fixed-width, worst case:** temp as a sign-padded `"-100.0"`-style field (6
  chars: sign + 3 integer digits + `.` + 1 decimal), `,` delimiter (1 char),
  humidity as 2 zero-padded digits (2 chars), `\n` terminator (1 char) =
  **10 bytes/sample**.
- **Typical/variable-length:** most field values won't hit the ±100°C extreme
  or need padding (e.g. `"23.4,56\n"` = 8 bytes) — **~8 bytes/sample average**,
  not a guaranteed bound.

### 2. Binary (raw fixed-width numeric fields)

- **Matching the current wire-format precision:** `data_packet.h`'s `packet_t`
  already encodes temp as `int16_t` (°C × 100) and humidity as `uint16_t`
  (% RH × 100). Reusing those exact types/precision = **4 bytes/sample**.
- **Integer humidity, per this prompt's stated 0–99% range (no fractional
  percent):** `int16_t` temp (unchanged, still covers ±100.00°C) + `uint8_t`
  humidity (0–99 fits trivially in a byte) = **3 bytes/sample**.

### 3. Bit-packed ("compressed")

Per the prompt's suggestion of using exactly as many bits as the value's range
needs:
- Humidity, 0–99 → needs ⌈log₂(100)⌉ = **7 bits** (2⁷ = 128 ≥ 100).
- Temp at 0.1°C resolution, -100.0 to +100.0 → 2001 distinct values → needs
  ⌈log₂(2001)⌉ = **11 bits** (2¹¹ = 2048 ≥ 2001).
  → **18 bits/sample** (2.25 bytes), packed as a continuous bitstream across
  the whole file (not byte-aligned per record — byte-aligning each 18-bit
  record individually would round up to 3 bytes/sample, erasing the gain
  over scheme 2's plain binary).
- More aggressive variant, whole-degree temp (no decimal), -100 to +100 → 201
  distinct values → **8 bits** (offset-encoded 0–200, 2⁸ = 256 ≥ 201) + 7-bit
  humidity = **15 bits/sample** (1.875 bytes) — trades away sub-degree
  resolution for more headroom; a real tradeoff, not a strictly-better option.

## Results

Total capacity: 2,097,152 bytes = 16,777,216 bits.

| Scheme | Size/sample | Max samples | Years of coverage @ hourly (FR-004 default, 8,760 samples/yr) |
|---|---|---:|---:|
| ASCII, fixed-width worst case | 10 B | 209,715 | 23.9 |
| ASCII, typical variable-length | ~8 B (avg) | ~262,144 | ~29.9 |
| Binary, wire-matching precision (int16 + uint16) | 4 B | 524,288 | 59.9 |
| Binary, integer humidity (int16 + uint8) | 3 B | 699,050 | 79.8 |
| Bit-packed, 0.1°C temp (11 bit) + humidity (7 bit) | 18 bits (2.25 B) | 932,067 | 106.4 |
| Bit-packed, whole-°C temp (8 bit) + humidity (7 bit) | 15 bits (1.875 B) | 1,118,481 | 127.7 |

## Cross-check against requirements

- **NFR-001** (>1 year unserviced field operation) and **NFR-002** (>2 year
  stretch target): every scheme above — including the least space-efficient,
  fixed-width plain ASCII — covers NFR-001 with roughly **24×** headroom and
  NFR-002 with roughly **12×** headroom, at the default hourly sample rate
  (FR-004). **Observation to verify:** raw flash byte capacity does not appear
  to be a binding constraint on the data-only log (no debug info), under any
  of the encodings considered here, for the field-deployment durations these
  NFRs target. The real constraint for `plans/flash-storage-plan.md`'s Phase 3
  "max file size" open question is more likely to come from something other
  than total bytes — e.g. `SerialFlash`'s requirement to declare a file's size
  at creation time, a practical limit on the number of directory entries, or
  NOR flash sector-erase endurance (typically ~100k erase cycles/sector) if a
  wraparound/overwrite scheme is ever used — not evaluated here, flagged as a
  separate concern.
- **IC-001** (RAM-constrained SAMD21, no dynamic allocation after `setup()`):
  not a capacity concern for flash itself, but worth noting if a bit-packing
  scheme (option 3) is ever implemented — packing/unpacking a bitstream needs
  a small fixed-size accumulator buffer, which fits IC-001's fixed-buffer
  requirement without difficulty, just flagging it as a real (if minor)
  implementation detail this analysis doesn't size.
- **SAMPLE_ONCE_PER_MINUTE test mode** (`platformio.ini`): at 60× the hourly
  rate, headroom shrinks a lot — e.g. the 3-byte binary scheme covers only
  **~1.3 years** of continuous once-per-minute sampling instead of ~80. Not a
  concern for its actual purpose (short test runs), but worth knowing it's not
  "free" the way hourly operation is.

## Recompute (2026-10-31): using the full record currently stored, not just temp/humidity

The analysis above deliberately stored only temperature + humidity, per the
original question's framing ("storage does not have to encode metadata...
supplied by a reader program"). This section redoes the same three encoding
categories for **everything actually written to the SD card today** — the
8 fields in `data_message_to_string(&data, false)`'s output (`log_data()`'s
argument at `src/leaf_node.cc:1060`), matching `data_message_t`
(`lib/soil_sensor_common/messages.h:141-151`): `node`, `message`, `time`,
`battery`, `last_tx_duration`, `temp`, `humidity`, `status`. This is a
materially different, more realistic record than the minimal one above, and
the capacity picture changes a lot as a result.

**Note on humidity precision:** unlike the first analysis's simplifying
assumption of integer 0–99%, this recompute uses the field's actual current
wire precision — `uint16_t`, "% relative humidity × 100" — so humidity is
treated as 0–100.00% (0–10000 centipercent), matching what's really encoded
today.

### ASCII — grounded two ways

- **Worst case, bounded by real constraints** (not raw type ceilings where a
  tighter bound exists): `node` 2 digits (IC-005: 1–15), `message` 10 digits
  (`uint32_t` ceiling — no documented bound exists to narrow this), `time` 10
  digits (`uint32_t` epoch; stays 10 digits until year 2286), `battery` 5
  digits (`uint16_t` ceiling — no documented voltage range to narrow it),
  `last_tx_duration` 4 digits (bounded by `WAIT_AVAILABLE` = 5000 ms,
  `src/leaf_node.cc:200`), `temp` 6 digits (`"-10000"`, the ±100.00°C bound
  from the original prompt), `humidity` 5 digits (`"10000"`, 0–100.00%),
  `status` fixed 4 chars (`"0x%02x"`). Plus 7×`", "` separators (14 chars) +
  `\n` (1 char) = **61 bytes/sample**.
- **Observed, measured directly from the repo's own field data**
  (`node_test_data_1.2026/Data51_N_5_Inside.csv` and `Data15_Node_6_Inside.csv`,
  280 real lines total): average **46.2 bytes/line**, max observed 47 bytes —
  not a guess, an actual `awk`-measured figure from real hardware output.

### Binary — two variants

- **Tightly packed** (the 8 fields' current types, back-to-back, no padding —
  same "binary for the numbers" approach as the first analysis):
  1+4+4+2+2+2+2+1 = **18 bytes/sample**.
- **Naive raw struct dump** (`memcpy`-ing `data_message_t` as-is — the
  simplest possible implementation, but wasteful): includes the 4-byte
  `MessageType type` field (always `data_message`/10 for this log — constant,
  arguably metadata a reader could already assume) plus compiler alignment
  padding. Host-compiler-measured (`g++ -std=c++14`, confirmed via
  `offsetof`-style layout, not the actual `arm-none-eabi-g++` target compiler
  — flagged, not asserted as exact): `sizeof(data_message_t)` = **28
  bytes/sample**.

### Bit-packed — only compress fields with a real, derivable bound

Unlike the temp/humidity-only analysis, most of this record's fields have no
documented range to compress against, so inventing one would violate the same
"don't guess a bound" discipline as the rest of this repo's planning work.
Only four fields get a derived, non-arbitrary bit width:

| Field | Bits | Basis |
|---|---|---|
| `node` | 4 | IC-005: addresses 1–15 (2⁴=16≥15) |
| `message` | 32 | no documented bound — kept at full `uint32_t` width |
| `time` | 32 | absolute epoch, no bound without delta-encoding (not requested) |
| `battery` | 16 | no documented voltage range — kept at full `uint16_t` width |
| `last_tx_duration` | 13 | bounded by `WAIT_AVAILABLE` = 5000 ms (2¹³=8192≥5001) |
| `temp` | 15 | ±100.00°C at 0.01°C steps, 20001 values (2¹⁵=32768≥20001) |
| `humidity` | 14 | 0–100.00% at 0.01% steps, 10001 values (2¹⁴=16384≥10001) |
| `status` | 8 | already a minimal bitmask byte |

Total = **134 bits/sample (16.75 bytes)** — only ~7% smaller than the
18-byte tightly-packed binary scheme, because `message`, `time`, and
`battery` (82 of the 134 bits — over 60%) can't be shrunk without either an
invented range or delta/differential encoding against the previous sample,
neither of which was asked for here.

### Results

| Scheme | Size/sample | Max samples | Years @ hourly |
|---|---|---:|---:|
| ASCII, worst case (constraint-bounded) | 61 B | 34,379 | 3.9 |
| ASCII, observed (real field data) | ~46.2 B | ~45,392 | ~5.2 |
| Binary, naive struct dump | 28 B | 74,898 | 8.6 |
| Binary, tightly packed | 18 B | 116,508 | 13.3 |
| Bit-packed (134 bits, only-bounded fields compressed) | 16.75 B | 125,203 | 14.3 |

### This changes the earlier conclusion

The temp/humidity-only analysis found flash capacity wasn't a binding
constraint under *any* encoding (12–24× headroom over NFR-001/002). That
conclusion does **not** carry over to the full current record:

- **ASCII** (today's actual on-SD format) covers NFR-001 (>1yr) with only
  ~4–5× margin and gets uncomfortably close to NFR-002's 2-year stretch
  target at worst-case field values (3.9 yrs — under 2× margin). If
  `plans/flash-storage-plan.md` ports the existing text format to flash
  as-is, per-file capacity becomes a real design parameter, not a
  non-issue.
- **Binary/bit-packed** schemes stay comfortable (8.6–14.3 yrs, 4–7×
  NFR-001's target), but require actually building the structured
  encode/decode path rather than reusing `data_message_to_string()`
  directly.
- The dominant cost is `message` + `time` + `battery` (10 of 18 bytes /
  82 of 134 bits) — fields with no documented range. If capacity ever
  becomes a real constraint, delta-encoding `time` (fixed hourly interval)
  and dropping or shrinking `message` (a reader could infer sequence from
  position) would be the highest-leverage next step — not pursued here
  since it wasn't asked for and isn't yet known to be necessary.

## Caveats

- Figures assume the 2 MiB capacity figure holds and are gated on that being
  confirmed against an actual datasheet (open question already tracked in
  `plans/flash-storage-plan.md`).
- No filesystem/directory overhead subtracted, per the prompt's explicit
  framing — a real implementation would use a small amount less.
- "Typical/variable-length ASCII" (~8 B) is not a guaranteed bound the way the
  other rows are — it depends on the actual distribution of field values, not
  a worst-case figure.
