<!-- This file is auto-loaded by Claude Code at the start of every session in this
     repo. It is a CONTRACT, not a log. If you're an editor here to update it, keep
     it short — it earns its place by being read every session, not by being complete. -->

# CLAUDE.md — `HAST-leaf-node`

**What this project is:** The HAST leaf node - the node uses LoRa to send data to a HAST main node

This repo contains the source code for the 'leaf node' of a system of in situ soil
temperature measurement devices. Each 'leaf node' combines a temperature and humidity
sensor with a ARM M0-based MCU, a LoRa transceiver, and an SD card. The leaf node 
reads the temperature, store the reading on the SD card and then sends that same data
to a 'Main node' over the LoRa. The main node serves as a hub to collect data from one
or more leaf nodes.

This repo plans work from written requirements, not from conversation memory or
assumption. Requirements, use cases, and constraints live in `docs/`. Plans that
Claude produces live in `plans/`. Every plan traces back to specific requirement IDs.
If a request has no requirement backing it, that's a signal to add one — not to
infer one silently.

## Read before planning anything

| File / folder | Holds |
|---|---|
| `docs/requirements/functional-requirements.md` | What the system must do — `FR-###` |
| `docs/requirements/non-functional-requirements.md` | Quality attributes & targets — `NFR-###` |
| `docs/requirements/use-cases.md` | Actor-driven flows — `UC-###` |
| `docs/constraints/implementation-constraints.md` | Hard boundaries on *how* — `IC-###` |
| `docs/decisions/DECISIONS.md` | Why past calls were made — `ADR-###` |
| `docs/bugs/BUG-LOG.md` | Deviations from intended behavior, report through root cause — `BUG-###` |
| `docs/tasks/TASK-LOG.md` | Scoped maintenance/engineering work not tied to a feature or bug — `TASK-###` |
| `docs/deep-dives/` | Persisted findings from code investigations, one file per question |
| `plans/` | Output: one plan file per feature or bug fix, each citing the IDs above |

Read the requirement and constraint docs **in full** before drafting or revising a
plan — don't rely on what they said earlier in the session, they may have changed.

## ID conventions

- IDs are `PREFIX-###`, zero-padded to 3 digits, assigned sequentially, **never reused
  or renumbered**. If a requirement is dropped, mark it `Status: Superseded by FR-0XX`
  or `Status: Deprecated` — don't delete the row. History is part of why traceability
  works.
- Prefixes: `FR` functional requirement, `NFR` non-functional requirement, `UC` use
  case, `IC` implementation constraint, `ADR` architecture/design decision, `BUG` a
  logged deviation from intended behavior, `TASK` a scoped maintenance/engineering
  task that is neither new capability nor a correction.
- Every plan phase or major step should cite the ID(s) it satisfies, e.g. `(FR-012,
  UC-003)`. A step with no citation is either scope creep or an uncaptured
  requirement — flag it, don't quietly do it.
- `BUG-###` is a different kind of ID from the rest: it doesn't describe intended
  behavior, it describes a *violation* of it (against an existing FR/NFR/UC where one
  exists, or against an undocumented assumption when it doesn't). Don't force a bug
  into a feature plan's shape — see `plans/_template-bugfix.md`.
- `TASK-###` is a third kind of ID: neither new capability like an FR/NFR/UC nor a
  correction like a BUG — scoped engineering work (dependency bumps, removing dead
  code or stale compile-time directives, retrofitting tests onto code that predates
  them) that doesn't need requirement backing to be legitimate. Don't force it into
  a feature or bugfix plan's shape — see `plans/_template-task.md`.

## The core discipline: don't invent

- If you can't find a requirement backing a feature request, say so and offer to run
  `/new-requirement` rather than writing a plausible-sounding requirement yourself.
  A plan built on an invented requirement looks identical to one built on a real one
  until it's too late to matter.
- If a field is unknown during an interview (priority, target metric, actor), leave
  it as `TBD` rather than guessing. A gap is honest; a plausible guess reads as fact
  later.
- If a proposed plan would violate an implementation constraint (`IC-###`), **say so
  explicitly** and ask how to proceed. Don't silently comply with the constraint by
  redesigning around it without flagging the tension, and don't silently ignore it.

## Work logging

Every plan, task, or bug touched in response to a user prompt gets a work-log
entry: a date/time stamp, the prompt that drove the work, and a short summary of
the reasoning behind what was concluded or decided. One entry per prompt — don't
merge several prompts into one entry, and don't skip an entry because nothing
changed (say so in the summary instead).

**Where the entry lives — per-item, not one running file:**
- Plan work → a `## Work Log` section at the bottom of that plan's file in
  `plans/`.
- Bug work → a `**Work Log**` subsection inside that bug's own entry in
  `docs/bugs/BUG-LOG.md`.
- Task work → a `**Work Log**` subsection inside that task's own entry in
  `docs/tasks/TASK-LOG.md`.

**Entry format:**
```
**YYYY-MM-DD HH:MM** — <the user's prompt, verbatim or lightly trimmed for length>
<2-4 sentence summary of the reasoning: what was concluded/decided and why>
```

**Read policy:** these work logs are *not* part of the "read in full before
planning" list above — they're historical record, not requirements. Open one only
when explicitly asked to review history on an item, or when resuming work on it
after a gap. Don't let a growing work log inflate the context cost of routine
planning.

## Branch & working-tree discipline

Before making any change for a plan, task, or bug — a new plan file, a BUG-LOG or
TASK-LOG entry, a work-log entry, or code — the working tree must be clean and the
change must happen on its own branch, never directly on `main`. This applies
uniformly to docs and code: drafting a plan, logging a bug/task, and implementing
one all happen on that item's branch.

- **Check first:** run `git status` before touching anything. If there are
  uncommitted edits, stop and ask the user whether to commit, stash, or discard
  them — don't layer new work on top of an already-dirty tree.
- **One branch per item:** before the first edit, confirm whether an existing
  branch already covers this item or a new one is needed. Name new branches
  `jhrg/<slug>`, matching the existing convention (e.g. `jhrg/sd-debug-log`) — a
  short kebab-case description of the plan/task/bug, not the raw ID.
- **Always ask before creating or switching branches** and confirm the name with
  the user first, even when the tree is clean — creating/switching branches
  changes shared git state, so it's never done silently.

## Custom commands available in this repo

| Command | Does |
|---|---|
| `/init-planning` | First-time setup: interviews you and seeds the requirement docs for an existing or new codebase |
| `/plan-feature <name or description>` | Reads the requirement docs, drafts a phased implementation plan in `plans/`, citing IDs throughout |
| `/fix-bug <description or BUG-###>` | Logs a bug (or resumes one), investigates root cause read-only, drafts a bugfix plan |
| `/deep-dive <area or question>` | Read-only investigation of existing code; checks it against the requirement docs and saves findings |
| `/new-requirement` | Interviews you to add a new FR / NFR / UC / IC entry with the next sequential ID |
| `/new-decision [title]` | Interviews you to record an architecture/design decision as the next `ADR-###` in `DECISIONS.md` |
| `/plan-task <description or TASK-###>` | Logs a maintenance/engineering task (or resumes one) and drafts a plan for it |
| `/trace <ID>` | Reports everywhere an ID is referenced — docs, plans, code — and flags orphaned requirements |
| `/audit-plan <plan file>` | Checks a plan's ID citations against the requirement docs; reports gaps and coverage, changes nothing |

## Plan mode

For anything nontrivial, prefer Claude Code's built-in plan mode (`Shift+Tab` twice)
combined with `/plan-feature` — read the requirements, think through the approach, and
present the plan before touching code. Read-only research and planning shouldn't need
write access to the codebase.

## Conventions — Arduino / PlatformIO (C/C++)

**Stack:** C++14 (bump to C++17 only if every target board's toolchain supports it —
check before assuming), Arduino framework via PlatformIO. Target board: RocketScream
Mini Ultra Pro V3 (SAMD21, ARM M0, 32 KB RAM), PlatformIO `board = zeroUSB`. This is
currently the only supported board — the code is not written to be portable to other
MCUs.

### Project layout & `platformio.ini`

- Pin exact versions: `platform = espressif32@6.x.x`, not a bare `platform =
  espressif32`. An unpinned platform/toolchain update is a silent way to break a build
  that worked yesterday.
- One `[env:...]` per physical target, plus a `[env:native]` (no `board =`, host
  compiler) for anything hardware-independent — this is what makes off-device unit
  testing possible at all.
- Build flags: `-Wall -Wextra` always on; move to `-Werror` once the codebase is
  warning-clean, and don't silence a warning with a pragma without a comment saying
  why.
- Keep algorithmic/business logic in plain C++ (`lib/` or `src/`) that does **not**
  include `Arduino.h`. Confine `Arduino.h`, `digitalRead/Write`, `Serial`, `Wire`,
  `SPI`, etc. to a thin hardware-adapter layer. Logic that doesn't touch a register
  directly has no business including the Arduino core.

### Language & style

- No exceptions, no RTTI — this matches the Arduino core's default
  `-fno-exceptions -fno-rtti` build. Report failure with status codes / enums, not
  `throw`.
- Fixed-width integer types (`uint8_t`, `int16_t`, `uint32_t`, ...) for anything tied
  to register widths, protocol fields, EEPROM/flash layout, or wire formats. Plain
  `int`/`long` are fine for loop counters and ordinary arithmetic, nowhere else.
- No dynamic allocation after `setup()` on RAM-constrained boards (classic AVR,
  SAMD21, anything in the 2–32 KB RAM range): no `new`, no `malloc`, no `String`
  concatenation in a loop. Heap fragmentation on a device with a few KB of RAM is a
  real, field-reported failure mode, not a style nitpick. Use fixed-size buffers or
  `std::array` instead. On boards with a real heap (ESP32, Teensy, etc.) this relaxes,
  but allocation still never happens inside an ISR or a tight timing loop.
- Avoid Arduino `String` in library/logic code — use `char[]` buffers or fixed spans.
  `String` is acceptable in top-level sketch glue code, not in reusable modules.
- Long string literals and lookup/constant tables go in flash (`PROGMEM`, `F()`) on
  AVR targets rather than RAM; skip this where the target has ample RAM and no flash
  pressure.
- Every variable shared between an ISR and the main loop is `volatile`. ISRs do the
  minimum possible work (set a flag, copy a value) and defer everything else to
  `loop()`.
- No blocking `delay()` in library code or anywhere with concurrent responsibilities —
  use `millis()`/`micros()`-driven state machines so multiple timed behaviors can
  coexist without starving each other.
- Pin numbers and board-specific constants are named `constexpr`s in one place (e.g.
  `pins.h`), never magic numbers scattered through `.cpp` files.

### Testing

- Hardware-independent logic gets a unit test under `test/`, using PlatformIO's
  Unity-based runner against `env:native` (`pio test -e native`) — tests run on the
  host, no board required.
- Anything that must touch real silicon to verify gets a fake/mock behind the
  hardware-adapter interface; on-target runs (`pio test -e <board>`) are for
  integration checks, not for exercising every logic branch.
- New logic-layer code isn't done without a native test. A bug fix isn't done without
  a regression test that fails before the fix and passes after.

### Static analysis & formatting

- `pio check` runs clean (cppcheck/clang-tidy backend) before a change is considered
  finished, or a new warning is justified inline with a comment.
- `clang-format` (config committed to the repo) is the formatting source of truth —
  don't hand-format around it.

### Documentation

- Every public function/class in `lib/` gets a one-line comment: what it does, units
  where relevant, and any hardware precondition (e.g. "call after `Wire.begin()`").
