---
description: Interview the user to record an architecture/design decision as a new ADR-### entry in DECISIONS.md
argument-hint: (optional) short title of the decision
---

Record a new architecture/design decision (`ADR-###`) in
`docs/decisions/DECISIONS.md`.

An ADR captures **why** a call was made — only for calls that could plausibly have
gone another way. It is not a log of what happened (that is git history and
`plans/`). If what the user describes is really a requirement (`/new-requirement`),
a constraint (`IC-###`), a bug, or a task, say so and suggest the right command
instead of forcing it into ADR shape.

## Steps

1. **Read `docs/decisions/DECISIONS.md` in full.** Learn the entry format from the
   existing entries (and the `ADR-EXAMPLE` template, if still present) — match it
   exactly rather than reconstructing it from memory.

2. **Compute the next ID.** Find the highest existing `ADR-###` number, ignoring
   `ADR-EXAMPLE`. The new ID is one higher, zero-padded to 3 digits (`ADR-001` if
   none exist). Never reuse a number that was superseded or deprecated.

3. **Interview for the fields — do not guess any of them.** If `$ARGUMENTS` gives a
   title, use it as the starting point. Ask in as few messages as practical:
   - **Title:** a short statement of the decision itself (e.g. "Store samples in
     on-board flash, not only on SD"), not just the topic.
   - **Context:** the problem or force that made a decision necessary.
   - **Decision:** what was chosen.
   - **Alternatives considered:** each alternative and why it was not chosen. If the
     user says there were none, ask once whether any option was ruled out; if still
     none, write `None recorded` — and note that a decision with no plausible
     alternative may not need an ADR.
   - **Consequences:** what this commits the project to, new failure modes, follow-on
     work.
   - **Status:** `Proposed` or `Accepted` (default to asking, not assuming).
   - **Related:** FR/NFR/UC/IC/BUG/TASK/ADR IDs and plan or deep-dive files this
     decision touches.
   - **Supersedes:** whether this replaces an earlier ADR.
   - **Date:** today's date unless the user says the decision was made earlier.

   Any field the user doesn't know yet gets `TBD`. TBD is honest and greppable; a
   plausible guess reads as settled fact to the next session. You may *suggest*
   Related IDs you found in the docs, but the user confirms them.

4. **Verify every Related ID exists.** `grep -rn` each one across `docs/` and
   `plans/`. Report any ID that has no definition — don't silently drop it and don't
   silently keep it; ask the user.

5. **Check for conflicts.** If the decision contradicts an existing `IC-###` or an
   `Accepted` ADR that it doesn't explicitly supersede, say so plainly and ask how to
   proceed (per CLAUDE.md: never redesign around or ignore an IC silently).

6. **Show the drafted entry before writing it**, formatted exactly like the existing
   entries (same bold field labels, same order, `---` separator between entries).

7. **On confirmation, write it:**
   - Append the entry at the end of `DECISIONS.md`. Do not edit other entries'
     content.
   - **Exception — supersession:** if this ADR supersedes `ADR-0NN`, change only
     that entry's `**Status:**` line to `Superseded by ADR-<new>`, after showing the
     user the one-line change. Never delete or rewrite the superseded entry.
   - If `ADR-EXAMPLE` is still in the file, ask whether to remove it now that a real
     entry exists (its own text says to delete it once seen). Don't remove it
     unasked.

8. **Report the new ID back**, and mention `/trace ADR-###` to see what references
   it. If Related included a plan, suggest citing the ADR in that plan where the
   decision is applied.
