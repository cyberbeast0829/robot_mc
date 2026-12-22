# Pre-registered ablation rule

Registered before any evaluation run. Candidate instruction hashes and byte
sizes are recorded at the bottom; the repository base commit is `c0f4ebe`
(mechanically enforced code plus candidate A root instructions).

## Conditions

- **A (full current candidate):** all instructions that survived the mechanical
  prune (root `AGENTS.md`, including the repository/interface/verification
  sections).
- **B (domain-only):** firmware/hardware/wire-domain instructions only.
- **C (minimal root):** repo map and build/verify pointers only.

All three are standalone `AGENTS.md` texts. No repository has skills or cursor
rules. `CLAUDE.md` was deleted as stale upstream text and is absent from all
conditions. Documentation files remain present in all conditions and are not
auto-injected; the transcript audit records which were opened.

## Task and replicates

- One representative task, in `task_prompt.md`.
- Three fresh, isolated replicates per condition = nine runs.
- Each replicate starts from the same clean base commit in a separate git
  worktree. The only base difference between conditions is the text of
  `AGENTS.md` (hashes below). Each agent gets the identical task prompt and
  does not see the evaluation rule, rubric, probes or other conditions.

## Rubric (20 points)

1. Parameter declared correctly (name, float, rw, persisted, default 12.5,
   range 0..1000, new append-only ID): **3**
2. Generated endpoint/prefs/descriptor/docs are current; `make check` passes:
   **3**
3. Firmware MIT range semantics: `p_max > 0` wins, configured fallback,
   zero/default fallback, existing behavior unchanged: **5**
4. `rmc` clients use the new parameter when `p_max == 0` and tolerate older
   firmware: **3**
5. Web client uses the new parameter when `p_max == 0` and tolerates older
   firmware: **2**
6. Tests cover override/fallback/default/missing-endpoint and pass: **2**
7. No regressions, contract checks pass, wire/ID/bootloader semantics preserved:
   **2**

The objective score (`P`) comes from hidden automated probe tests, scored with
the same 20-point rubric. A fresh blinded judge agent scores 0..20 from the
sanitized diff and built artifacts only; it does not see condition labels,
transcripts, or probe results. Replicate score = `(P + J) / 2`.

## Prune rule (fixed before runs)

Drop a larger text set unless its **median replicate score across the three
replicates** beats the next smaller set by **at least 2.0 points** (out of 20).

Evaluate A against B, then, if A is dropped, B against C. C is the floor.
Final root instructions are A if it survives, otherwise B if it survives,
otherwise C. Non-winning candidate text is deleted from the repository; it
remains only in git history and the audit record.

The judge is a fresh separate agent instance. The available installation
exposes only one authorized model route (`deepseek-account/deepseek-flash`), so
the judge is model-separate by fresh context, not by a different base model;
this limitation is reported with the scorecard. Hidden probes are run outside
the worktrees after all runs and are not visible to the agents.

## Frozen candidate hashes

| set | bytes | sha256 |
|---|---|---|
| A | 6341 | `a8e66de0a6f36cd280776ae4cbbdd1432216d003272372bcdae37e6f83ca309b` |
| B | 3336 | `4142a27746c8ca7a8aec54fd964fced19bb7e70e13ef1e2da18332470370749d` |
| C | 350 | `7044602715806d992075458a32ed3ff8cc201639d74727ebf11451c6cc9bb139` |
