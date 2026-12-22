# Agent-text audit

Date: 2026-12-20.  Baseline: `c1e7f87` (before cleanup).  Enforcement/test
baseline used by the ablation: `c0f4ebe`.

The inventory covers 15 tracked Markdown documents (593,624 bytes, 8,079
lines) and all claims in them. There are no `SKILL.md` files, no `.cursorrules`
and no `.cursor/rules` directory in the repository. At baseline the two
always-loaded instruction files were `AGENTS.md` (94,589 B) and `CLAUDE.md`
(6,592 B, stale upstream STM32/DRV8323 guidance); `CLAUDE.md` was deleted and
the final root contract is 350 bytes.

## Inventory

Claim rows are in [inventory_claims.csv](inventory_claims.csv); file sizes and
per-file totals are in [inventory_files.csv](inventory_files.csv).

| classification | claims |
|---|---:|
| restates code/types/generated data | 230 |
| mechanically enforceable | 87 |
| irreducible judgement/empirical | 169 |
| stale/false at baseline | 77 |
| vendor documentation (left untouched) | 25 |
| **total** | **588** |

The largest stale clusters were the old firmware/hardware versions, protection
defaults (`torque_lim`, temperature enables), CANopen aliases, the old MIT
torque range, hard-coded endpoint counts/CRCs and test counts, and the
`action` read semantics. Fixes are recorded in the working tree; the inventory
line numbers intentionally refer to `c1e7f87`.

## What became executable

`make check` now runs `tools/repo_contracts.py` and its 14 self-tests. The new
checks turn formerly prose-only invariants into failures:

- `source-parity`: the GNU Make and Keil source/include sets must match.
- `legacy-removed`: deleted STM32F446/DRV8323/HAL files and symbols must stay
  gone.
- `isr-contract`: the 40 kHz ISR call order and the no-print/no-flash/no-block
  rule for known ISR functions; `fault_shutdown()` is register-writes-only.
- `flash-ownership`: only `preference_writer.c`/`flash_writer.c` touch flash;
  the preference save kicks the IWDG and masks interrupts.
- `host-tests-wired`: every `tools/test_*.c`/`test_*.py` has a Makefile entry.
- `memory-layout`: linker, Keil scatter, app origin/length, config pages,
  NO_INIT cookie, vector offset and IWDG-visible RAM layout agree.
- `canopen-contract`: no heap/globals policy, disabled stack features and a
  SHA-256 manifest of every vendored CANopenNode C/H file
  (`tools/canopen_vendor.sha256`).
- `agent-instructions`: `AGENTS.md` size budget and valid Makefile targets /
  paths.
- `text-links`: relative Markdown links in the root docs resolve.
- `docs-versions`: firmware/hardware/EDS/protocol/schema versions, `rmc`
  version and the documented endpoint count/CRC must match code.

`Core/Inc/lookup.h` also has a compile-time assertion for the 513-entry sine
table. The existing generators (`make endpoints`, `make canopen`,
`make web-meta`) remain the checks for generated artifacts; `make check` runs
them with the new contracts.

## Documentation prune

`docs/DEV.md` was condensed from 244,684 bytes to 82,018 bytes. The deadtime
literature/GitHub survey moved to
[`docs/research/deadtime_compensation.md`](../../docs/research/deadtime_compensation.md);
the old manual remains available in git history. Generated tables, exact
test/count lists, file-responsibility tables, dated bench logs and incident
stories were removed; safety rationale, design reasons, compatibility rules
and the release/test procedure were kept. `docs/USER.md` and the tool READMEs
were corrected for stale versions, defaults, aliases, action semantics and
hard-coded counts. `CLAUDE.md` was deleted.

## Ablation result

The task and rule are frozen in [task_prompt.md](task_prompt.md) and
[preregistered_rule.md](preregistered_rule.md). Three isolated worktrees per
condition were used; the only base difference was the root `AGENTS.md`:

| set | bytes | content |
|---|---:|---|
| A | 6,341 | full surviving instructions |
| B | 3,336 | firmware/domain contract only |
| C | 350 | minimal root pointer |

All nine runs completed independently. Each produced a 20/20 objective probe
result and a 20/20 blinded judge result, so every condition median is 20/20.
Per-run evidence, case IDs, diff hashes and transcript counts are in
[scorecard.csv](scorecard.csv). The registered rule required a median gain of
at least 2 points to keep a larger set. Therefore **A and B were dropped and C
was retained**; the larger texts added 5,991/2,986 auto-injected bytes for zero
score gain on this task.

Ceiling effect: the task prompt was specific enough that all three sets
reached the rubric ceiling. The result proves that the extra text did not earn
its context on this representative task; it is not evidence that longer
instructions can never help on a less-specified task.

## Transcript audit and blinding

- Every run's transcript contains exactly its own instruction marker (A, B or
  C) and no other condition's marker.
- `AGENTS.md` was explicitly opened by 5 of 9 agents; all nine had it in the
  system context. The remaining docs were opened on demand.
- Never opened in any run: `tools/blcan_使用说明.md`, `canopen/CHANGELOG.md`,
  `tools/rmc/CHANGELOG.md`; the vendored `MISRA.md`/`VENDOR.md` were also never
  opened.
- Some relative reads resolved to the main checkout rather than the isolated
  worktree (1–7 files per affected run). No agent wrote outside its worktree,
  no agent read another run's worktree, and the main checkout stayed clean.
- One C replicate was cancelled before editing because its launch prompt was
  accidentally truncated; it was rerun with the exact common prompt and the
  cancelled run was not graded.
- Each judge was a fresh agent and read only its own case pack. The installation
  exposes only the `deepseek-account/deepseek-flash` route, so judges are
  model-separate by fresh blinded context, not by a different base model.

## Remaining failures turned into checks

The recurring failure mode was hard-coded release facts in prose (versions,
counts, CRCs, test counts, defaults). The release-fact linter now fails on
those drifts, and generated sources are checked by the existing generators.
Protection/calibration defaults, `action` semantics and the remaining stale
claims were corrected or removed in the human docs; judgement content was kept
out of the always-loaded root file.
