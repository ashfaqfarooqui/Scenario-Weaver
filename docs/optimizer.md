# Optimizer

← [Back to README](../README.md)

## Overview

The optimizer replaces the standard Z3 `Solver` with Z3 `Optimize`. The plain generation path
finds any satisfying assignment; the optimizer steers the search toward an extremal value of a
chosen metric instead – the closest approach two actors ever make, or the worst time-to-collision (TTC)
a spec's constraints still allow.

Use it when you need a specific boundary scenario rather than an arbitrary valid one: the
tightest gap that still satisfies every constraint, or the safest scenario the spec admits.

The key `optimization_target` and the CLI flag `--optimize` have four targets. The key
`optimize` has a fifth target, `pet`, for a pair of actors on a `t_junction` road. See
[The PET target](#the-pet-target).

## Usage

```bash
scenario-weaver -i scenario.yaml -o output/ --optimize <target>
```

or in YAML:

```yaml
optimization_target: minimize_distance
```

The YAML field and the CLI flag spell the same four targets differently on purpose: YAML uses
`snake_case` (serde's convention), the CLI uses `kebab-case` (clap's). Writing a CLI spelling in
YAML, or a YAML spelling on the command line, is a parse error rather than a silent no-op.

| CLI value | YAML value | What it finds |
|-----------|------------|---------------|
| `min-distance` | `minimize_distance` | Closest same-lane physical approach |
| `min-ttc` | `minimize_ttc` | Worst near-miss the constraints allow |
| `max-severity` | `maximize_severity` | Highest same-lane closing speed – the most severe interaction |
| `max-ttc` | `maximize_ttc` | Safest scenario by time-to-collision |

Omitting `--optimize` and `optimization_target` alike (the default, `none`) uses the plain
solver path with no objective at all.

`max-severity` **maximizes**: it drives the highest same-lane closing speed up. The closing speed is the speed of the rear actor minus the speed of the front actor, at the steps where the rear actor gains on the front actor. A pair that moves apart scores 0. It does this because a
severe interaction is a high relative-impact-speed one, and finding the worst interaction is
exactly what an adversarial generator is for. If what you want instead is the safest scenario,
use `max-ttc`, not `max-severity` – the two names describe opposite objectives despite both
containing "max".

## One pair of actors

The four targets above read all pairs of actors. To optimize one pair, use the `optimize` key.
It names a measure, a direction and two actors:

```yaml
optimize:
  minimize: gap
  actors: [ego, npc]
```

Write `maximize:` in place of `minimize:` to maximize the measure. The objective reads only the
named pair. The other pairs still obey all constraints of the spec.

| `optimize` | Same objective as |
|---|---|
| `minimize: gap` | `minimize_distance` |
| `minimize: ttc` | `minimize_ttc` |
| `maximize: ttc` | `maximize_ttc` |
| `maximize: relative_speed` | `maximize_severity` |

The relative speed is `|v_a - v_b|` of the pair when the two actors are in the same lane.

## The PET target

`minimize: pet` is a fifth target. It has no row in the table above, because it has no
`optimization_target` value. Only the `optimize` key selects it. The value
`optimization_target: minimize_pet` is not accepted, and the CLI flag `--optimize` has no value
for it.

- **Unit.** The PET is in seconds. It is a whole number of steps, multiplied by `time_step`. The
  optimizer cannot find a value between two steps.
- **Guard.** Each of the two actors must be in its conflict zone at one step or more. A scenario
  in which an actor never enters its zone has no PET, and the optimizer does not choose it.
- **Pair.** The paths of the pair must cross. For any other pair, validation stops with an error.
  The objective reads the pair that `actors` names.

`optimization.optimal_value` gives the PET that Z3 found. The validator measures the same PET
again in `validation.pet`. See [output-formats.md](output-formats.md). The definition of PET and
a YAML example are in [yaml-reference.md](yaml-reference.md).

Validation stops with an error for each of these:

- A measure that is not in the table.
- A direction that the table does not give for the measure, for example `maximize: gap`.
- An actor id that the spec does not have, or the same id two times.
- A spec that sets both `optimize` and `optimization_target`.

The JSON field `optimization.target` gives the name of the same objective in the table, for
example `minimize_distance`. The `--optimize` flag of the CLI replaces the `optimize` key and
reads all pairs.

## Same predicate as the validator

Every objective is scored over the same "same lane" test and the same closing-speed floor that
`compute_validation_metrics` uses when it reports `min_distance` and `min_ttc` for a generated
scenario. The two numbers agree because both use one predicate. An optimizer that used a narrower or
different same-lane test than the validator would optimize one quantity and report another. That
defeats the purpose of asking for a boundary scenario.

The output holds two separate fields:

- `optimization.optimal_value` is the objective value that Z3 found.
- `validation.min_distance` is an independent re-measurement. The validator computes it in plain
  arithmetic from the trajectories, not from the solver.

If you optimize for `min-distance`, the two fields show the same number.

## Why TTC needs a level ladder

Time-to-collision is `gap / closing_speed`, and division is not linear. The whole encoding is
deliberately confined to Linear Real Arithmetic (QF_LRA): every multiplication anywhere in
`src/solver/` is a constant times a variable, never variable times variable, because Z3's
`Optimize` backend has essentially no support for non-linear objectives. Worse than the division
itself: TTC is scale-invariant, `(d, v)` and `(λd, λv)` have the same TTC for any `λ`, and no
linear function of `d` and `v` can be. There is no single linear proxy that ranks scenarios by
TTC correctly, whichever one you pick.

The way out is that TTC only becomes non-linear when the *threshold* is a variable. For a fixed
constant `T`, both directions stay linear:

```text
ttc(d, v) ≥ T   ⟺   d ≥ T · v    (v > 0)
ttc(d, v) ≤ T   ⟺   d ≤ T · v    (v > 0)
```

So both TTC objectives are expressed over a ladder of constant levels – fine-grained below
1 s, coarsening to 10 s steps beyond 30 s, topping out at 60 s. These are the defaults of the key `rules.ttc_levels` (`DEFAULT_TTC_LEVELS` in
`src/dsl/types.rs`). One Boolean per level asks "does every approaching step clear this
level" (`max-ttc`) or "does some step fall below it" (`min-ttc`), and a linear pseudo-Boolean
sum reads the ladder off as a number of seconds. Every coefficient in that sum is a constant, so
the whole thing stays inside QF_LRA.

This makes the reported optimum a **certified bound**, not an exact TTC: a value of `3.0`
means "somewhere in the cell below 3.0 s", at the ladder's resolution, not exactly 3.0 s. The
two directions bound opposite ways: `min-ttc` never over-claims danger (the true minimum TTC is
at or below the reported value), and `max-ttc` never over-claims safety (the true minimum TTC is
at or above the reported value). `max-ttc` also saturates at the ladder's top – a scenario with
no closing pair at all has infinite TTC, and no finite ceiling can tell "60 s" from "never", so
`max-ttc` reports 60.0 in that case and stops caring how much larger the true value is.

## Single scalar objective

Each target optimizes exactly one scalar value; there is no lexicographic multi-priority
objective. The obvious lexicographic route for TTC (minimize gap, then maximize closing speed as
a tiebreaker) does not fix the non-linearity problem: it still ranks `(d = 2, v = 0)` ahead of
`(d = 50, v = 20)` because it compares `d` first, and the first is the infinite-TTC state. The
level ladder above is what actually fixes the ranking; a second-priority objective on top of a
broken first-priority one does not.

## Interaction with `-n`

`--optimize` and `-n`/`num_scenarios` compose the way you would expect: each of the `n`
scenarios is optimized independently against the same objective, not jointly. There is no
notion of "the best of n" or "n scenarios spanning a range of the objective" – each solve
extremizes the objective from scratch. The same stratified sampling that spreads a plain
multi-scenario batch (see [architecture.md](architecture.md)) constrains where each optimized
solve starts, so with narrow parameter ranges the `n` results may still be close to identical,
but with wide ranges the starting points (not the extremized value itself) spread across the
declared range rather than clustering. `--seed` governs the strata here exactly as it does
without `--optimize`.

The Z3 `Optimize` backend is substantially slower than the plain `Solver` on the same encoding,
and its cost grows quickly with the time horizon – the number of steps implied by
`duration / time_step`. In practice, `--optimize` stays comfortably usable at the coarse time
steps the shipped `*_optimize_*.yaml` examples use; a fine time step that is fine for plain
generation can make the optimizer slow enough to be impractical. If you need optimization over a
long or fine-grained horizon, coarsen `time_step` before reaching for other workarounds.

## Further reading

This document stays at the concept level on purpose. For the exact per-target Z3 encoding,
the `EncoderAccessor`/backend-agnostic machinery, and the underlying Satisfiability Modulo Theories (SMT) formulas, see
[z3_constraints.md](z3_constraints.md). For the full YAML schema including `optimization_target`
and its neighboring fields, see [yaml-reference.md](yaml-reference.md). For how the optimizer's
encoding pipeline relates to the plain solver path, see [architecture.md](architecture.md).
