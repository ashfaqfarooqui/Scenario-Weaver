# Creating New Scenario Types

← [Back to README](../README.md)

This guide covers adding a new scenario type to ScenarioWeaver in Rust. For writing YAML for the
scenario types that already exist, see [authoring-scenarios.md](authoring-scenarios.md) and
[yaml-reference.md](yaml-reference.md).

## The `ScenarioModel` trait

Every scenario type is a struct implementing `ScenarioModel` (`src/scenarios/mod.rs`):

```rust,ignore
pub trait ScenarioModel: Send + Sync {
    /// Validate scenario-specific requirements (actor count, required lane changes,
    /// required behavior keys, ...). Default: no extra checks.
    fn validate(&self, _spec: &ScenarioSpec) -> Result<()> {
        Ok(())
    }

    /// Generate the behavioral LTL formula. Required: this is the one method every
    /// scenario type must define. Covers initial conditions and scenario-specific
    /// behavior; safety is handled separately by generate_safety().
    fn generate_ltl(&self, spec: &ScenarioSpec) -> Result<LTLFormula>;

    /// Generate safety constraints. Default: generate_default_safety(spec), pairwise
    /// TTC, distance, lateral distance, relative velocity, and per-actor velocity
    /// constraints across every actor pair, one per constraint mode in the spec.
    fn generate_safety(&self, spec: &ScenarioSpec) -> Result<LTLFormula> {
        generate_default_safety(spec)
    }

    /// Add scenario-specific Z3 assertions beyond the LTL encoding. Default: none.
    fn add_z3_constraints(
        &self,
        _spec: &ScenarioSpec,
        _encoder: &dyn crate::solver::EncoderAccessor,
        _backend: &dyn crate::solver::Z3Backend,
        _horizon: usize,
    ) -> Result<()> {
        Ok(())
    }
}
```

Only `generate_ltl` is required. Most scenario types implement `validate` and `generate_ltl` and
take the default `generate_safety`; `add_z3_constraints` is rarely needed at all – none of the
six current types override it.

Two more methods have defaults that fit a straight road:

- `actor_paths(spec)` gives the path of each actor in the lane graph. The default puts each actor
  on the one path of the straight road. A junction type gives each actor one of the paths of the
  road, for example `left_turn`.
- `actor_zones(spec)` gives the conflict zone of each actor on its path. The default gives no
  zone. The parser uses the zone to place an actor at its `distance_to_zone`.

## LTL propositions and combinators

`generate_ltl` and `generate_safety` build a Linear Temporal Logic (LTL) formula, `LTLFormula`
(`src/ltl/formula.rs`), out of atomic propositions and the usual combinators.

**Combinators**, available as builder methods on `LTLFormula`:

| Method | Meaning |
|--------|---------|
| `.and(other)` | logical conjunction |
| `.or(other)` | logical disjunction |
| `.negate()` | logical negation |
| `.implies(other)` | material implication |
| `.always()` | `G φ`, holds at every remaining step |
| `.eventually()` | `F φ`, holds at some future step |
| `.until(other)` | `φ U ψ` |

`LTLFormula::True` and `LTLFormula::False` are the trivial cases; a scenario type with no
behavioral requirement beyond kinematics (`head_on` is one, see below) returns `Ok(LTLFormula::True)`.

**Propositions** (`Proposition` enum), the atoms these combinators wrap:

| Proposition | Meaning |
|-------------|---------|
| `InLane { actor, lane }` | actor occupies the given lane |
| `Ahead { actor1, actor2 }` | actor1 is longitudinally ahead of actor2 |
| `DistanceGT { actor1, actor2, distance }` | longitudinal gap exceeds the threshold |
| `Ttcgt { actor1, actor2, ttc }` | time-to-collision exceeds the threshold |
| `Approaching { follower, leader }` | follower is behind leader and gaining (the antecedent that makes an `enforce`d TTC non-vacuous, see below) |
| `RelativeVelocityGT { actor1, actor2, velocity }` | speed difference exceeds the threshold |
| `VelocityGT` / `VelocityLT { actor, velocity }` | longitudinal speed above/below a threshold |
| `OnSidewalk { actor, side }` | pedestrian is off the road, on the named side |
| `CrossingRoad { actor }` | pedestrian is actively crossing |
| `RectangularDistanceGT { actor1, actor2, threshold_x, threshold_y }` | `\|dx\| ≥ threshold_x ∨ \|dy\| ≥ threshold_y` (the pedestrian safety box, and `min_lateral_distance` with `threshold_x = W`) |
| `PedestrianTTCGT { ego, pedestrian, ttc }` | perpendicular-crossing TTC exceeds the threshold |
| `PedestrianTTCGuard { ego, pedestrian }` | the guard under which a pedestrian TTC is defined at all |

Two of these, `Approaching` and `PedestrianTTCGuard`, exist specifically to avoid a vacuity
trap. `Ttcgt` is a guarded implication ("whenever this pair is converging, TTC exceeds the
threshold"), so `G(Ttcgt(...))` is satisfied vacuously by a pair that never converges at all, and
an `enforce`d `min_ttc` then constrains nothing. Both `cut_in_left`/`cut_in_right` and
`pedestrian_crossing` instead assert `G(antecedent → Approaching/PedestrianTTCGuard)`, where the
antecedent is something the scenario's own behavior already forces true somewhere. If you are
writing a new scenario type where TTC matters, and the type has actors that might never actually
converge, follow the same pattern rather than asserting `Ttcgt` bare, otherwise the validator
can silently report `min_ttc: null` for a scenario that "enforced" it.

## Pair atoms and the pair relations

The solver reads each actor in the path frame `(s, d)` of a path in the lane graph (see
[coordinate systems](coordinate-systems.md#the-path-frame)). A pair atom compares the `s` of two
actors. It has a meaning only if the two paths of the actors have a shared `s` frame. The lane
graph gives one `PairRelation` for each pair of paths (`src/road/mod.rs`):

| Relation | Shared frame |
|----------|--------------|
| `Parallel { offset }` | Yes: `s_b = s_a + offset`. |
| `Merge { point_a, point_b }` | Yes, from the merge points on. |
| `Crossing { zone_a, zone_b }` | No. The lane bands overlap in one zone on each path. |
| `None` | No. The lane bands do not overlap. |

On the straight road, each actor is on its one path, so each pair is `Parallel` with offset 0,
and each pair atom is valid. On a `t_junction` road, the paths `left_turn` and `straight_sb` are
`Crossing`, so a pair atom on the ego and the NPC stops generation. Use the zone atoms of
[A junction scenario type](#a-junction-scenario-type-turn_across_path) for such a pair.

These atoms are pair atoms: `Ahead`, `DistanceGT`, `Ttcgt`, `Approaching`,
`RectangularDistanceGT` and `RelativeVelocityGT` need a shared frame (`Parallel` or `Merge`).
`PedestrianTTCGT` and `PedestrianTTCGuard` need `Parallel`, because they also read `d` on the
road cross-section. The atoms on one actor (`InLane`, `OnSidewalk`, `CrossingRoad`, `VelocityGT`
and `VelocityLT`) need no relation.

`LTLGenerator::generate` calls `check_pair_relations` (`src/ltl/pairs.rs`) on the finished formula,
before the encoder runs. If a pair atom is on a pair that lacks the needed relation, generation
stops with an `InvalidSpec` error. The message names the atom, the two actors, their paths and
the relation, for example:

```text
`DistanceGT` on the actors `ego` and `npc` needs a shared frame (Parallel or Merge), but the
relation of their paths `left_turn` and `straight_sb` is Crossing
```

If you add a `Proposition` variant, add an arm for it in `pair_atom` (`src/ltl/pairs.rs`) and in
`strictness_coverage` (`src/ltl/encode.rs`). Neither `match` has a wildcard arm. In the encoder,
`pair_frame` and `same_lane_guard` (`src/solver/encoder.rs`) give the guard of a pair atom. Use
`PairFrame::shift` to put the `s` of one actor on the frame of the other. Take the measure of a
pair from `src/solver/measures.rs`. Do not write a second formula for it.

## Reusable helpers in `scenarios/mod.rs`

- **`cut_in_conflict(ego_id, npc_id, ego_lane, target_lane, direction) -> LTLFormula`** builds
  exactly the guarded-`Approaching` conflict above for a merging NPC and an ego it should be
  closing on. It returns `LTLFormula::True` if the NPC's target lane isn't the ego's lane at all
  (no conflict to assert), and switches `follower`/`leader` based on `direction` so it works for
  actors traveling in either `+x` or `-x`. Both cut-in models call it; a new lane-change-based
  scenario type is the likely next caller.
- **`push_constraint(constraints, mode, atoms, polarity)`** is the one place that turns a
  `ConstraintMode` (`Enforce`/`Violate`/`Ignore`) into LTL formulas. It is private to
  `scenarios/mod.rs`, and the scenario modules call it as `super::push_constraint`. `atoms` holds
  all the atoms of one YAML field: one atom for each actor, or for each actor pair. `polarity` is
  an `AtomPolarity`: `Positive` if the atom is the safe condition, `Negated` if its negation is.
  The field is a property of the scene, so the modes work on the whole group of atoms:
  - `Enforce` adds one `G(safeᵢ)` for each atom.
  - `Violate` adds one `F(breach₁ ∨ breach₂ ∨ …)`. One actor or pair that breaks the bound at one
    step is enough.
  - `Ignore` adds nothing.
  - If `atoms` is empty (a pair field on a spec with one actor), all three modes add nothing.

  The caller reads the mode of the field from `spec.constraint_modes`. There are eight keys. The
  keys `zone_order` and `pet` are the modes of `turn_across_path` (`zone_order()` and `pet()` on
  `ConstraintModes`).

  See [adversarial-generation.md](adversarial-generation.md) for what each mode means at the YAML
  level.
- **`push_speed_bounds(spec, constraints)`** and **`push_lateral_distance_bound(spec, constraints)`**
  lower the optional fields of the spec. `push_speed_bounds` handles `max_relative_velocity` (each
  pair), `max_velocity` and `min_velocity` (each actor). `push_lateral_distance_bound` handles
  `min_lateral_distance` (each pair). It applies the bound only inside the longitudinal window
  `W` of `lateral_relevance_window(spec)`, as the box `RectangularDistanceGT { threshold_x: W,
  threshold_y: min_lateral_distance }`, and returns a `Result`, because `W` needs the ego. Each
  helper reads the `ConstraintMode` of its field and does nothing if the spec does not set the
  field. They are `pub(super)`.
- **`generate_default_safety(spec) -> Result<LTLFormula>`** is what the default `generate_safety` of
  `ScenarioModel` calls. It calls `push_constraint` for `min_ttc` and `min_distance` over every
  actor pair. Then it calls `push_lateral_distance_bound` and `push_speed_bounds`. Override
  `generate_safety` only when the "every pair, same predicate" shape of the default does not fit.
  `head_on` has a distinguished pair. `pedestrian_crossing` has a non-longitudinal safety region.
- **If you override `generate_safety`**, call `push_speed_bounds` and `push_lateral_distance_bound`
  yourself. If you do not, the fields `max_velocity`, `min_velocity`, `max_relative_velocity` and
  `min_lateral_distance` do nothing in your scenario type. `head_on` and
  `pedestrian_crossing` both call the two helpers. `head_on` does not call `push_constraint`:
  its `add_pair_constraints` has its own `match` on the mode for `min_ttc` and `min_distance`. Do not write the
  enforce/violate/ignore `match` again.

## Reference walkthrough: `cut_in_left`

`src/scenarios/cut_in_left.rs` implements `CutInLeftModel`. Its shape is representative of the
lane-change scenario types:

- **`validate`** requires exactly two actors and at least one `lane_changes` entry on the NPC:
  cheap structural checks that catch a malformed spec before any Z3 encoding happens.
- **`generate_ltl`** delegates to two private helpers and conjoins their results:
  - **`initial_conditions`** asserts each actor's starting lane, and, only when both actors
    travel the same direction, that the NPC starts ahead of the ego. On a bidirectional road
    with actors in opposite-direction lanes, `Ahead` has no meaningful reading, so it's
    conditionally omitted rather than asserted vacuously true or false.
  - **`cut_in_behavior`** computes the NPC's target lane by summing its `lane_changes` deltas
    (accounting for direction: `Right` means a lower lane index for a backward-traveling actor,
    since "right" is relative to the actor, not the road frame), asserts that the NPC holds its
    initial lane *until* it reaches the target lane, and, if the ego and NPC share a direction,
    conjoins `cut_in_conflict` so the merge is required to happen in front of a closing ego,
    not into empty road behind it.
- **`generate_safety`** is not overridden: cut-in scenarios use `generate_default_safety`
  unmodified.
- **`add_z3_constraints`** is a no-op; lane-change kinematics themselves are handled by the
  encoder from the `lane_changes` config, not by this trait method.

`cut_in_right.rs` and `overtake_left.rs` follow the same shape with different lane geometry;
`overtake_left` composes two sequential lane changes (into the passing lane, then back) the way
`head_on`'s ego does.

## A junction scenario type: `turn_across_path`

`src/scenarios/turn_across_path.rs` is the model of a pair of actors whose paths cross. It runs
on the `t_junction` road only. The ego is on the path `left_turn` and the NPC is on the path
`straight_sb`. The relation of the two paths is `Crossing`: each path has one conflict zone, and
the two paths share no `s` frame. Thus the model uses no pair atom. It uses `InLane` on a zone.

- **`InLane` on a zone.** `LaneRef::Named(name)` names a lane of the lane graph or a zone of the
  path of the actor. The name of a zone is `<path>~<other path>`, for example
  `left_turn~straight_sb`. The atom is true when `s` of the actor is in the `s` interval of the
  zone, ends included (`src/ltl/encode.rs`, `encode_proposition`). `E` is `InLane` of the ego in
  its zone and `N` is `InLane` of the NPC in its zone.
- **Zone exclusion and order.** `constraint_modes.zone_order` governs `G ¬(E ∧ N)` and
  `G (E → Past)`. `Past` is `InLane` of the NPC on one of the lanes of its path after its zone.
- **PET.** The PET is a whole number of steps. `pet.min` gives `k` steps, and the formula is
  `G ((N ∧ X ¬N) → X(¬E ∧ X(¬E ∧ …)))` with `k` nested `X`. `constraint_modes.pet` governs it.
  If `pet.max` gives `m` steps, `generate_ltl` adds `G ((N ∧ X ¬N) → X(E ∨ X(E ∨ …)))` with
  `m + 1` nested `X`. The encoding is in [z3_constraints.md](z3_constraints.md#14-post-encroachment-time-pet).
- **`F` on both zones.** `generate_ltl` requires that both actors reach their zones. Without this,
  an actor that stops before its zone makes each `G` true and gives no conflict.
- **Rejected keys.** `validate` rejects `min_lateral_distance` and `max_relative_velocity`,
  because the paths have no shared frame. It also requires exactly one ego, one NPC and a `pet`
  key. The model calls `push_constraint` for the zone formulas and `push_speed_bounds` for the
  speed keys.
- **Curve speed cap.** Both encoders cap the speed of a vehicle on the arc of the left turn. The
  model does not state this cap. See
  [z3_constraints.md](z3_constraints.md#13-curve-speed-cap).

The example is [`examples/turn_across_path.yaml`](../examples/turn_across_path.yaml). Run
`python3 scripts/esmini_compare.py examples/turn_across_path.yaml` to compare the exported
`.xosc` with the solver trajectory in esmini.

## The six current scenario types

| Type | YAML value | One-line description |
|------|------------|----------------------|
| `CutInLeft` | `cut_in_left` | NPC starts in the lane to the ego's left, ahead, and cuts in front of the ego. |
| `CutInRight` | `cut_in_right` | NPC starts in the lane to the ego's right, ahead, and cuts in front of the ego. |
| `OvertakeLeft` | `overtake_left` | NPC starts behind the ego, passes via the left lane (two sequential lane changes), and ends up ahead. |
| `PedestrianCrossing` | `pedestrian_crossing` | A pedestrian crosses the road perpendicular to the ego's path while the ego approaches. |
| `HeadOn` | `head_on` | The ego overtakes a slower vehicle on a bidirectional road, briefly entering the oncoming lane where a third actor approaches head-on. |
| `TurnAcrossPath` | `turn_across_path` | On a `t_junction` road, the ego turns left from the stem across the path of an NPC that drives from north to south. A PET bound separates the two. |

## Step-by-step: adding a new scenario type

The steps below add a `lane_change` type, an NPC that changes lanes on a timer with no cut-in
conflict requirement, as a worked example. Substitute your own scenario's behavior.

### 1. Create `src/scenarios/lane_change.rs`

```rust,ignore
//! Lane change scenario: NPC changes lanes on a timer, independent of the ego.

use crate::dsl::types::{LaneChangeDirection, ScenarioSpec};
use crate::error::{Result, ScenarioGenError};
use crate::ltl::formula::{LTLFormula, Proposition};
use crate::scenarios::ScenarioModel;

pub(crate) struct LaneChangeModel;

impl ScenarioModel for LaneChangeModel {
    fn validate(&self, spec: &ScenarioSpec) -> Result<()> {
        if spec.actors.len() != 2 {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "lane_change requires exactly 2 actors, found {}",
                spec.actors.len()
            )));
        }
        let npc = &spec.npcs()[0];
        if npc.lane_changes.is_empty() {
            return Err(ScenarioGenError::InvalidSpec(
                "lane_change requires at least one lane_change on the NPC".to_string(),
            ));
        }
        Ok(())
    }

    fn generate_ltl(&self, spec: &ScenarioSpec) -> Result<LTLFormula> {
        let ego = spec.ego().map_err(ScenarioGenError::InvalidSpec)?;
        let npc = &spec.npcs()[0];

        let init = LTLFormula::Atom(Proposition::InLane {
            actor: ego.id.clone(),
            lane: ego.lane,
        })
        .and(LTLFormula::Atom(Proposition::InLane {
            actor: npc.id.clone(),
            lane: npc.lane,
        }));

        let total_delta: i64 = npc
            .lane_changes
            .iter()
            .map(|lc| match lc.direction {
                LaneChangeDirection::Left => -(npc.direction as i64),
                LaneChangeDirection::Right => npc.direction as i64,
            })
            .sum();
        let target_lane = (npc.lane as i64 + total_delta).max(0) as usize;

        let ends_in_target_lane = LTLFormula::Atom(Proposition::InLane {
            actor: npc.id.clone(),
            lane: target_lane,
        })
        .eventually();

        Ok(init.and(ends_in_target_lane))
    }

    // generate_safety and add_z3_constraints take their defaults: pairwise
    // safety, no extra Z3 assertions.
}
```

`generate_safety` and `add_z3_constraints` are omitted entirely – the trait's defaults apply.

### 2. Register the module

In `src/scenarios/mod.rs`, add:

```rust,ignore
pub(crate) mod lane_change;
```

alongside the other five `pub(crate) mod` declarations at the bottom of the file.

### 3. Add the `ScenarioType` variant

In `src/dsl/types.rs`, add a variant to the enum:

```rust,ignore
#[derive(Debug, Clone, Copy, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ScenarioType {
    CutInLeft,
    CutInRight,
    OvertakeLeft,
    PedestrianCrossing,
    HeadOn,
    LaneChange, // new: YAML value `lane_change` via #[serde(rename_all = "snake_case")]
}
```

Add the matching `Display` arm:

```rust,ignore
ScenarioType::LaneChange => write!(f, "lane_change"),
```

Add the matching `get_model` arm:

```rust,ignore
ScenarioType::LaneChange => Box::new(crate::scenarios::lane_change::LaneChangeModel),
```

`#[serde(rename_all = "snake_case")]` on the enum means the YAML value falls out of the variant
name automatically (`LaneChange` → `lane_change`) – there is no separate string to keep in sync
beyond the `Display` arm, which exists because the tool also prints the scenario type in
human-readable output.

### 4. Add an example YAML and a test

`examples/lane_change.yaml`:

```yaml new-type
scenario_type: lane_change
num_scenarios: 1
time_step: 0.5
duration: 10.0

road:
  num_lanes: 2
  lane_width: 3.5
  lane_directions: [1, 1]

actors:
  - id: ego
    role: ego
    lane: 0
    direction: 1
    position: 50.0
    initial_speed: 15.0
    acceleration: [-8.0, 3.0]

  - id: npc
    role: npc
    lane: 1
    direction: 1
    position: [60.0, 80.0]
    initial_speed: [12.0, 14.0]
    acceleration: [-8.0, 3.0]
    lane_changes:
      - direction: left
        start_time: [3.0, 7.0]
        duration: [2.0, 3.0]

min_ttc: 3.0
min_distance: 5.0
```

```bash
cargo run --release -- -i examples/lane_change.yaml -o output/ -n 5
```

A unit test on the model itself (`validate`, `generate_ltl`) belongs in a `#[cfg(test)] mod
tests` block at the bottom of `lane_change.rs`. Build the fixtures with the helpers in
`src/test_support.rs` (`spec`, `actor`, `road`).

Write one rejection table for `validate`, not one test for each failure mode. Each row has a
name, a change to a valid spec, and the exact error message that `validate` must return. See
`test_cut_in_right_validate_rejections` in `src/scenarios/cut_in_right.rs`. Add one test that
checks the shape of the generated formula.

That completes the addition: `cargo build` picks up the new variant, and
`cargo run -- -i examples/lane_change.yaml -o output/` exercises the full pipeline, parsing,
LTL generation, Z3 encoding, solving, metric extraction, and export, end to end.

## See also

- [architecture.md](architecture.md): how a `ScenarioModel`'s LTL formula reaches the Z3
  encoder and where in the pipeline `add_z3_constraints` runs relative to the LTL encoding.
- [yaml-reference.md](yaml-reference.md): the full `ScenarioSpec` schema a new type's YAML
  examples draw from.
- [authoring-scenarios.md](authoring-scenarios.md): writing YAML for existing types.
- [coordinate-systems.md](coordinate-systems.md): Cartesian vs. bicycle encoding; relevant if
  a new scenario type needs coordinate-system-specific behavior in `add_z3_constraints`.
- [adversarial-generation.md](adversarial-generation.md): constraint modes, and what a
  `generate_safety` override needs to respect if it doesn't use `generate_default_safety`.
