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
take the default `generate_safety`; `add_z3_constraints` is rarely needed at all. Only
`pedestrian_crossing` overrides it. It fixes the lane of the pedestrian to 0, and it stops the
ego from passing through the sampled safety box between two steps.

Two more methods have defaults that fit a straight road:

- `actor_paths(spec)` gives the path of each actor in the lane graph. The default gives each
  actor the path of its `path:` key. Without the key, the direction of the start lane gives the
  path on the straight road: `road_fwd` or `road_bwd`. A junction type gives each actor one of the
  paths of the road, for example `left_turn`.
- `actor_zones(spec)` gives the conflict zone of each actor on its path. The default gives no
  zone. The parser uses the zone to place an actor at its `distance_to_zone`.

## When is a new scenario type necessary?

A scenario type is one interaction pattern. It has three parts:

- the LTL skeleton: which events happen, in which order, between which roles;
- the measure: PET, TTC or gap;
- the pair relation that the type requires.

 The YAML gives the rest: the road, the path of each actor, the side, the conflict zone,
and the ranges and targets. Thus the YAML selects one point in the space of the pattern.

Make a new type only if one of these cases is true:

1. The LTL skeleton has another shape: other events, or another order of events. Example: a
   cut-in (enter the lane, then stay ahead) and an aborted lane change (start to leave the lane,
   then return) have different skeletons.
2. The pattern needs a measure or an atom that the solver does not have. Example: reversing
   (`s_dot < 0`) or standstill.
3. The pattern needs another number of roles. Example: a lane change with a lead object and a
   following object has three actors. An actor that the LTL does not name is traffic, not a role.
   Only the safety bounds and the measures read it. The oncoming vehicle of `pass` is traffic.

If none of the cases is true, the change is YAML. The direction of travel is one example: it is
the `path:` key of an actor, not a type. Left and right are another: `enter_lead` covers both
sides, because the `direction` of the lane changes of the NPC gives the side.

`generate_ltl` may branch on spec data only to fill in an argument of the pattern. An argument is
an actor, a path, a side, a lane or a bound. A branch that selects other events is a defect. Make it a
`validate` error, or split the family.

`enter_lead` (`src/scenarios/enter_lead.rs`) is the example. It replaced the types `cut_in_left`
and `cut_in_right`. The two types had the same skeleton and differed in one argument, the side.
The pattern has this shape:

- The NPC starts ahead of the ego, in another lane.
- The NPC stays in its lane until it is in the lane of the ego.
- The ego closes on the NPC there.


`validate` requires the relation `Parallel` for the two actors.

When a family has a different pair relation, `validate` must check it. `enter_lead`, `exit_lead`
and `pass` require `Parallel`. `longitudinal` requires `Parallel` too. It rejects `Opposing`, and the error names `pass` with
`behavior.oncoming`.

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
behavioral requirement beyond kinematics returns `Ok(LTLFormula::True)`.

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
an `enforce`d `min_ttc` then constrains nothing. `enter_lead`, `exit_lead` and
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
| `Split { point_a, point_b }` | No. The paths share their first lane and then part. The relation has no pair frame yet. |
| `Opposing { length }` | Yes: `s_b = length − s_a`, `s_dot_b = −s_dot_a` and `d_b = −d_a`. The two paths of the straight road in opposite directions. |
| `Crossing { zone_a, zone_b }` | No. The lane bands overlap in one zone on each path. |
| `None` | No. The lane bands do not overlap. |

On the straight road, two actors on one path are `Parallel` with offset 0. Two actors on the
two paths (`road_fwd` and `road_bwd`) are `Opposing`. A pair atom is valid on both.
On a `t_junction` road, the paths `left_turn` and `straight_sb` are
`Crossing`, so a pair atom on the ego and the NPC stops generation. Use the zone atoms of
[A junction scenario type](#a-junction-scenario-type-crossing_conflict-and-merge_conflict) for such a pair.
The paths `left_turn` and `straight_nb` are `Merge`: a pair atom is valid there, but only after both
actors pass the merge point.

These atoms are pair atoms: `Ahead`, `DistanceGT`, `Ttcgt`, `Approaching`,
`RectangularDistanceGT` and `RelativeVelocityGT` need a shared frame (`Parallel`, `Merge` or `Opposing`).
`PedestrianTTCGT` and `PedestrianTTCGuard` need `Parallel`, because they also read `d` on the
road cross-section. The atoms on one actor (`InLane`, `OnSidewalk`, `CrossingRoad`, `VelocityGT`
and `VelocityLT`) need no relation.

`LTLGenerator::generate` calls `check_pair_relations` (`src/ltl/pairs.rs`) on the finished formula,
before the encoder runs. If a pair atom is on a pair that lacks the needed relation, generation
stops with an `InvalidSpec` error. The message names the atom, the two actors, their paths and
the relation, for example:

```text
`DistanceGT` on the actors `ego` and `npc` needs a shared frame (Parallel, Merge or Opposing), but the
relation of their paths `left_turn` and `straight_sb` is Crossing
```

If you add a `Proposition` variant, add an arm for it in `pair_atom` (`src/ltl/pairs.rs`) and in
`strictness_coverage` (`src/ltl/encode.rs`). Neither `match` has a wildcard arm. In the encoder,
`pair_frame` and `same_lane_guard` (`src/solver/encoder.rs`) give the guard of a pair atom. Use
`PairFrame::shift` to put the `s` of one actor on the frame of the other. Take the measure of a
pair from `src/solver/measures.rs`. Do not write a second formula for it.

## Reusable helpers in `scenarios/mod.rs`

- **`cut_in_conflict(ego_id, npc_id, ego_lane) -> LTLFormula`** builds the guarded-`Approaching`
  conflict above: while the NPC and the ego are both in the lane `ego_lane`, the ego is
  approaching the NPC (`G(both in lane → Approaching(ego, npc))`). The function has no argument
  for the target lane of the NPC. `enter_lead` and `exit_lead` call it, and their `validate`
  makes the conditions true for each spec. Both require the relation `Parallel`, because
  `Approaching` needs a shared frame. A new lane-change family is the likely next caller.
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
  keys `zone_order` and `pet` are the modes of `crossing_conflict` and `merge_conflict`
  (`zone_order()` and `pet()` on `ConstraintModes`).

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
  `pedestrian_crossing` has a non-longitudinal safety region.
- **If you override `generate_safety`**, call `push_speed_bounds` and `push_lateral_distance_bound`
  yourself. If you do not, the fields `max_velocity`, `min_velocity`, `max_relative_velocity` and
  `min_lateral_distance` do nothing in your scenario type. `pedestrian_crossing` calls the two
  helpers, and it calls `push_constraint` for its own constraints. Do not write the
  enforce/violate/ignore `match` again.

## Reference walkthrough: `enter_lead`

`src/scenarios/enter_lead.rs` implements `EnterLeadModel`. Its shape is representative of the
lane-change scenario types:

- **`validate`** requires exactly two actors and at least one `lane_changes` entry on the NPC:
  cheap structural checks that catch a malformed spec before any Z3 encoding happens. Then it
  reads the paths of the two actors (`actor_paths`) and requires the relation `Parallel` from
  the lane graph (`LaneGraph::relation`). A pair on `road_fwd` and `road_bwd` has the relation
  `Opposing`, and the error message names it.
- **`generate_ltl`** conjoins three parts:
  - **The start.** Each actor is in its start lane, and the NPC is `Ahead` of the ego.
  - **The merge.** The NPC stays in its start lane `until` it is in its target lane.
    `lane_after_changes` (`src/scenarios/mod.rs`) gives the target lane. It reads the delta of
    each lane change from the path of the actor. "Right" is the right of the direction of travel
    of the actor (`-d` on its path).
  - **The conflict.** `cut_in_conflict` requires that the merge happens in front of a closing
    ego, not into empty road behind it.
- **`generate_safety`** is not overridden: the family uses `generate_default_safety` unmodified.
- **`add_z3_constraints`** is a no-op; lane-change kinematics themselves are handled by the
  encoder from the `lane_changes` config, not by this trait method.

`exit_lead.rs` is the reverse pattern: the NPC starts in the lane of the ego and leaves it. `pass.rs`
composes two sequential lane changes (out of the lane, then back) for the passer, and it reads the
two roles from `behavior.passer` and `behavior.passed`. It also reads the optional role
`behavior.oncoming`. The passer and the oncoming actor must have the relation `Opposing`.
The mode `violate` applies to that pair only. See
[Roles of the scenario type `pass`](yaml-reference.md#roles-of-the-scenario-type-pass).

`longitudinal.rs` has no lane change.

## A junction scenario type: `crossing_conflict` and `merge_conflict`

Two families run on the `t_junction` road. Each family is a model of a pair of actors. The YAML
gives the `path:` of each actor and the roles `behavior.first` and `behavior.second` (D20). The
type checks the relation of the two paths. The road has six paths. The relation of each pair is
in the table of [`t_junction`](yaml-reference.md#t_junction).

| Family | Source | Required relation | Measure |
|--------|--------|-------------------|---------|
| `crossing_conflict` | `src/scenarios/crossing_conflict.rs` | `Crossing` | Zone exclusion, zone order and PET. |
| `merge_conflict` | `src/scenarios/merge_conflict.rs` | `Merge` | The same formulas on the overlap before the merge point. After the merge point: `min_distance` and the optional `min_ttc`. |

Both models share the helpers `first_second_roles`, `first_leaves` and `nested_next`
(`src/scenarios/mod.rs`). They use no pair atom on a pair with no shared frame. They use `InLane`
on a zone.

- **`InLane` on a zone.** `LaneRef::Named(name)` names a lane of the lane graph or a zone of the
  path of the actor. The name of a zone is `<path>~<other path>`, for example
  `left_turn~straight_sb`. The atom is true when `s` of the actor is in the `s` interval of the
  zone, ends included (`src/ltl/encode.rs`, `encode_proposition`). `B` is `InLane` of the
  second actor in its zone and `A` is `InLane` of the first actor in its zone.
- **Zone exclusion and order.** `constraint_modes.zone_order` governs `G ¬(B ∧ A)` and
  `G (B → Past)`. `Past` is `InLane` of the first actor on one of the lanes of its path after its
  zone (for `merge_conflict`: from its merge point).
- **PET.** The PET is a whole number of steps. `pet.min` gives `k` steps, and the formula is
  `G ((A ∧ X ¬A) → X(¬B ∧ X(¬B ∧ …)))` with `k` nested `X`. `constraint_modes.pet` governs it.
  If `pet.max` gives `m` steps, `generate_ltl` adds `G ((A ∧ X ¬A) → X(B ∨ X(B ∨ …)))` with
  `m + 1` nested `X`. The encoding is in [z3_constraints.md](z3_constraints.md#14-post-encroachment-time-pet).
- **`F` on both zones.** `generate_ltl` requires that both actors reach their zones. Without this,
  an actor that stops before its zone makes each `G` true and gives no conflict.
- **Rejected keys.** `validate` rejects `min_lateral_distance` and `max_relative_velocity` in both
  families. It also requires exactly one ego, one NPC and a `pet` key. `merge_conflict` also
  requires `min_distance`. `crossing_conflict` rejects `min_ttc` and `min_distance`. The models
  call `push_constraint` for the zone formulas and `push_speed_bounds` for the speed keys.
- **The merge measure (D22 (A)).** The PET of `merge_conflict` is on the overlap of the two lane
  bands before the merge point (`LaneGraph::pre_merge_zones`). After both actors pass the merge
  point, they share the frame `PairFrame::Merge`. There the model adds `G DistanceGT`. If the YAML
  has `min_ttc`, it adds `G Ttcgt` and `G ((Past_first ∧ Past_second) → Approaching(second, first))`.
  Without the `Approaching` conjunct, an `enforce`d `min_ttc` has no effect (see `cut_in_conflict`
  in `src/scenarios/mod.rs`).
- **Curve speed cap.** Both encoders cap the speed of a vehicle on an arc of a turn. The
  model does not state this cap. See
  [z3_constraints.md](z3_constraints.md#13-curve-speed-cap).

The examples of `crossing_conflict` are [`examples/crossing_left_turn_after_straight.yaml`](../examples/crossing_left_turn_after_straight.yaml)
and [`examples/crossing_pass_straight_oncoming_turning_left.yaml`](../examples/crossing_pass_straight_oncoming_turning_left.yaml).
The examples of `merge_conflict` are
[`examples/merge_left_turn_obj_from_right.yaml`](../examples/merge_left_turn_obj_from_right.yaml)
and [`examples/merge_right_turn_obj_from_left.yaml`](../examples/merge_right_turn_obj_from_left.yaml).
The CRUISE row of the left-turn merge is `left_turn_with_obj_from_right_passing_straight` (D19).
Run `python3 scripts/esmini_compare.py examples/<file>.yaml` to compare the exported
`.xosc` with the solver trajectory in esmini.

## The seven current scenario types

| Type | YAML value | One-line description |
|------|------------|----------------------|
| `EnterLead` | `enter_lead` | NPC starts in another lane, ahead of the ego, and changes into the lane of the ego. The `direction` of its lane changes gives the side. |
| `ExitLead` | `exit_lead` | The lead vehicle in the lane of the ego changes to another lane. The ego does not change lane. |
| `Pass` | `pass` | The passer (`behavior.passer`) starts behind the passed actor (`behavior.passed`), changes lane out and back, and ends ahead. The optional `behavior.oncoming` is an actor on the opposite path (relation `Opposing` with the passer). The other actors are traffic. |
| `Longitudinal` | `longitudinal` | The ego follows or approaches an object in its lane. No actor changes lane. |
| `PedestrianCrossing` | `pedestrian_crossing` | A pedestrian crosses the road perpendicular to the ego's path while the ego approaches. |
| `CrossingConflict` | `crossing_conflict` | On a `t_junction` road, the paths of two actors cross (relation `Crossing`). `behavior.first` passes its conflict zone first. A PET bound separates the two. |
| `MergeConflict` | `merge_conflict` | On a `t_junction` road, the paths of two actors merge (relation `Merge`). A PET bound on the overlap before the merge point and a gap bound after it. |

## Step-by-step: adding a new scenario type

The steps below add a `lane_change` type, an NPC that changes lanes on a timer with no cut-in
conflict requirement, as a worked example. Substitute your own scenario's behavior.
The example shows the steps only. A real new type must pass the rule in
[When is a new scenario type necessary?](#when-is-a-new-scenario-type-necessary).

### 1. Create `src/scenarios/lane_change.rs`

```rust,ignore
//! Lane change scenario: NPC changes lanes on a timer, independent of the ego.

use crate::dsl::types::ScenarioSpec;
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

        // The lane after all the lane changes. The delta of each lane change comes from the
        // path of the actor.
        let target_lane =
            crate::scenarios::lane_after_changes(spec, npc, npc.lane_changes.len());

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

alongside the other `pub(crate) mod` declarations at the bottom of the file.

### 3. Add the `ScenarioType` variant

In `src/dsl/types.rs`, add a variant to the enum:

```rust,ignore
#[derive(Debug, Clone, Copy, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ScenarioType {
    EnterLead,
    ExitLead,
    Pass,
    Longitudinal,
    PedestrianCrossing,
    CrossingConflict,
    MergeConflict,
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
    position: 50.0
    initial_speed: 15.0
    acceleration: [-8.0, 3.0]

  - id: npc
    role: npc
    lane: 1
    position: [60.0, 80.0]
    initial_speed: [12.0, 14.0]
    acceleration: [-8.0, 3.0]
    lane_changes:
      - direction: right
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
`test_enter_lead_validate_rejections` in `src/scenarios/enter_lead.rs`. Add one test that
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
