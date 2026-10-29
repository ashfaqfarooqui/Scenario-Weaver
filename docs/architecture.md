# Architecture

← [Back to README](../README.md)

ScenarioWeaver turns a short YAML description of a driving situation into a
concrete, physically consistent scenario: trajectories for every actor, plus the
road they drive on, exported in six formats. Between the input and the output sits
a temporal-logic specification and an SMT solver. What follows is that pipeline stage
by stage, the encoder design underneath it, and how the solver works.

## The pipeline at a glance

A single specification flows through five stages before it reaches the exporters.
Each stage owns one module and produces one data type.

```mermaid
flowchart TD
    CLI["CLI (src/main.rs)<br/>parse args, apply --adversarial / --optimize overrides"]
    PARSE["DSL parse (src/dsl/parser.rs)<br/>YAML + imports → ScenarioSpec, validated"]
    LTL["LTL generation (src/ltl/generator.rs + src/scenarios/*)<br/>behavioral + safety formula → LTLFormula"]
    ENCODE["Z3 encode + solve (src/solver/*)<br/>bounded LTL + physics → z3::Model"]
    EXTRACT["Extract + independent validation (src/scenario/metrics.rs)<br/>model → Scenario, metrics re-derived from trajectories"]
    OUT["6 exporters (src/scenario/*)<br/>JSON · XOSC · XODR · SVG · GIF · OpenLABEL"]

    CLI --> PARSE --> LTL --> ENCODE --> EXTRACT --> OUT

    subgraph SW["Two orthogonal switches, one shared encode pipeline"]
        direction LR
        S1["single ⟷ multi<br/>(stratified sampling)"]
        S2["SAT ⟷ Optimize<br/>(objective)"]
    end
    SW -.feeds.-> ENCODE
```

The two switches inside the encode stage are not four separate code paths. Whether one
scenario is requested or several, and whether the solver merely satisfies the
constraints or optimizes an objective over them, the same constraint-encoding
sequence runs. Single-versus-multi is a loop with blocking clauses added between
iterations (`src/solver/multi_solve.rs`); SAT-versus-Optimize is a choice of Z3
backend plus one extra objective assertion (`src/solver/objectives.rs`). The
shared sequence is `encode_standard_pipeline` in `multi_solve.rs`, and every
solve attempt goes through it, so the two backends cannot silently diverge on which
constraints they encode. Adversarial generation is not a code path at all: the
`--adversarial` flag sets `constraint_modes` to `violate_all` and the ordinary
pipeline does the rest.

## Per-stage walkthrough

### CLI (`src/main.rs`)

The entry point parses arguments with `clap`, loads the specification through
`parse_yaml_file`, and applies two possible overrides before anything else runs:
`--adversarial` rewrites `constraint_modes` to the `ViolateAll` shorthand, and
`--optimize` sets the `optimization_target`. It then dispatches to
`generate_single_scenario_from_spec` or `generate_multiple_scenarios_from_spec_seeded`
and writes each result to disk. See the [user guide](user-guide.md) for the full
CLI reference.

### DSL parse (`src/dsl/parser.rs`) → `ScenarioSpec`

`parse_yaml_file` first preprocesses `imports:` (resolving each imported file
relative to the input file's own directory, currently used to pull in shared road
definitions), then deserializes the merged YAML into a `ScenarioSpec`. The struct
is declared `deny_unknown_fields`, so a typo in a field name is a parse error
rather than a silently ignored setting. Validation runs here, and it runs again
later at the canonical point described below. The complete field-by-field schema is
documented in the [YAML reference](yaml-reference.md).

### LTL generation (`src/ltl/generator.rs` + `src/scenarios/*`) → `LTLFormula`

`LTLGenerator::generate` is the single canonical validation point for every
generation path. It validates the spec and the scenario-type model, then builds the
complete formula as the conjunction of two parts:

- the **behavioral** formula, produced by the scenario type's `generate_ltl`, which
  encodes what makes this a cut-in or an overtake or a crossing (lane changes,
  ordering, the manoeuvre itself); and
- the **safety** formula, produced by `generate_safety`, whose default implementation
  emits pairwise time-to-collision and distance constraints plus per-actor velocity
  and lateral-distance constraints, each according to its configured constraint mode.

Both parts are `LTLFormula` values, a small AST of the usual temporal operators
(`Always`, `Eventually`, `Until`, `Next`) over boolean connectives and atomic
`Proposition`s. Validation is deliberately re-run here even for a spec that was
already validated during parsing, because a caller may mutate the spec after
parsing (overriding the duration, say) and must not be able to bypass the checks by
doing so.

### Z3 encode and solve (`src/solver/*`) → `z3::Model`

The encoder translates the `LTLFormula` and the physics of every actor into SMT
constraints and hands them to Z3. It reads the road through the lane graph, in path
coordinates `(s, d)`; see [the road, the pair relations and the measures](#the-road-the-pair-relations-and-the-measures).
The encoder is described in its own section below. On a
satisfiable problem Z3 returns a model: a concrete assignment to every variable at
every time step. Unsatisfiable and unknown are distinguished all
the way out to the caller, since a solver timeout is not a proof that no scenario
exists.

### Extract and independently validate (`src/scenario/metrics.rs`) → `Scenario`

This stage does two things. It reads the trajectories out of the Z3 model into a
`Scenario` (positions, velocities, accelerations, and lane assignments per actor per
time step), and then it **independently re-derives the validation metrics** from those
extracted
trajectories. The minimum time-to-collision, the minimum distance, the per-actor
velocity and acceleration bounds are all recomputed here in plain arithmetic, not
read back from the solver. This is a deliberate audit: it is the only place a
generated scenario is checked against its spec independently of the solver that
produced it, so a bug in the encoding cannot certify its own output as safe.

`src/scenario/extractor.rs` is a private module. It holds a helper,
`extract_scenario_from_model`, that is `#[cfg(test)]` only and calls
`GenericEncoder::extract_scenario`. It is not part of the public API. The real work is in
`GenericEncoder::extract_scenario`, which `metrics.rs` provides.

The validation code carries one caveat that matters for spec authors. The top-level
`max_acceleration` and `max_deceleration` fields are report-only: the
validator records violations against them but they are never asserted as solver
constraints. The bound the solver actually enforces is each actor's own
`acceleration` range. By contrast, `max_lateral_acceleration` is a genuine solver
constraint.

### Export (`src/scenario/*`)

The finished `Scenario` is written to six formats: JSON (the canonical
serialization), OpenSCENARIO 1.3 `.xosc` (which references a sibling `.xodr`),
OpenDRIVE 1.7 `.xodr`, a static top-down `.svg`, an animated `.gif` at 10 FPS, and
OpenLABEL 1.0.0 `.ol.json` with one object per actor and one frame per time step.
The XODR is written before the XOSC so the road filename is ready for the XOSC to
reference. See [output formats](output-formats.md) for the details of each.

A `t_junction` road gets all six files. The GIF draws the lanes of the junction as the SVG does.
The OpenLABEL file of a junction has `metadata`, `ontologies`, `objects` and `frames`, and no
tags. The `.xosc` of a junction holds a `LanePosition` for each state.
The tool computes it from the path frame of the state and the map of the lane graph to the
XODR roads. See
[T-junction roads](output-formats.md#t-junction-roads).

## The encoder architecture

The solver layer supports more than one coordinate system without duplicating the
constraint logic, and it does so through a trait-based plugin design.

### `CoordinateEncoder<B>`: the plugin point (`src/solver/coordinate_encoder.rs`)

`CoordinateEncoder<B>` is the trait every coordinate system implements. It defines
how Z3 variables are created for all actors across the time horizon, how the
kinematic equations and the velocity, acceleration, and lane constraints are
encoded, and how a trajectory is read back out of a solved model. It is generic over
the backend `B`, so the same encoder serves both the SAT and the optimizer paths.
Constraint-writing code reaches an actor's state only through the trait's accessor
methods (`get_s`, `get_d_dot`, `get_lane_var`, and the rest),
never through encoder fields directly.

### `GenericEncoder<B>`: the facade (`src/solver/encoder.rs`)

`GenericEncoder<B>` is a thin facade that holds a `Box<dyn CoordinateEncoder<B>>`
and selects the concrete encoder at construction time from `spec.coordinate_system`.
It delegates variable creation, kinematics, and the coordinate-specific constraints
straight to the trait object, and it adds the parts that are the same regardless of
coordinate system: `encode_ltl` (which hands off to the bounded-LTL expansion in
`src/ltl/encode.rs`), extraction and validation (implemented in
`src/scenario/metrics.rs`), and objective encoding for the optimizer backend
(implemented in `src/solver/objectives.rs`). The type alias
`Z3Encoder = GenericEncoder<SolverBackend>` names the common SAT-solving case;
the optimizer path uses `GenericEncoder<OptimizerBackend>` directly.

### The two concrete encoders (`src/solver/encoders/`)

Two coordinate systems ship today, both selected in YAML by
`coordinate_system: cartesian | bicycle`:

| Encoder | Model | State variables |
|---------|-------|-----------------|
| `CartesianEncoder` (`cartesian.rs`) | 2D point-mass | `s`, `d`, `s_dot`, `d_dot`, `s_ddot`, `d_ddot`, `lane` |
| `BicycleEncoder` (`bicycle.rs`) | kinematic bicycle | above plus heading `θ` and steering `δ` |

The heading and steering variables are not cosmetic: the bicycle model derives lateral
motion from them, so removing them would change the exported trajectory. Neither is
exported, so a user sees their effect only through `s`, `d`, `s_dot`, and `d_dot` (`x`, `y`, `vx` and `vy` in the output).
Pedestrians are handled by a shared 2D point-mass sub-model
(`src/solver/encoders/pedestrian.rs`) that both encoders delegate to for any actor
with `role: pedestrian`; it is not a third coordinate system. The dynamics, the
linearization the bicycle model relies on, and the pedestrian sub-model are all
covered in [coordinate systems](coordinate-systems.md).

## The road, the pair relations and the measures

The encoder does not read the road geometry. It reads a lane graph, in path coordinates
`(s, d)`. The road compiler (`src/road/mod.rs`, `compile`) makes the lane graph from the road
of the YAML, before any Z3 term exists. The compiler builds the lane graph once for each solve.
The encoder holds it (`EncoderAccessor::road_graph`). The pair relations and the measures
come from it.

```mermaid
flowchart TD
    Y["YAML spec"] --> RC["Road compiler<br/>(src/road/mod.rs, no Z3)"]
    Y --> P["Rules, thresholds, optimizer target"]
    RC --> LG["Lane graph<br/>(LaneGraph: lanes, paths, bands in d)"]
    LG --> PR["Pair relations<br/>(PairRelation: Parallel, Merge, Split, Opposing, Crossing, None)"]
    LG --> ENC["Encoder in (s, d)<br/>(src/solver/encoders/*)"]
    P --> ENC
    LTL["LTL formula"] --> CHK["Pair-atom check<br/>(src/ltl/pairs.rs)"]
    PR --> CHK
    PR --> MS["Measures<br/>(src/solver/measures.rs)"]
    ENC --> MS
    MS --> AT["Atoms (src/ltl/encode.rs)"]
    MS --> OPT["Optimizer objectives"]
    MS --> VAL["Validator, f64 forms"]
    AT --> Z3["Z3"]
    OPT --> Z3
    ENC --> Z3
    Z3 --> EX["Extract: State with world fields and frenet"]
    EX --> VAL
```

The road compiler runs before Z3 and gives constants. A measure is the one place that defines
a quantity for the solver, the optimizer and the validator.

### The lane graph and the pair relations

A path has a reference line. `s` is the distance along it and `d` is the offset from it, positive
to the left. A lane is a band of `d` on a path (`Path`, `PathLane`). On the straight road the
reference line is `y = 0`, thus `s = x` and `d = y`, and lane `i` is the band
`d ∈ [i·w, (i+1)·w]`. See [coordinate systems](coordinate-systems.md#the-path-frame).

The road of the YAML (`RoadSpec`) has two forms. The path of each actor comes from
`ScenarioModel::actor_paths`.

- The straight road has two paths, `road_fwd` and `road_bwd` (`STRAIGHT_FWD` and `STRAIGHT_BWD`),
  each with one band for each lane. The choice of a path gives the direction of travel of an actor.
  The path is the `path:` key of the actor, or else the direction of its start lane. `s_dot` is never negative
  on a path. The two paths have the relation `Opposing`.
- The `t_junction` road is a network of lanes made of lines and arcs (`RoadNetwork::Lanes`,
  `RoadNetwork::t_junction` in `src/road/network.rs`). The lanes follow each other in `s`, and a
  path is a chain of lanes. The compiler gives the curvature of each segment
  (`Path::curvature_profile`). The encoders use it for the curve speed cap (see
  [z3_constraints.md](z3_constraints.md#13-curve-speed-cap)).

The compiler makes six paths from the preset (D21). They are `left_turn` (stem to north arm),
`right_turn` (stem to south arm), `straight_nb`, `straight_sb`, `south_left` (south arm to stem)
and `north_right` (north arm to stem). The three turns have an arc.

On a junction, two paths can cross. The compiler finds the conflict zone of each path
(`src/road/zones.rs`): the `s` interval in which its lane band overlaps the band of the other
path. The pair gets the relation `Crossing { zone_a, zone_b }`. The scenario type
`crossing_conflict` reads the two zones through the atom `InLane` on a zone name. The solver and
the validator measure the PET from the same zones (`pet_steps` in `src/solver/measures.rs`).
The PET is a count of whole time steps.

For a `Merge` pair, `LaneGraph::pre_merge_zones` gives the overlap before the merge point as one
zone on each path. `merge_conflict` reads these zones.

For each pair of paths, the lane graph gives one `PairRelation`:

| Relation | Meaning |
|----------|---------|
| `Parallel { offset }` | One shared `s` frame: `s_b = s_a + offset`. On the straight road, two actors on one path have this relation, with offset 0. |
| `Opposing { length }` | The two paths of the straight road, in opposite directions: `s_b = length − s_a`, `s_dot_b = −s_dot_a` and `d_b = −d_a`. It is a shared frame. |
| `Merge { point_a, point_b }` | A shared frame from the merge points on. The lane bands can overlap before the points. |
| `Split { point_a, point_b }` | No pair frame (D23 (b)). The paths share their first lane and then part. |
| `Crossing { zone_a, zone_b }` | No shared frame. The lane bands overlap in one zone on each path. |
| `None` | The lane bands do not overlap. |

A pair atom (`DistanceGT`, `Ttcgt`, `Ahead` and the others) compares the `s` of two actors. It
has a meaning only if the pair has a shared frame. `check_pair_relations` (`src/ltl/pairs.rs`)
checks each pair atom of the formula, and `LTLGenerator::generate` calls it.

Take a pair atom on a pair with no shared frame. Generation then stops with an `InvalidSpec` error. The error names the
atom, the actors and the relation. In the encoder, `pair_frame` gives the static frame of a pair
(`PairFrame`) and `same_lane_guard` adds the dynamic same-lane test.

### The measures

`src/solver/measures.rs` defines five measures. They are the gap, the relative speed, the
closing speed, the TTC and the speed. Each measure has one definition. A definition has up to three forms:

- a Z3 term with its guard, for the atoms
- a form for the optimizer
- an `f64` form for the validator

Thus the solver, the optimizer and the validator measure each quantity in the same way. The module doc of `measures.rs` has the table
of forms.

## How the solver works

The core idea is bounded model checking. Time is discretized into a finite number of
steps over a fixed horizon, and the LTL formula is expanded across those steps into
an ordinary boolean formula. `Always(φ)` becomes the conjunction of `φ` at every
remaining step; `Eventually(φ)` becomes the disjunction; `Until` and `Next` unroll
the same way. Each atomic proposition is lowered to a Z3 constraint over the actor
variables at a specific step. Alongside the expanded formula, the encoder asserts the
physics: the kinematic update equations, the initial conditions, and the velocity,
acceleration, and lane bounds. Z3 then searches for an assignment that satisfies all
of it at once, and that assignment is the scenario.

A defining property of this encoding is that it stays inside linear real arithmetic
(QF_LRA). This is a deliberate constraint that runs through every part of the
encoder. QF_LRA is decidable, so Z3 answers definitively rather than returning
"unknown", and Z3's `Optimize` backend has usable support for it, which the nonlinear
fragments do not have. Keeping the encoding linear has a cost. The bicycle model's
true dynamics are nonlinear (products of variables), so the encoder recovers
linearity through a small-angle approximation and a constant reference-speed
linearization: each actor's speed range is split into buckets, a boolean selects the
bucket a given step falls in, and the constant midpoint of that bucket stands in for
the variable speed inside the products. Time-to-collision is a division and therefore
cannot be a linear objective at all, so the optimizer ranks scenarios against a set of
constant TTC thresholds rather than against TTC directly. Each assertion is a
comparison between existing variables with no variable-by-variable products, which
keeps the problem in the fragment Z3 can both decide and optimize.

The per-constraint SMT encoding, with the exact formulas for each proposition and each
kinematic update, is documented for contributors in
[z3_constraints.md](z3_constraints.md).

## Scenario types and the `ScenarioModel` trait

A scenario type is a behavior, and each one is a `ScenarioModel`
(`src/scenarios/mod.rs`). The trait requires a single method, `generate_ltl`, which
produces the behavioral formula for that scenario. Three further methods have
defaults: `validate` for scenario-specific checks, `generate_safety` for the pairwise
safety formula (most scenario types keep the default), and
`add_z3_constraints` for the rare case that needs direct Z3 assertions beyond the LTL
encoding.

Six scenario types ship today. Each one is an interaction pattern: the LTL skeleton, the measure and the pair relation that it requires. The `ScenarioType` enum in `src/dsl/types.rs` maps
each YAML `scenario_type` value to its model through `get_model`:

| `scenario_type` | Model | Behavior |
|-----------------|-------|----------|
| `enter_lead` | `EnterLeadModel` | NPC changes into the lane of the ego, ahead of the ego. The side is the `direction` of its lane changes. Pair relation `Parallel` |
| `exit_lead` | `ExitLeadModel` | the lead vehicle in the lane of the ego changes to another lane. Pair relation `Parallel` |
| `pass` | `PassModel` | the passer (`behavior.passer`) passes the passed actor (`behavior.passed`) with two lane changes. Pair relation `Parallel`. The optional `behavior.oncoming` is an actor on the opposite path. The pair of the passer and this actor must have the relation `Opposing`, and `violate` applies to that pair only. The other actors are traffic. See [Roles of the scenario type `pass`](yaml-reference.md#roles-of-the-scenario-type-pass) |
| `longitudinal` | `LongitudinalModel` | the ego follows or approaches an object in its lane, with no lane change. Pair relation `Parallel` |
| `pedestrian_crossing` | `PedestrianCrossingModel` | pedestrian crosses while ego approaches |
| `crossing_conflict` | `CrossingConflictModel` | on a `t_junction` road, the paths of two actors cross (`behavior.first`, `behavior.second`). Pair relation `Crossing` |
| `merge_conflict` | `MergeConflictModel` | on a `t_junction` road, the paths of two actors merge (`behavior.first`, `behavior.second`). Pair relation `Merge` |

A scenario type may branch on spec data only to fill in an argument of the pattern (actor, path,
side, lane, bound). A branch that selects other events is a defect. The rules for a new type are in
[creating scenario types](creating-scenario-types.md#when-is-a-new-scenario-type-necessary).

Adding a new type means implementing the trait and registering the variant. The full
walkthrough is in [creating scenario types](creating-scenario-types.md).

## Constraint modes and multi-scenario diversity

Each controllable safety constraint carries a mode, set either in bulk or per
constraint (see the [YAML reference](yaml-reference.md)):

- **Enforce** lowers the constraint to `G(c)`: it must hold at every step.
- **Violate** lowers the whole field to one `F(¬c₁ ∨ ¬c₂ ∨ …)`: one actor (or pair) must
  break the bound at some step.
- **Ignore** omits the constraint entirely.

A single helper, `push_constraint`, takes one field and all its atoms (one for each actor
or pair). `Enforce` adds one `G` for each atom. `Violate` adds one `F` over the disjunction of
the breaches. The full rule is in
[constraint modes](z3_constraints.md#53-constraint-modes). Adversarial
generation is every mode set to Violate. The `--adversarial` flag selects the
`violate_all` shorthand. There is no separate adversarial code path.
See [adversarial generation](adversarial-generation.md).

When more than one scenario is requested, diversity comes primarily from **stratified
sampling**. Before generation starts, every free initial-condition range in the spec
(each actor's `position:` or `initial_speed:` given as a range rather than a fixed value, the
ego included) is cut into `N` strata, and a seeded Latin hypercube assigns scenario
`i` one stratum per dimension (`--seed`, default `0x5745_4156_4552`; see
[`src/solver/diversity.rs`](../src/solver/diversity.rs)). This is what actually spreads
a batch: at `e851b9b`, `-n 5` on `cut_in_left.yaml` moved the NPC's initial `position_x`
from 1.86 m of its declared 60 m range to 48 m, and the ego's from no spread
(0 m of 55 m) to 33 m. `cargo run`'s own printed diversity report for the same batch
shows the aggregate effect: min pairwise L∞ distance rose from 0.0108 to 0.4000, mean
from 0.0516 to 0.6950.

On a junction, the parser turns `distance_to_zone` into a `position:` range on the path of the
actor. The solver stratifies that range.

The diversity report reads `s` and `s_dot` of the path frame of each state, and the lane
signature of a state holds its path id. On the straight road these are `x` and `vx`.

The **blocking clause** stays underneath as a safety net. It is not the primary
mechanism. After each solve it asserts a clause that excludes a near duplicate
(0.5 m / 0.2 m/s at `t = 0`) of the solution just found. Two scenarios then cannot be
near duplicates, even if their strata collapse under the fallback ladder described below. The
clause does not by itself produce spread, and it does not touch anything beyond the `t = 0`
position and velocity. See
[blocking clauses](z3_constraints.md#6-multi-scenario-blocking-clauses).

The clause compares `s` and `s_dot` of each actor on its own path. On a junction path these
differ from the world `x` and `vx`.

Neither mechanism reaches manoeuvre structure. `distinct_lane_sequences` on the same
run is `1/5` before and after: every scenario still performs the same lane change at
the same simulated time, because `collect_lane_change_data`
(`src/solver/encoder_utils.rs:248`) collapses a declared timing range to its midpoint
before the solver ever sees it. Widening the initial-condition spread does not widen
that: making the timing a solver variable is separate, still-pending work.

A stratum cell can be genuinely infeasible – `enter_lead` requires the NPC ahead of
the ego, so the ego-high/NPC-low corner has no solution. On that outcome the solver
relaxes one dimension's stratum at a time (narrowest declared range first) and finally
drops stratification for that scenario, logging each step with `tracing::warn!`. A library user must install a
`tracing` subscriber to see these messages. A spec that pins
every value still produces one scenario regardless of `num_scenarios`, because there is
nothing left to sample.

## Module map

```
src/
  main.rs                    CLI entry point
  lib.rs                     Public API, single/multi and SAT/optimizer dispatch
  error.rs                   Error types
  test_support.rs            ScenarioSpec fixtures for unit tests (test builds only)
  dsl/
    types.rs                 ScenarioSpec, ActorSpec, RoadSpec, ScenarioType, ConstraintModes
    parser.rs                YAML parsing, import preprocessing, validation
  road/
    mod.rs                   Road compiler: LaneGraph, Path, PairRelation, compile
    network.rs               RoadNetwork, the input of the compiler
    geometry.rs              Lines, arcs and poses of a reference line
    zones.rs                 Conflict zones of two paths
  ltl/
    formula.rs               LTLFormula AST and Proposition variants
    generator.rs             LTLFormula generation, canonical validation point
    pairs.rs                 Check of the pair atoms against the pair relations
    encode.rs                Bounded-LTL expansion + proposition → Z3 lowering
  solver/
    encoder.rs               GenericEncoder facade, pair_frame and same_lane_guard
    measures.rs              Gap, relative speed, closing speed, TTC and speed
    coordinate_encoder.rs    CoordinateEncoder trait (the plugin point)
    encoders/
      cartesian.rs           CartesianEncoder (2D point-mass)
      bicycle.rs             BicycleEncoder (kinematic bicycle, linearized to QF_LRA)
      pedestrian.rs          Shared pedestrian point-mass sub-model
    encoder_utils.rs         Shared helpers: lane-change resolution, value extraction
    objectives.rs            Optimizer objective encoding (GenericEncoder<OptimizerBackend>)
    diversity.rs             Stratified (Latin-hypercube) sampling of initial-condition ranges
    multi_solve.rs           encode_standard_pipeline, the solve loop and the blocking clause
    backend.rs               SolverBackend / OptimizerBackend traits
  scenarios/
    mod.rs                   ScenarioModel trait + default safety
    enter_lead.rs            per-type behavioral models
    exit_lead.rs
    pass.rs
    longitudinal.rs
    pedestrian_crossing.rs
    crossing_conflict.rs     junction model: zone atoms and the PET formulas
    merge_conflict.rs        junction model: PET before the merge point, gap after it
  scenario/
    model.rs                 Scenario, ActorTrajectory, State, ValidationInfo
    lane_ids.rs              Lane-id mapping shared by the XOSC and XODR exporters
    visualization_common.rs  Viewport, colour and projection helpers shared by SVG and GIF
    extractor.rs             Test-only helper around extract_scenario (private module)
    metrics.rs               Extraction + independent metric re-derivation
    xosc_exporter.rs         OpenSCENARIO export
    xodr_exporter.rs         OpenDRIVE export
    openlabel_exporter.rs    OpenLABEL export
    svg_visualizer.rs        SVG static visualization
    gif_animator.rs          GIF animation export
```

## Related documents

- [User guide](user-guide.md): install, quick start, CLI reference
- [YAML reference](yaml-reference.md): the complete specification schema
- [Creating scenario types](creating-scenario-types.md): adding a `ScenarioModel`
- [Coordinate systems](coordinate-systems.md): Cartesian, bicycle, and the pedestrian sub-model
- [Output formats](output-formats.md): the six exported formats
- [Optimizer](optimizer.md): optimization targets and the LRA boundary
- [Adversarial generation](adversarial-generation.md): constraint modes and violation
- [Z3 constraints](z3_constraints.md): the per-constraint SMT encoding (advanced)
