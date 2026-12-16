# YAML Reference

This document is the field-by-field reference for the YAML that ScenarioWeaver
reads. It describes every key the parser accepts, its type, whether it is
required, its default, and what it means. For a narrative walkthrough of how to
assemble these fields into a working scenario, see
[authoring-scenarios.md](authoring-scenarios.md); for the concepts behind the
coordinate systems, see [coordinate-systems.md](coordinate-systems.md).

A scenario file is a single YAML document that deserializes into the
`ScenarioSpec` structure. Every struct in the schema is declared with
`deny_unknown_fields`, so any key the parser does not recognize is a parse
error, not a silently-ignored extra. This is deliberate: a typo such as
`min_tcc` for `min_ttc` stops generation with a message naming the offending
key, rather than leaving the constraint at its default and producing a scenario
that quietly ignores what you asked for. The same discipline applies to the
constraint-mode block, the actor behavior map, and the value-or-range fields,
each of which rejects input it does not recognize.

## Value shapes

Two conventions recur throughout the schema and are defined here once.

**ValueOrRange.** Several numeric fields (an actor's `position`, `initial_speed`,
`speed_limits`, and `acceleration`) accept either
a scalar or a two-element `[min, max]` array. A scalar fixes the value: the
solver is handed an equality and must honor it exactly. An array gives the
solver a closed interval to choose from, and it will pick any value inside
`[min, max]` that satisfies every other constraint. Fixing a value and giving a
range are the two ways you control how much freedom the solver gets; a file
that fixes everything asks for one specific scenario, while a file built from
ranges asks for a family of them.

```yaml skip
initial_speed: 15.0            # fixed: exactly 15 m/s
# initial_speed: [14.0, 16.0]  # range: solver chooses anywhere in [14, 16]
```

**deny_unknown_fields.** As above, unknown keys are rejected everywhere. When a
scenario fails to parse with a complaint about an unknown field, the cause is
almost always a misspelled key or a field placed at the wrong nesting level.

## Top-level: `ScenarioSpec`

The root of the document. The required fields have no default and must appear
in the file (or, for `road`, arrive through an import – see [Imports](#imports)).

| Key | Type | Required | Default | Meaning |
|---|---|---|---|---|
| `scenario_type` | enum | yes | n/a | Which behavioral model to generate. One of `enter_lead`, `exit_lead`, `pass`, `longitudinal`, `pedestrian_crossing`, `crossing_conflict`, `merge_conflict`. A removed name (`cut_in_left`, `cut_in_right`, `overtake_left`, `head_on`, `turn_across_path`) gives a parse error that names the replacement. See [Scenario types](#scenario-types). |
| `time_step` | float (s) | yes | n/a | Discretization interval. Must be at least `0.001`, and `duration / time_step` must not exceed 100000 steps. Smaller steps give smoother trajectories at the cost of solve time. |
| `duration` | float (s) | yes | n/a | Total scenario length. Must be positive, at most `3600.0`, and at least `time_step`. |
| `actors` | list of `ActorSpec` | yes | n/a | Every actor in the scenario. Exactly one must have `role: ego`, and at least one NPC or pedestrian must be present. |
| `min_ttc` | float (s) | straight road: yes | n/a | Minimum time-to-collision threshold. Must be positive. How it is applied is governed by `constraint_modes.min_ttc`. A `t_junction` road takes no `min_ttc`, except for `merge_conflict` (optional). Use `pet` for `crossing_conflict`. |
| `min_distance` | float (m) | straight road: yes | n/a | Minimum longitudinal distance threshold. Must be positive. Governed by `constraint_modes.min_distance`. A `t_junction` road takes no `min_distance`, except for `merge_conflict` (required). For `crossing_conflict` the zone formulas take its place (`constraint_modes.zone_order`). |
| `num_scenarios` | integer | yes | n/a | How many distinct scenarios to generate. Must be at least 1. Values above 1 stratify every declared `position:`/`initial_speed:` range (any actor, ego included) into that many strata and assign one scenario per stratum, seeded by the CLI's `--seed`; a blocking clause still rules out near duplicates (0.5 m / 0.2 m/s at `t = 0`) underneath; see [z3_constraints.md](z3_constraints.md#6-multi-scenario-blocking-clauses). A spec with no ranges – every value fixed – produces one scenario regardless of this field. See [architecture.md](architecture.md#constraint-modes-and-multi-scenario-diversity). |
| `road` | `RoadSpec` | effectively yes | none | The road geometry. See [`RoadSpec`](#roadspec). Validation rejects a spec with no road, so this must be present either inline or via `imports`. |
| `coordinate_system` | enum | no | `cartesian` | Motion model: `cartesian` (2D point mass) or `bicycle` (kinematic bicycle with heading and steering). See [coordinate-systems.md](coordinate-systems.md). |
| `constraint_modes` | shorthand or mapping | no | `enforce_all` | How each safety constraint is treated. See [Constraint modes](#constraint-modes). |
| `optimization_target` | enum | no | `none` | When set, the solver searches for an optimal scenario rather than any satisfying one. See [Optimization target](#optimization-target). |
| `optimize` | mapping | no | none | Optimizer target for one pair of actors: `{ minimize: <measure>, actors: [<id>, <id>] }`. Do not set it together with `optimization_target`. See [Optimization target](#optimization-target). |
| `behavior` | `ScenarioBehavior` | `pass`, `crossing_conflict` and `merge_conflict`: yes | none | The roles of the actors. `pass` reads `passer`, `passed` and the optional `oncoming` (see [Roles of the scenario type `pass`](#roles-of-the-scenario-type-pass)). `crossing_conflict` and `merge_conflict` read `first` and `second` (see [Roles of the junction types](#roles-of-the-junction-types)). Every other scenario type rejects these keys. |
| `pet` | `PetSpec` | `crossing_conflict` and `merge_conflict`: yes | none | The post-encroachment time of the two actors whose paths cross or merge. See [`pet`](#pet). Every other scenario type rejects it. |
| `max_lateral_acceleration` | float (m/s²) | no | `2.0` | Comfort bound on lateral acceleration during lane changes. This is a genuine solver constraint. Must be positive. |
| `max_velocity` | float (m/s) | no | none | Optional upper speed bound. Must be positive if set. Governed by `constraint_modes.max_velocity`. |
| `min_velocity` | float (m/s) | no | none | Optional lower speed bound. Must be non-negative if set. Governed by `constraint_modes.min_velocity`. |
| `min_lateral_distance` | float (m) | no | none | Optional lateral separation bound. Must be positive if set. Governed by `constraint_modes.min_lateral_distance`. Applies only while a pair is longitudinally close; see the note below. |
| `max_relative_velocity` | float (m/s) | no | none | Optional bound on the relative speed of a pair, `\|Δs_dot\|`. Must be positive if set. Governed by `constraint_modes.max_relative_velocity`. |
| `max_acceleration` | float (m/s²) | no | none | **Report-only.** Must be positive if set. See the caveat below. |
| `max_deceleration` | float (m/s²) | no | none | **Report-only.** Must be negative if set. See the caveat below. |
| `bicycle_config` | `BicycleConfig` | no | none | Scenario-level default bicycle parameters. Only valid when `coordinate_system: bicycle`; rejected otherwise. See [`BicycleConfig`](#bicycleconfig). |
| `rules` | `RulesSpec` | no | see table | Behavior rules that decide which scenarios exist, for example the forward-progress floor and the pedestrian speeds. See [`RulesSpec`](#rulesspec). |
| `lane_width` | n/a | n/a | n/a | **Removed.** A top-level `lane_width` is a validation error: use `road.lane_width`. |

### `min_lateral_distance` and the longitudinal window

`min_lateral_distance` applies to every actor pair, in every scenario type, only
while the two actors are longitudinally close:

```text
at every step:   |dx| < W   =>   |dy| >= min_lateral_distance
```

`dx` and `dy` are the longitudinal and lateral separations of the pair. `W` is
the **longitudinal relevance window**:

```text
W = max( min_ttc * (the ego's declared top speed),  min_distance / 2 )
```

`W` is the distance that the ego can move in its own time-to-collision budget.
The floor is the longitudinal half-width of the pedestrian safety box, so the
two constraints use the same meaning of "longitudinally close". You do not set
`W` directly. It comes from fields that you already set.

The window is necessary because two actors can share a lane safely when they
are far apart:

- An `enter_lead` scenario ends with the npc in the ego's lane, where `|dy| = 0`.
- A `pass` scenario starts the passer and the passed actor in one lane.
- A crossing pedestrian walks through the lateral position of the ego.

Without the window, the bound applies at every step, and each of these pairs
breaks it. Then `enforce` is unsatisfiable on every built-in scenario type.
For a pedestrian, a small value held only because the solver samples the
trajectory at discrete steps. A smaller `time_step` made an unchanged spec
unsatisfiable.

What this means in practice:

- **A physically meaningful value works.** `min_lateral_distance: 2.0` on
  `examples/pedestrian_wide_road.yaml` (`W = 18.0 m`) is satisfiable. The
  pedestrian crosses while the ego is more than 18 m away. Or it waits at the
  kerb until the ego passes. On a cut-in, the npc must finish
  its merge while it is more than `W` ahead of the ego.
- **`enforce`** requires the clearance only inside the window. Outside the
  window, the pair can share a lane.
- **`violate`** asks for the negation, `|dx| < W AND |dy| < min_lateral_distance`
  at one step at least. This is a real near miss: the pair must be inside the
  window. A pair that is far apart in one lane does not satisfy it.
- **A larger `min_ttc` makes the window wider**, also when
  `constraint_modes.min_ttc` is `ignore`. If the window covers the whole
  scenario, the bound applies at every step again, and a realistic clearance
  becomes unsatisfiable.

`compute_validation_metrics` measures the same guarded property with the same
window. So `all_constraints_satisfied` in a generated scenario agrees with the
constraint that the solver received.

### Acceleration fields: report-only versus solver-enforced

Three fields carry the word "acceleration" at the top level, and they do not
all mean the same thing. They differ in whether the solver sees them at all, so
the distinction is set out here.

- `max_acceleration` and `max_deceleration` are **report-only**. They are not
  handed to the solver. After a scenario is generated, an independent
  validation pass compares the trajectory's acceleration against these bounds
  and records any excursion in the report. The solver is free to produce a
  scenario that exceeds them; you will simply be told that it did. If you want
  the solver to respect an acceleration bound, that is not the field to use.
- The **actual per-actor acceleration bound** is the actor's own
  `acceleration` range (see [`ActorSpec`](#actorspec)). Writing
  `acceleration: [-8.0, 3.0]` on an actor constrains that actor's longitudinal
  acceleration to `[-8, 3] m/s²` inside the solver, and the solver honors it.
- `max_lateral_acceleration` **is** a genuine solver constraint. It bounds the
  lateral acceleration during lane changes and defaults to `2.0 m/s²`.

In short: use the actor's `acceleration` range for a real longitudinal bound,
`max_lateral_acceleration` for a real lateral bound, and treat the top-level
`max_acceleration`/`max_deceleration` pair as post-hoc reporting only.

## `RoadSpec`

The top-level `road` key has one of two forms:

- The straight form: the keys in the table below.
- The junction form: one key, `t_junction`. See [`t_junction`](#t_junction).

A road with keys of the two forms is a parse error.

### The straight form

A single straight road with a fixed number of lanes, each carrying traffic in
one direction. Nested under the top-level `road` key.

| Key | Type | Required | Default | Meaning |
|---|---|---|---|---|
| `num_lanes` | integer | yes | n/a | Total number of lanes across both directions. Must be at least 1 and not more than 32. |
| `lane_width` | float (m) | yes | n/a | Width of every lane. Must be within `[1.0, 20.0]`. |
| `lane_directions` | list of int | no | all `+1` | One entry per lane: `+1` for forward (+x), `-1` for backward (-x). Its length must equal `num_lanes`. If you omit it, every lane is forward. See the rule below. |
| `road_length` | float (m) | no | auto | Length of the road. If omitted, it is `duration * rules.road_length_per_second` (30 m/s by default). Must be positive if set. |

**The `lane_directions` rule.** The list must have exactly `num_lanes` entries,
each `+1` or `-1`, and all forward lanes must come before all backward lanes –
a single forward block followed by a single backward block. `[1, 1, -1, -1]`
is valid; `[-1, -1, 1, 1]` and any interleaving such as `[1, -1, 1, -1]` are
rejected. This is not an arbitrary restriction: the OpenDRIVE exporter maps a
lane index to a physical position independently of direction, and splits
forward and backward lanes onto opposite sides of the road by index. An
interleaved layout would place a lane a full lane-width away from where its
trajectories actually drive, so the parser rejects it rather than emit a road
that disagrees with the motion on it.

If you omit `lane_directions`, every lane is forward. A three-lane road
without the key gets `[1, 1, 1]`.

The straight road has two paths. A `+1` lane is on `road_fwd`, and a `-1` lane is on `road_bwd`.
An actor takes the path of its start lane, or the path of its `path:` key. See
[Path of an actor](#path-of-an-actor).

### `t_junction`

A T-junction preset. The main road goes from south to north. The stem comes from the west.
Each arm has one lane in each direction, with right-hand traffic. The YAML gives three
values. It does not give lines or arcs.

```yaml skip
road:
  t_junction:
    lane_width: 3.5
    corner: 2.0
    arm_length: 50.0
```

| Key | Type | Required | Meaning |
|---|---|---|---|
| `lane_width` | float (m) | yes | Width of each lane. Must be finite and positive, and within `[1.0, 20.0]`. |
| `corner` | float (m) | yes | Distance from the far edge of the stem to the edge of the junction area. The left turn is a quarter arc with the radius `1.5 * lane_width + corner`. Must be finite and positive. |
| `arm_length` | float (m) | yes | Length of each arm outside the junction area. Must be finite and positive. |

The road compiler makes six paths from the preset:

| Path | Route |
|---|---|
| `left_turn` | from the stem to the north arm |
| `right_turn` | from the stem to the south arm |
| `straight_nb` | from south to north |
| `straight_sb` | from north to south |
| `south_left` | from the south arm to the stem |
| `north_right` | from the north arm to the stem |

Each path has one lane across it. The preset sets the relation of each pair of paths. The
table has the relation of each pair (`w` is `lane_width`, `c` is `corner`, `L` is `arm_length`):

| | `straight_nb` | `straight_sb` | `right_turn` | `south_left` | `north_right` |
|---|---|---|---|---|---|
| `left_turn` | `Merge` | `Crossing` | `Split` (at `L`, `L`) | `Crossing` | `None` (the bands touch) |
| `straight_nb` | | `None` | `None` | `Split` (at `L`, `L`) | `None` |
| `straight_sb` | | | `Merge` | `Crossing` | `Split` (at `L`, `L`) |
| `right_turn` | | | | `None` (the bands touch) | `None` |
| `south_left` | | | | | `Merge` |

- `Crossing`: the lane bands overlap in one conflict zone on each path. The two paths have no
  shared frame.
- `Merge`: the two paths share their lanes from a merge point on each path to the end. They have
  a shared frame from the merge points on. Before the merge points, the bands can overlap.
- `Split`: the two paths share their first lane and then part. The relation has no pair frame.
  A pair atom on a `Split` pair is an error.
- `None`: the bands do not overlap.

An actor on a `t_junction` road must have a `path:` key. The error for a missing key lists the
known paths.

Two scenario types accept a `t_junction` road: `crossing_conflict` (pair relation `Crossing`) and
`merge_conflict` (pair relation `Merge`). No other type accepts it. Any other pair gives a
validation error that names the scenario type and the road form.

| Example | Type | Paths |
|---|---|---|
| [`examples/crossing_left_turn_after_straight.yaml`](../examples/crossing_left_turn_after_straight.yaml) | `crossing_conflict` | `left_turn` and `straight_sb` |
| [`examples/crossing_pass_straight_oncoming_turning_left.yaml`](../examples/crossing_pass_straight_oncoming_turning_left.yaml) | `crossing_conflict` | `straight_sb` and `south_left` |
| [`examples/merge_left_turn_obj_from_right.yaml`](../examples/merge_left_turn_obj_from_right.yaml) | `merge_conflict` | `left_turn` and `straight_nb` |
| [`examples/merge_right_turn_obj_from_left.yaml`](../examples/merge_right_turn_obj_from_left.yaml) | `merge_conflict` | `right_turn` and `straight_sb` |

The CRUISE row of the left-turn merge is `left_turn_with_obj_from_right_passing_straight`.
The ego turns left from the stem. It crosses the car from the left on `straight_sb`, and it
merges with the car from the right on `straight_nb`.

A `t_junction` spec rejects these keys:

- On an actor: `lane`, `position` and `lane_changes`. The path has one lane across it. Give
  `distance_to_zone` in place of `lane` and `position`. The key `path` is mandatory.
- At the top level, for `crossing_conflict`: `min_ttc`, `min_distance`, `max_relative_velocity`
  and `min_lateral_distance`. The two paths cross and have no shared frame. Give the time margin
  of the pair as `pet`.
- At the top level, for `merge_conflict`: `min_lateral_distance` and `max_relative_velocity`.
  The type takes `min_distance` (required) and `min_ttc` (optional), because the two paths
  share a frame after the merge point.
- In `constraint_modes`, for `crossing_conflict`: the keys `min_ttc` and `min_distance`. Use
  `pet` and `zone_order`.

The solver caps the speed of a vehicle on an arc of a turn. The key
`rules.curve_lateral_acceleration` sets the cap (see [`RulesSpec`](#rulesspec)).

### `pet`

The top-level key `pet` sets the post-encroachment time (PET) of `crossing_conflict` and
`merge_conflict`. The PET is a whole number of steps of `time_step`. The solver counts the steps
from the first step at which the actor `behavior.first` is out of its zone. It stops at the first
step at which the actor `behavior.second` is in its zone. For `merge_conflict`, the zone is the
overlap of the two lane bands before the merge point.

```yaml skip
pet: { min: 0.5, max: 1.5 }
```

| Key | Type | Required | Meaning |
|---|---|---|---|
| `min` | float (s) | yes | The smallest PET. The solver requires `ceil(min / time_step)` steps or more. Must be finite and positive. |
| `max` | float (s) | no | The largest PET. The solver permits `floor(max / time_step)` steps or less. It must give at least as many steps as `min`. |

The scenario types `crossing_conflict` and `merge_conflict` require `pet`. Every other type rejects it. The mode key
`constraint_modes.pet` governs the minimum. The output has the PET in
[`validation.pet`](output-formats.md#json-json).

A conflict zone and the PET use the reference point of each actor, not its body. A PET floor
does not guarantee that two bodies do not touch. For example, with the floor `min: 0.5` the
example `crossing_left_turn_after_straight_min_pet` had a body overlap at t = 2.75 s and still
reported `all_constraints_satisfied: true`. The example now has the floor `min: 0.75`. Check
a PET result with the `dimensions` of the actors before you use it as a near-miss.

## `ActorSpec`

One entry in the top-level `actors` list. Every actor's position and speed can
be fixed or given as a range; ranges let the solver choose concrete values that
satisfy the scenario's constraints.

| Key | Type | Required | Default | Meaning |
|---|---|---|---|---|
| `id` | string | yes | n/a | Unique identifier for the actor. Duplicate IDs are rejected. |
| `role` | enum | yes | n/a | `ego`, `npc`, or `pedestrian`. Exactly one `ego` is required; pedestrians use a simplified point-mass model with no steering. |
| `lane` | integer | straight road: yes | n/a | Starting lane index, `0`-based. Must be less than `num_lanes`. A `t_junction` road takes no `lane`. |
| `position` | ValueOrRange (m) | straight road: yes | n/a | Initial longitudinal position along the road. A range gives the solver a spawn window. A `t_junction` road takes no `position`. |
| `distance_to_zone` | ValueOrRange (m) | `t_junction` road: yes | n/a | The distance along the path of the actor from its start to the start of its conflict zone. A range gives the solver a spawn window. Must be positive and not longer than the path before the zone. A straight road takes no `distance_to_zone`. |
| `initial_speed` | ValueOrRange (m/s) | yes | n/a | Speed at `t = 0`, as a magnitude. Must be non-negative. For a vehicle, it is a start state only: see [`speed_limits`](#speed_limits). For a pedestrian, it is the start range of the crossing speed. Its maximum is also the ceiling of that speed at every step. |
| `speed_limits` | number or `[min, max]` (m/s) | no | none | Vehicles only. The along-track speed stays inside this range at every step. One number `v` means `[v, v]`. `initial_speed` must be inside it. Rejected on a pedestrian. See [`speed_limits`](#speed_limits). |
| `acceleration` | ValueOrRange (m/s²) | yes | n/a | Acceleration bound along the direction of travel of this actor, in the frame of its path. It holds for every actor and for both coordinate systems. This is the real per-actor acceleration constraint the solver enforces. |
| `path` | string | no | from the lane | The path of the actor. On a straight road: `road_fwd` or `road_bwd`. See [Path of an actor](#path-of-an-actor). On a `t_junction` road the key is required: it is one of the six paths of the preset. |
| `behavior` | map | no | `{}` | Scenario-specific behavior parameters. Only two keys are accepted; see [Behavior keys](#behavior-keys). |
| `lane_changes` | list of `LaneChangeConfig` | no | `[]` | Zero or more lane changes, applied in order. Presence in the list means enabled, with no separate on/off flag. A `t_junction` road takes no `lane_changes`. |
| `bicycle_params` | `BicycleParams` | no | none | Per-actor bicycle parameters, overriding `bicycle_config`. Only valid under `coordinate_system: bicycle`; rejected otherwise. See [`BicycleParams`](#bicycleparams). |
| `dimensions` | `{length, width, height}` (m) | no | vehicle 4.5 × 1.8 × 1.4; pedestrian 0.6 × 0.6 × 1.8 | The size of the actor. Each value must be finite and above 0. The `.xosc` export writes it as the `BoundingBox`, and the JSON output shows it. The solver does not read it: `min_distance` stays a distance from centre to centre. |

The lowest start position of a vehicle must not be past the end of its path. A spec with such a
start gives a validation error that names the actor, the path and the length of the path. The
solver keeps each vehicle on its path to the horizon, so such a start has no solution.

### Path of an actor

The direction of travel of an actor is the choice of a path. The straight road has two paths:

- `road_fwd`: the road in the direction of `s`. A lane with `lane_directions` entry `+1` is on it.
- `road_bwd`: the same road in the other direction. A lane with `lane_directions` entry `-1` is on it.

`s_dot` is never negative on a path. An actor on `road_bwd` moves with positive `s_dot` along
`road_bwd`. Its world `x` decreases.

- If `path` is absent, the lane gives the path: `road_fwd` for `+1`, `road_bwd` for `-1`.
- If `path` is present, it must agree with `lane_directions[lane]`. A vehicle with `path: road_bwd` in
  a `+1` lane is an error. Move the actor to a lane in the direction of the path, or remove `path`.
- A name other than a path of the road is an error. The message lists the known paths.
- A pedestrian takes only `road_fwd`.
- On a `t_junction` road each actor needs a `path`. See [`t_junction`](#t_junction).

The actor key `direction` does not exist now. A file that still sets it gives the parse error "the path of
the actor gives the direction of travel; remove `direction`, or set `path:`".

### Behavior keys

The `behavior` map is untyped, so it is validated against a small allowlist
rather than a per-scenario-type schema. Only two keys are accepted; any other
key is a parse error, which turns a typo such as `walking_moad` into an
immediate failure rather than a silently-defaulted behavior. Each accepted key
is range-checked too, so a well-spelled key holding a nonsense value is also an
error rather than a silent default.

| Key | Values | Meaning |
|---|---|---|
| `walking_mode` | `walk`, `run`, `hesitate` | Pedestrian gait. `walk` caps speed at `rules.pedestrian_walk_speed` (2.0 m/s by default), `run` at `rules.pedestrian_run_speed` (5.0 m/s by default), `hesitate` introduces pauses during the crossing. |
| `direction` | `left_to_right`, `right_to_left` | Pedestrian crossing direction. `left_to_right` moves the pedestrian from the left of the ego (`d > 0`) to the right of the ego (`d < 0`) in the frame of the path of the ego. `right_to_left` moves it the other way. The ego must be on `road_fwd`. |

Both keys apply to a pedestrian only. A vehicle that sets `walking_mode` or `direction` is an error.
A `walking_mode` other than `walk`, `run` or `hesitate` is an error.
A pedestrian that sets `lane_changes` or `bicycle_params` is also an error. For vehicles, the
behavioral pattern comes from `scenario_type` and `lane_changes`, not from the `behavior` map of the actor.
The top-level `behavior` key is a different key: see [Roles of the scenario type `pass`](#roles-of-the-scenario-type-pass).
The key `behavior.speed_retention` no longer exists. If a spec sets it, validation
fails with a message that names the replacement: the actor key `speed_limits`.

#### `speed_limits`

`initial_speed:` is a start state. It pins the speed of the actor at `t = 0`
and nothing else refers to it again. Between the first and last step, only the
`acceleration:` band of the actor, the net-displacement floor and the
terminal-step floor bound its speed (see
[`docs/z3_constraints.md`](z3_constraints.md)). Thus, without `speed_limits`, an
actor can leave its start range. In `examples/cut_in_left.yaml`, the `npc` starts
at `[16, 20]` m/s, and a solved scenario takes it down to 5.4 m/s and up to
32.9 m/s.

`speed_limits: [min, max]` is an actor key, next to `initial_speed`. It bounds the
speed of this actor at every step. The speed is `s_dot`, the speed along the path of the
actor. It is never negative, so the same range holds on `road_fwd` and on `road_bwd`:

```text
min  <=  s_dot[t]  <=  max          for t = 0 .. horizon
```

One number `v` means `[v, v]`: the actor holds an exact speed. Validation
rejects these specs:

- `speed_limits` on a pedestrian. The crossing speed of a pedestrian comes from
  `initial_speed` and `walking_mode`.
- A value that is not finite, or not `0 <= min <= max`.
- An `initial_speed` range that is not inside `speed_limits`.

The key is off by default. You opt in for each actor, on purpose. A speed
floor on every actor at every step would forbid hard braking, and the ego must
brake for a pedestrian in the road. In that scenario type, the braking is the
point. For each actor, you state which vehicles are background traffic that
holds a speed and which vehicle is under test and can do anything. Both head-on
examples set `speed_limits` on `slow_npc` and `oncoming_npc` and leave the ego free.

Both bounds are constants against one solver variable, so the encoding stays in
QF_LRA. The key can make a spec unsatisfiable. If the limits contradict what the
safety constraints need, the generator reports UNSAT. It does not return a
vehicle that ignores its limits.

A pedestrian has no `speed_limits`, but its `initial_speed` already acts as a
limit. The maximum of `initial_speed` is the ceiling of the crossing speed at
every step, and the range is also the start range.

`speed_limits` is not the same as the spec-wide `max_velocity` and
`min_velocity`:

| | `speed_limits` | `max_velocity` / `min_velocity` |
|---|---|---|
| Scope | One actor | All actors in the spec |
| Enforcement | Always a hard constraint | Set by `constraint_modes` (`enforce`, `ignore`, `violate`) |
| Mode | None | Yes |

## `LaneChangeConfig`

One entry in an actor's `lane_changes` list. Multiple entries describe
sequential lane changes, each applied to the lane the actor reached after the
previous one.

| Key | Type | Required | Default | Meaning |
|---|---|---|---|---|
| `direction` | enum | yes | n/a | `left` or `right`, relative to the actor's own direction of travel. See the note below. |
| `start_time` | number (s) | yes | n/a | When the change begins. Give one value: a range is a parse error, because the solver does not choose the time. Must be non-negative and start before the horizon. The time is rounded down to a whole number of steps, and a time within 1e-9 steps of a step counts as that step (`2.4` with `time_step: 0.1` is step 24). |
| `duration` | number (s) | yes | n/a | How long the change takes. Give one value: a range is a parse error. Must be positive and at least `time_step`, otherwise it spans no simulated step and would be discarded. `start_time + duration` must not be more than the scenario `duration`. |

**Left and right are the sides of the actor.** `left` moves one lane to the left of the
direction of travel of the actor. This is the side of positive `d`. `right` moves
one lane to the right. For an actor on `road_fwd`, `left` raises the lane index and `right`
lowers it. For an actor on `road_bwd`, `left` lowers the lane index and `right` raises it. In
both cases the side agrees with OpenDRIVE (see
[coordinate-systems.md](./coordinate-systems.md#left-and-right-in-the-dsl)). The solver discovers the actual
trajectory of each change dynamically under smoothness constraints; you specify
only the direction, the start time, and the duration.

A lane change must stay on the road. A change whose target lane index falls
outside `0 .. num_lanes` is rejected. For `enter_lead`,
an NPC's lane changes must also end in the ego's lane – otherwise
the two never share a lane, no conflict is asserted, and `min_ttc`/`min_distance`
are never evaluated for the pair. Validation catches this and tells you which
lane the actors end up in.

## `BicycleParams`

Per-actor kinematic bicycle parameters, given under an actor's `bicycle_params`
key. Only meaningful when `coordinate_system: bicycle`. All three fields are
required when the struct is present.

| Key | Type | Required | Default | Meaning |
|---|---|---|---|---|
| `wheelbase` | float (m) | yes | n/a | Distance between the front and rear axles. Must be positive. |
| `max_steering_angle` | float (rad) | yes | n/a | Maximum steering angle at the front wheels. Must be positive and below π/2. |
| `max_steering_rate` | float (rad/s) | yes | n/a | Maximum rate of change of the steering angle. Must be positive. |

The minimum turn radius is the exact kinematic relation
`wheelbase / tan(max_steering_angle)`, so these parameters directly bound how
tightly the vehicle can turn.

## `BicycleConfig`

Scenario-level default bicycle parameters, given under the top-level
`bicycle_config` key. Any actor without its own `bicycle_params` inherits these.
Valid only when `coordinate_system: bicycle`, and rejected otherwise. All three
fields are required when the struct is present.

| Key | Type | Required | Default | Meaning |
|---|---|---|---|---|
| `default_wheelbase` | float (m) | yes | n/a | Wheelbase for actors without their own `bicycle_params`. Must be positive. |
| `default_max_steering_angle` | float (rad) | yes | n/a | Maximum steering angle for such actors. Must be positive and below π/2. |
| `default_max_steering_rate` | float (rad/s) | yes | n/a | Maximum steering rate for such actors. Must be positive. |

Under the bicycle model, every non-pedestrian actor must have parameters from
one source or the other. A vehicle with neither its own `bicycle_params` nor a
scenario-level `bicycle_config` is a validation error.

## `RulesSpec`

Some rules decide which scenarios exist. The `rules` key sets them. The key is
optional, and each key in it is optional. A spec with no `rules` key gives the
same scenarios as before the key existed. An unknown key in the block is a parse
error. A value out of its range stops generation with a message that names the
key.

```yaml fragment
rules:
  forward_progress_fraction: 0.6
  max_lateral_speed: 1.5
  pedestrian_box_divisors: [2.0, 1.5]
```

| Key | Type | Default | Valid range | Meaning |
|---|---|---|---|---|
| `forward_progress_fraction` | float | `0.5` | `[0, 1]` | Each vehicle must cover this fraction of `duration` times its lowest declared speed. The lowest declared speed is `speed_limits[0]` if the actor sets it, and the lowest `initial_speed` if not. The floor stops a vehicle that parks to satisfy every safety atom. A value above 1 asks for more distance than the declared speed gives. |
| `terminal_speed_fraction` | float | `0.5` | `[0, 1]` | Each vehicle must have this fraction of its lowest declared speed at the last step. The encoder asserts the floor only for an actor whose speed and acceleration bands can reach it. |
| `lateral_velocity_ratio` | float | `0.15` | above 0, at most `0.3` | During a lane change, `\|vy\| <= ratio * \|vx\|`. The bicycle model also uses `atan(ratio)` as its heading bound. It replaces `sin(theta)` with `theta`, and the error is more than 1.4 % above `0.3`. |
| `max_lateral_speed` | float (m/s) | `2.0` | above 0, at most `5.0` | Absolute limit of `\|vy\|` for each vehicle. A lane change of one lane over 3 s needs about 1.2 m/s. |
| `pedestrian_walk_speed` | float (m/s) | `2.0` | above 0, at most `pedestrian_run_speed` | Highest speed of a pedestrian with `walking_mode: walk`. |
| `pedestrian_run_speed` | float (m/s) | `5.0` | above 0, at most `12.0` | Highest speed of a pedestrian with `walking_mode: run`. |
| `pedestrian_acceleration` | float (m/s²) | `1.0` | above 0, at most `5.0` | Highest acceleration and highest deceleration of a pedestrian. The `acceleration` range of the actor is cut to this limit. |
| `pedestrian_box_divisors` | `[longitudinal, lateral]` | `[2.0, 1.5]` | each from `1.0` to `10.0` | The pedestrian safety box has the half-sizes `min_distance / longitudinal` and `min_distance / lateral`. A divisor below 1 makes the box larger than `min_distance`. |
| `road_length_per_second` | float (m/s) | `30.0` | above 0, at most `100.0` | The road length per second of `duration`, when `road.road_length` is not set. |
| `sidewalk_width` | float (m) | `2.0` | above 0, at most `10.0` | Width of the sidewalk strip on each side of the road. A pedestrian starts at the middle of the strip. |
| `ttc_levels` | list of floats (s) | 21 levels: `0.25, 0.5, 0.75, 1, 1.5, 2, 2.5, 3, 3.5, 4, 5, 6, 8, 10, 12.5, 15, 20, 25, 30, 40, 60` | not empty, each level above 0, strictly increasing | The levels of the TTC ladder of the `minimize_ttc` and `maximize_ttc` objectives. The optimum is a bound that is exact only on a level. A finer ladder gives a tighter bound and a larger problem. Both optimizer forms (`optimize` and `optimization_target`) and the CLI flag `--optimize` read this key. The top level is the highest value that `maximize_ttc` can report. |
| `bicycle_speed_bucket_width` | float (m/s) | `5.0` | above 0, at most `50.0` | Width of a reference-speed bucket of the bicycle model. A narrower bucket gives a smaller error in the link of the heading to the lateral speed. It costs one Bool for each bucket and lane-change step. |
| `bicycle_max_speed_buckets` | integer | `8` | 1 to 64 | Highest number of speed buckets for one actor. If the speed range of the actor needs more, the buckets become wider than `bicycle_speed_bucket_width`. |
| `curve_lateral_acceleration` | float (m/s²) | `3.0` | above 0, at most `10.0` | Highest lateral acceleration of a vehicle on a curved segment of its path. On a segment of curvature `κ`, the speed along the path is at most `sqrt(curve_lateral_acceleration / \|κ\|)`. The default is the limit of UN Regulation No. 79, paragraph 5.6.2.1.3 (b), for the lane-keeping function of a car. A straight road has no curved segment, so the key does not change its scenarios. See [Curve speed cap](z3_constraints.md#13-curve-speed-cap). |

`pedestrian_walk_speed` and `pedestrian_run_speed` set the pedestrian speed
cap in the solver. `max_lateral_speed` does not apply to a pedestrian.

The `.xodr` exporter and the `lateral_relevance_window` of
`min_lateral_distance` still use the default `sidewalk_width` and the default
longitudinal divisor.

## Scenario types

The `scenario_type` field selects one of seven behavioral models. Each generates
its own LTL and validation rules. A scenario type is one interaction pattern: the LTL
skeleton, the measure and the pair relation that it requires. The YAML gives the road, the path
of each actor, the side and the ranges.

| Value | Meaning | Required pair relation |
|---|---|---|
| `enter_lead` | An NPC in another lane changes into the lane of the ego, ahead of the ego. The `direction` of its lane changes gives the side (from the left or from the right). | `Parallel` for the ego and the NPC. |
| `exit_lead` | The lead vehicle in the lane of the ego changes to another lane. The `direction` of its lane changes gives the side. The ego does not change lane. | `Parallel` for the ego and the lead. |
| `pass` | The passer starts behind the passed actor in the same lane, changes lane out and back (two `lane_changes`), and ends ahead of the passed actor. The other actors are traffic. | `Parallel` for the passer and the passed actor. |
| `longitudinal` | The ego follows or approaches an object ahead in its lane. No actor changes lane. The speed ranges and the modes of `min_ttc` and `min_distance` give follow, approach or a static object. | `Parallel`. An `Opposing` pair gives an error that names `pass` with `behavior.oncoming`. |
| `pedestrian_crossing` | A pedestrian crosses the road while the ego approaches. | Not applicable. |
| `crossing_conflict` | On a `t_junction` road, the paths of two actors cross. `behavior.first` passes its conflict zone first. `behavior.second` enters its zone a PET later. The spec must have `pet`. | `Crossing` for the paths of the two actors. |
| `merge_conflict` | On a `t_junction` road, the paths of two actors merge. `behavior.first` passes the merge point first. `behavior.second` enters the overlap before the point a PET later, and then follows. The spec must have `pet` and `min_distance`. | `Merge` for the paths of the two actors. |

A pair relation is a property of two paths. `Parallel` is one path. `Opposing` is the two paths
of one road in opposite directions (`road_fwd` and `road_bwd`). `Crossing` is two paths that
cross, with no shared frame. `Merge` is two paths that share their lanes from a merge point on.
A spec whose actors have another relation gives a validation error
that names the relation.

An old name gives a parse error that names the replacement:

| Removed name | Use |
|---|---|
| `cut_in_left`, `cut_in_right` | `enter_lead` |
| `overtake_left`, `head_on` | `pass`, with `behavior.passer` and `behavior.passed` |
| `turn_across_path` | `crossing_conflict`, with `path:` on each actor and `behavior.first` and `behavior.second` |

### Roles of the scenario type `pass`

The top-level key `behavior` names the roles of the actors of `pass`. Each value is an actor
`id`. The scenario type `pass` requires `passer` and `passed`. The key `oncoming` is optional.
Every other scenario type rejects these three keys.

```yaml skip
behavior:
  passer: ego
  passed: slow_npc
  oncoming: oncoming_npc
```

| Key | Meaning |
|---|---|
| `passer` | The actor that leaves the lane and returns ahead of the passed actor. It has two `lane_changes`, in opposite directions. |
| `passed` | The actor that the passer passes. It starts in the lane of the passer. |
| `oncoming` | Optional. The actor that comes toward the passer on the opposite path. The pair of the passer and this actor must have the relation `Opposing`. |

Each key must name a different actor. The LTL names the passer and the passed actor only. Each
other actor is traffic. Only the safety bounds and the measures read traffic.

The key `oncoming` changes only the safety set of `min_ttc` and `min_distance`:

- Without `oncoming`, `pass` uses the default safety set over all pairs. One breach of any pair
  satisfies the mode `violate`. Thus the breach can be a breach of the pair of the passer and
  the passed actor.
- With `oncoming`, the mode `violate` applies to the pair of the passer and the oncoming actor
  only. The solver must find a breach of that pair: the head-on risk. The other pairs get no
  bound of that field.
- The mode `enforce` applies to each pair, with or without `oncoming`.

The four head-on examples (`head_on_collision.yaml`, `head_on_near_miss.yaml`,
`head_on_near_miss_bicycle.yaml` and `overtake_with_opposite.yaml`) set `oncoming`.

### Roles of the junction types

The top-level key `behavior` names the order of the two actors of `crossing_conflict` and
`merge_conflict`. Each value is an actor `id`. Both types require `first` and `second`. Each
key must name a different actor. Every other scenario type rejects these two keys.

```yaml skip
behavior: { first: npc, second: ego }
```

| Key | Meaning |
|---|---|
| `first` | The actor that passes its conflict zone first (`crossing_conflict`), or the merge point first (`merge_conflict`). |
| `second` | The actor that enters its zone a PET after `first` has left its zone. In `merge_conflict`, it then follows `first`. |

The two actors can be the ego and the NPC in either order. The type does not fix which one is
first.

`crossing_conflict` has these rules:

- The spec must have `pet`, and exactly two actors: one ego and one NPC.
- The spec must not have `min_lateral_distance` or `max_relative_velocity`. The two paths have no
  shared frame.
- The zone formulas keep the two actors out of their zones together, and keep `second` behind
  `first` (`constraint_modes.zone_order`). The PET is the gap between the two (`constraint_modes.pet`).

`merge_conflict` has these rules:

- The spec must have `pet` and `min_distance`. The key `min_ttc` is optional.
- The spec must not have `min_lateral_distance` or `max_relative_velocity`.
- The PET is the time gap on the overlap of the two lane bands before the merge point. The solver
  measures the gap and the TTC on the shared frame after both actors pass the merge point.
- If the spec has `min_ttc` and `constraint_modes.min_ttc` is not `ignore`, the solver forces
  `second` to close on `first` after the merge point. Without this, an `enforce`d bound on the
  TTC has no effect.

The two examples of `merge_conflict` are `examples/merge_left_turn_obj_from_right.yaml` and
`examples/merge_right_turn_obj_from_left.yaml`.

### Notes on `enter_lead`, `exit_lead` and `longitudinal`

- `enter_lead` and `exit_lead` need an `Approaching` conflict between the two actors. Without
  it, an `enforce`d `min_ttc` would constrain nothing. Thus `exit_lead` rejects a lane change of
  the ego.
- `longitudinal` rejects every `lane_changes` entry.
- An `enforce`d `min_ttc` gives `null` in the output when the speed ranges let the follower
  never close on the object. This is correct for a follow scenario. The example
  `examples/longitudinal_follow_lead.yaml` enforces `min_distance` only.

To add a scenario type of your own, see
[creating-scenario-types.md](creating-scenario-types.md).

## Constraint modes

`constraint_modes` controls how each safety constraint is treated during
generation. There are three modes:

- **enforce**: the constraint must hold at all times (`G(constraint)`).
- **violate**: the constraint must be broken at some point (`F(¬constraint)`).
  This is how adversarial, near-miss scenarios are generated.
- **ignore**: the constraint is not added to the formula at all.

The field takes one of two forms. The **shorthand** form is a single string
that applies one mode to every constraint:

```yaml
constraint_modes: violate_all   # or enforce_all, or ignore_all
```

The **per-constraint** form is a mapping that sets each of the eight
controllable constraints independently. Any constraint omitted from the mapping
defaults to `enforce`.

```yaml
constraint_modes:
  min_ttc: violate
  min_distance: enforce
```

The eight controllable constraints are:

| Key | Governs |
|---|---|
| `min_ttc` | the `min_ttc` threshold |
| `min_distance` | the `min_distance` threshold |
| `max_velocity` | the optional `max_velocity` bound |
| `min_velocity` | the optional `min_velocity` bound |
| `min_lateral_distance` | the optional `min_lateral_distance` bound |
| `max_relative_velocity` | the optional `max_relative_velocity` bound |
| `zone_order` | `crossing_conflict` and `merge_conflict`: the two actors are never in their zones together, and `behavior.second` enters its zone after `behavior.first` passed its own |
| `pet` | `crossing_conflict` and `merge_conflict`: the PET minimum of the [`pet`](#pet) key |

A mode keyed to an optional scalar that is not set is inert. Four of these
constraints (`max_velocity`, `min_velocity`, `min_lateral_distance`, and
`max_relative_velocity`) correspond to top-level fields that default to unset.
Setting `min_velocity: violate` in `constraint_modes` does nothing unless you
also give a `min_velocity` value for it to act on. The default when the whole
block is omitted is `enforce_all`.

The keys `zone_order` and `pet` apply to `crossing_conflict` and `merge_conflict` only. For
`crossing_conflict`, the mapping must not have the keys `min_ttc` and `min_distance`. They have no
meaning there. `merge_conflict` takes both keys. The
error message names the replacement: `pet` for `min_ttc`, `zone_order` for `min_distance`. A bulk string sets all keys.

The shorthand form is validated strictly: a typo such as `violate-all` (with a
hyphen) is a parse error naming the valid values, not a silently-accepted
string. The per-constraint form rejects unknown keys the same way.

`max_acceleration` is not a key of the per-constraint form. The top-level
`max_acceleration` and `max_deceleration` are report-only (see
[Acceleration fields](#acceleration-fields-report-only-versus-solver-enforced)),
so a mode on them has no effect. The parser rejects a `max_acceleration` key
in `constraint_modes` with a message that tells you this. The shorthand form
has no effect on the two fields.

For a fuller treatment of adversarial generation and the `--adversarial` flag,
see [adversarial-generation.md](adversarial-generation.md).

## Optimization target

By default the solver returns any scenario that satisfies the constraints. Set
`optimization_target` and it instead searches for an optimal one, using Z3's
optimizing solver.

| YAML value | Meaning |
|---|---|
| `none` | No optimization (default). Any satisfying scenario. |
| `minimize_ttc` | The worst near-miss the constraints allow: the smallest same-lane time-to-collision. |
| `minimize_distance` | The closest approach: the smallest same-lane longitudinal gap. |
| `maximize_severity` | The most severe interaction: the highest same-lane closing speed. The closing speed is the speed of the rear actor minus the speed of the front actor, at the steps where the rear actor gains on the front actor. A pair that moves apart scores 0. |
| `maximize_ttc` | The safest scenario: the largest same-lane time-to-collision. |

Note the spelling. The YAML field uses **snake_case** (`minimize_ttc`,
`maximize_severity`, …), while the CLI's `--optimize` flag uses **kebab-case**
(`min-ttc`, `max-severity`, …) for the same set. The two are not
interchangeable: `optimization_target: min-ttc` in a YAML file is a parse
error. See [optimizer.md](optimizer.md) for what each target certifies about
the trajectory it ships.

### One pair of actors

The values above read all pairs of actors. The `optimize` key reads one pair. It has these
keys:

| Key | Type | Required | Meaning |
|---|---|---|---|
| `minimize` | measure | one of the two | The measure to minimize. |
| `maximize` | measure | one of the two | The measure to maximize. |
| `actors` | list of two ids | yes | The two actors of the pair. Each id must be an actor of the spec. |

The measures are `gap`, `ttc`, `relative_speed` and `pet`. Five combinations are valid:
`minimize: gap`, `minimize: ttc`, `maximize: ttc`, `maximize: relative_speed` and
`minimize: pet`. The first four have the same objectives as `minimize_distance`,
`minimize_ttc`, `maximize_ttc` and `maximize_severity`. Validation stops with an error for each
other combination.

```yaml
optimize:
  minimize: ttc
  actors: [ego, npc]
```

`pet` is the post-encroachment time of a pair whose paths cross, in seconds. It is a whole
number of steps of `time_step`. Let `A` be the actor that passes its conflict zone first. The
PET is then the first step of the other actor in its zone, minus the first step of `A` out of
its zone. Only `optimize` selects `pet`. The key `optimization_target` has no value for it.

```yaml
scenario_type: crossing_conflict
time_step: 0.25
duration: 7.0
num_scenarios: 1
road:
  t_junction: { lane_width: 3.5, corner: 2.0, arm_length: 50.0 }
pet: { min: 1.1 }   # 5 whole steps: the optimum is 1.25 s
optimize:
  minimize: pet
  actors: [ego, npc]
behavior: { first: npc, second: ego }
actors:
  - { id: ego, role: ego, path: left_turn, distance_to_zone: [8.0, 15.0], initial_speed: [3.0, 5.0], acceleration: [-3.0, 2.0] }
  - { id: npc, role: npc, path: straight_sb, distance_to_zone: [5.0, 15.0], initial_speed: [6.0, 9.0], acceleration: [-3.0, 2.0] }
```

The measure must fit the relation of the paths of the pair:

- `pet` needs a pair whose paths cross or merge, for example the ego and the NPC of `crossing_conflict`
  or `merge_conflict`.
- `gap`, `ttc` and `relative_speed` need a pair with a shared frame. Validation stops with an
  error if the paths of the pair cross. This rule also applies to each value of
  `optimization_target`.
- A pair whose paths split after a shared first lane (`Split`) has no pair frame and no PET. Every
  measure on such a pair is an error.

A spec cannot set both `optimize` and `optimization_target`.

## Imports

A scenario file may pull its road definition from another file, which lets a
library of roads be reused across scenarios. The top-level `imports` key is a
list of paths, each resolved relative to the importing file's own directory.

```yaml fragment
imports:
  - ../roads/4_lane_bidirectional.yaml

scenario_type: enter_lead
# ... the rest of the scenario, with no inline `road` block
```

Imports are preprocessed before the document is parsed. Only the road
specification is merged, and only when the main document has no `road` of its
own – an inline `road` always wins over an imported one. An imported file may
contain either a nested `road:` block or a flat road spec (a document whose top
level is `num_lanes`, `lane_width`, and `lane_directions`); both are recognized. A flat
file can also have the key `t_junction` at its top level.
The `imports` key itself is stripped before parsing, so it does not collide with
`deny_unknown_fields`.

The parser rejects three kinds of bad import with an `InvalidSpec` error that
names the import:

- The value of `imports` is not a list.
- An entry of the list is not a string.
- An imported file has no `road:` key, no `num_lanes` and no `t_junction`.

An error in a file with `imports:` has no line and column. A file with no
`imports:` keeps them.

This is the one mechanism by which the effectively-required `road` may be absent
from the main document: it can arrive entirely through an import.
