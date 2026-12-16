# Changelog

All notable changes of this crate are in this file.
The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).
The crate follows [Semantic Versioning](https://semver.org/). Before 1.0.0, a change of the
minor version can break the API.

## [0.4.0] - 2026-12-16

ScenarioWeaver generates driving-scenario trajectories from YAML specs. It uses Linear Temporal
Logic and the Z3 SMT solver. It writes JSON, OpenSCENARIO, OpenDRIVE, SVG, GIF and OpenLABEL
files. It has a straight road and a T-junction, with vehicles, bicycles and pedestrians.

The changes below are changes since 0.1.0.

### Breaking changes

- **The side words "left" and "right" are physical sides.** They agree with OpenDRIVE. For an
  actor on `road_fwd`, left is `+y` (`+d`, OpenDRIVE `+t`). The lane index does not change: lane
  0 is the lane with the lowest `y`. Thus an example with a side word in its name has its lanes
  swapped. Change the side word in a spec that uses the old meaning. The pedestrian key
  `left_to_right` goes from the left of the ego to the right of the ego. The OpenLABEL
  lane-change tag is the sign of the movement in `frenet.d`.
- **`pedestrian_crossing` rejects an ego on `road_bwd`.** The keys name the sides as an ego on
  `road_fwd` sees them. Before, such a spec ran only with `min_ttc: ignore`.
- **A lane-change `start_time` or `duration` is one value.** A range is a parse error. Before,
  the solver used the midpoint of the range. `LaneChangeConfig.start_time` and `.duration` are
  `f64`. A time that is not on the step grid rounds down to a step. A lane change that ends
  after the horizon is an error.
- **The error type changed.** `ScenarioGenError` is `#[non_exhaustive]`. The variants
  `ValidationFailed` and `JsonSerialize` no longer exist. The `From` impls for
  `serde_saphyr::Error` and `serde_json::Error` no longer exist. `YamlParse` holds a boxed error.
  The text of `Io` is "I/O error", and `source()` gives the I/O error.
- **The library has no global solver state.** The new type `GenerateOptions` holds `seed` and
  `timeout`. It has `Default`, `with_seed` and `with_timeout`.
  - `generate_single_scenario_from_spec(spec, &GenerateOptions)` has a new argument.
  - `generate_multiple_scenarios_from_spec(spec, n, &GenerateOptions, callback)` has a new
    argument.
  - `set_solver_timeout` and `generate_multiple_scenarios_from_spec_seeded` no longer exist.
  - `generate_single_scenario` and `generate_multiple_scenarios` keep their signatures and use
    `GenerateOptions::default()`.
- **The public types can grow.** 15 types and the variant `ConstraintModes::Detailed` of
  `dsl::types`, ten types of `scenario::model`, `Resolution` and `DiversityReport` are
  `#[non_exhaustive]`. A struct literal of these types outside the crate does not compile. Use
  the new constructors `ActorSpec::new`, `StraightRoadSpec::new`, `TJunctionSpec::new`,
  `LaneChangeConfig::new`, `OptimizeSpec::minimizing`, `OptimizeSpec::maximizing` and
  `ConstraintModes::with_mode`.
- **The features `cli` and `test-support`.** The default feature `cli` builds the binary and
  turns on `clap` and `tracing-subscriber`. Write
  `scenario-weaver = { version = "0.4", default-features = false }` to use the library without
  them. `clap` stays in the dependency tree, because `openscenario-rs` depends on it with no
  option. The feature `test-support` is for the tests of this crate and is not API. The flag
  `--pin-check` and the items `pin_check`, `same_lane_f64`, `SIDEWALK_WIDTH` and
  `path_state_to_world` exist only with `test-support`.
- **`ActorSpec::behavior` is a typed `ActorBehavior`.** Before, it was a map of
  `serde_json` values. The new public types are `ActorBehavior`, `WalkingMode` and
  `CrossingDirection`. The YAML does not change. The constant `ALLOWED_BEHAVIOR_KEYS` no longer
  exists. An unknown key or value in `behavior` is now a parse error.
- **`lane_index_to_xodr_id` is not public.**
- **`export_scenario_to_xodr` takes the spec.** Its signature is
  `export_scenario_to_xodr(scenario, spec)`. The speed limit of the road is
  `max_velocity` of the spec. With no such key, it is the speed that the trajectories reach,
  rounded up to 5 m/s, with a floor of 30.
- **`optimization.target` in the JSON has the YAML spelling.** For example, the value is
  `minimize_ttc` and not the Rust name of the variant.
- **`scenario_id` is a UUID v5** of the scenario type and the actor trajectories. Equal
  scenarios have equal ids, also in one batch.
- **`maximize_severity` scores the closing speed.** A pair that moves apart scores 0. Before,
  the objective scored the relative speed, also for a pair that moves apart.
- **`pedestrian_crossing` has no `OnSidewalk` goal.** The solver now needs only
  `F(CrossingRoad)`. The other goals were redundant. The Z3 model of `pedestrian_wide_road`
  can change, but it still satisfies all constraints.
- **A spec with an ego speed in (0, 0.01] m/s is UNSAT** when it has a pedestrian `min_ttc` with
  `enforce` or `violate`. The solver and the validator now use the same speed floor of 0.01 m/s
  for the TTC of a pedestrian.

### Added

- `--timeout <SECONDS>`: the time limit of each Z3 check. A batch that reaches the limit keeps
  its scenarios and prints "Generated k of n scenarios". Before, a short batch had no message.
- `--optimize min-pet`: minimize the PET of the pairs whose paths cross or merge.
- The CLI rejects `--seed` with a run that makes one scenario, and `--timeout` with
  `--pin-check`.
- OpenLABEL tags for a junction: `IntersectionTJunction` and the turn of each path that an
  actor uses (`MotionTurnLeft`, `MotionTurnRight`).
- Input checks. The parser and `validate` give an error that names the actor and the key for
  these cases:
  - `num_lanes` above 32;
  - a pedestrian with `lane_changes` or `bicycle_params`;
  - a `behavior.walking_mode` that is not `walk`, `run` or `hesitate`;
  - a vehicle with `behavior.walking_mode` or `behavior.direction`;
  - a pedestrian as the second actor of `enter_lead`, `exit_lead`, `longitudinal` and `pass`;
  - a bicycle path with a radius below the minimum turn radius of the bicycle (checked before
    the solve).
- `merge_conflict` with `min_ttc` forces the second actor to close on the first after the merge
  point. It does this only when `constraint_modes.min_ttc` is not `ignore`.
- `SOURCE_DATE_EPOCH` sets the date in the headers of the `.xosc`, `.xodr` and `.ol.json` files.
  With it, two runs on the same input give equal files.

### Changed

- For a pair with a pedestrian, `validation.min_distance` is the clearance of the two bodies.
  `validation.min_ttc` is the time until the vehicle gets to the `x` of the pedestrian.
- `compute_validation_metrics` returns `ExtractionFailed` for a hand-built scenario with an
  actor that does not have `horizon + 1` states. Before, it panicked.
- The validator tests the edges of a conflict zone, the merge point and the road edge as Z3
  sees them. Thus the validator and the solver agree on a step at the edge.
- The accelerate and decelerate tags of OpenLABEL read the rate of the speed along the path.
  A crossing pedestrian now gets `MotionAccelerate`. A `road_bwd` actor that accelerates gets
  the correct tag.
- OpenLABEL writes only `TravelDirectionLeft` or `TravelDirectionRight`, not their parent.
  The ontology `uri` is the `.ttl` file of the ASAM OpenLABEL scenario tagging ontology.
- On a junction, the SVG and the GIF show the PET only for a pair whose paths do not share
  a frame. On a straight road, they show TTC and distance. The GIF frame delay follows `time_step`
  and the frame skip.
- `examples/crossing_left_turn_after_straight_min_pet.yaml` has the PET floor 0.75 s. With the
  floor 0.5 s, the two bodies overlapped at t = 2.75 s.

### Fixed

- The `.xosc` writes the centre of the bounding box on the reference point, and the heading of a
  stopped actor from `frenet.heading`.
- Each `.xosc` trajectory starts at t = 0 (start trigger `SimulationTime >= 0`), and the stop
  trigger fires at `duration`. Before, each fired one step late.
- The `LanePosition` offset of a junction path on lane +1 has the correct sign.
- `generate_single_scenario_from_spec` places the actors of a junction spec at their
  `distance_to_zone` also when the spec did not come from the parser.
- A hand-built `Scenario` with a short `scenario_id` no longer makes the SVG header panic.
  This holds also for an id with a multi-byte character.

### Known limitations

- A conflict zone and the PET use the reference point of each actor, not its body. A PET floor
  does not guarantee that two bodies do not touch.
- The pedestrian box check does not read the vehicle body.
- `validation.min_distance` of two vehicles is centre-to-centre.
- esmini replays an exported `.xosc` with an error of about 0.5 m for a slow actor, unless you
  pass `--traj_filter 0`.
- You must install Z3 4.13.3 or later. The crate does not build its own Z3.

## [0.1.0] - 2026-10-25

First release.
