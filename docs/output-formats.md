# Output Formats

← [Back to README](../README.md)

ScenarioWeaver produces the same **six formats** for every scenario it solves. All six are
exported from one solved `Scenario` value (see `src/scenario/model.rs`) after the LTL/Z3 pipeline
finishes – none of them re-derives its own data, so the JSON, the `.xosc`, and the SVG can never
disagree about what actually happened in a scenario. If you only need one format, generating all
six still costs nothing extra: the solve dominates the runtime, not the export.

A `t_junction` road gives all six formats. The OpenLABEL file has the junction tags. See
[T-junction roads](#t-junction-roads).

For how a scenario spec turns into that `Scenario` value in the first place, see
[architecture.md](architecture.md); for the coordinate systems the trajectories are expressed in,
see [coordinate-systems.md](coordinate-systems.md).

## File Naming

**Single scenario mode** (`-o output/`):

```text
output/scenario.json
output/scenario.xosc
output/scenario.xodr
output/scenario.svg
output/scenario.gif
output/scenario.ol.json
```

**Multiple scenario mode** (`-o scenarios/ -n 5`):

```text
scenarios/scenario_0.json  scenario_0.xosc  scenario_0.xodr  scenario_0.svg  scenario_0.gif  scenario_0.ol.json
scenarios/scenario_1.json  scenario_1.xosc  scenario_1.xodr  scenario_1.svg  scenario_1.gif  scenario_1.ol.json
...
```

The `.xodr` is written before the `.xosc` in both modes, since the `.xosc`'s `RoadNetwork`
reference needs the sibling filename to already be settled.

---

## JSON (.json)

The canonical serialization of the `Scenario` model – the source of truth every other format is
derived from. It round-trips: `serde_json::from_str` on this file reconstructs exactly what the
solver produced, with nothing lost to a lossy export step.

```json
{
  "scenario_id": "uuid-here",
  "scenario_type": "enter_lead",
  "time_step": 0.5,
  "duration": 10.0,
  "road": { "num_lanes": 2, "lane_width": 3.5, "lane_directions": [1, 1] },
  "actors": [
    {
      "id": "ego",
      "role": "ego",
      "dimensions": { "length": 4.5, "width": 1.8, "height": 1.4 },
      "states": [
        {
          "time": 0.0,
          "cartesian": {
            "position": { "x": 50.0, "y": 5.25 },
            "velocity": { "vx": 15.0, "vy": 0.0 },
            "acceleration": { "ax": 0.0, "ay": 0.0 },
            "lane": 1
          },
          "frenet": {
            "path": "road_fwd",
            "s": 50.0,
            "d": 5.25,
            "s_dot": 15.0,
            "d_dot": 0.0,
            "s_ddot": 0.0,
            "d_ddot": 0.0,
            "heading": 0.0
          }
        }
      ]
    }
  ],
  "validation": {
    "min_ttc": 3.5,
    "min_distance": 8.2,
    "all_constraints_satisfied": true,
    "safety_violations": [],
    "max_acceleration": 3.0,
    "max_deceleration": -8.0,
    "acceleration_violations": []
  }
}
```

- **Top level**: `scenario_id` (a UUID v5 of the scenario type and the actor trajectories, so
  equal scenarios have equal ids), `scenario_type`, `time_step`, `duration`, the `road` spec,
  the per-actor `actors` list, a `validation` block, and, only when the run used `--optimize`, an
  `optimization` block with the requested `target` and the `optimal_value` Z3 found. The `target` has the YAML spelling,
  for example `minimize_ttc`. If the
  spec has an `optimize:` key, the block also has `actors`: the two actor ids that the objective
  reads. Without `optimize:`, the key is absent and the objective reads all pairs of actors.
  The JSON has no date. The `.xosc`, `.xodr` and `.ol.json` files hold a date in their header.
  When the environment variable `SOURCE_DATE_EPOCH` has a value, the date comes from it. Then
  two runs on the same input give equal files.
- **Per actor**: `id`, `role` (`ego`, `npc`, or `pedestrian`), `dimensions`, and `states`, one
  entry per time step from `0.0` to `duration`.
- **`dimensions`**: the size of the actor in metres: `length`, `width` and `height`. It is the
  `dimensions` key of the actor in the spec. Without that key, a vehicle is 4.5 × 1.8 × 1.4 m
  and a pedestrian is 0.6 × 0.6 × 1.8 m. The `.xosc` export writes it as the `BoundingBox` of the
  entity. The solver does not read it. JSON without this key reads as the vehicle size.
- **Per state**: `time`, plus a `cartesian` block with `position` (`x`, `y`), `velocity` (`vx`,
  `vy`), `acceleration` (`ax`, `ay`), and the current `lane` index. This is a flat 2D point-mass
  representation regardless of which coordinate system solved the scenario: a bicycle-model run's
  steering angle δ is load-bearing during solving but is not exported here. Its effect shows up
  only through `x`, `y`, `vx`, and `vy`. The heading θ is in `frenet.heading`. See
  [coordinate-systems.md](coordinate-systems.md) for why.
- **`frenet`**: the state in the frame of the path of the actor. `path` is the path id. `s` is
  the distance along the reference line of the path, and `d` is the lateral offset from it,
  positive to the left. `s_dot`, `d_dot`, `s_ddot` and `d_ddot` are the rates of change of `s`
  and `d`. `heading` is the world heading in radians, counter-clockwise from `+x`, in `(-π, π]`.
  - The straight road has two paths. An actor in a lane with `lane_directions` entry `+1` (or
    with `path: road_fwd`) is on `road_fwd`. Its reference line is the road edge `y = 0` in
    the `+x` direction. Thus `s = x`, `d = y`, and the rates are equal to the `cartesian`
    values.
  - An actor on `road_bwd` has `frenet` values in the frame of that path. Its reference line
    starts at `x = L` and goes in the `-x` direction, where `L` is the length of the road. Thus
    `s = L − x`, `d = −y`, `s_dot = −vx`, `d_dot = −vy`, and `s_dot` is never negative. The
    `cartesian` values stay in the world frame.
  - The heading is the heading of the path tangent at `s` plus the heading of the actor relative
    to that tangent. The two rules below give the relative part. On the straight road the
    tangent heading is `0`, so the relative part is the whole heading. On a path with a curve,
    for example in a junction, the tangent heading is not `0`.
  - The cartesian model and a pedestrian get the relative heading from `atan2(d_dot, s_dot)`. If the
    actor does not move, the relative heading is `0` for a vehicle, `-π/2` for a `left_to_right`
    pedestrian and `π/2` for `right_to_left`. The tangent of `road_bwd` has the heading `π`, so
    a vehicle on `road_bwd` at rest has the world heading `π`.
  - The bicycle model gets the relative heading from its heading θ. The world heading is the
    heading of the path tangent plus θ, on both straight paths.
  - The extraction of a solved scenario always writes `frenet`. JSON from an older version does
    not have it. Such JSON still loads, with no path frame.
- **`validation`**: `min_ttc` and `min_distance` are `Option<f64>`. If the metric was not
  evaluated (no pair of actors was ever in a comparable configuration), the key is absent from the
  JSON. This is a different case from "very safe". Do not read a missing key as a safe result.
  - For a pair with a pedestrian, `min_distance` is the clearance of the two bodies. The
    clearance is the smallest distance between the rectangles of the `dimensions` of the two
    actors, along their headings, and 0 if the bodies touch.
  - For a pair with a pedestrian, `min_ttc` is the time until the vehicle gets to the `x` of
    the pedestrian. It has a value only while the pedestrian is on the road and the vehicle is
    behind it and moves forward. This is the TTC that `min_ttc` limits for
    `pedestrian_crossing`, not a time until the two bodies touch.
  `all_constraints_satisfied` and `safety_violations` (with timestamps) matter most for
  adversarial runs, where some violation is expected and the JSON shows when it happened.
  `max_acceleration` (m/s²), `max_deceleration` (m/s², a negative value) and
  `acceleration_violations` are always present. They report the acceleration bounds. For their
  meaning, see
  [Acceleration fields](yaml-reference.md#acceleration-fields-report-only-versus-solver-enforced).
- **`validation.violations`**: `safety_violations` is a list of text lines. `violations` gives
  the same violations as data, in the same order. Each entry has a `time` in seconds, the
  `actors` (a list of actor IDs), a `kind` and the `message`. The `message` is the text line of
  `safety_violations`. The `kind` is one of `distance`, `ttc`, `lateral_distance`,
  `relative_velocity`, `velocity`, `pedestrian_distance_box`, `pedestrian_box_tunnelling`,
  `pedestrian_ttc` and `pet`.
  - If there is no violation, the JSON does not have the `violations` key.
  - Use `violations` in a program. Do not parse the text of `safety_violations`.
- **`validation.pet`**: the post-encroachment time (PET) of each pair of actors whose paths
  cross or merge, as on the `t_junction` road. Each path has one conflict zone. For a merge pair,
  the zone is the overlap before the merge point. Each entry has these
  keys:
  - `actors`: the two actor IDs, in the order of the spec.
  - `first`: the ID of the actor that is in its zone first.
  - `steps`: the PET in whole steps of `time_step`. It is the first step of the second actor
    in its zone, minus the first step of the first actor out of its zone. A negative value
    means that the two actors are in their zones at the same step.
  - `seconds`: `steps` times `time_step`.

  If an actor is never in its zone, the entry has no `first`, `steps` and `seconds`. If the
  two actors are first in their zones at the same step, the entry has no `first`. A PET below
  `pet.min` of the YAML is a violation of the kind `pet`. On a junction the validator measures
  no gap and no TTC for a pair whose paths cross, thus `min_ttc` and `min_distance` are absent.

  For a pair whose paths merge, the validator also measures the gap and the TTC.
  It uses the shared frame after both actors pass the merge point.
  On a straight road no paths cross, and the JSON does not have the `pet` key.

Use this format for post-processing, analysis pipelines, or feeding trajectories into your own
tools – it is the only format that carries every field the solver produced.

---

## OpenSCENARIO 1.3 (.xosc)

A runnable OpenSCENARIO 1.3 file (the revision is declared explicitly via
`ScenarioBuilder::with_revision`, not left to the `openscenario-rs` default), built with:

- One entity per actor: a `PassengerCar` for `ego`/`npc` roles, a `Pedestrian` for `role:
  pedestrian` – each typed correctly rather than represented as a vehicle.
- `InitAction`s setting each actor's starting position and speed.
- A storyboard with one `Act`/`Maneuver` per actor, each carrying a `FollowTrajectoryAction` built
  from that actor's full state sequence, plus a stop trigger keyed to the scenario's `duration`.
- A `RoadNetwork/LogicFile` reference to the sibling `.xodr` (via
  `export_to_xosc_with_road_file`, which is what `main.rs` calls) so the two files load together
  in a simulator.

Three limitations are worth knowing before you feed a `.xosc` into strict tooling.

- The bounding box of each entity is the `dimensions` of the actor (see the
  [JSON section](#json-json)). The solver does not read it.
- For a pair of two vehicles, `min_distance` in the validation block is centre-to-centre, not
  bumper-to-bumper. A reported minimum distance of 5m does not mean 5m of physical clearance.
  For a pair with a pedestrian, it is the clearance of the two bodies. The `min_distance`
  check of `pedestrian_crossing` reads the centre of each actor. Thus a clearance of 0 can
  occur with no violation.
- esmini filters a trajectory with `--traj_filter` (default 0.1 m). A replay of an exported
  `.xosc` with the default filter can be off by about 0.5 m for a slow actor. Replay with
  `--traj_filter 0`.

**Programmatic export:** the export snippets use `parse_yaml_file`, so `imports:` work. See [Parsing a spec](#parsing-a-spec-without-re-reading-yaml).

```rust,no_run
# fn main() -> Result<(), Box<dyn std::error::Error>> {
use scenario_weaver::{generate_single_scenario_from_spec, export_scenario_to_xosc, GenerateOptions};
use scenario_weaver::dsl::parser::parse_yaml_file;
use std::path::Path;

let spec = parse_yaml_file(Path::new("scenario.yaml"))?;
let scenario = generate_single_scenario_from_spec(spec, &GenerateOptions::default())?;
let xosc_xml = export_scenario_to_xosc(&scenario)?;
std::fs::write("scenario.xosc", xosc_xml)?;
# Ok(())
# }
```

To reference a specific road file (this is what the CLI does):

```rust,no_run
# fn main() -> Result<(), Box<dyn std::error::Error>> {
# let spec = scenario_weaver::dsl::parser::parse_yaml_file(std::path::Path::new("scenario.yaml"))?;
# let scenario = scenario_weaver::generate_single_scenario_from_spec(spec, &scenario_weaver::GenerateOptions::default())?;
use scenario_weaver::export_scenario_to_xosc_with_road_file;
let xosc_xml = export_scenario_to_xosc_with_road_file(&scenario, "scenario.xodr")?;
# Ok(())
# }
```

---

## OpenDRIVE 1.7 (.xodr)

A single straight-road OpenDRIVE 1.7 network matching the YAML `road:` spec: lane count, lane
widths, per-lane travel directions, lane road marks, and a speed limit per lane. The road's `s=0`
does not always coincide with world `x=0` – if any actor's trajectory reaches negative `x` (a
backward-direction actor, typically), the road's start is pulled back far enough to cover the most
negative `x` any actor reaches, with padding, so every actor's position lands at a valid,
non-negative `s`. The `.xosc`'s `LanePosition`s are computed against this same offset, which is why
the two files are meant to be used together rather than independently.

The exporter also adds a `Sidewalk`-type lane strip on each side, wide enough to cover the actual
lateral excursion of any actor in the scenario (including a pedestrian who drifts past the road's
nominal edge) rather than a fixed width that a wide crossing could exceed.

**Programmatic export:**

```rust,no_run
# fn main() -> Result<(), Box<dyn std::error::Error>> {
use scenario_weaver::{generate_single_scenario_from_spec, export_scenario_to_xodr, GenerateOptions};
use scenario_weaver::dsl::parser::parse_yaml_file;
use std::path::Path;

let spec = parse_yaml_file(Path::new("scenario.yaml"))?;
let scenario = generate_single_scenario_from_spec(spec.clone(), &GenerateOptions::default())?;
let xodr_xml = export_scenario_to_xodr(&scenario, &spec)?;
std::fs::write("scenario.xodr", xodr_xml)?;
# Ok(())
# }
```

---

## SVG (.svg)

A static, 1200×600 top-down vector rendering of the whole scenario:

- A metrics bar across the top with min TTC, min distance, and overall pass/fail status.
- The road surface with lane markings, drawn from the same `road` spec as the `.xodr`.
- Every actor's complete trajectory from `t=0` to `t=duration`, plus explicit start and end
  markers so direction of travel is legible without an animation.
- A legend identifying each actor.
- Violation markers where a safety constraint was breached (relevant mainly for adversarial runs).

Being plain SVG, it opens in any browser or image viewer and scales to any zoom level without
artifacts – a reasonable default for reports and documentation where a GIF would be overkill.

**Programmatic export:**

```rust,no_run
# fn main() -> Result<(), Box<dyn std::error::Error>> {
use scenario_weaver::{generate_single_scenario_from_spec, export_scenario_to_svg, GenerateOptions};
use scenario_weaver::dsl::parser::parse_yaml_file;
use std::path::Path;

let spec = parse_yaml_file(Path::new("scenario.yaml"))?;
let scenario = generate_single_scenario_from_spec(spec, &GenerateOptions::default())?;
let svg = export_scenario_to_svg(&scenario)?;
std::fs::write("scenario.svg", svg)?;
# Ok(())
# }
```

---

## GIF (.gif)

An animated top-down rendering of the same scenario at 10 FPS (one frame per time step, 100ms
frame delay), looping indefinitely. Each frame shows:

- Every actor as a rectangle at its current position, with a heading arrow derived from its
  instantaneous velocity vector (the arrow disappears once an actor is nearly stationary, since a
  near-zero velocity has no meaningful heading).
- A live metrics overlay (current time, TTC, distance, and constraint status) updated frame by
  frame rather than fixed to the scenario's overall summary.
- Red highlighting on a violation frame, where applicable.

Resolution is selectable: `Resolution::High` (1200×600), `Resolution::Medium` (900×450, the
default used by both `export_to_gif` and the CLI), and `Resolution::Low` (600×300). A typical
10-second scenario at the default resolution runs close to 900KB, small enough to drop straight
into a browser, Slack, GitHub, or email without a hosting step.

**Programmatic export:**

```rust,no_run
# fn main() -> Result<(), Box<dyn std::error::Error>> {
use scenario_weaver::{generate_single_scenario_from_spec, export_scenario_to_gif, GenerateOptions};
use scenario_weaver::dsl::parser::parse_yaml_file;
use std::path::Path;

let spec = parse_yaml_file(Path::new("scenario.yaml"))?;
let scenario = generate_single_scenario_from_spec(spec, &GenerateOptions::default())?;
let gif_bytes = export_scenario_to_gif(&scenario)?;
std::fs::write("scenario.gif", gif_bytes)?;
# Ok(())
# }
```

Custom resolution:

```rust,no_run
# fn main() -> Result<(), Box<dyn std::error::Error>> {
# let spec = scenario_weaver::dsl::parser::parse_yaml_file(std::path::Path::new("scenario.yaml"))?;
# let scenario = scenario_weaver::generate_single_scenario_from_spec(spec, &scenario_weaver::GenerateOptions::default())?;
use scenario_weaver::{export_scenario_to_gif_with_resolution, Resolution};
let gif_bytes = export_scenario_to_gif_with_resolution(&scenario, Resolution::High)?;
# Ok(())
# }
```

Implementation notes, in case you are debugging the renderer itself: it is built on the `image`,
`gif`, `imageproc`, and `ab_glyph` crates, with an embedded font (`assets/DejaVuSans.ttf`) so text
rendering does not depend on fonts installed on the host.

---

## OpenLABEL 1.0.0 (.ol.json)

OpenLABEL 1.0.0 JSON describing the scenario as `objects` and `frames`, plus a set of semantic
tags – meant for cataloging, search, and filtering across a dataset of generated scenarios rather
than for re-deriving the trajectories themselves.

- **`objects`**: one entry per actor, typed `"vehicle"` or `"pedestrian"` by role, with a `name`
  that matches the actor's id exactly as it appears in the sibling `.xosc`'s `<ScenarioObject
  name="...">`. This shared name is what lets you join the `.ol.json` and the `.xosc` (and, through
  it, the `.json`) for the same scenario.
- **`frames`**: one entry per timestep, keyed by frame index, with each present actor's `(x, y)`
  position recorded under `object_data.vec` and a `frame_properties.timestamp`. Frames are built
  defensively against actors with mismatched state counts: the frame count is the max across
  actors, and a frame's timestamp is read from whichever actor has a state at that index first.
  Every bundled example advances all actors in lockstep, so in practice each frame carries every
  actor.
- **`tags`**: scenario category, lane-change direction, per-actor roles and behaviors, and lane
  count, all derived from data actually present in the trajectories.
- **`metadata`**: the real ASAM OpenLABEL 1.0.0 schema fields (`schema_version`, `file_version`,
  `annotator`, `comment`) sit at the top level. Everything else this project needs, such as
  scenario id, timestamps, and generator info, is namespaced under a `scenario_weaver` extension object
  (`metadata.scenario_weaver`) instead of being added as bare, non-schema keys, so a strict
  OpenLABEL consumer can ignore it cleanly.

Road-type tags (`RoadTypeMotorway`/`Distributor`/`Minor`) that used to be guessed from lane count
and directionality alone have been removed: they were never derived from a real classification,
and a wrong guess is worse than no tag at all. A travel-direction tag is emitted only when every
lane agrees on one direction; a bidirectional road gets none, on the same principle – an honest
absence of a tag beats a tag that might be lying.

**Programmatic export:**

```rust,no_run
# fn main() -> Result<(), Box<dyn std::error::Error>> {
use scenario_weaver::{generate_single_scenario_from_spec, export_scenario_to_openlabel, GenerateOptions};
use scenario_weaver::dsl::parser::parse_yaml_file;
use std::path::Path;

let spec = parse_yaml_file(Path::new("scenario.yaml"))?;
let scenario = generate_single_scenario_from_spec(spec, &GenerateOptions::default())?;
let openlabel_json = export_scenario_to_openlabel(&scenario)?;
std::fs::write("scenario.ol.json", openlabel_json)?;
# Ok(())
# }
```

---

## T-junction roads

A spec with the road `t_junction` (see [yaml-reference.md](yaml-reference.md#t_junction)) writes
JSON, `.xosc`, `.xodr` and SVG. The examples are
[`examples/crossing_left_turn_after_straight.yaml`](../examples/crossing_left_turn_after_straight.yaml) (`crossing_conflict`) and
[`examples/merge_left_turn_obj_from_right.yaml`](../examples/merge_left_turn_obj_from_right.yaml) (`merge_conflict`).

- **JSON.** The `frenet` block of each state gives the path (for example `left_turn` or `straight_sb`), `s`
  and `d` on it. The `validation` block has the key `pet` (see
  [`validation.pet`](#json-json)). For `crossing_conflict`, it has no `min_ttc` and no `min_distance`. A junction state
  has the lane index 0, because the path has one lane across it.
- **`.xodr`.** The file has nine roads and one `<junction>` with the id `100`. Three roads are
  arms (`stem`, `south` and `north`, each 50 m long in the example) with `junction="-1"`. Six
  connecting roads (`left_turn`, `nb_through`, `sb_through`, `right_turn`, `south_left` and
  `north_right`, the roads 4 to 9) have `junction="100"`. The
  `<junction>` has one `<connection>` for each connecting road. The roads use the same lines and
  arcs as the solver (`JunctionLayout` in `src/scenario/lane_ids.rs`). A junction road has no
  sidewalk.
- **`.xosc`.** Each state of the `FollowTrajectoryAction` is a `LanePosition`. The tool takes the
  lane of the path at the `s` of the state and maps it to a `roadId` and a `laneId` of the
  `.xodr`. The `s` of the position is the distance on that road. The `offset` is the `d` of the
  state from the centre of the lane. The heading is `frenet.heading`. Use the `.xosc` with the
  `.xodr` of the same run.
- **SVG.** The picture shows each lane of the junction as a closed outline, with one scale on
  both axes. The picture shows the trajectories as on a straight road.
- **GIF.** The animation draws each lane of the junction as the SVG does, with one scale on
  both axes. The overlay shows the smallest PET of the scenario. It shows no TTC and no distance
  on a junction.
- **OpenLABEL.** The file has `metadata`, `ontologies`, `objects` and `frames` as on a straight
  road. Its tags are `IntersectionTJunction` and the turn of each path that an actor uses.
  A turn is `MotionTurnLeft` or `MotionTurnRight`, from a heading change of more than 45
  degrees. It has no lane-count or travel-direction tag, because those tags describe a straight
  road. The CLI
  writes all six files for a junction.

To check the exports, run `python3 scripts/esmini_compare.py examples/crossing_left_turn_after_straight.yaml`
([`scripts/esmini_compare.py`](../scripts/esmini_compare.py)). The script runs the tool, runs
esmini 3.8.1 on the `.xosc`, and compares each pose of esmini with the solver trajectory. The
script exits 1 if a distance is above 0.5 m or a heading is off by more than 0.05 rad.

---

## Parsing a spec without re-reading YAML

If you already have a parsed `ScenarioSpec` (for example, one you built or modified
programmatically), you can generate directly from it and skip the YAML round-trip:

```rust,no_run
# fn main() -> Result<(), Box<dyn std::error::Error>> {
use scenario_weaver::{generate_single_scenario_from_spec, GenerateOptions};
use scenario_weaver::dsl::parser::parse_yaml_file;
use std::path::Path;

let spec = parse_yaml_file(Path::new("scenario.yaml"))?;
// Modify spec programmatically if needed...
let scenario = generate_single_scenario_from_spec(spec, &GenerateOptions::default())?;
# Ok(())
# }
```

To set the seed or the time limit of the solver, pass a `GenerateOptions` value. It has the
fields `seed` and `timeout`, and the methods `with_seed` and `with_timeout`:

```rust,no_run
# fn main() -> Result<(), Box<dyn std::error::Error>> {
use scenario_weaver::{generate_single_scenario_from_spec, GenerateOptions};
use scenario_weaver::dsl::parser::parse_yaml_file;
use std::{path::Path, time::Duration};

let spec = parse_yaml_file(Path::new("scenario.yaml"))?;
let options = GenerateOptions::default()
    .with_seed(7)
    .with_timeout(Some(Duration::from_secs(60)));
let scenario = generate_single_scenario_from_spec(spec, &options)?;
# Ok(())
# }
```

The limit is for each Z3 check. A check that reaches it gives `ScenarioGenError::SolverUnknown`.
The options of one call do not change another call. `generate_single_scenario` and
`generate_multiple_scenarios` take a YAML string and use `GenerateOptions::default()`.

`parse_yaml_file` resolves `imports:` and is the function that the CLI uses. `parse_yaml` and
`generate_single_scenario` take a YAML string and do not resolve `imports:`. A spec with an
`imports:` key fails with these two functions. See
[yaml-reference.md](yaml-reference.md#imports).
