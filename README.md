<div style="background-color: white; padding: 12px; border-radius: 8px; display: inline-block;">
  <p align="center">
  <img src="assets/scenarioweaver-lockup.svg" alt="ScenarioWeaver" width="460" />
</p>
</div>

# ScenarioWeaver

Automatically generate diverse, safety-critical driving test scenarios from high-level YAML specifications using Linear Temporal Logic (LTL) and the Z3 SMT solver.

## Features

- **Declarative YAML specs** — describe actors, lanes, speeds, and constraints; Z3 finds valid trajectories
- **Safety validation** — built-in TTC and minimum-distance checks at every time step
- **Adversarial generation** — intentionally violate constraints to test edge cases and failure modes
- **Per-constraint control** — enforce, violate, or ignore each constraint independently
- **Multiple coordinate systems** — Cartesian (x, y) and kinematic Bicycle (x, y, θ, v)
- **Multi-scenario diversity** — stratified sampling gives each scenario its own part of each range. A seed makes a batch reproducible
- **Six output formats** — JSON, OpenSCENARIO, OpenDRIVE, SVG, GIF, OpenLabel
- **Scenario families** — `enter_lead`, `exit_lead`, `pass`, `longitudinal` and `pedestrian_crossing` on a straight road. A family is one interaction pattern. The YAML gives the side, the paths and the ranges
- **Direction of travel** — the straight road has two paths, `road_fwd` and `road_bwd`. The optional actor key `path:` chooses one. Without it, the direction of the start lane chooses
- **T-junction** — the `t_junction` road has six paths. `crossing_conflict` takes two paths that cross, and `merge_conflict` takes two paths that merge. Each has a PET bound, and the YAML gives the order of the two actors (`behavior.first`, `behavior.second`)

## Requirements

- `C` toolchain, Z3 and libxml2 (install on Ubuntu 24.04 via `sudo apt install build-essential clang libclang-dev pkg-config libz3-dev libxml2-dev`)
  - `libclang-dev` is necessary for the bindgen of `libxml`, which `openscenario-rs` uses. `libxml2-dev` is necessary for the same crate.
- Z3 4.13.3 or later. The `z3-sys` 0.13.1 crate sets this minimum (`MIN_SUPPORTED` in its `version.rs`). The `libz3-dev` package of Ubuntu 24.04 is version 4.8.12, which is below the minimum. Use one of these ways to get a newer Z3:
  - Run `nix develop`. The flake of this repository gives a newer Z3.
  - Download a Z3 release from <https://github.com/Z3Prover/z3/releases>. Set `Z3_SYS_Z3_HEADER` to the path of its `z3.h`. Set `Z3_LIBRARY_PATH_OVERRIDE` to the folder of its library. Set `LD_LIBRARY_PATH` to the same folder at run time.
  - Build Z3 from source (<https://github.com/Z3Prover/z3>), then set the same variables.
- The program links to the Z3 shared library (`libz3.so`) at run time. If you ship a binary, ship `libz3` with it.
- The full prerequisite text is in [docs/user-guide.md](docs/user-guide.md#prerequisites).
- Rust 1.90+ and Cargo (install from <https://doc.rust-lang.org/cargo/getting-started/installation.html>)

## Install

From crates.io:

```bash
cargo install scenario-weaver
```

Install the requirements above first. The build needs the Z3 library and header, `libxml2` and `libclang`.

From source:

```bash
git clone https://github.com/ashfaqfarooqui/Scenario-Weaver
cd Scenario-Weaver
cargo build --release
```

## Quick Start

```bash
# Single scenario → output/scenario.{json,xosc,xodr,svg,gif,ol.json}
cargo run --release -- -i examples/cut_in_left.yaml -o output/

# Five diverse scenarios
cargo run --release -- -i examples/cut_in_left.yaml -o scenarios/ -n 5

# Adversarial (violate all safety constraints)
cargo run --release -- -i examples/cut_in_left.yaml -o adversarial/ --adversarial

# Bicycle model
cargo run --release -- -i examples/bicycle_lane_change.yaml -o output/

# Verbose logging
cargo run --release -- -i examples/cut_in_left.yaml -o output/ -v
```

## CLI Options

```
scenario-weaver [OPTIONS] --input <FILE> --output <DIR>

Options:
  -i, --input <FILE>          Input YAML specification file
  -o, --output <DIR>          Output directory
  -n, --num <NUM>             Number of scenarios to generate (overrides YAML)
  -v, --verbose               Enable verbose logging
      --adversarial           Override all constraint modes to violate
      --optimize <TARGET>     Optimization target: min-ttc | min-distance | max-severity | max-ttc | min-pet
      --seed <SEED>           Seed for multi-scenario diversity (`-n` > 1); same seed reproduces
                               the same batch. Defaults to a fixed constant.
      --timeout <SECONDS>     Time limit of each Z3 check. Default: no limit.
  -h, --help                  Print help
  -V, --version               Print version
```

## YAML Specification

```yaml
scenario_type: enter_lead
time_step: 0.1
duration: 10.0

actors:
    - id: ego
      role: ego
      lane: 1
      position: 50.0 # fixed value
      initial_speed: 15.0
      acceleration: [-8.0, 3.0]

    - id: npc
      role: npc
      lane: 0
      position: [60.0, 80.0] # range — Z3 chooses
      initial_speed: [16.0, 20.0]
      acceleration: [-8.0, 3.0]
      lane_changes:
          - direction: left
            start_time: 3.0
            duration: 3.5

road:
    num_lanes: 2
    lane_width: 3.5
    lane_directions: [1, 1] # 1 = forward, -1 = backward

min_ttc: 3.0
min_distance: 5.0

num_scenarios: 1
```

**Value formats:**

- `position: 50.0` — Z3 must use exactly 50.0
- `position: [45.0, 55.0]` — Z3 chooses any value in range

Road definitions can be shared across files using `imports: [roads/3_lane_highway.yaml]`.

## T-junction

The road key `t_junction` builds a T-junction from three values: `lane_width`, `corner` and `arm_length`.
The scenario types `crossing_conflict` and `merge_conflict` are the only types that accept this road.
Each actor gives one of the six paths (`left_turn`, `right_turn`, `straight_nb`, `straight_sb`, `south_left`, `north_right`) with `path:`.

In the first example, the ego comes from the stem and turns left onto the north arm. The NPC drives from north to south. The two paths cross in one conflict zone.

- The key `pet: { min, max }` sets the post-encroachment time (PET) of the two actors, in whole time steps.
- The solver caps the speed of a vehicle on the arc of a turn.
- Each actor gives `distance_to_zone`, the distance from its start to its conflict zone. This key replaces `lane` and `position`.

```bash
cargo run --release -- -i examples/crossing_left_turn_after_straight.yaml -o output/
python3 scripts/esmini_compare.py examples/crossing_left_turn_after_straight.yaml
```

- [`examples/crossing_left_turn_after_straight.yaml`](examples/crossing_left_turn_after_straight.yaml) is the example spec.
- [`examples/crossing_pass_straight_oncoming_turning_left.yaml`](examples/crossing_pass_straight_oncoming_turning_left.yaml) is a `crossing_conflict` spec: the ego goes straight and an oncoming NPC turns left.
- [`examples/merge_left_turn_obj_from_right.yaml`](examples/merge_left_turn_obj_from_right.yaml) and [`examples/merge_right_turn_obj_from_left.yaml`](examples/merge_right_turn_obj_from_left.yaml) are `merge_conflict` specs. The CRUISE row of the left-turn merge is `left_turn_with_obj_from_right_passing_straight`.
- [`scripts/esmini_compare.py`](scripts/esmini_compare.py) runs the exported `.xosc` in esmini. It compares each pose of esmini with the solver trajectory.
- A junction scenario writes all six files. The OpenLABEL file of a junction has the tags `IntersectionTJunction` and the turn of each path.
- The YAML keys are in [docs/yaml-reference.md](docs/yaml-reference.md#t_junction). The exports are in [docs/output-formats.md](docs/output-formats.md#t-junction-roads).

## Use as a library

The crate has a library, `scenario_weaver`. The default feature `cli` builds the binary and
turns on `clap` and `tracing-subscriber`. To use the library without them, write:

```toml
scenario-weaver = { version = "0.4", default-features = false }
```

`openscenario-rs` depends on `clap` with no option. Thus `clap` stays in the dependency tree
also without `cli`. The feature `test-support` is for the tests of this crate. It is not API.

To set the seed or the time limit of the solver, parse the spec, then call
`generate_single_scenario_from_spec(spec, &GenerateOptions::default().with_seed(7))`.
See [docs/output-formats.md](docs/output-formats.md#parsing-a-spec-without-re-reading-yaml).

## Output Formats

Outputs JSON, OpenSCENARIO (.xosc), OpenDRIVE (.xodr), SVG, GIF, and OpenLabel (.ol.json) automatically.
See [docs/output-formats.md](docs/output-formats.md) for format details and programmatic Rust API.

### Upload to ScenarioDB

`scripts/sdb_package.sh` packs each scenario of an output folder as one ZIP for
[sdb-cli](https://github.com/das-rise/sdb-cli) (`sdb-cli upload --zip <file>` or the web upload).
Each ZIP has the `.xosc` at its root, the `.xodr` it references, and the OpenLABEL tags as
`<xosc stem>.json`. The `.xosc` gets the name of its example folder, so the ScenarioDB ID starts
with that name.

```bash
./run_examples.sh                              # writes output/<example>/
scripts/sdb_package.sh output sdb_upload       # writes sdb_upload/<example>[_<n>].zip
scripts/sdb_package.sh --with-extras           # also adds the JSON, SVG and GIF in extras/
for z in sdb_upload/*.zip; do sdb-cli upload --zip "$z"; done
```

## Known limitations

- **Conflict zones and PET use one point of each actor.** A conflict zone and the PET use the
  reference point of each actor, not its body. A PET floor does not guarantee that two bodies do
  not touch. For example, the example `crossing_left_turn_after_straight_min_pet` had the floor
  `min: 0.5`. The two bodies overlapped at t = 2.75 s, and the run still reported
  `All Constraints Satisfied: true`. The example now has the floor `min: 0.75`, with no overlap.
- **A pedestrian check does not read the vehicle body.** The `min_distance` check of
  `pedestrian_crossing` compares the reference points with `threshold_x` and `threshold_y`.
  On `pedestrian_running` at t = 2.0 s the bodies overlap, but `|dx|` is 2.4 m and
  `threshold_x` is 1.0 m. Thus with `min_distance: enforce`, a result can have touching bodies
  and `all_constraints_satisfied: true`.
- **Distance is centre-to-centre for two vehicles.** `validation.min_distance` of a pair of two
  vehicles is not the distance between the bumpers. For a pair with a pedestrian, it is the
  clearance of the two bodies.
- **esmini filters the trajectory.** A replay of an exported `.xosc` with the default
  `--traj_filter 0.1` can be off by about 0.5 m for a slow actor. Replay with `--traj_filter 0`.
- **Z3 4.13.3 or later is necessary.** The crate links to the Z3 library of your system. It does
  not build a Z3 of its own. See *Requirements*.

## Development

```bash
# Run all tests
cargo test

# Unit tests only
cargo test --lib

# Integration tests only
cargo test --test integration_test

# Linting and formatting
cargo clippy
cargo fmt

# Build API docs
cargo doc --open
```

Before you commit, run `SCENARIO_WEAVER_GATE=1 scripts/check.sh`. Before you release, run `SCENARIO_WEAVER_GATE=1 scripts/release-check.sh`.

The second script runs `check.sh` first. Then it runs the docs build and the esmini replay. If esmini is missing, the replay prints one SKIP line. Then it runs `cargo publish --dry-run`, a RUSTSEC audit, an MSRV build and a coverage report.
The `nix develop` shell (see `flake.nix`) has all the tools. Run each script in the foreground; each takes several minutes.

## Documentation

Start at the [documentation index](docs/README.md). Individual guides:

| Document                                                             | Contents                                                          |
| ------------------------------------------------------------------- | ---------------------------------------------------------------- |
| [docs/user-guide.md](docs/user-guide.md)                             | Install, build, quick start, and the full CLI reference          |
| [docs/authoring-scenarios.md](docs/authoring-scenarios.md)           | Step-by-step: build a cut-in scenario from scratch               |
| [docs/yaml-reference.md](docs/yaml-reference.md)                     | The complete YAML schema, field by field                         |
| [docs/adversarial-generation.md](docs/adversarial-generation.md)     | Enforce / violate / ignore constraint modes and `--adversarial`  |
| [docs/optimizer.md](docs/optimizer.md)                               | Optimization targets (TTC, distance, severity)                   |
| [docs/coordinate-systems.md](docs/coordinate-systems.md)             | Cartesian vs bicycle motion models, and the pedestrian sub-model |
| [docs/output-formats.md](docs/output-formats.md)                     | The six output files, and the programmatic Rust API              |
| [docs/architecture.md](docs/architecture.md)                         | Pipeline, encoder plugin system, and how the solver works        |
| [docs/creating-scenario-types.md](docs/creating-scenario-types.md)   | Adding a new scenario type in Rust                               |
| [docs/z3_constraints.md](docs/z3_constraints.md)                     | Advanced contributor reference: the SMT constraint encoding      |

## License

See LICENSE file.

## Acknowledgement

<p align="center">
<img src="assets/synergies.svg" alt="Synergies logo" width="200"/>
</p>

This package is developed as part of the [SYNERGIES](https://synergies-ccam.eu/) project.

<p align="center">
<img src="assets/funded_by_eu.svg" alt="Funded by EU" width="200"/>
</p>

Funded by the European Union. Views and opinions expressed are however those of the author(s) only and do not necessarily reflect those of the European Union or the European Climate, Infrastructure and Environment Executive Agency (CINEA). Neither the European Union nor the granting authority can be held responsible for them.
