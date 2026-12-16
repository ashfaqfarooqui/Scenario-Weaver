# User Guide

← [Back to README](../README.md)

ScenarioWeaver generates diverse, safety-critical driving test scenarios from declarative YAML
specifications. You describe the actors, the road, and the constraints; the tool encodes the
description as Linear Temporal Logic (LTL) over a Z3 SMT model and asks the solver for concrete
trajectories that satisfy what you asked for, or, in adversarial mode, deliberately violate it.

This guide covers installation, the quick-start commands, and the full CLI reference. For how to
actually write a scenario spec, see [authoring-scenarios.md](authoring-scenarios.md) (a worked
walkthrough) and [yaml-reference.md](yaml-reference.md) (the complete field-by-field schema). For
how the pipeline fits together internally, see [architecture.md](architecture.md); for the
difference between the two coordinate systems, see
[coordinate-systems.md](coordinate-systems.md).

---

## Installation

### Prerequisites

- A `C` toolchain, Z3, and libxml2. On Ubuntu 24.04:

  ```bash
  sudo apt install build-essential clang libclang-dev pkg-config libz3-dev libxml2-dev
  ```

  `libclang-dev` is necessary for the bindgen of `libxml` (through `openscenario-rs`).
  `libxml2-dev` is necessary for the same crate. On macOS, `brew install z3` covers the solver, though you may
  still need Xcode's command-line tools for the rest of the toolchain.
- Z3 4.13.3 or later. The `z3-sys` 0.13.1 crate sets this minimum (`MIN_SUPPORTED` in its `version.rs`).
  The `libz3-dev` package of Ubuntu 24.04 is version 4.8.12, which is below the minimum.
  The `apt` line above gives the other tools, but not a Z3 that is new enough. Use one of these ways:
  - Run `nix develop`. The flake of this repository gives a newer Z3.
  - Download a Z3 release from [github.com/Z3Prover/z3/releases](https://github.com/Z3Prover/z3/releases).
    Set `Z3_SYS_Z3_HEADER` to the path of its `z3.h`. Set `Z3_LIBRARY_PATH_OVERRIDE` to the folder of its
    library. Set `LD_LIBRARY_PATH` to the same folder at run time.
  - Build Z3 from source ([github.com/Z3Prover/z3](https://github.com/Z3Prover/z3)), then set the same variables.
- Rust 1.90+ and Cargo. Install from
  [doc.rust-lang.org/cargo/getting-started/installation.html](https://doc.rust-lang.org/cargo/getting-started/installation.html).

### Build

```bash
git clone https://github.com/ashfaqfarooqui/Scenario-Weaver
cd Scenario-Weaver
cargo build --release
```

Verify the build:

```bash
cargo test
```

The binary lands at `target/release/scenario-weaver`. The examples below use `cargo run
--release --` in its place; swap in the binary path once you have built it, or drop `--release`
for a faster (but slower-running) debug build during iteration.

If the Z3 library is missing, the build fails at the link step with a linker error that names
`z3` (for example `unable to find library -lz3`). The linker decides the exact message. Install
the Z3 development package from the prerequisites above.

The binary links to `libz3.so` at run time. Ship `libz3.so` with a binary that you copy to
another machine.

---

## Quick Start

Generate a single scenario from one of the bundled examples:

```bash
cargo run --release -- -i examples/cut_in_left.yaml -o output/
```

This solves the spec once and writes six files to `output/`:

```
output/scenario.json
output/scenario.xosc
output/scenario.xodr
output/scenario.svg
output/scenario.gif
output/scenario.ol.json
```

Open `scenario.svg` in a browser for the complete top-down trajectory, or `scenario.gif` to watch
the scenario play out. See [output-formats.md](output-formats.md) for what each file actually
contains and how the formats relate to one another.

A few more entry points into the same spec:

```bash
# Ten scenarios from one spec, spread over the declared ranges (stratified sampling)
cargo run --release -- -i examples/cut_in_left.yaml -o scenarios/ -n 10

# Adversarial: override every constraint mode to "violate"
cargo run --release -- -i examples/cut_in_left.yaml -o adversarial/ --adversarial

# The kinematic bicycle model instead of the default Cartesian point-mass
cargo run --release -- -i examples/bicycle_lane_change.yaml -o output/

# Verbose logging, useful when a spec comes back UNSAT
cargo run --release -- -i examples/cut_in_left.yaml -o output/ -v
```

The `-n 10` run spreads the scenarios over the declared ranges. All ten have the same manoeuvre.
See [architecture.md](architecture.md#constraint-modes-and-multi-scenario-diversity).

In multi-scenario mode (`-n N`), the six files above are named `scenario_0.*` .. `scenario_{N-1}.*`
in the output directory rather than `scenario.*`.

---

## CLI Reference

```
scenario-weaver [OPTIONS] --input <FILE> --output <DIR>

Options:
  -i, --input <FILE>       Input YAML specification file (required)
  -o, --output <DIR>       Output directory for generated scenarios (required)
  -n, --num <N>            Number of scenarios to generate (overrides the YAML's num_scenarios)
  -v, --verbose            Enable debug-level logging
      --adversarial        Override all constraint modes to violate
      --optimize <TARGET>  Find an optimal scenario instead of any satisfying one:
                            min-ttc, min-distance, max-severity, max-ttc, min-pet
      --seed <SEED>        Seed for multi-scenario diversity (`-n` > 1). Defaults to a
                            fixed constant.
      --timeout <SECONDS>  Time limit of each Z3 check. Default: no limit.
  -h, --help                Print help
  -V, --version              Print version
```

Every option maps directly onto the `Cli` struct in `src/main.rs`; there is no hidden
configuration file or environment variable behind any of these flags.

- `-i/--input` and `-o/--output` are the only required flags. The output directory is created if
  it does not already exist.
- `-n/--num`, when given, overrides the spec's own `num_scenarios:` field. Omit it to use whatever
  the YAML says.
- `-v/--verbose` raises the log level from `INFO` to `DEBUG`. Reach for it first when a spec
  returns UNSAT and you need to see which constraint the solver could not satisfy.
- `--adversarial` sets `constraint_modes` to the `violate_all` shorthand for this run, regardless
  of what the spec says. It is a CLI-level override, not a separate code path: the same
  `enforce`/`violate`/`ignore` machinery documented in
  [adversarial-generation.md](adversarial-generation.md) handles it.
- `--optimize <TARGET>` switches from Z3's plain Solver to its Optimize solver and returns the
  scenario that best matches `TARGET` instead of the first one found. The CLI spelling is
  kebab-case (`min-ttc`); the equivalent YAML field, `optimization_target:`, uses snake_case
  (`minimize_ttc`) – the two are not interchangeable, and one spelling is a parse error in the
  other's slot. See [optimizer.md](optimizer.md) for what each target actually optimizes and the
  direction of its bound.
- `--seed <SEED>` governs how a batch (`-n` > 1) is spread across its declared ranges – it seeds
  the Latin-hypercube strata described in
  [architecture.md](architecture.md#constraint-modes-and-multi-scenario-diversity), not Z3 itself.
  The same seed gives the same scenarios. The `scenario_id` comes from the content of a
  scenario, so it is equal too. The files also hold a date. To get equal files, set the
  environment variable `SOURCE_DATE_EPOCH`
  ([specification](https://reproducible-builds.org/specs/source-date-epoch/)). A different seed
  gives a different, equally valid batch. If you omit the seed, the default is a fixed constant.
  A seed with a run that gives one scenario is an error.
- `--timeout <SECONDS>` sets the time limit of each Z3 check, for example `60` or `0.5`. A check
  that reaches the limit gives the error "Z3 solver returned UNKNOWN". A batch keeps the
  scenarios that it made before the limit. The CLI then prints "Generated k of n scenarios" and
  exits with 0.
- `--optimize min-pet` minimizes the post-encroachment time of the pairs whose paths cross or
  merge. It needs such a pair, for example on a `t_junction` road.

---

## What You Get

Every run, single or multi-scenario, standard or adversarial or optimized, produces the same six
files per scenario: a canonical JSON record of the solved trajectories, an OpenSCENARIO `.xosc`
and a matching OpenDRIVE `.xodr` for simulator import, a static SVG and an animated GIF for quick
visual inspection, and an OpenLABEL `.ol.json` for dataset cataloging. All six are derived from the
same solved `Scenario`, so they never disagree with one another. The full description of each
format (exact contents, JSON shape, and known limitations) lives in
[output-formats.md](output-formats.md).

If the road is not a straight road (for example a `t_junction`), a run writes all six files.
The OpenLABEL file of a junction has the tags `IntersectionTJunction` and the turn of each path.

---

## Writing a Scenario Spec

This guide stops at running the tool. To actually write a spec (the five parts of a
`ScenarioSpec`, fixed values versus ranges, lane changes, constraint modes), see
[authoring-scenarios.md](authoring-scenarios.md) for a worked cut-in walkthrough and
[yaml-reference.md](yaml-reference.md) for the complete schema. If you are choosing between the
Cartesian and bicycle coordinate systems, [coordinate-systems.md](coordinate-systems.md) covers
the trade-off and the honest limits of the bicycle model's linearization.
