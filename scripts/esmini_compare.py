#!/usr/bin/env python3
"""Run a scenario in esmini and compare each logged pose with the solver trajectory.

Usage:
    python3 scripts/esmini_compare.py examples/crossing_left_turn_after_straight.yaml [--xosc FILE] [--json FILE]
        [--esmini FILE] [--max-position-error METRES]

Steps:
1. Build the release binary and run it on the YAML into a temporary folder.
2. Run esmini on the exported XOSC:
   `esmini --headless --osc scenario.xosc --fixed_timestep <time_step> --csv_logger log.csv
   --traj_filter 0`.
3. For each CSV row whose time is a step of the solver, measure for each actor:
   - the distance in the x-y plane between the esmini position and the solver position;
   - the heading difference between the esmini heading and the solver heading
     (`frenet.heading`), wrapped to [-pi, pi].
4. Print the worst distance and the worst heading difference of each actor. Exit 1 if a
   distance is above 0.5 m, if a heading difference is above 0.05 rad (about 3 degrees),
   or if an actor has no compared step. With `--max-position-error M`, the limit of the
   distance is M metres in place of 0.5 m.

The script sets `--traj_filter 0`. By default esmini merges trajectory vertices that are
closer than 0.1 m. A slow actor moves less than 0.1 m in one step. Then esmini drops
vertices, and the replay is off by up to about 0.5 m. The filter is a global option of
esmini, and an XOSC cannot set it. With the filter off, the script measures the export and
not the filter.

A user who replays an exported XOSC in esmini must also pass `--traj_filter 0`.

The esmini binary is the `--esmini` option, else the environment variable `ESMINI_BIN`,
else `esmini-demo/bin/esmini` next to the repository. If esmini exits with a non-zero
code, the script prints the esmini stderr and exits with code 2.

`--xosc FILE` runs esmini on FILE in place of the exported XOSC, and `--json FILE`
compares with FILE in place of the exported `scenario.json`. Use them to show that the
check can fail: change an `s` value of the XOSC, or a heading of the JSON, by hand.
esmini 3.8.1 reads the heading of a vertex. A heading in the XOSC that jumps to 0 gives
a jump in the esmini log (seen in an audit of the exporter).

The esmini options are from `esmini --help` of v3.8.1 (`esmini-demo/docs/commands.txt`).
The CSV columns are from the header row that esmini writes (`CSV_Logger::Open` in
`EnvironmentSimulator/Modules/CommonMini/CommonMini.cpp`, tag v3.8.1): `TimeStamp [s]`,
then for vehicle k the columns `#k Entity_Name [-]`, `#k World_Position_X [m]`,
`#k World_Position_Y [m]` and `#k World_Heading_Angle [rad]`. The script reads the columns
by name, not by index.
"""

import argparse
import csv
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
DEFAULT_ESMINI = Path(
    os.environ.get("ESMINI_BIN") or REPO.parent / "esmini-demo" / "bin" / "esmini"
)
THRESHOLD_M = 0.5
HEADING_THRESHOLD_RAD = 0.05
TIME_TOL_S = 1e-6


def solver_trajectories(
    scenario: dict,
) -> dict[str, list[tuple[float, float, float, float]]]:
    """The `(time, x, y, heading)` of each state of each actor, by actor id."""
    return {
        actor["id"]: [
            (
                state["time"],
                state["cartesian"]["position"]["x"],
                state["cartesian"]["position"]["y"],
                state["frenet"]["heading"],
            )
            for state in actor["states"]
        ]
        for actor in scenario["actors"]
    }


def esmini_rows(csv_path: Path) -> list[tuple[float, str, float, float, float]]:
    """The `(time, entity name, x, y, heading)` of each vehicle in each row of the CSV."""
    with csv_path.open(newline="") as f:
        lines = list(csv.reader(f, skipinitialspace=True))
    header_at = next(
        i for i, row in enumerate(lines) if row and row[0].strip() == "Index [-]"
    )
    header = [c.strip() for c in lines[header_at]]
    time_col = header.index("TimeStamp [s]")
    vehicles = sorted(
        {
            int(c[1:].split(" ", 1)[0])
            for c in header
            if c.startswith("#") and "Entity_Name" in c
        }
    )
    columns = [
        (
            header.index(f"#{k} Entity_Name [-]"),
            header.index(f"#{k} World_Position_X [m]"),
            header.index(f"#{k} World_Position_Y [m]"),
            header.index(f"#{k} World_Heading_Angle [rad]"),
        )
        for k in vehicles
    ]
    out = []
    for row in lines[header_at + 1 :]:
        if not row:
            continue
        t = float(row[time_col])
        for name_col, x_col, y_col, h_col in columns:
            out.append(
                (
                    t,
                    row[name_col].strip(),
                    float(row[x_col]),
                    float(row[y_col]),
                    float(row[h_col]),
                )
            )
    return out


def angle_difference(a: float, b: float) -> float:
    """The absolute difference of two angles, wrapped to [0, pi]."""
    return abs(math.remainder(a - b, math.tau))


def worst_errors(
    scenario: dict, rows: list[tuple[float, str, float, float, float]]
) -> dict:
    """For each actor: worst (distance, time), worst (heading difference, time), steps."""
    dt = scenario["time_step"]
    trajectories = solver_trajectories(scenario)
    result = {actor: [(0.0, 0.0), (0.0, 0.0), 0] for actor in trajectories}
    for t, name, x, y, h in rows:
        states = trajectories.get(name)
        if states is None:
            continue
        k = round(t / dt)
        # esmini logs one row after the last vertex; it has no solver state.
        if k >= len(states) or abs(states[k][0] - t) > TIME_TOL_S:
            continue
        _, sx, sy, sh = states[k]
        entry = result[name]
        distance = math.hypot(x - sx, y - sy)
        if distance > entry[0][0]:
            entry[0] = (distance, t)
        heading = angle_difference(h, sh)
        if heading > entry[1][0]:
            entry[1] = (heading, t)
        entry[2] += 1
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("yaml", type=Path, help="scenario YAML with num_scenarios: 1")
    parser.add_argument(
        "--xosc", type=Path, help="run esmini on this XOSC in place of the export"
    )
    parser.add_argument(
        "--json",
        type=Path,
        help="compare with this scenario.json in place of the export",
    )
    parser.add_argument(
        "--esmini", type=Path, default=DEFAULT_ESMINI, help="esmini binary"
    )
    parser.add_argument(
        "--max-position-error",
        type=float,
        default=THRESHOLD_M,
        metavar="M",
        help="exit 1 if the worst position error is above M metres (default %(default)s)",
    )
    args = parser.parse_args()

    if not args.esmini.is_file():
        print(
            f"esmini binary not found: {args.esmini} (set ESMINI_BIN)", file=sys.stderr
        )
        return 2
    for option, path in (("--xosc", args.xosc), ("--json", args.json)):
        if path is not None and not path.is_file():
            print(f"{option} file not found: {path}", file=sys.stderr)
            return 2

    subprocess.run(
        [
            "cargo",
            "build",
            "-q",
            "--release",
            "--manifest-path",
            str(REPO / "Cargo.toml"),
        ],
        check=True,
    )
    binary = REPO / "target" / "release" / "scenario-weaver"
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp)
        subprocess.run(
            [str(binary), "-i", str(args.yaml), "-o", str(out)],
            check=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        json_path = args.json if args.json is not None else out / "scenario.json"
        scenario = json.loads(json_path.read_text())
        if args.xosc is not None:
            shutil.copyfile(args.xosc, out / "scenario.xosc")
        # The XOSC names its XODR with a relative path, so esmini runs in the output folder.
        run = subprocess.run(
            [
                str(args.esmini),
                "--headless",
                "--osc",
                "scenario.xosc",
                "--fixed_timestep",
                str(scenario["time_step"]),
                "--csv_logger",
                "log.csv",
                "--disable_log",
                # Filter off: see the module docstring (commands.txt:153).
                "--traj_filter",
                "0",
            ],
            cwd=out,
            check=False,
            capture_output=True,
            text=True,
        )
        if run.returncode != 0:
            print(
                f"esmini exited with code {run.returncode}:\n{run.stderr}{run.stdout}",
                file=sys.stderr,
            )
            return 2
        rows = esmini_rows(out / "log.csv")

    failed = False
    for actor, (distance, heading, n) in worst_errors(scenario, rows).items():
        if n == 0:
            print(f"{actor}: no esmini row at a solver step")
            failed = True
            continue
        print(
            f"{actor}: worst distance {distance[0]:.3f} m at t = {distance[1]:.2f} s, "
            f"worst heading difference {heading[0]:.4f} rad at t = {heading[1]:.2f} s, "
            f"over {n} steps"
        )
        failed |= (
            distance[0] > args.max_position_error or heading[0] > HEADING_THRESHOLD_RAD
        )
    print(
        f"FAIL: a distance is above {args.max_position_error} m "
        f"or a heading difference is above {HEADING_THRESHOLD_RAD} rad"
        if failed
        else "PASS"
    )
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
