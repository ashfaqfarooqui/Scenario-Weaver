# Examples

This directory contains 38 YAML scenario specifications covering the full range of ScenarioWeaver features.

## Running an Example

```bash
cargo run --release -- -i examples/cut_in_left.yaml -o output/
```

Each run produces six output files: `.json`, `.xosc`, `.xodr`, `.svg`, `.gif`, `.ol.json`.

---

## Scenario types

Each example has one `scenario_type`. The examples that map to a CRUISE base scenario name it in their header.

| `scenario_type` | Examples |
|-----------------|----------|
| `enter_lead` | `cut_in_left.yaml` (CRUISE `enter_lead_l`), `cut_in_right.yaml` (`enter_lead_r`) and the other cut-in examples |
| `exit_lead` | `exit_lead_left.yaml` (`exit_lead_l`), `exit_lead_right.yaml` (`exit_lead_r`) |
| `pass` | `overtake_left.yaml` (`passing_l`), `overtake_with_opposite.yaml`, `head_on_collision.yaml`, `head_on_near_miss.yaml`, `head_on_near_miss_bicycle.yaml` (passing with oncoming traffic), `pass_oncoming_overtakes.yaml` (the oncoming car passes and enters the ego lane) |
| `longitudinal` | `longitudinal_follow_lead.yaml` (`follow_lead`), `longitudinal_approach_lead.yaml` (`approach_lead`), `longitudinal_approach_static.yaml` (`approach_static`) |
| `pedestrian_crossing` | `pedestrian_crossing.yaml` (`approach_lat_crossing_traffic_area_from_right`), `pedestrian_crossing_from_left.yaml` (`approach_lat_crossing_traffic_area_from_left`) |
| `crossing_conflict` | the five `crossing_left_turn_after_straight*.yaml` files, `crossing_pass_straight_oncoming_turning_left.yaml` |
| `merge_conflict` | `merge_left_turn_obj_from_right.yaml` (CRUISE `left_turn_with_obj_from_right_passing_straight`, D19), `merge_right_turn_obj_from_left.yaml` (`right_turn_with_obj_from_left_passing_straight`) |

The direction of travel of an actor is the choice of a path (`road_fwd` or `road_bwd`). The
optional actor key `path:` states it. Without it, the direction of the start lane gives the path.

---

## Core Scenarios

### cut_in_left.yaml
`scenario_type: enter_lead`, CRUISE `enter_lead_l`. NPC in the left lane cuts right into the ego's lane on a 3-lane bidirectional road.
Canonical reference example. Generates 5 diverse scenarios.
```bash
cargo run --release -- -i examples/cut_in_left.yaml -o output/
```

### cut_in_right.yaml
`scenario_type: enter_lead`, CRUISE `enter_lead_r`. Mirror of cut_in_left: NPC in the right lane cuts left into the ego's lane.
```bash
cargo run --release -- -i examples/cut_in_right.yaml -o output/
```

### overtake_left.yaml
`scenario_type: pass`, CRUISE `passing_l`. The roles are `behavior: {passer: npc, passed: ego}`. NPC overtakes ego using two sequential lane changes: move left into passing lane, accelerate past, then return right. Demonstrates multi-step lane change maneuvers.
```bash
cargo run --release -- -i examples/overtake_left.yaml -o output/
```

### exit_lead_left.yaml
`scenario_type: exit_lead`, CRUISE `exit_lead_l`. The ego closes on a slower lead vehicle in its lane. Then the lead vehicle changes to the left lane. The ego does not change lane.
```bash
cargo run --release -- -i examples/exit_lead_left.yaml -o output/
```

### exit_lead_right.yaml
`scenario_type: exit_lead`, CRUISE `exit_lead_r`. Mirror of `exit_lead_left.yaml`: the lead vehicle changes to the right lane.
```bash
cargo run --release -- -i examples/exit_lead_right.yaml -o output/
```

### longitudinal_follow_lead.yaml
`scenario_type: longitudinal`, CRUISE `follow_lead`. The ego follows a lead vehicle in one lane, and the two speed ranges are equal. The example enforces `min_distance` and not `min_ttc`. No actor changes lane.
```bash
cargo run --release -- -i examples/longitudinal_follow_lead.yaml -o output/
```

### longitudinal_approach_lead.yaml
`scenario_type: longitudinal`, CRUISE `approach_lead`. The ego is faster than the lead vehicle and closes on it. The example enforces `min_ttc` and `min_distance`.
```bash
cargo run --release -- -i examples/longitudinal_approach_lead.yaml -o output/
```

### longitudinal_approach_static.yaml
`scenario_type: longitudinal`, CRUISE `approach_static`. The object stands still in the lane of the ego. The example enforces `min_ttc` and `min_distance`.
```bash
cargo run --release -- -i examples/longitudinal_approach_static.yaml -o output/
```

An `enforce`d `min_ttc` gives `null` in the output when the speed ranges let the follower never close on the object. This is correct for a follow scenario. Thus `longitudinal_follow_lead.yaml` enforces `min_distance` only.

### pedestrian_crossing.yaml
CRUISE `approach_lat_crossing_traffic_area_from_right`. `behavior.direction: left_to_right` moves the pedestrian from the right of the ego (`d < 0`) to the left of the ego (`d > 0`).
Pedestrian crosses a two-lane road while the ego vehicle approaches. The pedestrian walks at 0.8-1.5 m/s.
```bash
cargo run --release -- -i examples/pedestrian_crossing.yaml -o output/
```

### pedestrian_crossing_from_left.yaml
CRUISE `approach_lat_crossing_traffic_area_from_left`. Same values as `pedestrian_crossing.yaml`. `behavior.direction: right_to_left` moves the pedestrian from the left of the ego (`d > 0`) to the right of the ego (`d < 0`).
```bash
cargo run --release -- -i examples/pedestrian_crossing_from_left.yaml -o output/
```

### pedestrian_running.yaml
Pedestrian runs across a two-lane road while the ego vehicle approaches. Tests the shared pedestrian encoder with the `run` walking mode.
```bash
cargo run --release -- -i examples/pedestrian_running.yaml -o output/
```

### pedestrian_wide_road.yaml
Pedestrian walks across a wider 3-lane road (10.5 m) while the ego vehicle drives in the middle lane. Tests pedestrian dynamics over a longer crossing distance.
```bash
cargo run --release -- -i examples/pedestrian_wide_road.yaml -o output/
```

### crossing_left_turn_after_straight.yaml
`scenario_type: crossing_conflict`. The file name keeps the old type name. At a T-junction, the ego turns left from the stem across the path of an NPC that drives straight through from north to south. The NPC passes its zone first (`behavior: { first: npc, second: ego }`). The post-encroachment time (PET) is from 0.5 s to 1.5 s. `scripts/esmini_compare.py` compares the esmini run of the export with the solver trajectory.
```bash
cargo run --release -- -i examples/crossing_left_turn_after_straight.yaml -o output/
python3 scripts/esmini_compare.py examples/crossing_left_turn_after_straight.yaml
```

### crossing_left_turn_after_straight_min_pet.yaml
The same junction as `crossing_left_turn_after_straight.yaml`. The optimizer (`optimize: { minimize: pet, actors: [ego, npc] }`) finds the smallest PET that the range allows. The result is 2 steps (0.50 s).
```bash
cargo run --release -- -i examples/crossing_left_turn_after_straight_min_pet.yaml -o output/
python3 scripts/esmini_compare.py examples/crossing_left_turn_after_straight_min_pet.yaml
```

### crossing_left_turn_after_straight_pet_violate.yaml
The same junction, with `constraint_modes: { pet: violate }`. The solved PET is outside the range of `pet`. The CLI reports the PET violation. The zone exclusion and the order of the actors stay in Enforce mode.
```bash
cargo run --release -- -i examples/crossing_left_turn_after_straight_pet_violate.yaml -o output/
python3 scripts/esmini_compare.py examples/crossing_left_turn_after_straight_pet_violate.yaml
```

### crossing_left_turn_after_straight_bicycle.yaml
The same junction with `coordinate_system: bicycle`. The bicycle model drives the curved path of the ego. The wheelbase is 2.7 m and the largest steering angle is 0.6 rad. The minimum turn radius is then 3.95 m. The left turn has a radius of 7.25 m, so the turn is possible.
```bash
cargo run --release -- -i examples/crossing_left_turn_after_straight_bicycle.yaml -o output/
python3 scripts/esmini_compare.py examples/crossing_left_turn_after_straight_bicycle.yaml
```

### crossing_left_turn_after_straight_batch.yaml
The same junction with `num_scenarios: 4`. The solver writes four different scenarios (`scenario_0` to `scenario_3`). `scripts/esmini_compare.py` needs one scenario, so it does not run on this file.
```bash
cargo run --release -- -i examples/crossing_left_turn_after_straight_batch.yaml -o output/
```

### crossing_pass_straight_oncoming_turning_left.yaml
`scenario_type: crossing_conflict`, CRUISE `pass_straight_with_oncoming_obj_turning_left`. The ego goes straight from north to south on `straight_sb`. An oncoming NPC turns left from the south arm into the stem on `south_left`. The roles are `behavior: { first: ego, second: npc }`: the ego passes its zone first, and the NPC yields. The PET is from 0.5 s to 1.5 s.
```bash
cargo run --release -- -i examples/crossing_pass_straight_oncoming_turning_left.yaml -o output/
python3 scripts/esmini_compare.py examples/crossing_pass_straight_oncoming_turning_left.yaml
```

### merge_left_turn_obj_from_right.yaml
`scenario_type: merge_conflict`, CRUISE `left_turn_with_obj_from_right_passing_straight` (D19). The ego turns left from the stem on `left_turn`. The NPC comes from the south arm on `straight_nb`. The two paths merge on the north arm. The NPC is first (`behavior: { first: npc, second: ego }`). The PET before the merge point is from 0.5 s to 1.5 s, and `min_distance: 10.0` applies after it.
```bash
cargo run --release -- -i examples/merge_left_turn_obj_from_right.yaml -o output/
python3 scripts/esmini_compare.py examples/merge_left_turn_obj_from_right.yaml
```

### merge_right_turn_obj_from_left.yaml
`scenario_type: merge_conflict`, CRUISE `right_turn_with_obj_from_left_passing_straight`. The ego turns right from the stem on `right_turn`. The NPC comes from the north arm on `straight_sb`. The two paths merge on the south arm. The spec adds `min_ttc: 2.0`, so the ego closes on the NPC after the merge point.
```bash
cargo run --release -- -i examples/merge_right_turn_obj_from_left.yaml -o output/
python3 scripts/esmini_compare.py examples/merge_right_turn_obj_from_left.yaml
```

---

## Bicycle Model Scenarios

These use the kinematic bicycle model (`coordinate_system: bicycle`) with heading tracking and steering constraints.

### bicycle_lane_change.yaml
Cut-in-left scenario using the bicycle model. Demonstrates realistic vehicle dynamics with wheelbase, max steering angle, and steering rate configuration.
```bash
cargo run --release -- -i examples/bicycle_lane_change.yaml -o output/
```

### cut_in_right_bicycle.yaml
Right-side cut-in using the bicycle model on a 3-lane highway. Mirror of `bicycle_lane_change.yaml`.
```bash
cargo run --release -- -i examples/cut_in_right_bicycle.yaml -o output/
```

---

## Adversarial Scenarios

These intentionally violate safety constraints to generate edge cases for AV testing.

### cut_in_left_adversarial_all.yaml
Cut-in with `constraint_modes: violate_all` — both TTC and distance constraints are violated. Generates 5 worst-case scenarios.
```bash
cargo run --release -- -i examples/cut_in_left_adversarial_all.yaml -o output/
```

### cut_in_left_adversarial_ttc.yaml
Selective adversarial: violates TTC while enforcing minimum distance. Demonstrates fine-grained constraint mode control.
```bash
cargo run --release -- -i examples/cut_in_left_adversarial_ttc.yaml -o output/
```

### head_on_collision.yaml
`scenario_type: pass`, CRUISE: passing with oncoming traffic. On a 2-lane bidirectional road (`[1, -1]`), the ego overtakes a slow vehicle and enters the oncoming lane. An oncoming NPC creates the head-on risk. The scenario violates the safety constraints. The closing speed is about 27-30 m/s.
```bash
cargo run --release -- -i examples/head_on_collision.yaml -o output/
```

### speed_limit_violation.yaml
Ego exceeds a 22 m/s speed limit (`max_velocity: violate`) while TTC and distance remain enforced. Demonstrates `VelocityGT` proposition.
```bash
cargo run --release -- -i examples/speed_limit_violation.yaml -o output/
```

### unsafe_following.yaml
NPC cuts in with a relative speed >10 m/s above the ego (`max_relative_velocity: violate`). Demonstrates `RelativeVelocityGT` proposition.
```bash
cargo run --release -- -i examples/unsafe_following.yaml -o output/
```

### multi_lane_safety.yaml
NPC lane change violates the lateral distance threshold (`min_lateral_distance: violate`) while TTC and longitudinal distance stay enforced. The breach is a real near miss: at one step the pair is closer than 1.5 m laterally and inside the longitudinal window `W = max(min_ttc · ego top speed, min_distance / 2) = 60 m`. Demonstrates the `RectangularDistanceGT` proposition.
```bash
cargo run --release -- -i examples/multi_lane_safety.yaml -o output/
```

---

## Bidirectional Road Scenarios

### simple_bidirectional.yaml
Basic cut-in on a 4-lane bidirectional road (2 forward, 2 backward). Both actors travel in the forward direction.
```bash
cargo run --release -- -i examples/simple_bidirectional.yaml -o output/
```

### head_on_near_miss.yaml
`scenario_type: pass`, CRUISE: passing with oncoming traffic. The ego overtakes a slow vehicle on a 2-lane bidirectional road and enters the oncoming lane. An oncoming NPC is traffic: the LTL of `pass` does not name it. It creates head-on risk, but the solver enforces the safety constraints. This is the safe counterpart to `head_on_collision.yaml`.
```bash
cargo run --release -- -i examples/head_on_near_miss.yaml -o output/
```

### head_on_near_miss_bicycle.yaml
Bicycle-model twin of `head_on_near_miss.yaml`, with an oncoming actor in a backward lane (path `road_bwd`). The solver enforces the safety constraints.
```bash
cargo run --release -- -i examples/head_on_near_miss_bicycle.yaml -o output/
```

### pass_oncoming_overtakes.yaml
`scenario_type: pass`, the reverse of `head_on_collision.yaml`. The passer is an NPC on the backward lane. It passes its own slow lead and enters the lane of the ego. The ego is the `oncoming` actor, so `violate` applies to the pair of the overtaker and the ego. The first lane change is `right`, because a backward driver turns from lane 1 to lane 0 on its right. CRUISE: an oncoming object that enters the ego lane (`approach_oncoming`, `enter_oncoming_entering_ego_traffic_area`).
```bash
cargo run --release -- -i examples/pass_oncoming_overtakes.yaml -o output/
```

### overtake_with_opposite.yaml
The ego overtakes a slow lead vehicle on a 3-lane road and enters the oncoming lane (`scenario_type: pass`). An oncoming NPC creates head-on risk, and the solver enforces the safety constraints. It is a variant of `head_on_near_miss.yaml` with a wider road.
```bash
cargo run --release -- -i examples/overtake_with_opposite.yaml -o output/
```

---

## Optimizer Scenarios

These use Z3 `Optimize` to find extremal scenarios rather than arbitrary satisfying assignments. Each targets a different metric. The `-n` option works with `--optimize`: see [optimizer.md](../docs/optimizer.md#interaction-with--n).

### cut_in_left_optimize_min_distance.yaml
Minimizes the smallest same-lane gap (closest approach) between ego and NPC during a cut-in while satisfying all constraints.
```bash
cargo run --release -- -i examples/cut_in_left_optimize_min_distance.yaml -o output/ --optimize min-distance
```

### cut_in_left_optimize_min_ttc.yaml
Minimizes the smallest same-lane time-to-collision (worst near-miss).
```bash
cargo run --release -- -i examples/cut_in_left_optimize_min_ttc.yaml -o output/ --optimize min-ttc
```

### cut_in_left_optimize_max_severity.yaml
Maximizes the highest same-lane closing speed (most severe interaction). To find the safest scenario, use `max-ttc`.
```bash
cargo run --release -- -i examples/cut_in_left_optimize_max_severity.yaml -o output/ --optimize max-severity
```

### cut_in_left_optimize_max_ttc.yaml
Maximizes the smallest same-lane time-to-collision (safest scenario by TTC). This is not the same as the largest gap.
```bash
cargo run --release -- -i examples/cut_in_left_optimize_max_ttc.yaml -o output/ --optimize max-ttc
```

---

## Feature Demonstrations

### with_import.yaml
Cut-in scenario that imports its road definition from `roads/4_lane_bidirectional.yaml`. Demonstrates the road library import feature.
```bash
cargo run --release -- -i examples/with_import.yaml -o output/
```

---

## Coordinate Systems

All examples use one of two coordinate systems set via `coordinate_system` in the YAML:

| System | Variables | Use case |
|--------|-----------|----------|
| `cartesian` (default) | x, y, vx, vy | General scenarios, fast solving |
| `bicycle` | x, y, vx, vy, plus heading θ and steering δ | Realistic dynamics with heading and steering |

The bicycle model requires a `bicycle_config` block:
```yaml
coordinate_system: bicycle
bicycle_config:
  default_wheelbase: 2.7
  default_max_steering_angle: 0.6
  default_max_steering_rate: 0.5
```

---

## Output Format

All scenarios (both coordinate systems) produce Cartesian output for compatibility with visualization and simulation tools. Each state has a `time` and a `cartesian` object:

```json
{
  "time": 1.0,
  "cartesian": {
    "position": {"x": 65.0, "y": 1.75},
    "velocity": {"vx": 15.0, "vy": 0.0},
    "acceleration": {"ax": 0.0, "ay": 0.0},
    "lane": 1
  }
}
```

See [output-formats.md](../docs/output-formats.md#json-json) for the full file.
