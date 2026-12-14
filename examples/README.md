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

## All examples at a glance

| Example | Covers | What happens, and why it is important |
|---------|--------|----------------------------------------|
| `cut_in_left.yaml` | `enter_lead`, straight road | A car in the left lane moves into the ego lane, in front of the ego. Cut-ins are one of the most frequent causes of hard braking on a highway. This is the reference example; most other examples change one thing in it. |
| `cut_in_right.yaml` | `enter_lead`, straight road | The mirror image: the car comes in from the right lane. A cut-in from the right is less expected and is often missed by a system that is tuned for the left side. |
| `bicycle_lane_change.yaml` | `enter_lead`, bicycle model | The cut-in from the right lane with a kinematic bicycle model (heading, steering angle and steering rate). It shows that the lane change is possible for a real car, not only for a point that moves sideways. |
| `cut_in_right_bicycle.yaml` | `enter_lead`, bicycle model | The cut-in from the right lane with the bicycle model on a 3-lane highway. It checks the steering limits on the other side. |
| `simple_bidirectional.yaml` | `enter_lead`, 4-lane two-way road | A cut-in on a road with two lanes in each direction; both cars drive forward. It shows that oncoming lanes do not change a same-direction scenario. |
| `with_import.yaml` | `enter_lead`, road import | A cut-in whose road comes from `roads/4_lane_bidirectional.yaml`. It shows how many scenarios can share one road file. |
| `cut_in_left_adversarial_all.yaml` | `enter_lead`, `violate_all` | The cut-in must break both the TTC and the distance limits. This gives worst-case cut-ins to test the emergency response of the ego. |
| `cut_in_left_adversarial_ttc.yaml` | `enter_lead`, one limit violated | The cut-in breaks the TTC limit but keeps the minimum distance. It shows that you can choose which safety limit fails, so a test can target one function. |
| `speed_limit_violation.yaml` | `enter_lead`, `max_velocity: violate` | The ego drives faster than 22 m/s while TTC and distance stay safe. It tests a speed rule apart from the collision rules. |
| `unsafe_following.yaml` | `enter_lead`, `max_relative_velocity: violate` | The cutting-in car is more than 10 m/s faster than the ego. A large speed difference at the moment of a cut-in is a known risk even when the gap is large. |
| `multi_lane_safety.yaml` | `enter_lead`, `min_lateral_distance: violate` | The lane change comes closer than 1.5 m sideways to the ego, a real near miss. It tests the side-distance check, which a TTC check alone does not see. |
| `cut_in_left_optimize_min_distance.yaml` | `enter_lead`, optimizer | The solver finds the cut-in with the smallest gap that still obeys all limits. It gives the tightest legal case, the edge of the safe region. |
| `cut_in_left_optimize_min_ttc.yaml` | `enter_lead`, optimizer | The solver finds the legal cut-in with the lowest TTC. It is the closest near miss that the rules allow. |
| `cut_in_left_optimize_max_severity.yaml` | `enter_lead`, optimizer | The solver finds the cut-in with the highest closing speed. It gives the most severe case if a collision does occur. |
| `cut_in_left_optimize_max_ttc.yaml` | `enter_lead`, optimizer | The solver finds the safest cut-in by TTC. It is a good baseline case to compare with the critical cases above. |
| `exit_lead_left.yaml` | `exit_lead`, CRUISE `exit_lead_l` | The ego closes on a slower car, which then moves to the left lane. The ego must react when the obstacle in front goes away, and must not follow it out of the lane. |
| `exit_lead_right.yaml` | `exit_lead`, CRUISE `exit_lead_r` | The same, but the lead car moves to the right lane. Together the two files cover both exit sides. |
| `longitudinal_follow_lead.yaml` | `longitudinal`, CRUISE `follow_lead` | The ego follows a car at the same speed in one lane. This is the most common driving situation, and it checks that the ego keeps a stable distance. |
| `longitudinal_approach_lead.yaml` | `longitudinal`, CRUISE `approach_lead` | The ego is faster than the car in front and closes on it. It tests when and how hard the ego starts to brake. |
| `longitudinal_approach_static.yaml` | `longitudinal`, CRUISE `approach_static` | The object in the ego lane stands still, for example a stopped car or a breakdown. Stationary obstacles are a known weak point of radar-based systems. |
| `overtake_left.yaml` | `pass`, CRUISE `passing_l` | A car passes the ego on the left and returns to the lane in front of it. It covers the full lane change out, pass and lane change back. |
| `overtake_with_opposite.yaml` | `pass`, oncoming traffic | The ego passes a slow car through the oncoming lane on a 3-lane road, and an oncoming car is present. The solver keeps the scenario safe, so it is a valid pass with oncoming traffic. |
| `head_on_near_miss.yaml` | `pass`, oncoming traffic | The ego passes on a 2-lane road and the oncoming car comes close but the safety limits hold. It is the safe twin of `head_on_collision.yaml`. |
| `head_on_near_miss_bicycle.yaml` | `pass`, bicycle model | The near miss with the bicycle model; the oncoming car drives on `road_bwd`. It shows the two-path road with realistic steering. |
| `head_on_collision.yaml` | `pass`, safety violated | The ego passes into the oncoming lane and the pair breaks the safety limits at a closing speed of about 27–30 m/s. Head-on crashes are rare but very severe, so a test set must include them. |
| `pass_oncoming_overtakes.yaml` | `pass`, CRUISE `approach_oncoming` | An oncoming car passes its own slow lead and enters the ego lane. The ego is the one that must react, which is the reverse of `head_on_collision.yaml`. |
| `pedestrian_crossing.yaml` | `pedestrian_crossing`, from the right | A pedestrian walks across a two-lane road from the right while the ego approaches. Pedestrian crossings are a core test of any automated emergency brake. |
| `pedestrian_crossing_from_left.yaml` | `pedestrian_crossing`, from the left | The same crossing from the left. A pedestrian from the far side is visible for longer but crosses more lanes. |
| `pedestrian_running.yaml` | `pedestrian_crossing`, `run` mode | The pedestrian runs instead of walks. A fast pedestrian gives the ego less time to detect and brake. |
| `pedestrian_wide_road.yaml` | `pedestrian_crossing`, 3-lane road | The pedestrian crosses a 10.5 m wide road. The longer crossing keeps the pedestrian in the path of the ego for more time. |
| `crossing_left_turn_after_straight.yaml` | `crossing_conflict`, T-junction | The ego turns left from the stem of a T across a car that goes straight; the car passes first. Left turns across traffic are among the most frequent junction crashes. |
| `crossing_left_turn_after_straight_min_pet.yaml` | `crossing_conflict`, optimizer | The solver finds the smallest PET (time gap at the conflict zone) that the range allows. It gives the tightest legal left turn. |
| `crossing_left_turn_after_straight_pet_violate.yaml` | `crossing_conflict`, `pet: violate` | The PET is outside its safe range, so the turn is too close. It gives a critical junction case while the order of the cars stays fixed. |
| `crossing_left_turn_after_straight_bicycle.yaml` | `crossing_conflict`, bicycle model | The left turn with the bicycle model. It shows that the turn radius of the junction is possible for a real car. |
| `crossing_left_turn_after_straight_batch.yaml` | `crossing_conflict`, `num_scenarios: 4` | Four different left-turn scenarios from one file. A test set needs variation, not one fixed case. |
| `crossing_pass_straight_oncoming_turning_left.yaml` | `crossing_conflict`, CRUISE `pass_straight_with_oncoming_obj_turning_left` | The ego goes straight and an oncoming car turns left across its path; the ego goes first. Here the ego has the right of way, and the other car must yield. |
| `merge_left_turn_obj_from_right.yaml` | `merge_conflict`, CRUISE `left_turn_with_obj_from_right_passing_straight` | The ego turns left into a road where a car from the right goes straight; the two paths merge and the car is first. It tests the gap that the ego accepts before it joins the traffic. |
| `merge_right_turn_obj_from_left.yaml` | `merge_conflict`, CRUISE `right_turn_with_obj_from_left_passing_straight` | The ego turns right and merges behind a car that comes from the left, with a TTC limit after the merge. It tests the following distance just after a turn, when the ego is often too close. |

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
CRUISE `approach_lat_crossing_traffic_area_from_right`. `behavior.direction: right_to_left` moves the pedestrian from the right of the ego (`d < 0`) to the left of the ego (`d > 0`).
Pedestrian crosses a two-lane road while the ego vehicle approaches. The pedestrian walks at 0.8-1.5 m/s.
```bash
cargo run --release -- -i examples/pedestrian_crossing.yaml -o output/
```

### pedestrian_crossing_from_left.yaml
CRUISE `approach_lat_crossing_traffic_area_from_left`. Same values as `pedestrian_crossing.yaml`. `behavior.direction: left_to_right` moves the pedestrian from the left of the ego (`d > 0`) to the right of the ego (`d < 0`).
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
Cut-in scenario using the bicycle model. The NPC is in lane 0, the right lane, and moves left into the lane of the ego. Demonstrates realistic vehicle dynamics with wheelbase, max steering angle, and steering rate configuration.
```bash
cargo run --release -- -i examples/bicycle_lane_change.yaml -o output/
```

### cut_in_right_bicycle.yaml
Cut-in from the right lane using the bicycle model on a 3-lane highway. The NPC is in lane 0 and the ego is in lane 1, as in `bicycle_lane_change.yaml`.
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
`scenario_type: pass`, the reverse of `head_on_collision.yaml`. The passer is an NPC on the backward lane. It passes its own slow lead and enters the lane of the ego. The ego is the `oncoming` actor, so `violate` applies to the pair of the overtaker and the ego. The first lane change is `left`, because a backward driver turns from lane 1 to lane 0 on its left. CRUISE: an oncoming object that enters the ego lane (`approach_oncoming`, `enter_oncoming_entering_ego_traffic_area`).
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
