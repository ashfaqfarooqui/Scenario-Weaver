# Coordinate Systems

← [Back to docs](./README.md)

Every actor in a scenario moves according to one of two motion models: a
**Cartesian** point mass or a **kinematic bicycle** model. The choice is
scenario-wide and is made with a single YAML field, `coordinate_system`. This
document explains what each model can and cannot express, how to configure them,
and the one place where the bicycle model trades exact dynamics for a linear
encoding the solver can decide.

Pedestrians are a special case that sits underneath both models. They are covered
in [Pedestrians](#pedestrians) below.

For where the encoders fit in the generation pipeline, see
[architecture.md](./architecture.md); for the full YAML field list, see
[yaml-reference.md](./yaml-reference.md).

---

## The path frame

The encoder does not work in world coordinates `(x, y)`. It works in the coordinates `(s, d)` of
a path in the lane graph (`src/road/mod.rs`). A path has a reference line.

- `s` is the distance along the reference line.
- `d` is the offset from the reference line, positive to the left. It is not the offset from the
  centre of the lane of the actor. A lane is a band of `d`, so an actor that changes lane
  stays on one path and its `d` stays continuous.
- `s_dot`, `d_dot`, `s_ddot` and `d_ddot` are the rates of change of `s` and `d`.

On the straight road, there are two paths, one for each direction of travel (see
[The two paths of the straight road](#the-two-paths-of-the-straight-road)). On `road_fwd`, the
reference line is the line `y = 0` in the `+x` direction. Thus
`s = x`, `d = y`, `s_dot = vx`, `d_dot = vy`, `s_ddot = ax` and `d_ddot = ay`. Lane `i` is the
band `d ∈ [i·w, (i+1)·w]`, where `w` is `lane_width`, and its centre is at
`d = i·w + w/2`.

The path of an actor gives its direction of travel. Thus `s_dot` is never negative, for each
actor on each path. Constraint code reads the values through `get_s`, `get_d`, `get_s_dot`,
`get_d_dot` and `get_lane_var`.

Each `State` in the output has a `frenet` block. It holds the path frame of the actor: `path`, `s`,
`d`, `s_dot`, `d_dot`, `s_ddot`, `d_ddot` and the world `heading`. The fields `position`,
`velocity` and `acceleration` stay in world coordinates. The two agree on `road_fwd`. On `road_bwd`
they differ in sign. See
[output-formats.md](./output-formats.md).

### The two paths of the straight road

The straight road has the paths `road_fwd` and `road_bwd`. The key `path:` of an actor chooses
one. Without the key, the direction of the start lane chooses it (`lane_directions` entry `+1` for
`road_fwd`, `-1` for `road_bwd`).

| Path | Reference line | Lane `i` | Map to the world |
|------|----------------|----------|------------------|
| `road_fwd` | `y = 0`, from `x = 0` in the `+x` direction | `d ∈ [i·w, (i+1)·w]` | `x = s`, `y = d` |
| `road_bwd` | `y = 0`, from `x = L` in the `-x` direction | `d ∈ [-(i+1)·w, -i·w]` | `x = L − s`, `y = −d` |

`L` is the length of the road. A pair of paths has a relation (`PairRelation`). A path with itself
is `Parallel` with offset 0. The two paths with each other are `Opposing`. A pair atom is valid on
`Opposing`, because the relation maps the frame of one path to the frame of the other:

| Quantity | Map from the frame `a` to the frame `b` |
|----------|-------------------------------------------|
| `s` | `s_b = L − s_a` |
| `s_dot` | `s_dot_b = −s_dot_a` |
| `d` | `d_b = −d_a` |

For this relation, the solver judges `Ahead(a, b)` in the frame of `road_fwd` for both orders of
the pair. It means that the world `x` of `a` is greater than the world `x` of `b`. Thus
`Ahead(a, b)` and `Ahead(b, a)` cannot both be true.

The acceleration band `acceleration` bounds `s_ddot`, the acceleration along the direction of
travel of the actor, in the frame of its path. It has the same meaning for each actor and for
both coordinate systems. Braking is negative.

### The path frame on a T-junction

The `t_junction` road (see [yaml-reference.md](./yaml-reference.md#t_junction)) has six paths:
`left_turn`, `right_turn`, `straight_nb`, `straight_sb`, `south_left` and `north_right`. Each actor
gives its path with the actor key `path:`. For example, an actor on `left_turn` and an actor on
`straight_sb` form a `crossing_conflict` pair.

- The reference line of a path is the centre of its lane, made of lines and arcs. Thus
  `d = 0` is the centre of the lane. The `left_turn` arc has the radius `1.5 * lane_width +
  corner` (see [yaml-reference.md](./yaml-reference.md#t_junction)).
- `s` and `d` are not `x` and `y`. The map from `(s, d)` to the world is the reference point at
  `s` plus `d` along the normal (`path_to_world` in `src/solver/coordinate_encoder.rs`). On an
  arc the velocity and the acceleration get the curvature terms.
- The heading in the `frenet` block is the heading of the path tangent at `s` plus the heading
  of the actor relative to that tangent.
- The two paths of a pair can cross or split. They then have no shared `s` frame. A pair atom
  (`DistanceGT`, `Ttcgt` and the others) is not valid on such a pair. `crossing_conflict` uses the
  atom `InLane` on a conflict zone and the PET, a count of whole time steps, in its place. Two
  paths that merge share a frame from the merge points on. `merge_conflict` uses the pair atoms
  there.
- On a curved segment the solver caps the speed along the path. The cap is
  `sqrt(a_lat / |κ|)` for the curvature `κ` of the segment, where `a_lat` is
  `rules.curve_lateral_acceleration` (3.0 m/s² by default). See
  [z3_constraints.md](./z3_constraints.md#13-curve-speed-cap).

Both models work on any path. The road does not select the model and does not restrict it.
The key `coordinate_system` chooses the model as on a straight road. An actor on a junction
path has the lane index 0, because the path has one lane across it.

---

## Left and right in the DSL

A side word in the DSL names a side of the direction of travel of the actor. It agrees with
OpenDRIVE. `d` and `y` are positive to the left. Lane 0 is the lane with the lowest `y`, so lane 0
is the right-most lane of `road_fwd`.

- `direction: left` in `lane_changes` moves the actor to the lane on its left (`+d` on its path).
- `direction: right` moves the actor to the lane on its right (`-d` on its path).
- On `road_fwd`, `left` raises the lane index. On `road_bwd`, `left` lowers it.

```mermaid
flowchart BT
    subgraph road["road_fwd: the direction of travel is +x"]
        L0["lane 0: y from 0 to w, the right lane"]
        L1["lane 1: y from w to 2w, the left lane"]
    end
    L0 -- "+y: left" --> L1
```

The arrow shows the direction of `+y`, which is the left of an actor that drives in the `+x`
direction on `road_fwd`.

---

## The two models at a glance

| | Cartesian (default) | Bicycle |
|---|---|---|
| Internal state per actor per step | `s`, `d`, `s_dot`, `d_dot`, `s_ddot`, `d_ddot`, `lane` | the Cartesian state **plus** a real heading `θ` and a steering angle `δ` |
| Motion model | 2D point mass, with longitudinal and lateral motion independent | kinematic bicycle, where lateral motion is driven by heading and heading by steering |
| Steering / turn radius | none: no steering angle, no curvature, no turn-radius limit | a real steering angle `δ`, a steering-rate limit, and a genuine minimum turn radius from wheelbase and maximum steering angle |
| Heading | not modeled; the actor is a point with a velocity vector | tracked explicitly as `θ` and coupled to lateral motion |
| Extra configuration | none | requires `bicycle_config` or per-actor `bicycle_params` |
| Solver cost | lower | higher, since the heading/steering coupling adds variables and a case split on speed |
| Exported trajectory fields | `x`, `y`, `vx`, `vy`, `ax`, `ay`, `lane`, and the `frenet` block | **the same** fields |

The final row is the important one. Both models export the identical set of
fields. The heading `θ` and steering angle `δ` are internal to the bicycle
encoder and are **not** part of the output; there is no heading column. Their
effect appears instead in the exported fields: a bicycle-model actor's `x`, `y`,
`vx`, and `vy` are the trajectory that a bounded heading and a limited steering
rate produce. The output format is documented in
[output-formats.md](./output-formats.md).

In practice, Cartesian can express *where* an actor is and *how fast* it moves in
each axis, but nothing about *how* a vehicle would have to steer to get there. A
Cartesian lane change is a lateral velocity that respects a lateral-speed cap; it
carries no notion of a turning circle. The bicycle model adds exactly that notion.
If a maneuver would require a passenger car to turn inside its own minimum radius,
the bicycle model rejects it and the Cartesian model does not.

---

## Choosing a model

Use **Cartesian** unless you have a specific reason not to. It is the default, it
needs no extra parameters, and it solves faster. For common scenarios such as
cut-ins, passes, following, and pedestrian crossings, a point mass with a
lateral-speed cap is an adequate model of where the vehicles are and how they
interact.

Use the **bicycle** model when the plausibility of the *maneuver itself* matters:
when you want steering realism, when a scenario hinges on whether a vehicle can
physically make a turn at a given speed, or when you are exercising a system under
test that is sensitive to turn-radius-feasible trajectories. The cost is real but
modest, a little extra YAML and more solver work, and in return the trajectories
are ones a real vehicle with the declared wheelbase and steering lock could drive.

The two models are close but not identical for the same YAML. Both route a lane
change through the same lateral-speed envelope, so neither one permits gross
motion the other forbids. The difference is that the bicycle model additionally
ties that lateral motion to a bounded heading and a limited steering rate, so its
lane changes are smoother and its turns respect a minimum radius.

---

## Selecting a model in YAML

The model is chosen once, at the top level of the scenario:

```yaml
coordinate_system: cartesian   # the default; may be omitted entirely
```

```yaml skip
coordinate_system: bicycle
```

Cartesian needs nothing more. The bicycle model needs vehicle geometry, supplied
in one of two ways.

**Scenario-level defaults** apply to every vehicle that does not override them:

```yaml
coordinate_system: bicycle

bicycle_config:
  default_wheelbase: 2.7            # meters, front-to-rear axle (typical sedan)
  default_max_steering_angle: 0.6   # radians (~34°)
  default_max_steering_rate: 0.5    # radians per second
```

**Per-actor parameters** override the defaults for a single vehicle:

```yaml skip
actors:
  - id: npc
    role: npc
    # ...
    bicycle_params:
      wheelbase: 2.9            # a larger vehicle
      max_steering_angle: 0.5   # less maneuverable
      max_steering_rate: 0.4    # slower steering
```

The wheelbase and the maximum steering angle together fix the **minimum turn
radius**, `R = wheelbase / tan(max_steering_angle)`. With the defaults above that
is `2.7 / tan(0.6) ≈ 3.95 m`, the tightest circle that vehicle is allowed to
turn, at any speed.

Validation is strict and symmetric. A bicycle scenario must supply geometry: if
`coordinate_system: bicycle` is set and an actor has neither a scenario-level
`bicycle_config` default nor its own `bicycle_params`, the parser reports an error
naming that actor. The reverse is rejected too. A `bicycle_config` or
`bicycle_params` block on a scenario that is not `bicycle` is an error, rather
than a silently ignored block. See [yaml-reference.md](./yaml-reference.md) for
the full field list and [authoring-scenarios.md](./authoring-scenarios.md) for
worked examples.

Working bicycle-model scenarios ship with the tool:

- `examples/bicycle_lane_change.yaml` is a highway cut-in driven by bicycle dynamics
- `examples/cut_in_right_bicycle.yaml` is the mirror-image cut-in on a three-lane road
- `examples/head_on_near_miss_bicycle.yaml` is a pass with oncoming traffic and steering realism

---

## The linearization and its error bounds

The bicycle model's heading and steering are real and load-bearing. The heading
drives lateral motion, the steering drives the heading, and the steering rate and
turn radius are enforced against them. Remove the heading and the turn-radius
guarantee goes with it. The model is accurate up to a single, small, documented
approximation of the dynamics, described below.

The exact kinematic bicycle model is nonlinear. Its lateral velocity is
`v · sin(θ)` and its turn rate is `(v / L) · tan(δ)`, each a product of a variable
speed with a trigonometric function of a variable angle. ScenarioWeaver generates
scenarios by handing the whole problem to a solver that works in **linear real
arithmetic**: it decides systems of linear constraints exactly, but it has no
decision procedure for the variable-times-variable products those two equations
contain. To keep the model inside that linear world, the encoder makes two
approximations, and only two.

**A small-angle approximation.** For small angles, `sin(θ) ≈ θ` and
`tan(δ) ≈ δ`, which removes the trigonometry. This holds only while the angles
stay small, so the encoder bounds the heading to `atan(rules.lateral_velocity_ratio)`, which is
about **8.5°** by default. At that bound the
approximation error on lateral velocity is at most about **0.37%**, and in a
typical highway lane change the steering angle is far smaller still, where the
error is smaller again. The bound is a genuine restriction: a scenario that needs
a sharper heading than 8.5° is outside this encoder's scope. Within the bound, the
heading is an accurate stand-in for the real thing.

**A constant reference speed.** Removing the trigonometry still leaves a speed
multiplying an angle, a variable times a variable. The encoder replaces the
variable speed in those two couplings with a **constant** reference speed, so that
a constant times a variable stays linear. It does this without pretending the
actor moves at one fixed speed. Each actor's reachable speed range is partitioned
into **buckets**. The key `rules.bicycle_speed_bucket_width` sets the width of a bucket (5 m/s by
default). The key `rules.bicycle_max_speed_buckets` sets the number of buckets for each actor
(at most eight by default). The solver can
place the actor in any bucket, one for each step.
It uses the midpoint of that bucket as the reference. The approximation error is
therefore at most half a bucket's worth of speed, and it is **exactly zero** for
any actor whose whole reachable speed span fits inside a single bucket.

The result is an accurate *kinematic* bicycle model, exact up to a small, bounded,
and documented approximation of the dynamics. The approximation is of the
*dynamics*, not of the exported trajectory's internal consistency: within a single
scenario the positions, velocities, and accelerations agree with each other,
because the lateral position is integrated from the same lateral velocity the
heading defines. The exported numbers are the solver's own, mutually consistent,
and drivable by a vehicle with the geometry you declared.

---

## Pedestrians

A pedestrian is **not** a third coordinate system. Pedestrians share one 2D
point-mass sub-model that both the Cartesian and bicycle encoders delegate to for
any actor with `role: pedestrian`. Whichever coordinate system a scenario
declares, its pedestrians move the same way.

The pedestrian model is deliberately simple. It has no heading, no steering, and
no lane-following: a pedestrian is a point that can move in any direction across
the road. It has no lane either, so its start is a kerb rather than a lane centre.
The pedestrian begins on the sidewalk it crosses *from* — the near kerb, on the
side opposite the one it is heading for — and the crossing carries it across the
road surface to settle on the far kerb; `behavior.direction` (`left_to_right` or
`right_to_left`) chooses which pair of kerbs those are. `left_to_right` moves the pedestrian
from the kerb on the left of the ego path (`d > road_width`) to the kerb on its right (`d < 0`).
The ego must be on `road_fwd`, because the keys name the sides as that ego sees them.

Because the road runs along the longitudinal axis, a crossing is lateral motion,
and it is the lateral velocity that the authored `initial_speed:` governs: the pedestrian
crosses at its walking speed, not drifting along the road. The speed is capped by
a walking mode, selected with `behavior.walking_mode`, walking by default or
running when set to `run`. A pedestrian may begin the scenario already in motion
across the road at that walking speed, rather than from a standstill at the kerb,
which lets you author a crossing that is already underway at the first time step.

The speed cap is enforced as an **octagon** rather than a disk. A true circular
speed limit is nonlinear and would take the problem out of linear real arithmetic;
a plain box would be too loose, letting a pedestrian move faster along a diagonal
than straight across. The octagon is the linear compromise that keeps the cap
close to circular in every direction, including the perpendicular-crossing
direction typical of a pedestrian scenario.

One implementation detail is useful to know, because it explains why the two
coordinate systems agree so closely: the Cartesian encoder reuses this same
point-mass integration for its **vehicles** as well. In the Cartesian world every
actor, vehicle or pedestrian, is a 2D point mass integrated by one shared step.
The bicycle encoder is the only one that adds heading and steering on top, and
does so only for vehicles.

---

## See also

- [architecture.md](./architecture.md) for where the encoders sit in the pipeline
- [yaml-reference.md](./yaml-reference.md) for every YAML field, including `coordinate_system`, `bicycle_config`, and `bicycle_params`
- [authoring-scenarios.md](./authoring-scenarios.md) for writing a scenario end to end
- [output-formats.md](./output-formats.md) for what the exported trajectory contains
