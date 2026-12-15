# Z3 Constraint Reference: Cartesian and Bicycle Encoders

> **Advanced / contributor reference.** This document walks through the Z3
> assertions each encoder emits, at the level of individual formulas and their
> arithmetic theory. It is written for someone about to modify
> `src/solver/encoders/*.rs` or debug a solver timeout, not for someone
> writing a scenario YAML. If you are authoring scenarios, start with
> [`architecture.md`](architecture.md) and [`coordinate-systems.md`](coordinate-systems.md)
> instead – this document assumes both as background and does not repeat
> their concept-level explanations. New scenario types are covered in
> [`creating-scenario-types.md`](creating-scenario-types.md).

Both encoders share one property that is easy to lose sight of while reading
formula-by-formula: every constraint in the standard pipeline is linear.
There is no non-linear arithmetic anywhere in a generated scenario's
encoding: not in the kinematics, not in the lane coupling, not in the TTC
proposition. That was not always true, and section 11 covers what changed and
why; sections 3-7 describe the encoding as it exists today.

---

## 1. Z3 Theory Primer

Z3 is an SMT (Satisfiability Modulo Theories) solver. It dispatches
constraints to specialized decision procedures depending on which *theory*
the constraints belong to:

| Theory | Full Name | What it covers | Solver used | Speed |
|--------|-----------|-----------------|-------------|-------|
| **QF_LRA** | Quantifier-Free Linear Real Arithmetic | Addition, subtraction, scalar multiplication, comparisons of Real variables | Simplex | Fast, polynomial time |
| **QF_LIA** | Quantifier-Free Linear Integer Arithmetic | Same as LRA but for Int variables | Branch-and-bound / Omega test | Fast |
| **QF_LIRA** | Mixed linear Int + Real | Linear combinations where an Int variable is coerced to Real (`to_real(n)`) and then only multiplied by constants | Combined Simplex + branch-and-bound | Fast, decidable |
| **QF_NRA** | Quantifier-Free Non-linear Real Arithmetic | Multiplication of two *symbolic* Real variables | NLSAT / CAD | Slow, can be exponential |
| **QF_NIRA** | Non-linear, with an Int variable in the same problem | Any of the above plus a genuinely non-linear term | No complete decision procedure; Z3 may answer `unknown` | N/A |

**Key rule:** `constant × symbolic_var` is linear, regardless of theory.
`symbolic_var × symbolic_var` is non-linear.

```
15.0 * theta[t]          -- linear  (15.0 is a constant rational)
min_ttc * rel_vel[t]     -- linear  (min_ttc is a YAML-supplied f64, fixed at encode time)
v[t] * theta[t]          -- non-linear  (both are free symbolic variables)
```

`QF_NIRA` is the trap this codebase is built to avoid. The lane index is a
symbolic `Int` in every scenario (there is no coordinate system without
lanes), so as soon as *any* constraint anywhere in the problem contains a
non-linear Real term, the combined problem is `QF_NIRA`, which has no
complete decision procedure – Z3 can and does answer `unknown` on it, and
`Optimize` has essentially no support for it at all. `QF_LIRA` alone (an Int
coerced to Real and then only scaled by a constant, as the Cartesian
encoder's lane-position coupling does) stays fully decidable. The distinction
the encoders care about at every step is therefore not "is this Real or
Int" but "does this term multiply two things Z3 doesn't already know the
value of."

Every technique in sections 3 and 4 (trapezoidal integration, the
lane-position bracket, the bicycle model's speed buckets) exists to keep
every asserted formula on the linear side of that line while still
expressing something that looks, and drives, like a real vehicle.

---

## 2. Encoding Pipeline

Both encoders use one call sequence: `encode_standard_pipeline` in
`src/solver/multi_solve.rs`. The single-scenario entry points in `src/lib.rs`
and the multi-scenario solves in `src/solver/multi_solve.rs` all call it, for
the SAT backend and for the optimizer backend:

```
Step 1  encoder.create_variables()
        -> allocate all Z3 variables for t = 0 .. horizon

Step 2  encoder.encode_initial_conditions()
        -> fix starting state at t = 0

Step 3  encoder.encode_kinematics()
        -> add motion equations linking each t to t+1
           [bicycle only: also calls encode_lane_coupling_with_lane_changes(),
            encode_bicycle_constraints(), and encode_heading_coupling() here]

Step 4  encoder.encode_velocity_constraints()
        -> see the per-encoder notes below; not a no-op for either encoder

Step 5  encoder.encode_acceleration_constraints()
        -> see the per-encoder notes below; not a no-op for either encoder

Step 6  encoder.encode_lane_velocity_constraints()
        -> integer lane bounds and single-lane-jump constraint

Step 7  encoder.encode_lateral_velocity_bounds()
        -> absolute |d_dot| cap, both encoders

Step 8  encoder.encode_ltl(formula)
        -> expand G / F / U operators over [0, horizon]

Step 9  encoder.encode_scenario_specific_constraints(model)
        -> delegates to the ScenarioModel's own add_z3_constraints()

Step 10 [multi-scenario mode: assert_strata() confines the scenario to its stratum cell;
        see src/solver/diversity.rs]

Step 11 [blocking clauses, one per prior scenario in multi-scenario mode; see section 6]

Step 12 [optimizer backend only: encoder.encode_objective(); see docs/optimizer.md]
```

Steps 4 and 5 look identical from the call site, since the `CoordinateEncoder`
trait requires both encoders to implement them, but they do different
amounts of work per implementor, and it is worth being explicit about that
rather than assuming symmetry:

- **`encode_velocity_constraints()`** is a no-op for `CartesianEncoder`.
  `encode_lane_velocity_constraints()` asserts the bound `s_dot ≥ 0` instead,
  and a declared `max_velocity` is enforced coordinate-system-agnostically as
  a `VelocityLT` LTL proposition. For `BicycleEncoder` this method asserts
  that same `max_velocity` ceiling directly on the speed variable, the
  encoder's only *unconditional* enforcement of it, since not every spec
  reaches a `VelocityLT` atom.
- **`encode_acceleration_constraints()`** is a no-op for `CartesianEncoder`,
  which asserts its acceleration band inline inside `encode_kinematics()`.
  For `BicycleEncoder` this is where the acceleration band is asserted;
  `encode_kinematics()` does not do it there. Neither encoder forces a
  constant acceleration across the whole horizon any more (see §3.3 and
  §4.7 for why that constraint was removed).

The bicycle encoder additionally calls lane coupling, bicycle-specific bounds
(steering, heading, speed sign), and the heading-to-lateral-velocity coupling
from *inside* `encode_kinematics()`, in that order, because each stage
depends on state the previous one pins down (phase classification first,
then the coupling that reads it).

The encoder works in the path frame `(s, d)` of the lane graph (`src/road/mod.rs`).
`s` is the distance along the reference line of the path of the actor. `d` is the offset
from that reference line. Constraint code reads these values through `get_s`, `get_d`,
`get_s_dot`, `get_d_dot` and `get_lane_var` (`EncoderAccessor`, `src/solver/encoder.rs`). On the
straight road, the reference line is `y = 0`. Thus `s = x` and `d = y`, and lane `i` is the
band `d ∈ [i·lw, (i+1)·lw]`. A pair atom reads the `s` of two actors on one frame. See
[`architecture.md`](architecture.md#the-lane-graph-and-the-pair-relations).

---

## 3. Cartesian Encoder

### 3.1 Variables (`create_variables()`)

Source: `src/solver/encoders/cartesian.rs`

Per actor, per time step `t ∈ [0, horizon]`:

```
s[a][t]   : Real   longitudinal position (m)
d[a][t]   : Real   lateral position (m)
s_dot[a][t]   : Real   velocity along the path (m/s), never negative for a vehicle
d_dot[a][t]   : Real   lateral velocity (m/s)
s_ddot[a][t]   : Real   longitudinal acceleration (m/s^2)
d_ddot[a][t]   : Real   lateral acceleration (m/s^2)
lane[a][t] : Int    discrete lane index
```

Seven variables per actor per time step (six Real, one Int) – unchanged in
shape from the original design, though every one of the six Real variables
now participates in an equation (see §3.3): none of them is free-floating.

The names above are the path names of the values. The Z3 symbols keep their old names, because
a symbol name is part of the solver input. The Cartesian encoder names a symbol
`<actor>_<suffix>_<t>` and the bicycle encoder names it `<actor>__<suffix>_<t>`. The suffix
maps as follows:

| Path name | Z3 suffix |
|-----------|-----------|
| `s` | `px` |
| `d` | `py` |
| `s_dot` | `vx` |
| `d_dot` | `vy` |
| `s_ddot` | `ax` |
| `d_ddot` | `ay` |

### 3.2 Initial Conditions (`encode_initial_conditions()`)

Source: `encode_actor_initial_state()`, `encoders::pedestrian::encode_pedestrian_initial_state()`

Vehicles and pedestrians take different initial-state paths, both called
from the same method:

| Variable | Vehicle | Pedestrian |
|----------|---------|------------|
| `lane[0]` | `lane[0] = lane_spec` (LIA) | `lane[0] = lane_spec` (LIA) |
| `s[0]` | fixed or ranged from `actor.position` (LRA) | same, from `actor.position` (LRA) |
| `s_dot[0]` | from `actor.initial_speed`, a magnitude along the path (LRA) | `= 0` (a crossing pedestrian has no along-road velocity) |
| `d_dot[0]` | `= 0` (not changing lanes at t=0) | the `actor.initial_speed` range, signed by `behavior.direction` and capped by the walk/run speed (LRA) |
| `s_ddot[0]` | fixed or ranged from `actor.acceleration` (LRA) | ranged from `actor.acceleration`, clamped to `±rules.pedestrian_acceleration` (1.0 m/s² by default) |
| `d_ddot[0]` | `= 0` | no initial-state constraint. The per-step bound still applies at `t=0`. The bound is the `actor.acceleration` range, clamped to `±rules.pedestrian_acceleration` (1.0 m/s² by default, `RulesSpec::pedestrian_acceleration`). Source: `pedestrian_accel_range` (`src/solver/encoders/pedestrian.rs`), used for `d_ddot` in `encode_pedestrian_bounds_step` |
| `d[0]` | via `encode_lane_position_coupling_at_time(0)`: `d[0] = to_real(lane[0])·lw + lw/2` (mixed LIA+LRA) | `road_width + rules.sidewalk_width/2` for a `left_to_right` crossing, `-rules.sidewalk_width/2` for `right_to_left`, a constant (LRA) |

For a pedestrian, `initial_speed` is the crossing speed. It goes on `d_dot`,
the lateral (crossing) axis, because a crossing is defined by predicates on
`d`. The sign comes from `behavior.direction`. Without the key, the pedestrian crosses as for `right_to_left`.
`s_dot[0]` is pinned to 0, so the authored speed does not become an
along-road drift.

The pedestrian path leaves `d_ddot[0]` without an initial-state constraint on
purpose. The per-step acceleration bound of §3.3 still limits it.

### 3.3 Kinematics (`encode_kinematics()`)

Source: `src/solver/encoders/cartesian.rs`, delegating per-step arithmetic to
`encoders::pedestrian::encode_pedestrian_kinematics_step()`

The Cartesian encoder treats every actor, vehicle or pedestrian alike, as a 2D
point mass, and both use the *same* integration step, asserted once per axis
per time step:

```
s_dot[t+1] = s_dot[t] + s_ddot[t]*dt                          LRA
d_dot[t+1] = d_dot[t] + d_ddot[t]*dt                           LRA
s[t+1] = s[t] + (s_dot[t] + s_dot[t+1]) * dt/2           LRA  (trapezoidal)
d[t+1] = d[t] + (d_dot[t] + d_dot[t+1]) * dt/2           LRA  (trapezoidal)
```

The trapezoidal form is algebraically identical to the exact
constant-acceleration update `s + v*dt + 0.5*a*dt²` given the velocity
update asserted alongside it, and it is the cheaper of the two for Z3
because it couples position only to the velocity chain rather than to both
velocity and acceleration directly. It also closes a null space the older
forward-Euler position update left open: with `d` unconstrained between
updates, a stationary vehicle could satisfy `d[t+1] = d[t]` by picking any
`d_dot[t+1] = -d_dot[t]`, which let Z3 sawtooth a parked vehicle's lateral velocity
between its bounds at zero cost. Chaining `d_dot` to a *bounded* `d_ddot` removes
that freedom.

`s_ddot`/`d_ddot` bounds are asserted alongside the integration step, in the same
loop, for every time step up to and including the horizon (not
`horizon - 1`) – the trapezoidal update reads `v[t+1]`, so `a[horizon]`
reaches into the encoding through the velocity chain and must not be left
free:

```
s_ddot_min ≤ s_ddot[t] ≤ s_ddot_max     LRA   (vehicles: actor.acceleration range)
d_ddot_min ≤ d_ddot[t] ≤ d_ddot_max     LRA   (max_lateral_acceleration, both signs)
```

There is no forced `s_ddot[t+1] = s_ddot[t]` constant-acceleration chain in either
encoder any more. It used to exist to prevent Z3 from oscillating
acceleration freely across the horizon; combined with a speed ceiling
computed from the wrong quantity, it instead made positive acceleration
mathematically unreachable for an entire scenario. The acceleration *range*
from the YAML spec is now the whole of the longitudinal envelope.

Pedestrians additionally get, at every step:

```
|s_dot| ≤ v_max_ped,  |d_dot| ≤ v_max_ped,  |s_dot|+|d_dot| ≤ sqrt(2)*v_max_ped      LRA (octagon)
-rules.sidewalk_width ≤ d ≤ road_width + rules.sidewalk_width              LRA
```

The speed octagon (four linear half-planes cutting the corners off the
`|s_dot| ≤ v, |d_dot| ≤ v` box) approximates the physically-correct speed disk
`s_dot² + d_dot² ≤ v²` without the product of two symbolic variables the disk
would require. A plain box would let a pedestrian move at `sqrt(2)*v` on the
diagonal; the octagon instead admits that at most on the exact 45° line and
keeps every other heading, including straight-across-the-road, within `v`.
`v_max_ped` is `rules.pedestrian_walk_speed` (2.0 m/s by default) or
`rules.pedestrian_run_speed` (5.0 m/s by default), selected from the `walking_mode`
behavior field. The lateral containment bound uses `rules.sidewalk_width` (2.0 m by default)
and is asserted unconditionally at every step, not only where an
`OnSidewalk` proposition happens to pin one instant – otherwise a pedestrian
is free to drift arbitrarily far past the sidewalk strip everywhere the LTL
formula doesn't literally say otherwise.

On top of the octagon, a crossing model holds at every step
(`encode_pedestrian_bounds_step()`):

```
s_dot[t] = 0                                                                  LRA
0 ≤ d_dot[t] ≤ initial_speed.max   (right_to_left)                            LRA
-initial_speed.max ≤ d_dot[t] ≤ 0  (left_to_right)                            LRA
```

`initial_speed.max` is capped by `v_max_ped`. For a pedestrian, the maximum
of `initial_speed` is thus also a per-step limit on the crossing speed.

Lane-position coupling for non-pedestrian actors is handled separately, in
two forms:

```
Stable step:      d[t] = to_real(lane[t])·lw + lw/2      Mixed LIA+LRA, equality
Transition step:  |d[t] - (lane[t]·lw + lw/2)| ≤ lw/2     Mixed LIA+LRA, bracket
```

During a lane change `d` is between two lane centers and cannot equal
either exactly, so the equality form cannot be asserted there – but `lane`
must still name whichever lane's strip physically contains `d`. The bracket
form says exactly that, and unlike a schedule that pins `lane` to the source
value for the whole window and flips it only at the last step, it lets `d`
and `lane` disagree for at most the width of one lane, never a whole
manoeuvre's worth of it.

### 3.4 Lane Change Transition (`encode_smooth_lane_transition()`)

Source: `src/solver/encoders/cartesian.rs`

During the lane change window `[start_step, end_step]`:

| Assertion | Formula | Type |
|-----------|---------|------|
| Source position (soft) | `d[start] ∈ [src_center - 0.5, src_center + 0.5]` m | LRA |
| Target position (soft) | `d[end] ∈ [tgt_center - 0.5, tgt_center + 0.5]` m | LRA |
| Lane bracket, every step in the window | `\|d[t] - lane[t]·lw - lw/2\| ≤ lw/2` | Mixed LIA+LRA |
| Velocity ratio | `\|d_dot[t]\| ≤ k · \|s_dot[t]\|`, `k = rules.lateral_velocity_ratio` (0.15 by default) | LRA |

The velocity ratio is bounded from `start_step - 1`, not `start_step`: `d`
is pinned to the source lane center for every `t < start_step`, so
`d[start_step] = d[start_step - 1] + d_dot[start_step - 1]*dt` makes
`d_dot[start_step - 1]` the first lateral velocity actually free to move – bounding the ratio only from `start_step` onward left that one step covered
by nothing tighter than the flat `|d_dot| ≤ 2.0` cap (§3.8), and Z3 has been
observed to use exactly that slack. `k = 0.15` corresponds to a heading of
`atan(0.15) ≈ 8.5°`. `s_dot` is never negative on a path, so the ratio reads as a
magnitude bound for every actor, also for an actor on `road_bwd`.

### 3.5–3.6 Velocity and Acceleration Constraint Methods

Both are no-ops for `CartesianEncoder` – see §2 for why, and where the
equivalent enforcement actually lives (`encode_lane_velocity_constraints()`
for `s_dot ≥ 0`, inline in `encode_kinematics()` for the acceleration band).

### 3.7 Lane and Velocity Constraints (`encode_lane_velocity_constraints()`)

Source: `src/solver/encoders/cartesian.rs`

For every non-pedestrian actor, all time steps:

| Assertion | Formula | Type |
|-----------|---------|------|
| Direction of travel | `s_dot[t] ≥ 0` on the path of the actor, for each actor (a backward actor is on `road_bwd`) | LRA |
| Lane lower bound | `lane[t] ≥ 0` | LIA |
| Lane upper bound | `lane[t] ≤ num_lanes - 1` | LIA |

Single-lane-jump, applied to every NPC and to the ego whenever it has a
declared lane change:

```
-1 ≤ lane[t+1] - lane[t] ≤ 1     LIA
```

An ego with no `lane_changes` declared is exempt from the jump constraint – it never needs it, since lane coupling already pins it to one lane for the
whole run.

**Speed limits (`encode_speed_limits()`, both encoders).** Source:
`src/solver/encoder.rs`. For each non-pedestrian actor that declares
`speed_limits`, and for every step `t = 0 .. horizon`, the encoder asserts

```
min  ≤  s_dot[t]  ≤  max     LRA
```

`s_dot` is the speed along the path, so the same bounds hold for an actor on
`road_fwd` and for an actor on `road_bwd`. Without `speed_limits`, `initial_speed` bounds the speed only
at `t = 0`. See [`speed_limits`](yaml-reference.md#speed_limits).

### 3.8 Lateral Velocity Bounds (`encode_lateral_velocity_bounds()`)

Applied to every NPC and to an ego with declared lane changes:

```
-m ≤ d_dot[t] ≤ m,  m = rules.max_lateral_speed (2.0 m/s by default)     LRA
```

The default of 2.0 m/s is a hand-picked ceiling: a 3.5 m lane change completed smoothly over
3 s needs roughly 1.17 m/s of average lateral speed, so 2.0 leaves headroom
for a non-uniform profile without being loose enough to make the ratio bound
in §3.4 the only thing doing work.

### 3.9 Cartesian Constraint Count – Order of Magnitude

The exact count depends on the number of actors, the horizon, and how many
steps fall inside a lane-change window, and it is not worth pinning to a
specific number that the next kinematics change will falsify. As orders of
magnitude, for `A` actors and `H` steps:

| Stage | Order | Type |
|-------|-------|------|
| Initial conditions | `O(A)` | LRA/LIA/Mixed |
| Kinematics (4 equations/actor/step) | `O(A·H)` | LRA |
| Lane coupling (one bracket or equality per actor per step) | `O(A·H)` | Mixed LIA+LRA |
| Lane and direction bounds | `O(A·H)` | LRA/LIA |
| Lateral velocity bounds | `O(A·H)` | LRA |
| Lane-change ratio (only inside transition windows) | `O(A·W)`, `W` = window width | LRA |
| LTL safety, `G` over `[0,H]` | `O(A²·H)` for pairwise propositions | LRA (see §5) |

For a typical two-actor, 50-step cut-in the total is on the order of a
thousand assertions, and there is no non-linear term among them – every row
above is LRA, LIA, or their linear mix. Z3 solves scenarios like this in
well under two seconds.

---

## 4. Bicycle Encoder (Hybrid LRA)

The bicycle encoder gives vehicles a heading and a steering angle, the
whole reason to pick this coordinate system over Cartesian, while keeping
every assertion linear. The mechanism for that has changed since this
document last described it: the current encoder does not treat `d_dot` as an
independent variable bounded by a fixed ratio to `v`. It derives `d_dot` from
the heading, `d_dot = v̄ · θ`, where `v̄` is a constant standing in for the
symbolic speed `v`. Getting from "the exact bicycle model is non-linear" to
"this coupling is a constant times a variable" is the load-bearing idea in
this section, so it is worth stating precisely before the per-method detail.

### 4.1 The exact model, and the two approximations that linearize it

The exact kinematic bicycle model is:

```
d_dot = v * sin(theta)            NRA (product of two symbolic variables)
dtheta/dt = (v / L) * tan(delta)      NRA (product of two symbolic variables)
```

With the `Int` lane variable present in every scenario, asserting either of
these as written puts the whole problem in `QF_NIRA` – no decision
procedure, and no `Optimize` support at all (§1). Two approximations buy
linearity back:

1. **Small angle.** `sin(θ) ≈ θ` and `tan(δ) ≈ δ`. The relative error on the
   first is `θ²/6`; the heading bound (§4.4) keeps `|θ| ≤ atan(0.15) ≈ 8.5°`,
   so the error is under 0.4% on `d_dot`. `δ` stays smaller still in practice: a highway lane change at 16 m/s uses `|δ| < 0.02` rad, where the tangent
   error is under 0.02%.
2. **Reference speed.** `v` in both products is replaced by the midpoint
   `v̄` of a *bucket* that `v[t]` is asserted to lie in, a constant fixed at
   encode time, not the symbolic `v[t]` itself. The relative error is then at
   most half a bucket width over `v̄`: under 8% at 16 m/s with the default
   5 m/s buckets (`rules.bicycle_speed_bucket_width`), and exactly zero when the actor's whole reachable speed
   range fits inside one bucket. A disjunction over finitely many buckets,
   each holding a linear constraint, is still QF_LRA: the disjunction
   itself costs nothing extra because the buckets are asserted as a guarded
   implication, not a Z3-chosen case split (§4.3.3 covers why that
   distinction was worth 10x on solve time).

Both approximations affect the *dynamics* the encoder assumes, not whether
the exported trajectory is internally consistent: `s`, `d`, `s_dot`, `d_dot`,
`s_ddot`, `d_ddot` remain mutually consistent to machine precision, because `d` is
integrated from the very `d_dot` the coupling defines, using exact rational
arithmetic throughout.

### 4.2 Variables (`create_variables()`)

Source: `src/solver/encoders/bicycle.rs`

Per actor, per time step:

```
s[a][t]    : Real   longitudinal position (m)
d[a][t]    : Real   lateral position (m)
theta[a][t] : Real   heading angle (rad), deviation from nominal direction
v[a][t]     : Real   scalar speed (m/s), always >= 0
delta[a][t] : Real   front-wheel steering angle (rad)
a[a][t]     : Real   longitudinal acceleration (m/s^2)
lane[a][t]  : Int    discrete lane index
d_dot[a][t]    : Real   lateral velocity (m/s), derived: d_dot = v-bar * theta
d_ddot[a][t]    : Real   lateral acceleration (m/s^2), chained to d_dot
```

Eight Real variables plus one Int, one more Real than the May-era design
(`d_ddot` is now a genuine variable rather than a hard-coded zero at extraction, see §4.9). There is no separate signed `s_dot`: the longitudinal velocity is the
speed `v` along the path, and it is never negative. The direction of travel is the
choice of the path (`road_fwd` or `road_bwd`), so the `s` update (§4.3.1) has one form for
each actor, and `get_s_dot()` returns `v`. A relative speed or a closing speed of a pair
reads the two `s_dot` values in one frame (`PairFrame`), see §5.

### 4.3 Kinematics – All Linear (`encode_kinematics()`)

Source: `src/solver/encoders/bicycle.rs`

#### 4.3.1 Motion Equations

For every non-pedestrian actor, `t ∈ [0, horizon)`:

```
s[t+1] = s[t] + (v[t] + v[t+1]) * dt/2     LRA (each actor, on its own path)
d_dot[t+1] = d_dot[t] + d_ddot[t]*dt                   LRA
d[t+1] = d[t] + (d_dot[t] + d_dot[t+1]) * dt/2   LRA
v[t+1]  = v[t]  + a[t]*dt                    LRA
```

Same trapezoidal form as the Cartesian encoder (§3.3) and the same
rationale: it is exact for piecewise-constant acceleration given the
velocity update beside it, and chaining `d_dot` to a bounded `d_ddot` closes the
same sawtooth null space a free `d_dot` would otherwise leave open.

Pedestrians in bicycle-coordinate scenarios go through the identical
point-mass helper the Cartesian encoder uses (`encoders::pedestrian`) – `speed_v` stands in for `s_dot`, `velocities_y` for `d_dot`. They have no heading
or steering and are excluded from every constraint in the rest of this
section.

#### 4.3.2 Phase-Specific Constraints

Every step is classified as **stable** (no lane change in progress) or
**lane-change** (inside a declared transition window), from the schedule
computed at encode time. For every non-pedestrian actor, all
`t ∈ [0, horizon]`:

```
Stable:  d_dot[t] = 0,  theta[t] = 0,  delta[t] = 0     LRA
```

No lateral motion, no heading deviation, no steering while driving straight.
Lane-change steps get the heading coupling instead (§4.3.3–4.3.4).

#### 4.3.3 Heading Rate Constraint

For steps where `t` or `t+1` falls in a lane change:

```
-R*dt ≤ theta[t+1] - theta[t] ≤ R*dt     LRA
```

`R = v_ceiling / R_min`, where `v_ceiling` is the actor's reachable speed
span's upper end (the initial speed range widened by the acceleration band
over the whole horizon, clipped to `max_velocity` when declared – not the
initial `speed.max()` alone, which would understate how fast a still-
accelerating vehicle can turn). When the actor sets `speed_limits`, the span
is also clipped to that range. §3.7 holds the speed in that range at every
step. `R_min = wheelbase / tan(delta_max)` is
the exact minimum turn radius. Both are Rust `f64` constants computed once
per actor before any Z3 term is built, so the bound stays linear.

#### 4.3.4 Heading Coupling (`encode_heading_coupling()`)

This is the constraint that actually ties `θ` and `δ` to the vehicle's
motion – the reason to have a bicycle model at all. For every step where the
heading is allowed to be non-zero (the lane-change windows identified in
§4.3.2) and for each reference-speed bucket `[lo, hi)` with midpoint `v̄`:

```
lo ≤ v[t] < hi   =>   d_dot[t] = v̄ * theta[t]                    LRA (guarded)
                 =>   theta[t+1] = theta[t] + (v̄/L) * delta[t] * dt   LRA (guarded)
```

Buckets are built by `speed_buckets()`: the actor's reachable speed span
(§4.3.3) is tiled into spans of width `rules.bicycle_speed_bucket_width` (5.0 m/s by default), capped
at `rules.bicycle_max_speed_buckets` (8 by default) buckets total (an actor with a wide acceleration
range gets wider buckets instead of more of them, trading fidelity for
solver time past that cap). The buckets are half-open and partition the
whole real line (the outermost two are left open at their far edges), so
exactly one guard holds at every step and the four-way antecedent above
never needs to be asserted as a disjunction. That distinction is between
**propagation** (Simplex derives the one bucket that already holds from the
asserted bounds on `v[t]`, a single deterministic pass) and **search** (Z3
must try candidate buckets, backtracking on failure, because nothing in the
formula picks one for it), and it is not academic: an earlier draft let Z3
choose the bucket via a free Bool selector per bucket per step, turning 36
lane-change steps into an `8^36` search that took 12.6 s on
`bicycle_lane_change.yaml`, against 1.2 s for the guarded (propagated) form
here.

One step is handled specially: the step immediately before a lane-change
window opens has `theta[t]` and `delta[t]` both pinned to zero by the stable
phase, so `theta[t+1] = theta[t]` holds trivially there for any reference
speed, and the encoder asserts it directly without touching the bucket
machinery. This is what forces every lane change to begin from zero heading.

At extraction time (§4.8), `reference_speed_at()` re-evaluates the same
guard predicates against the solved model to recover which bucket Z3
selected, so the exported `d_dot` is read back from the same rationals the
solver reasoned over rather than recomputed from a rounded `f64` speed – avoiding disagreement right at a bucket boundary.

### 4.4 Bicycle-Specific Constraints (`encode_bicycle_constraints()`)

Source: `src/solver/encoders/bicycle.rs`, called from inside
`encode_kinematics()`

For every non-pedestrian actor, all `t ∈ [0, horizon]`:

| Assertion | Formula | Type | Reason |
|-----------|---------|------|--------|
| Steering bound | `\|δ[t]\| ≤ δ_max`, `δ_max = atan(wheelbase / R_min)` | LRA | Written through the turn radius so `R_min` is a real quantity in the encoding, not a method with no caller; algebraically identical to `\|δ\| ≤ max_steering_angle` |
| Heading bound | `\|θ[t]\| ≤ atan(k)`, `k = rules.lateral_velocity_ratio`; `atan(0.15) ≈ 8.5°` by default | LRA | Matches the Cartesian encoder's `\|d_dot\| ≤ 0.15·\|s_dot\|` envelope exactly, rather than a separately-chosen angle |
| Speed non-negative | `v[t] ≥ 0` | LRA | `v` is a magnitude |

For `t ∈ [0, horizon)`:

```
-max_steering_rate*dt ≤ delta[t+1] - delta[t] ≤ max_steering_rate*dt     LRA
```

Default bicycle parameters (from `BicycleConfig`, used when an actor has no
per-actor `bicycle_params`): wheelbase 2.7 m, `max_steering_angle` 0.6 rad
(~34°), `max_steering_rate` 0.5 rad/s. The heading bound is derived from the
lateral-velocity ratio (`atan(0.15)`, ≈0.149 rad), not from
`max_steering_angle` directly – the two used to be different numbers
(±30°, `sin(π/6) = 0.5`) picked to match a lateral-velocity ratio the
bicycle encoder no longer uses; keeping one number shared between the two
coordinate systems means the same YAML now produces the same lateral speed
envelope under either.

### 4.5 Lane Coupling (`encode_lane_coupling_with_lane_changes()`)

Source: `src/solver/encoders/bicycle.rs`

Uses **concrete** lane indices computed from the YAML lane-change schedule
at encode time, never a symbolic `Int` inside an arithmetic expression – the
bicycle encoder's lane coupling is pure LRA/LIA with no mixed coercion at
all, unlike the Cartesian encoder's `to_real(lane)·lw`.

For a stable stretch at lane `L` (a Rust `usize`):

```
d[t] >= L * lw            LRA
d[t] <= (L+1) * lw         LRA
lane[t] = L                  LIA
```

During a transition window (`encode_smooth_lane_transition_bicycle()`):

```
d[start] in [src_center - 0.5, src_center + 0.5]     LRA (soft)
d[end]   in [tgt_center - 0.5, tgt_center + 0.5]      LRA (soft)
```

Rather than pinning `lane` to `source` for the whole window and `target`
only at the last step (which let `d` reach the target lane's center
seconds before `lane` acknowledged it), the encoder asserts a two-way case
split at every step of the window:

```
lane[t] = source OR lane[t] = target                                LIA
lane[t] = source  =>  |d[t] - source_center| <= lw/2                LRA
lane[t] = target  =>  |d[t] - target_center| <= lw/2                LRA
```

Because only two lanes are reachable in one window, this is expressed as a
disjunction over exactly those two rather than the general
`|d - lane·lw - lw/2| <= lw/2` bracket the Cartesian encoder uses (which
needs a symbolic `lane` and the mixed coercion that comes with it); it is
strictly stronger, since it also rules out a third lane index the schedule
never intended. Alongside it:

```
|d_dot[t]| <= k * v[t],  k = rules.lateral_velocity_ratio (0.15 by default)     LRA
0 <= d[t] <= num_lanes * lw       LRA (road bounds)
```

`k` is the same `LATERAL_VELOCITY_RATIO` constant the heading bound in §4.4
derives from – one number shared with the Cartesian encoder, not two
independently chosen ones.

### 4.6–4.7 Velocity and Acceleration Constraint Methods

`encode_velocity_constraints()` asserts `v[t] ≤ max_velocity` for every
non-pedestrian actor at every step, when `spec.max_velocity` is declared (see §2 for why this is the one place that bound is unconditionally
enforced). `encode_acceleration_constraints()` asserts the acceleration range
bound (`a_min ≤ a[t] ≤ a_max`) for every actor at every step and nothing
else: there is no forced `a[t+1] = a[t]` here either (§3.3 explains the
Cartesian-side removal; the bicycle-side removal fixed the same defect,
combined with a speed ceiling read from the wrong field, which made positive
acceleration unreachable for the whole run regardless of the declared
range).

### 4.8 Lane and Velocity Constraints (`encode_lane_velocity_constraints()`)

Lane bounds (`0 ≤ lane[t] ≤ num_lanes - 1`, LIA) apply to every actor.
Single-lane-jump (`-1 ≤ lane[t+1] - lane[t] ≤ 1`, LIA) applies to every
non-pedestrian actor **including ego** – unlike the Cartesian encoder, which
exempts an ego with no declared lane changes. `v ≥ 0` is asserted in
§4.4. The direction of travel is the path of the actor, so the `s` update of §4.3.1 has no
sign choice.

### 4.9 Lateral Velocity Bounds (`encode_lateral_velocity_bounds()`)

The absolute cap here is the same `|d_dot| ≤ rules.max_lateral_speed` (2.0 m/s by default) that the Cartesian encoder
applies (§3.8), for the same reason. It is a genuine *second* bound, tighter
in practice than the heading-derived one at low speed and looser at high
speed: the heading coupling already limits `d_dot` to `0.1489 * v̄` through
`|θ| ≤ atan(0.15)`, so the two together give `d_dot` the smaller of a
speed-proportional bound and a flat 2.0 m/s ceiling. Both bounds are real
and both are asserted here: this method used to be an empty body, with a
comment attributing the bound to the heading constraints alone, from before
the heading was wired to `d_dot` at all (§4.3.4) and so could not have bounded
anything.

### 4.10 Bicycle Constraint Count – Order of Magnitude

As with the Cartesian encoder (§3.9), pinning an exact total invites drift.
The structural difference from Cartesian worth keeping in mind:

- Kinematics, phase pinning, and bicycle-specific bounds are `O(A·H)`, same
  as Cartesian's equivalent stages.
- Heading coupling is `O(A·W·N)`, where `W` is the total number of steps
  across all of an actor's lane-change windows (zero contribution outside
  them: no buckets, no guards) and `N` is that actor's bucket count
  (`≤ rules.bicycle_max_speed_buckets`, 8 by default). A scenario with short or no lane changes pays
  almost nothing here; one with wide speed ranges and long transitions pays
  proportionally more.
- Every term in every stage remains linear. There is no NRA contribution
  from the bicycle model itself, at any horizon or bucket count: the whole
  point of §4.1's two approximations.

In practice, scenarios of the size this project's example corpus uses (tens
of steps, one or two lane changes, two to four actors) solve in well under a
second; see §10 for what actually drives solve time now that neither
encoder contributes non-linear terms.

---

## 5. LTL Expansion (shared by both encoders)

Source: `src/ltl/encode.rs` (`encode_ltl_bounded()`, `encode_proposition()`)

### 5.1 Temporal Operators

```
G(phi)  [Always]     ->  phi[0] AND phi[1] AND ... AND phi[horizon]
F(phi)  [Eventually] ->  phi[0] OR  phi[1] OR  ... OR  phi[horizon]
phi U psi [Until]    ->  psi[t] OR (phi[t] AND (phi U psi at t+1))     (recursive)
```

`G` is the most common – it is how `enforce` mode works, and it produces
`horizon + 1` copies of whatever proposition it wraps.

### 5.2 Proposition Catalog

Source: `src/ltl/formula.rs` (the `Proposition` enum), `src/ltl/encode.rs`
(`encode_proposition()`)

| Proposition | Formula | Type |
|-------------|---------|------|
| `InLane(a, L)` | `lane[a][t] = L` | LIA |
| `Ahead(a1, a2)` | `s[a1][t] > s[a2][t]` in one frame of the pair (see below) | LRA |
| `DistanceGT(a1,a2,dist)` | `same_lane ⟹ \|s1-s2\| ≥ dist` | LRA |
| `TTCGT(a1,a2,ttc)` | guarded TTC bound, `ttc` a YAML constant | LRA |
| `Approaching(follower,leader)` | `s_lead > s_follow ∧ (s_dot_follow - s_dot_lead) > ε` | LRA |
| `OnSidewalk(a, side)` | `d` inside the sidewalk strip on the named side | LRA |
| `CrossingRoad(a)` | `0 ≤ d[a][t] ≤ road_width` | LRA |
| `RectangularDistanceGT(a1,a2,tx,ty)` | `\|Δs\| ≥ tx ∨ \|Δd\| ≥ ty`; the pedestrian `min_distance` box, and `min_lateral_distance` for every pair with `tx = W` (see `docs/yaml-reference.md`) | LRA |
| `PedestrianTTCGT(ego,ped,ttc)` | guarded TTC bound for perpendicular crossing | LRA |
| `PedestrianTTCGuard(ego,ped)` | the antecedent of `PedestrianTTCGT`, named standalone | LRA |
| `VelocityGT(a,v)` / `VelocityLT(a,v)` | `\|s_dot[a][t]\| ≥ v` / `≤ v` | LRA |
| `RelativeVelocityGT(a1,a2,v)` | `\|s_dot1-s_dot2\| > v` | LRA |

**Every proposition in the current catalog is linear.** This is a change
from the encoding this document previously described: `TTCGT` and
`PedestrianTTCGT` look like they multiply two symbolic quantities
(`ttc * relative_velocity`), but `ttc` is a scalar the scenario spec fixes
before encoding starts: it becomes a Z3 rational constant the moment
`encode_ttc_constraint()` builds `real_from_f64(min_ttc)`, not a free
variable. `min_ttc_val * rel_vel` is therefore constant × variable, exactly
like every other bound in this document. Four propositions this document
used to list (`Distance2DGT`, `ManhattanDistanceGT`, `OnLeftOf`, `OnRightOf`)
have since been removed from the enum entirely, since they were never emitted by
any scenario type, so they cost real-arithmetic decisions in the compiler
and reviewer attention for zero encoding effect.

`Approaching` and `PedestrianTTCGuard` exist because a guarded implication
like `G(TTCGT(...))` is satisfied vacuously by two actors that never
converge – an `enforce`d `min_ttc` then constrains nothing at all unless
something else forces the guard true somewhere. Each scenario type that
relies on a TTC bound also asserts `G(condition ⟹ Guard(...))` with a
condition the scenario already forces true (e.g., a lane match, or
`F(CrossingRoad(pedestrian))`), so the TTC bound cannot be satisfied by
never triggering it.

`Ahead(a1, a2)` compares the `s` of the two actors in one frame (`PairFrame::s`). For two
actors on one path, or on two paths in one direction (`Parallel`, `Merge`), the actors travel
in one direction, and the atom is `s1 > s2`. For a pair with the relation `Opposing` (one
actor on `road_fwd` and one on `road_bwd`), the atom is judged in the frame of `road_fwd` for
both orders of the pair: `Ahead(a1, a2)` means that the world `x` of `a1` is greater than the
world `x` of `a2`. The frame of `a1` alone would make `Ahead(a,b)` and `Ahead(b,a)` the same
constraint, and both would hold at once. This choice keeps the antisymmetry that `pass`
depends on.

### 5.3 Constraint Modes

A mode applies to a YAML field, not to one atom. `push_constraint()`
(`src/scenarios/mod.rs`) gets all the atoms of one field: one atom for each
actor, or one atom for each actor pair. For each atom, `safeᵢ` is the safe
formula and `breachᵢ` is its negation.

```
enforce (default)   G(safe₁), G(safe₂), …            -- every atom holds at every step
violate             F(breach₁ ∨ breach₂ ∨ …)          -- one breach at one step
ignore              (nothing asserted)
```

- `Enforce` adds one `G(safeᵢ)` for each atom.
- `Violate` adds one `F` over the disjunction of the breaches. One actor or
  one pair that breaks the bound at one step is enough.
- `Ignore` adds nothing.
- If the field has no atoms, no mode adds a formula. An example is a pair
  field on a spec with one actor.

The polarity (`AtomPolarity`) tells which formula is safe. For a `Positive`
atom, the atom is `safeᵢ`. For a `Negated` atom, the negation of the atom
is `safeᵢ`. Most fields are `Positive`: `min_velocity` uses `VelocityGT`,
and the speed above the floor is the safe condition. `max_relative_velocity`
is `Negated`. Its atom `RelativeVelocityGT` names the unsafe condition, so
`violate` asserts the atom itself at one step.

---

## 6. Multi-Scenario Blocking Clauses

Source: `src/solver/multi_solve.rs` (`create_blocking_clause()`)

If `num_scenarios > 1`, each solve gets one blocking clause for each prior
scenario of the batch. The clause blocks a near duplicate of the prior
scenario, not only an exact copy. The clause looks at every actor, the ego
included, at `t = 0`. The tolerance is 0.5 m on the position and 0.2 m/s on
the velocity. For every actor:

```
s_close = |s[a][0] - prev_s[a][0]| <= 0.5     LRA
s_dot_close = |s_dot[a][0] - prev_s_dot[a][0]| <= 0.2     LRA
```

For a pedestrian, the lateral pair is checked too:

```
d_close = |d[a][0] - prev_d[a][0]| <= 0.5     LRA
d_dot_close = |d_dot[a][0] - prev_d_dot[a][0]| <= 0.2     LRA
```

A pedestrian is close to the prior scenario only if all four of `s_close`,
`s_dot_close`, `d_close` and `d_dot_close` hold. A vehicle, the ego included, uses
only `s_close` and `s_dot_close`. The blocking clause is the disjunction of
`NOT(all axes close)` over every actor. Thus at least one actor must move out
of its tolerance box. The clause is LRA and adds a small number of assertions
for each prior scenario.

The blocking clause does not spread the batch. It only stops a near repeat.
The stratified sampling in `src/solver/diversity.rs` spreads the batch over
the declared ranges of the initial conditions.

---

## 7. TTC and Distance Constraints (Y-Proximity Encoding)

Source: `src/solver/measures.rs` (`encode_ttc_constraint()`,
`encode_approaching()`, `gap_at_least()`), `src/solver/encoder.rs` (`pair_frame()`,
`same_lane_guard()`), `src/solver/encoder_utils.rs` (`encode_same_lane_constraint()`)

TTC and longitudinal-distance propositions gate on a shared "same lane"
predicate rather than a bare discrete lane match:

```
same_lane = (lane[a1][t] = lane[a2][t])                    LIA
            OR (|d[a1][t] - d[a2][t]| < lane_width)       LRA
```

`same_lane_guard()` joins this test with the static pair relation. If the two paths of the
pair have no shared frame, the guard is `false`. See
[`architecture.md`](architecture.md#the-lane-graph-and-the-pair-relations). On the straight road
a pair on one path is `Parallel` with offset 0, and the guard is the test above. A pair on
the two paths is `Opposing`: the guard maps the frame of one path to the other with
`s_b = L − s_a` and `d_b = −d_a`.

The lateral-proximity disjunct matters specifically during a lane-change
transition: `lane` is derived from `d` (§3.3, §4.5) and can lag `d` by up
to one lane width inside a transition window, so a discrete-only match would
let two vehicles pass within a lane width of each other, mid-manoeuvre,
without either safety proposition ever engaging. The same predicate backs
`DistanceGT`, `TTCGT`, and the optimizer's `directed_conflict()` – one
definition, not three that could silently diverge.

```
TTC constraint (both directions of "who's ahead"):
  same_lane AND actor1_ahead AND actor2_faster
    => (s1 - s2) >= min_ttc * (s_dot2 - s_dot1)      LRA (min_ttc is a constant)
  same_lane AND actor2_ahead AND actor1_faster
    => (s2 - s1) >= min_ttc * (s_dot1 - s_dot2)      LRA

Distance constraint:
  same_lane => (s1 - s2 >= min_dist) OR (s2 - s1 >= min_dist)     LRA
```

`Approaching(follower, leader)` (§5.2) is deliberately lane-free: it is used
as the *antecedent* of a guarded implication, and hoisting the (disjunctive)
lane test into the hypothesis rather than the consequent turned a measured
103-second solve into 14 seconds on a `cut_in_left.yaml` corpus – a disjunction Z3
must satisfy inside a consequent is search, the same disjunction as a
hypothesis is propagation.

---

## 8. Trajectory Extraction

Source: `extract_actor_trajectory()` in both `cartesian.rs` and
`bicycle.rs`

The Cartesian encoder's extraction is the identity map. It reads `s`, `d`, `s_dot`, `d_dot`,
`s_ddot`, `d_ddot` and `lane` straight out of the solved model. It also reads the path frame
of each state (`State.frenet`) through `get_s`, `get_d`, `get_s_dot` and `get_d_dot`. On the
straight road, `x = s`, `y = d`, `vx = s_dot` and `vy = d_dot`.

The bicycle encoder's extraction reconstructs the Cartesian output fields
from the bicycle state:

| Output field | Source |
|---------------|--------|
| `position.x`, `position.y` | `s[t]`, `d[t]`, read directly |
| `velocity.vx` | `v[t]` along the path, mapped to the world by `path_to_world`: `vx = v[t]` on `road_fwd` and `vx = −v[t]` on `road_bwd` |
| `velocity.vy` | `v̄ * theta[t]`, where `v̄` is the reference speed `reference_speed_at()` recovers for that step (§4.3.4); falls back to the raw `v[t]` where the heading is pinned to zero and no bucket was asserted, which gives the same answer either way since `theta = 0` there |
| `acceleration.ax` | `a[t]` along the path, mapped to the world by `path_to_world`. The band `acceleration` bounds `a[t]` itself, so braking is negative for each vehicle |
| `acceleration.ay` | `d_ddot[t]`, read directly, a real solver variable and not a hard-coded zero |
| `theta[t]` | extracted internally, not part of the exported `State` |

`s_dot ≈ v` (not `v * cos(theta)`) is a small-angle choice made to match the
`s` integration in §4.3.1, which itself uses `v`, not `v * cos(theta)`; at
`|θ| ≤ atan(0.15)` the omitted `cos(θ)` factor is within 1.1% of 1, and
using it in extraction without also using it in the kinematics would put the
exported velocity out of step with the exported position.

---

## 9. Cartesian vs Bicycle – Side by Side

| Property | Cartesian | Bicycle (Hybrid LRA) |
|----------|-----------|-----------------------|
| Variables per actor per step | 7 (6 Real + 1 Int) | 8 Real + 1 Int |
| Non-linear terms, anywhere | 0 | 0 |
| Lane coupling | `to_real(lane) * lw` (mixed LIA+LRA) | Concrete `L * lw` (pure LRA/LIA, no coercion) |
| Lateral velocity | Independent `d_dot`, ratio-bounded by `s_dot` | Derived: `d_dot = v̄ * θ`, plus the same ratio and a flat cap |
| Heading tracking | None (implicit, via the `d_dot`/`s_dot` ratio) | Explicit `θ`, `δ` variables, driving `d_dot` |
| Steering constraints | None | Angle and rate limits, both linear |
| Acceleration profile | Range bound only, no forced constant-`a` | Same |
| Direction encoding | `s_dot ≥ 0` on the path of the actor | `v ≥ 0` on the path of the actor |
| Phase-specific pinning | Implicit (lane coupling holds `d`/`d_dot` still) | Explicit: `d_dot = θ = δ = 0` outside lane changes |

---

## 10. Performance Guide

With no non-linear term anywhere in the standard pipeline, "avoid NRA" is no
longer the operative piece of advice it once was. What now drives solve time:

| Factor | Effect |
|--------|--------|
| Number of actor pairs | Pairwise safety propositions are `O(A²)` per time step |
| Horizon length | Every stage in §3.9/§4.10 is at least linear in `H` |
| Lane-change window width and bucket count (bicycle only) | Heading coupling cost is `O(A·W·N)` – long transitions on wide-speed-range actors cost more, not more than that |
| Guarded vs. Z3-chosen disjunctions | A hypothesis-side disjunction is propagation; the same disjunction in a consequent, or as a free Bool selector, is search (§4.3.4, §7) |
| `min_ttc: ignore` / `min_distance: ignore` | Removes those propositions' `O(A²·H)` contribution outright |

### UNSAT diagnostics

If Z3 returns UNSAT, common causes remain kinematic rather than theoretic:

1. **Lane change too short.** With a `0.15` lateral ratio and a `2.0` m/s
   absolute cap, the achievable lateral speed at low `v` is `0.15*v`; a 3.5 m
   lane change then needs at least `3.5 / (0.15*v)` seconds – at 15 m/s,
   about 1.6 s, not the sub-second figure the old, more permissive ratio
   would have implied.
2. **Conflicting safety constraints.** A tight `min_ttc`/`min_distance` can
   conflict with a lane-change schedule that necessarily brings two actors
   laterally close for a window.
3. **A speed range too narrow given the acceleration band and horizon**, so
   no trajectory satisfies both the range and the kinematics.

---

## 11. Historical Note: Two Rounds of Linearization

The bicycle encoder has gone through two designs, not one, and it is worth
naming both so a change to the current one isn't mistaken for reintroducing
the first.

**Round 1 – the exact model.** The original encoder asserted `d_dot = v*θ` and
`θ[t+1] = θ[t] + (v*δ/L)*dt` directly, both products of two symbolic
variables. With the lane `Int` in every problem this was `QF_NIRA`, which
has no decision procedure; Z3 could not reliably solve even ten-step
scenarios.

**Round 2: an independent lateral velocity.** The fix at the time made `d_dot` an
independent variable bounded by a fixed ratio to `v` (`|d_dot| ≤ k*v`, `k =
0.5`), used a linear rate bound for `θ`, and pinned `θ = δ = 0` outside lane
changes. This eliminated the non-linear terms, but `θ` and `δ` were now
related to the vehicle's actual lateral motion by nothing at all: deleting
every `θ`/`δ` constraint would not have changed a single exported number,
and the `k = 0.5` ratio (a ±30° heading) admitted lateral speeds, 8 m/s at
16 m/s forward speed, that the Cartesian encoder would never have allowed on the
same YAML.

**Round 3: the current design (§4).** The reference-speed-bucket coupling
in §4.3.4 makes `θ` and `δ` load-bearing: `d_dot` is now *derived* from `θ`
rather than bounded independently of it, and `k` was brought down to `0.15`
to match the Cartesian encoder exactly. The linearization technique that
makes this possible, a disjunction of guarded linear constraints, one per
speed bucket, standing in for one non-linear one, is the piece this
document did not previously describe, because it did not exist yet.

---

## 12. Model constants

Some values belong to the method of the solver, not to a scenario. The rule is: a value that
changes which scenario comes out is a YAML key with a visible default. Any other value is a
constant in code. This section lists each constant that stays in code.

Three constants of the method are YAML keys of the `rules` block. They keep their old values as
defaults: `rules.ttc_levels` (the TTC ladder), `rules.bicycle_speed_bucket_width` and
`rules.bicycle_max_speed_buckets`. See [`RulesSpec`](yaml-reference.md#rulesspec).

| Constant | File | Value | Reason |
|---|---|---|---|
| `METRIC_TOL` | `src/solver/encoder.rs` | `1e-6` | Z3 returns exact rationals, and the validator reads them as `f64`. A division can lose about `1e-15`. The tolerance stops the validator from reporting a breach of a bound that the solver proved. It is a rounding allowance, not a modelling allowance. |
| `LANE_OVERLAP_EPS` | `src/solver/encoder_utils.rs` | `1e-6` m | The `f64` side of the same-lane test uses it. A threshold that is shifted by it would change each constant that Z3 sees. This changes the model of nearly every example. |
| `TTC_CLOSING_SPEED_EPSILON` | `src/solver/encoder.rs` | `0.01` m/s | A pair with a closing speed below it is not approaching. The solver and the validator use it, so both measure TTC on the same states. |
| `MAX_DECIMAL_DIGITS` | `src/solver/encoder_utils.rs` | `12` | A constant for Z3 has at most 12 digits after the point. A longer decimal makes the rational larger without a gain in accuracy. |

A value moves from this table to a YAML key when it changes which scenario comes out.

---

## 13. Curve speed cap

Source: `encode_curve_speed_cap()` in `src/solver/encoder_utils.rs`. The Cartesian encoder
and the bicycle encoder assert it for each actor.

A vehicle on a curve has the lateral acceleration `κ·v²`. Here `κ` is the curvature of the
path and `v` is the speed. The rule `κ·v² ≤ a_lat_max` is not linear in `v`. But `κ` is a
constant on each segment of the reference line of a path. Thus the rule on one segment is
the linear bound `v ≤ c` with the constant `c = sqrt(a_lat_max / |κ|)`.

For each actor, each segment `[lo, hi]` with `κ ≠ 0`, and each step pair `(t, t+1)`, the
helper gives one rule:

```text
((s[t] ≤ hi ∨ s[t+1] ≤ hi) ∧ (s[t] ≥ lo ∨ s[t+1] ≥ lo)) → (s_dot[t] ≤ c ∧ s_dot[t+1] ≤ c)
```

The condition is true when the interval from `s[t]` to `s[t+1]` touches the segment. An actor
can enter the segment, or cross all of the segment, between two steps. A rule at the steps only
does not see these two cases. In one step the speed changes linearly, so the two speeds of the
pair bound the speed on the segment. With one step only, the pair is `(0, 0)`.

The rule is conservative. The speed at step `t` must be at most `c` also when the actor gets to
the segment at the end of the step.

`lo`, `hi` and `c` are rational constants (`real_from_f64`), so the rule stays in QF_LRA.
`a_lat_max` is the YAML key `rules.curve_lateral_acceleration`. The default is 3.0 m/s². This
is the highest value that UN Regulation No. 79, paragraph 5.6.2.1.3 (b), permits for the
lane-keeping function of a car. The segments come from `Path::curvature_profile()` in
`src/road/mod.rs`.

The cap reads `s_dot`, the speed along the reference line. On a junction path the reference
line is the lane centre, so `s_dot` is the speed of the vehicle when `d = 0`.

A line has `κ = 0` and gives no rule. The straight road has one line, so it gets no new
assertion, and its scenarios do not change.

---

## 14. Post-encroachment time (PET)

Source: `src/scenarios/crossing_conflict.rs` and `src/scenarios/merge_conflict.rs` (the formulas) and `pet_steps()` in
`src/solver/measures.rs` (the measure).

Two actors on paths with the relation `Crossing` have one conflict zone each. On a pair with the
relation `Merge`, the zone is the overlap before the merge point. Let `B` be "the actor `behavior.second`
is in its zone" and `A` be "the actor `behavior.first` is in its zone". Each is the atom `InLane` with a zone name:
`lo ≤ s[t] ≤ hi`, ends included (LRA).

The PET is a whole number of steps. Let `last_A` be the last step of the first actor in its zone.
Let `first_B` be the first step of the second actor in its zone. Then the PET is `first_B - last_A - 1`
steps.

A negative value means that the two actors are in their zones at the same step.

`crossing_conflict` and `merge_conflict` write the PET bounds with the present atoms and `X`. They use no new
proposition. `A ∧ X ¬A` is true at the step `last_A`.

| Bound | Formula | Nested `X` |
|---|---|---|
| PET of `k` steps or more (`pet.min`) | `G ((A ∧ X ¬A) → X(¬B ∧ X(¬B ∧ …)))` | `k` |
| PET of `m` steps or less (`pet.max`) | `G ((A ∧ X ¬A) → X(B ∨ X(B ∨ …)))` | `m + 1` |

`k` is `ceil(min / time_step)` and `m` is `floor(max / time_step)`. A tolerance of
`1e-9` steps stops a quotient such as `1.1 / 0.1 = 11.000000000000002` from rounding up to 12
(`PetSpec::min_steps` in `src/dsl/types.rs`). Each formula expands to a finite boolean formula
over linear atoms, thus the encoding stays in QF_LRA. The minimum formula is a safety formula,
and `constraint_modes.pet` sets its mode. The maximum formula is in the behaviour formula and
has no mode.

Two `F` formulas, `F A` and `F B`, make both actors reach their zones. Without them, an actor
that stops before its zone makes each `G` formula true with no conflict.

The optimizer target `minimize: pet` and the validator use the measure `pet_steps()`. For each
actor, the first and the last step in the zone are `ite` chains over constant step numbers, thus
the term is linear. The measure is valid only under a guard: each actor is in its zone at one
step or more. The `f64` form `pet_steps_f64()` gives the same value to the validator. The value
is `max(first_b - last_a - 1, first_a - last_b - 1)`. See
[optimizer.md](optimizer.md#the-pet-target).
