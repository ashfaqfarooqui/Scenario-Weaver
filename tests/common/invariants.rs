//! Physical and semantic invariants that every generated scenario must satisfy.
//!
//! Before this module the suite asserted that generation *returned* something.
//! `tests/pedestrian_physics_test.rs` was the only file that looked at the
//! numbers, and only for pedestrians, in one scenario type, at a `1e-1`
//! tolerance against `dt = 0.5` — roughly ten percent of slack, enough to hide
//! a sign error on a small `vy`.
//!
//! # Tolerance
//!
//! [`TOL`] is `1e-6`. Z3 works in exact rationals and extraction is
//! deterministic (verified: byte-identical output across repeated runs, no RNG,
//! default `Config::new()`), so the only error between an asserted constraint
//! and an extracted `f64` is the rational-to-double rounding. There is no
//! physical source of slack, and a tolerance wide enough to absorb a modelling
//! error is a tolerance that hides one. **Never widen this to make something
//! pass** — if a check fails, either the invariant is wrong or the code is, and
//! the failing case belongs behind `#[ignore = "<reason>"]` until the owning issue
//! lands.
//!
//! # Envelope bounds come from the spec
//!
//! Every bound checked here is read off the [`ScenarioSpec`] (or, for
//! pedestrians, off the `PEDESTRIAN_*` constants the encoder itself uses).
//! Nothing is transcribed as a literal. The old
//! `pedestrian_physics_test::test_pedestrian_crossing_acceleration_bounds`
//! hardcoded `1.0` for the acceleration bound while correctly importing
//! `PEDESTRIAN_WALK_MAX_SPEED` for the speed bound; a hardcoded bound stops
//! testing the code the moment the code changes.
//!
//! # Constraint modes
//!
//! A bound that has a [`ConstraintMode`] belongs to [`Invariant::ConstraintModes`]
//! only. That check reads the mode: `Enforce` means the bound holds at every
//! step, `Violate` means it fails at one step at least, and `Ignore` means
//! nothing was asserted, so no check applies. [`Invariant::Envelope`] checks
//! only the bounds that have no mode.

use scenario_weaver::dsl::types::{
    ActorRole, ActorSpec, ConstraintMode, RoadSpec, ScenarioSpec, ScenarioType, TJunctionSpec,
};
use scenario_weaver::scenario::model::{
    ActorTrajectory, FrenetState, Scenario, State, ViolationKind,
};
use scenario_weaver::{path_state_to_world, same_lane_f64};

/// Numeric tolerance for every comparison in this module.
///
/// See the module docs: this is the rounding error of an exact rational
/// rendered as `f64`, not an allowance for modelling error.
pub const TOL: f64 = 1e-6;

/// The eight properties a generated scenario is committed to.
///
/// Named so a failure can be attributed to one property rather than to "the
/// invariants failed".
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Invariant {
    /// `p[i+1] = p[i] + v[i]·dt + ½·a[i]·dt²` and `v[i+1] = v[i] + a[i]·dt`,
    /// in `s` *and* in `d` of the path frame, for every actor at every step.
    Kinematics,
    /// Each state has a path frame, and the world state agrees with the path
    /// state mapped through the geometry of the path.
    PathFrame,
    /// The bounds that have no constraint mode: the pedestrian speed and
    /// acceleration ceilings, `max_lateral_acceleration`, the start ranges
    /// `position` (or `distance_to_zone`) and `initial_speed`, the start order of
    /// `enter_lead` (the NPC ahead of the ego), and `speed_limits`.
    Envelope,
    /// For each of the six constraint-mode fields: `Enforce ⟹` the bound
    /// holds at every step, `Violate ⟹` it fails strictly at one step at least,
    /// `Ignore ⟹` nothing asserted.
    ConstraintModes,
    /// Lateral position inside the road surface, and `lane` consistent with `y`.
    Containment,
    /// Not every vehicle is stationary for a majority of the horizon.
    ForwardProgress,
    /// `scenario.validation` re-derives from the extracted trajectories.
    ExtractionAgreement,
    /// A `pedestrian_crossing` pedestrian's shipped trajectory actually
    /// reaches the sidewalk opposite its declared crossing direction
    /// — the goal `generate_ltl` asserts as `on_opposite_sidewalk.
    /// eventually()`, confirmed here independently of the encoder rather
    /// than trusted from it.
    Liveness,
}

impl std::fmt::Display for Invariant {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let s = match self {
            Invariant::Kinematics => "kinematic consistency",
            Invariant::PathFrame => "path-frame agreement",
            Invariant::Envelope => "envelope compliance",
            Invariant::ConstraintModes => "constraint-mode semantics",
            Invariant::Containment => "lane/road containment",
            Invariant::ForwardProgress => "forward progress",
            Invariant::ExtractionAgreement => "model-vs-extraction agreement",
            Invariant::Liveness => "pedestrian crossing liveness",
        };
        f.write_str(s)
    }
}

/// One concrete breach: which property, and the numbers that broke it.
#[derive(Debug, Clone)]
pub struct Violation {
    pub invariant: Invariant,
    pub detail: String,
}

impl std::fmt::Display for Violation {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "[{}] {}", self.invariant, self.detail)
    }
}

// ---------------------------------------------------------------------------
// Entry points
// ---------------------------------------------------------------------------

/// Assert every invariant, panicking with all breaches at once.
///
/// This is the call that belongs in every test that generates a scenario; the
/// shared generators in `tests/common/mod.rs` make it automatic. Breaches are
/// collected before the panic so one broken property does not hide the others.
///
/// # Panics
/// If any invariant is violated.
pub fn assert_scenario_invariants(scenario: &Scenario, spec: &ScenarioSpec) {
    report(scenario, &check_scenario_invariants(scenario, spec));
}

/// Assert a single invariant in isolation.
///
/// Used where a test is about one property: the failure message then shows
/// only the breaches of that property.
///
/// # Panics
/// If `invariant` is violated.
pub fn assert_invariant(scenario: &Scenario, spec: &ScenarioSpec, invariant: Invariant) {
    let found: Vec<Violation> = check_scenario_invariants(scenario, spec)
        .into_iter()
        .filter(|v| v.invariant == invariant)
        .collect();
    report(scenario, &found);
}

fn report(scenario: &Scenario, found: &[Violation]) {
    assert!(
        found.is_empty(),
        "{}: {} scenario invariant violation(s):\n  {}",
        scenario.scenario_type,
        found.len(),
        found
            .iter()
            .map(ToString::to_string)
            .collect::<Vec<_>>()
            .join("\n  ")
    );
}

/// Evaluate every invariant and return the breaches, in `Invariant` order.
#[must_use]
pub fn check_scenario_invariants(scenario: &Scenario, spec: &ScenarioSpec) -> Vec<Violation> {
    let mut v = Vec::new();
    check_kinematics(scenario, spec, &mut v);
    check_path_frame(scenario, &mut v);
    check_envelope(scenario, spec, &mut v);
    check_constraint_modes(scenario, spec, &mut v);
    check_containment(scenario, spec, &mut v);
    check_forward_progress(scenario, spec, &mut v);
    check_extraction_agreement(scenario, spec, &mut v);
    check_pedestrian_crossing_liveness(scenario, spec, &mut v);
    v.sort_by_key(|x| x.invariant);
    v
}

fn push(out: &mut Vec<Violation>, invariant: Invariant, detail: String) {
    out.push(Violation { invariant, detail });
}

/// The spec entry for an extracted trajectory. Extraction is driven by the
/// spec's actor list, so a missing entry is itself a defect worth reporting.
fn spec_actor<'a>(spec: &'a ScenarioSpec, traj: &ActorTrajectory) -> Option<&'a ActorSpec> {
    spec.get_actor(&traj.id)
}

// ---------------------------------------------------------------------------
// 1. Kinematic consistency
// ---------------------------------------------------------------------------

/// Position and velocity must integrate the accelerations that are reported
/// alongside them, on both axes of the path frame: `s` along the path and `d`
/// across it.
///
/// The check reads the path frame ([`FrenetState`]), not world `x` and `y`. On
/// a curve the map from `s` to `(x, y)` is not linear, so an exact trajectory
/// does not satisfy a world-axis check (2.08e-4 m at 5 m/s on a 10 m arc, found in an audit of the
/// junction work). [`Invariant::PathFrame`] ties
/// the world fields to the path frame. A state with no path frame is reported
/// there, and this check skips its step.
///
/// The position form asserted here is the exact constant-acceleration update
/// `p + v·dt + ½·a·dt²`, not the forward-Euler `p + v·dt` the encoder currently
/// writes. Forward Euler is not a discretisation choice here: the
/// velocity update keeps the full `a·dt` term, so `p` and `v` are integrated
/// under two different assumptions and the trajectory in the JSON is not the
/// trajectory the velocities describe. At `dt = 0.5, a = 3` the gap is 0.375 m
/// per step, about 7.5 m over twenty steps — larger than a typical
/// `min_distance` threshold, so it corrupts the very margins being enforced.
/// The correct form is still linear in `a` and costs the solver nothing.
///
/// The failure message reports both residuals, so a breach shows at a glance
/// whether the trajectory is forward-Euler (½a·dt² residual) or incoherent in
/// some other way.
fn check_kinematics(scenario: &Scenario, _spec: &ScenarioSpec, out: &mut Vec<Violation>) {
    let dt = scenario.time_step;
    let half_dt2 = 0.5 * dt * dt;

    for traj in &scenario.actors {
        for w in traj.states.windows(2) {
            let (Some(f), Some(nf)) = (&w[0].frenet, &w[1].frenet) else {
                continue;
            };
            let time = w[1].time;

            for (axis, got, from_p, from_v, from_a) in [
                ("s", nf.s, f.s, f.s_dot, f.s_ddot),
                ("d", nf.d, f.d, f.d_dot, f.d_ddot),
            ] {
                let expected = from_p + from_v * dt + from_a * half_dt2;
                let euler = from_p + from_v * dt;
                if (got - expected).abs() > TOL {
                    push(
                        out,
                        Invariant::Kinematics,
                        format!(
                            "{}: {axis}[t={time:.2}s] = {got:.9}, but {axis} + {axis}_dot·dt + \
                             ½·{axis}_ddot·dt² = {expected:.9} ({axis}={from_p:.9}, \
                             {axis}_dot={from_v:.9}, {axis}_ddot={from_a:.9}, dt={dt}); \
                             residual {:.3e}, forward-Euler residual {:.3e}",
                            traj.id,
                            got - expected,
                            got - euler,
                        ),
                    );
                }
            }

            for (axis, got, from_v, from_a) in [
                ("s", nf.s_dot, f.s_dot, f.s_ddot),
                ("d", nf.d_dot, f.d_dot, f.d_ddot),
            ] {
                let expected = from_v + from_a * dt;
                if (got - expected).abs() > TOL {
                    push(
                        out,
                        Invariant::Kinematics,
                        format!(
                            "{}: {axis}_dot[t={time:.2}s] = {got:.9}, but {axis}_dot + \
                             {axis}_ddot·dt = {expected:.9} ({axis}_dot={from_v:.9}, \
                             {axis}_ddot={from_a:.9}, dt={dt}); residual {:.3e}",
                            traj.id,
                            got - expected,
                        ),
                    );
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 1b. Path-frame agreement
// ---------------------------------------------------------------------------

/// The world state of `frenet` on its path, as `(x, y, vx, vy, ax, ay)`, or
/// `None` for a path that the road of `scenario` does not have.
///
/// The map is [`path_state_to_world`], the map of the crate, with the curvature
/// terms for the velocity and the acceleration. On the straight road it is the
/// identity: `x = s`, `y = d`, and the same for the rates.
fn path_to_world(scenario: &Scenario, frenet: &FrenetState) -> Option<[f64; 6]> {
    let (p, v, a) = path_state_to_world(scenario, frenet)?;
    Some([p.x, p.y, v.vx, v.vy, a.ax, a.ay])
}

/// Every state has a path frame, and its world position, velocity and
/// acceleration are the path state mapped to the world (`Path::to_world` in
/// the crate).
///
/// [`Invariant::Kinematics`] reads only the path frame, so this check is
/// what ties the world fields, which the exporters read, to a trajectory that
/// is kinematically consistent.
fn check_path_frame(scenario: &Scenario, out: &mut Vec<Violation>) {
    for traj in &scenario.actors {
        for st in &traj.states {
            let at = format!("{} at t={:.2}s", traj.id, st.time);
            let Some(f) = &st.frenet else {
                push(out, Invariant::PathFrame, format!("{at}: no path frame"));
                continue;
            };
            let Some(expected) = path_to_world(scenario, f) else {
                push(
                    out,
                    Invariant::PathFrame,
                    format!("{at}: unknown path '{}'", f.path),
                );
                continue;
            };
            let (p, v, a) = (st.position(), st.velocity(), st.acceleration());
            let world = [p.x, p.y, v.vx, v.vy, a.ax, a.ay];
            let names = ["x", "y", "vx", "vy", "ax", "ay"];
            for ((name, got), want) in names.iter().zip(world).zip(expected) {
                if (got - want).abs() > TOL {
                    push(
                        out,
                        Invariant::PathFrame,
                        format!(
                            "{at}: {name} = {got:.9}, but the path frame (path '{}', \
                             s={:.9}, d={:.9}) maps to {want:.9}; residual {:.3e}",
                            f.path,
                            f.s,
                            f.d,
                            got - want,
                        ),
                    );
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 2. Envelope compliance
// ---------------------------------------------------------------------------

/// A pedestrian's speed ceiling, read from the same `walking_mode` behaviour key
/// the encoder reads (`src/solver/encoders/pedestrian.rs`).
fn pedestrian_max_speed(actor: &ActorSpec, spec: &ScenarioSpec) -> f64 {
    actor
        .behavior
        .get("walking_mode")
        .map_or(spec.rules.pedestrian_walk_speed, |mode| {
            match mode.as_str() {
                Some("run") => spec.rules.pedestrian_run_speed,
                _ => spec.rules.pedestrian_walk_speed,
            }
        })
}

/// Every bound here is read from the spec (or from the pedestrian constants the
/// encoder itself uses). None of them has a constraint mode, so each holds
/// unconditionally. `max_velocity` and `min_velocity` have a mode;
/// [`check_constraint_modes`] owns them. The start ranges are in
/// [`check_start_ranges`], and `speed_limits` is in [`check_speed_limits`].
fn check_envelope(scenario: &Scenario, spec: &ScenarioSpec, out: &mut Vec<Violation>) {
    for traj in &scenario.actors {
        let Some(actor) = spec_actor(spec, traj) else {
            continue;
        };
        let is_ped = actor.role == ActorRole::Pedestrian;

        for st in &traj.states {
            let (v, a) = (st.velocity(), st.acceleration());
            let at = format!("{} at t={:.2}s", traj.id, st.time);

            if is_ped {
                // The encoder bounds each pedestrian axis independently (a box,
                // not a disk); the constants are pre-divided by sqrt(2) to keep
                // the diagonal speed semantics. Check the same box.
                let vmax = pedestrian_max_speed(actor, spec);
                for (axis, val) in [("vx", v.vx), ("vy", v.vy)] {
                    if val.abs() > vmax + TOL {
                        push(
                            out,
                            Invariant::Envelope,
                            format!(
                                "{at}: |{axis}| = {:.9} exceeds pedestrian ceiling {vmax}",
                                val.abs()
                            ),
                        );
                    }
                }
                let ped_accel = spec.rules.pedestrian_acceleration;
                for (axis, val) in [("ax", a.ax), ("ay", a.ay)] {
                    if val > ped_accel + TOL || val < -ped_accel - TOL {
                        push(
                            out,
                            Invariant::Envelope,
                            format!(
                                "{at}: {axis} = {val:.9} outside pedestrian band \
                                 [-{ped_accel}, {ped_accel}]"
                            ),
                        );
                    }
                }
                continue;
            }

            // `max_lateral_acceleration` has no ConstraintMode of its own: the
            // spec field is unconditional (`default_max_lateral_acceleration`),
            // so it is a hard envelope for every vehicle at every step.
            //
            // The bound is on `d_ddot`, the lateral acceleration in the path
            // frame, as the encoder asserts it. On the straight road
            // `d_ddot = ay`. On a curve the world `ay` also holds the
            // longitudinal acceleration (on the north arm of the T-junction it
            // is `s_ddot`), and the curve speed cap of the encoder bounds the
            // part from the curvature. A state with no path frame is reported by
            // `check_path_frame`, and this check reads its world `ay`.
            let ay_max = spec.max_lateral_acceleration;
            let lateral = st.frenet.as_ref().map_or(a.ay, |f| f.d_ddot);
            if lateral.abs() > ay_max + TOL {
                push(
                    out,
                    Invariant::Envelope,
                    format!(
                        "{at}: |d_ddot| = {:.9} exceeds spec.max_lateral_acceleration {ay_max}",
                        lateral.abs()
                    ),
                );
            }
        }
    }
    check_start_ranges(scenario, spec, out);
    check_start_order(scenario, spec, out);
    check_speed_limits(scenario, spec, out);
    check_actor_acceleration(scenario, spec, out);
}

/// Push an [`Invariant::Envelope`] breach if `got` is not in `[lo, hi]` at [`TOL`].
fn envelope_range(out: &mut Vec<Violation>, at: &str, what: &str, got: f64, (lo, hi): (f64, f64)) {
    if got < lo - TOL || got > hi + TOL {
        push(
            out,
            Invariant::Envelope,
            format!("{at}: {what} = {got:.9} is outside [{lo}, {hi}]"),
        );
    }
}

/// The speed of a vehicle along its direction of travel.
///
/// On the straight road it is the world `vx` with the sign of the start lane
/// (`spec.get_lane_direction`): `+1` on a forward lane, `-1` on a backward lane. This
/// is the reading of `pass_test::test_pass_speed_limits_hold_at_every_step`. On the
/// T-junction no world axis is along a curved path, so the reading is `s_dot` of the
/// path frame: the path points in the direction of travel. [`Invariant::PathFrame`]
/// ties `s_dot` to the world velocity. `None` for a junction state with no path frame;
/// [`check_path_frame`] reports it.
fn along_track_speed(spec: &ScenarioSpec, actor: &ActorSpec, st: &State) -> Option<f64> {
    if matches!(spec.road, Some(RoadSpec::TJunction(_))) {
        return st.frenet.as_ref().map(|f| f.s_dot);
    }
    Some(f64::from(spec.get_lane_direction(actor.lane)) * st.velocity().vx)
}

/// The `s` range on its path at which a junction actor starts: the start of its
/// conflict zone minus `distance_to_zone`. `None` for an actor with no
/// `distance_to_zone`, or with no zone in [`junction_zone`].
///
/// The zone of an actor is the zone of its path against the path of the other actor
/// of the pair `behavior.first`, `behavior.second` (`actor_zones` of
/// `crossing_conflict.rs` and `merge_conflict.rs`). The paths are read from the path
/// frame of the first states.
fn junction_start_range(
    scenario: &Scenario,
    spec: &ScenarioSpec,
    junction: &TJunctionSpec,
    actor: &ActorSpec,
    path: &str,
) -> Option<(f64, f64)> {
    let distance = actor.distance_to_zone.as_ref()?;
    let (first, second) = (
        spec.behavior.first.as_ref()?,
        spec.behavior.second.as_ref()?,
    );
    let other = if &actor.id == first { second } else { first };
    let other_path = &scenario
        .get_actor(other)?
        .states
        .first()?
        .frenet
        .as_ref()?
        .path;
    let (zone_start, _) = junction_zone(junction, path, other_path)?;
    Some((zone_start - distance.max(), zone_start - distance.min()))
}

/// The first state of each actor is inside the start ranges of the spec: the
/// position in `position` (or `distance_to_zone`), and the speed in
/// `initial_speed`. A fixed value is a range of width 0.
///
/// The ranges come from the spec, and the state values that they bound come from
/// the encoder:
///
/// | Actor | Spec key | Encoder line | Value checked here |
/// |---|---|---|---|
/// | vehicle, straight road | `position` | `encode_actor_initial_state` (`src/solver/encoders/cartesian.rs`, `bicycle.rs`) on `s[0]`, from `position_on_path` (`src/solver/encoder_utils.rs`) | world `x` |
/// | vehicle, T-junction | `distance_to_zone` | the same, on `s[0]`; `place_at_zone_distance` (`src/dsl/parser.rs`) gives `position` | `s`, against [`junction_zone`] |
/// | vehicle | `initial_speed` | `encode_actor_initial_state` on `s_dot[0]` (`velocities_x`, the bicycle `speed_v`) | [`along_track_speed`] |
/// | pedestrian | `position` | `encode_pedestrian_initial_state` (`src/solver/encoders/pedestrian.rs`) on `s[0]` | world `x` |
/// | pedestrian | `initial_speed` | the same, on `d_dot[0]`, capped by the walk or run speed and signed by `behavior.direction` | `d_dot` |
///
/// The YAML `position` is the world `x` on the straight road, on each path
/// (`position_on_path`): on `road_bwd` the encoder bounds `s = length - x`. This
/// check reads `x`, so it does not copy that map. On the T-junction the position is
/// `s` on the path, and the expected range comes from the closed form of
/// [`junction_zone`], not from the zone of the crate. A junction actor with no zone in
/// [`junction_zone`] has no position check here; [`check_pet_agreement`] fails for that
/// pair.
fn check_start_ranges(scenario: &Scenario, spec: &ScenarioSpec, out: &mut Vec<Violation>) {
    let junction = match &spec.road {
        Some(RoadSpec::TJunction(junction)) => Some(junction),
        _ => None,
    };
    for traj in &scenario.actors {
        let Some(actor) = spec_actor(spec, traj) else {
            continue;
        };
        let Some(first) = traj.states.first() else {
            continue;
        };
        let Some(frenet) = &first.frenet else {
            continue;
        };
        let at = format!("{} at t={:.2}s", traj.id, first.time);

        if let Some(junction) = junction {
            if let Some(range) = junction_start_range(scenario, spec, junction, actor, &frenet.path)
            {
                let what = "s (from distance_to_zone)";
                envelope_range(out, &at, what, frenet.s, range);
            }
        } else {
            let range = (actor.position.min(), actor.position.max());
            let x = first.position().x;
            envelope_range(out, &at, "x (from position)", x, range);
        }

        let (lo, hi) = (actor.initial_speed.min(), actor.initial_speed.max());
        if actor.role == ActorRole::Pedestrian {
            let vmax = pedestrian_max_speed(actor, spec);
            let (lo, hi) = (lo.min(vmax), hi.min(vmax));
            let toward_larger_d =
                actor.behavior.get("direction").and_then(|v| v.as_str()) != Some("left_to_right");
            let range = if toward_larger_d {
                (lo, hi)
            } else {
                (-hi, -lo)
            };
            let what = "d_dot (from initial_speed)";
            envelope_range(out, &at, what, frenet.d_dot, range);
        } else if let Some(speed) = along_track_speed(spec, actor, first) {
            let what = "speed (from initial_speed)";
            envelope_range(out, &at, what, speed, (lo, hi));
        }
    }
}

/// In `enter_lead` the NPC starts ahead of the ego: its `s` on the shared path is larger
/// than the `s` of the ego at the first step.
///
/// `src/scenarios/enter_lead.rs` puts `Ahead { actor1: npc, actor2: ego }` in the start
/// formula, with the ego and the first NPC of the spec. The two actors are on one path, so
/// `s` points in the direction of travel of both. A pair on two paths has no shared `s`
/// here, and this check skips it. The atom is strict. The check allows [`TOL`] of rounding, as
/// [`envelope_range`] does.
fn check_start_order(scenario: &Scenario, spec: &ScenarioSpec, out: &mut Vec<Violation>) {
    if spec.scenario_type != ScenarioType::EnterLead {
        return;
    }
    let (Ok(ego), Some(npc)) = (spec.ego(), spec.npcs().first().copied()) else {
        return;
    };
    let first_frenet = |id: &str| {
        scenario
            .get_actor(id)
            .and_then(|traj| traj.states.first())
            .and_then(|st| st.frenet.as_ref())
    };
    let (Some(ego_start), Some(npc_start)) = (first_frenet(&ego.id), first_frenet(&npc.id)) else {
        return;
    };
    if ego_start.path == npc_start.path && npc_start.s < ego_start.s - TOL {
        push(
            out,
            Invariant::Envelope,
            format!(
                "{} at t=0: s = {:.9} is not ahead of {} at s = {:.9} on `{}`",
                npc.id, npc_start.s, ego.id, ego_start.s, ego_start.path
            ),
        );
    }
}

/// Each vehicle that sets `speed_limits: [min, max]` keeps its speed along its
/// direction of travel ([`along_track_speed`]) in that range at every step.
///
/// `encode_speed_limits` (`src/solver/encoder.rs`) asserts `min <= s_dot[t] <= max`
/// for each step `t` of each actor with the key. It has no [`ConstraintMode`], so the
/// bound holds unconditionally. The range comes from the spec. A pedestrian has no
/// `speed_limits`: `ScenarioSpec::validate` rejects the key on one.
fn check_speed_limits(scenario: &Scenario, spec: &ScenarioSpec, out: &mut Vec<Violation>) {
    for traj in &scenario.actors {
        let Some(actor) = spec_actor(spec, traj) else {
            continue;
        };
        let Some(limits) = &actor.speed_limits else {
            continue;
        };
        let range = (limits.min(), limits.max());
        for st in &traj.states {
            let Some(speed) = along_track_speed(spec, actor, st) else {
                continue;
            };
            let at = format!("{} at t={:.2}s", traj.id, st.time);
            envelope_range(out, &at, "speed (from speed_limits)", speed, range);
        }
    }
}

/// The acceleration of each actor is inside the `acceleration` range of the actor at
/// every step, `t = 0` to the horizon.
///
/// The range comes from the spec. The state values that it bounds come from the
/// encoder:
///
/// | Actor | Encoder line | Value checked here |
/// |---|---|---|
/// | vehicle, `cartesian` | `encode_kinematics` (`src/solver/encoders/cartesian.rs:488-489`, `:538-539`), for each `t` in `0..=horizon`; `encode_actor_initial_state` (`:266-277`) adds the same bound at `t = 0` | `s_ddot` |
/// | vehicle, `bicycle` | `encode_acceleration_constraints` (`src/solver/encoders/bicycle.rs:1246-1258`), for each `t` in `0..=horizon`; `encode_actor_initial_state` (`:317-329`) adds the same bound at `t = 0` | `s_ddot` |
/// | vehicle, T-junction | the same two encoders (`src/solver/encoder.rs:139-146`), on the path of the actor | `s_ddot` |
/// | pedestrian, both encoders | `encode_pedestrian_bounds_step` (`src/solver/encoders/pedestrian.rs:237-245`, called at `cartesian.rs:516` and `bicycle.rs:963`) on both axes, with the range clamped to `±rules.pedestrian_acceleration` (`pedestrian_accel_range`, `pedestrian.rs:43-48`) | `s_ddot` and `d_ddot` |
///
/// For a vehicle, `s_ddot` is the acceleration along the path, in the direction of
/// travel: braking is negative on each lane. The lateral `d_ddot` of a vehicle has
/// the bound `max_lateral_acceleration`, not `acceleration`; [`check_envelope`]
/// checks it. A state with no path frame is reported by [`check_path_frame`], and
/// this check skips it.
///
/// No kind of actor is skipped. The global `max_acceleration` and
/// `max_deceleration` of `validation` are the widest values of the scene. They do
/// not show an actor that breaks a range narrower than the widest range.
fn check_actor_acceleration(scenario: &Scenario, spec: &ScenarioSpec, out: &mut Vec<Violation>) {
    for traj in &scenario.actors {
        let Some(actor) = spec_actor(spec, traj) else {
            continue;
        };
        let (lo, hi) = (actor.acceleration.min(), actor.acceleration.max());
        let is_ped = actor.role == ActorRole::Pedestrian;
        let range = if is_ped {
            let ped = spec.rules.pedestrian_acceleration;
            (lo.max(-ped), hi.min(ped))
        } else {
            (lo, hi)
        };
        for st in &traj.states {
            let Some(f) = &st.frenet else {
                continue;
            };
            let at = format!("{} at t={:.2}s", traj.id, st.time);
            envelope_range(out, &at, "s_ddot (from acceleration)", f.s_ddot, range);
            if is_ped {
                envelope_range(out, &at, "d_ddot (from acceleration)", f.d_ddot, range);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 3. Constraint-mode semantics
// ---------------------------------------------------------------------------

/// The property `ConstraintMode` exists to express, for the six fields that a
/// scenario type lowers.
///
/// # What each mode promises
///
/// `push_constraint` (`src/scenarios/mod.rs`) lowers every field the same way:
/// `Enforce` asserts `G(safe)`, `Violate` asserts `F(¬safe)`, and `Ignore`
/// asserts nothing (`docs/adversarial-generation.md`, *Constraint modes*). The
/// fields differ only in the `safe` atom (`src/ltl/encode.rs`) and in what this
/// check measures to decide it:
///
/// | Field | `safe` atom, per step | Measured here |
/// |---|---|---|
/// | `min_ttc` | `Ttcgt`: same lane ∧ closing ⟹ `gap ≥ min_ttc · closing` | `validation.min_ttc` |
/// | `min_distance` | `DistanceGT`: same lane ⟹ `\|dx\| ≥ min_distance` | `validation.min_distance` |
/// | `max_velocity` | `VelocityLT`, each actor: `\|s_dot\| ≤ max_velocity` | largest `\|s_dot\|` of any actor |
/// | `min_velocity` | `VelocityGT`, each actor: `\|s_dot\| ≥ min_velocity` | smallest `\|s_dot\|` of any actor |
/// | `min_lateral_distance` | `RectangularDistanceGT`, each pair: `\|dx\| ≥ W ∨ \|dy\| ≥ d`, `W` from [`lateral_relevance_window`] | smallest `max(\|dx\| − W, \|dy\| − d)` of any pair |
/// | `max_relative_velocity` | `¬RelativeVelocityGT`, each pair: `\|s_dot1 − s_dot2\| ≤ v` | largest `\|s_dot1 − s_dot2\|` of any pair |
///
/// `max_velocity`, `min_velocity`, `min_lateral_distance` and
/// `max_relative_velocity` are `Option`s. When the spec does not set the
/// value, the mode is inert (`docs/yaml-reference.md`) and this check skips
/// the field.
///
/// The top-level `max_acceleration` and `max_deceleration` are report-only.
/// No scenario type lowers them and the YAML mapping takes no mode for
/// them, so this check does not judge `ax`. See
/// `constraint_modes_test::test_report_only_acceleration_bounds_are_not_judged`.
///
/// `Violate` is one `F(∨ breach)` for the scene, and this check
/// requires one breach in the scene, which is what the docs promise.
/// `constraint_modes_test::test_violate_of_a_speed_bound_needs_one_actor_to_break_it`
/// shows the case.
///
/// The measurements for the five per-step fields are re-derived from the
/// trajectories, as [`check_extraction_agreement`] does. `validation` has no
/// scalar for them.
///
/// On the straight road, one scenario type overrides the default lowering.
/// `pedestrian_crossing` calls `push_speed_bounds`, and it lowers
/// `min_distance` and `min_ttc` as different atoms; see [`check_pedestrian_constraint_modes`]. It lowers
/// `min_lateral_distance` with the same guarded atom as the other types, so
/// the table row applies to it too.
///
/// # Decision rule
///
/// `Violate` is checked **strictly**: the breach must be larger than [`TOL`].
/// Equality is the defect this catches — `cut_in_left_adversarial_*` reports
/// `min_distance == 5.0` against a threshold of exactly 5.0 and calls it a
/// violation.
///
/// A metric of `None` (never evaluated) is a breach under both `Enforce`
/// and `Violate`: a constraint the validator never evaluates is neither
/// enforced nor violated, whatever the YAML says.
fn check_constraint_modes(scenario: &Scenario, spec: &ScenarioSpec, out: &mut Vec<Violation>) {
    check_per_step_constraint_modes(scenario, spec, out);

    // A `pedestrian_crossing` spec is checked against the constraints it
    // was actually given, which are not the two scalars below.
    //
    // For a pair with a pedestrian, `validation.min_distance` is the clearance
    // of the two bodies, and `validation.min_ttc` is the TTC of
    // `PedestrianTTCGT` ([`pedestrian_reading`]). The clearance is not the
    // constraint that `min_distance` gives. What
    // `pedestrian_crossing.rs::generate_safety` asserts for `min_distance` is
    // `RectangularDistanceGT`, a box on the distance of the two reference
    // points, and `compute_validation_metrics` measures that box. Thus a
    // comparison of the scalar with `min_distance` does not tell if the box held.
    //
    // Before the fix the two scalars were a `same_lane`-gated *longitudinal*
    // reading for each pair, also for a pedestrian pair. Applying the scalar
    // check here was therefore a false positive waiting for
    // the right model: an ego stopped 5.3 m to the side of a pedestrian on the
    // far sidewalk has a *longitudinal* separation of 0 m and is entirely safe
    // by every constraint the encoder asserted, and this invariant called it an
    // `enforce` breach. Every `enforce`d pedestrian spec fails the scalar check
    // — measured at `76dd7e8`, before any of this wave's edits — and
    // `test_declared_braking_manoeuvre_may_end_at_rest` passed only because Z3
    // happened to return a model with a large longitudinal gap; adding the
    // between-steps guard, which that model satisfies, was enough to move Z3 to
    // a different and equally valid one.
    //
    // The replacement reads the validator's own verdict rather than
    // re-deriving the box here: the thresholds are
    // `min_distance / PEDESTRIAN_BOX_{LONGITUDINAL,LATERAL}_DIVISOR`, and those
    // divisors are `pub(crate)` precisely so there is one copy of each number
    // Copying them into the test suite to re-derive the box would
    // recreate the divergence they were hoisted to prevent. It is a stronger
    // check than the one it replaces, not a weaker one: the scalar never looked
    // at the box, the lateral axis, the TTC guard or the between-steps guard,
    // and this looks at all four.
    if spec.scenario_type == ScenarioType::PedestrianCrossing {
        check_pedestrian_constraint_modes(scenario, spec, out);
        return;
    }

    // A junction spec has `pet` and `zone_order`. The validator measures no gap and
    // no TTC for a pair whose paths cross. Only `merge_conflict` gives `min_distance` and
    // `min_ttc` on a junction: its pair has a gap and a TTC after the merge point.
    if matches!(spec.road, Some(RoadSpec::TJunction(_))) {
        check_junction_constraint_modes(scenario, spec, out);
    }
    check_gap_constraint_modes(scenario, spec, out);
}

/// [`check_constraint_modes`] for `min_ttc` and `min_distance`, against `validation.min_ttc`
/// and `validation.min_distance`. A spec with no threshold for a field has nothing to judge
/// for that field: a straight spec has both, a junction spec has them only for
/// `merge_conflict`.
fn check_gap_constraint_modes(scenario: &Scenario, spec: &ScenarioSpec, out: &mut Vec<Violation>) {
    for (name, mode, threshold, measured, unit) in [
        (
            "min_ttc",
            spec.constraint_modes.min_ttc(),
            spec.min_ttc,
            scenario.validation.min_ttc,
            "s",
        ),
        (
            "min_distance",
            spec.constraint_modes.min_distance(),
            spec.min_distance,
            scenario.validation.min_distance,
            "m",
        ),
    ] {
        let Some(threshold) = threshold else {
            continue;
        };
        let worst = measured.map(|m| Worst {
            slack: m - threshold,
            at: format!("validation.{name} = {m:.9}{unit}"),
        });
        judge(
            scenario,
            out,
            name,
            mode,
            &format!("{name} >= {threshold}{unit}"),
            worst,
        );
    }
}

/// The step at which a safe condition is nearest to failing, or most broken.
///
/// `slack` is how far the measured value is inside the bound: positive when
/// safe, negative when breached.
struct Worst {
    slack: f64,
    at: String,
}

/// The [`Worst`] of `samples`, or `None` when there is no sample.
fn worst_of(samples: impl Iterator<Item = (f64, String)>) -> Option<Worst> {
    samples
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(slack, at)| Worst { slack, at })
}

/// One sample per actor per step.
fn per_actor(
    scenario: &Scenario,
    slack: impl Fn(&State) -> f64,
    describe: impl Fn(&State) -> String,
) -> Option<Worst> {
    worst_of(scenario.actors.iter().flat_map(|traj| {
        traj.states.iter().map(|st| {
            (
                slack(st),
                format!("{} at t={:.2}s: {}", traj.id, st.time, describe(st)),
            )
        })
    }))
}

/// One sample per actor pair per step, for each step at which `slack` gives a value.
fn per_pair(
    scenario: &Scenario,
    slack: impl Fn(&State, &State) -> Option<f64>,
    describe: impl Fn(&State, &State) -> String,
) -> Option<Worst> {
    let actors = &scenario.actors;
    worst_of(actors.iter().enumerate().flat_map(|(i, a1)| {
        let slack = &slack;
        let describe = &describe;
        actors.iter().skip(i + 1).flat_map(move |a2| {
            a1.states
                .iter()
                .zip(&a2.states)
                .filter_map(move |(s1, s2)| {
                    Some((
                        slack(s1, s2)?,
                        format!(
                            "{}-{} at t={:.2}s: {}",
                            a1.id,
                            a2.id,
                            s1.time,
                            describe(s1, s2)
                        ),
                    ))
                })
        })
    }))
}

/// The path of an actor on the straight road that travels in `+x`.
pub const ROAD_FWD: &str = "road_fwd";
/// The path of an actor on the straight road that travels in `-x`, from `x = L`. On it
/// `s = L - x` and `d = -y`.
pub const ROAD_BWD: &str = "road_bwd";

/// The path values `(s, s_dot, d)` of one actor.
type PathValues = (f64, f64, f64);

/// The path values of the states `s1` and `s2` on one frame, the frame of the path of `s1`.
/// `None` for a pair with no shared frame, and for a state with no path frame
/// (`check_path_frame` reports it).
///
/// This is the map of the crate (`PairFrame` and `measures::on_one_frame_f64`), for the
/// relations that the paths of a scenario tell without the lane graph:
///
/// - one path (`Parallel`, offset 0): the values do not change;
/// - [`ROAD_FWD`] and [`ROAD_BWD`] (`Opposing`, the length `L` of the road): `s2` becomes
///   `L - s2`, `s_dot2` becomes `-s_dot2` and `d2` becomes `-d2`;
/// - two paths of the T-junction that merge (`Merge`, [`merge_point`]): only when each actor
///   is at or past its merge point. Then `s1` becomes `s1 + p2 - p1`, with `p1` and `p2` the
///   merge points of the two paths. This is the frame of the path of `s2`;
/// - each other pair of paths: `None`. On the T-junction such a pair is `Crossing` or has no
///   relation, and the validator gives it no pair check either. No junction scenario
///   type accepts the pair bounds that read this map.
fn on_one_frame(scenario: &Scenario, s1: &State, s2: &State) -> Option<[PathValues; 2]> {
    let (f1, f2) = (s1.frenet.as_ref()?, s2.frenet.as_ref()?);
    let a = (f1.s, f1.s_dot, f1.d);
    let b = (f2.s, f2.s_dot, f2.d);
    if f1.path == f2.path {
        return Some([a, b]);
    }
    if let RoadSpec::TJunction(junction) = &scenario.road {
        let (p1, p2) = merge_point(junction, &f1.path, &f2.path)
            .zip(merge_point(junction, &f2.path, &f1.path))?;
        if f1.s < p1 || f2.s < p2 {
            return None;
        }
        return Some([(f1.s + (p2 - p1), f1.s_dot, f1.d), b]);
    }
    let opposing = matches!(
        (f1.path.as_str(), f2.path.as_str()),
        (ROAD_FWD, ROAD_BWD) | (ROAD_BWD, ROAD_FWD)
    );
    if !opposing {
        return None;
    }
    let RoadSpec::Straight(road) = &scenario.road else {
        return None;
    };
    let length = road
        .road_length
        .expect("the extraction writes the length of a straight road");
    Some([a, (length - f2.s, -f2.s_dot, -f2.d)])
}

/// The acceleration of `state` along its path: `s_ddot`, or the world `ax` with no path frame.
fn path_acceleration(state: &State) -> f64 {
    state
        .frenet
        .as_ref()
        .map_or(state.acceleration().ax, |f| f.s_ddot)
}

/// The fields of the table on [`check_constraint_modes`] that this check
/// re-derives from the trajectories, step by step.
///
/// `min_lateral_distance` has the same longitudinal guard for every scenario
/// type, so this check applies to a `pedestrian_crossing` spec too.
fn check_per_step_constraint_modes(
    scenario: &Scenario,
    spec: &ScenarioSpec,
    out: &mut Vec<Violation>,
) {
    let modes = &spec.constraint_modes;
    // The speed along the path, as the encoder bounds it (`s_dot = vx` on the straight road).
    let speed = |s: &State| path_speed(s).abs();
    // The pair values on one frame (`on_one_frame`). A pair with no shared frame gets no
    // sample: the encoder does not bound it, as the validator does not check it.
    let relative_speed = |s1: &State, s2: &State| {
        let [(_, v1, _), (_, v2, _)] = on_one_frame(scenario, s1, s2)?;
        Some((v1 - v2).abs())
    };
    let dx_dy = |s1: &State, s2: &State| {
        let [(x1, _, y1), (x2, _, y2)] = on_one_frame(scenario, s1, s2)?;
        Some(((x1 - x2).abs(), (y1 - y2).abs()))
    };
    // With no pair on one frame (each pair crosses), the encoder asserts no pair
    // bound and the validator measures none. Then the two pair fields have nothing to judge.
    let actors = &scenario.actors;
    let has_pair_on_one_frame = actors.iter().enumerate().any(|(i, a1)| {
        actors.iter().skip(i + 1).any(|a2| {
            a1.states
                .iter()
                .zip(&a2.states)
                .any(|(s1, s2)| on_one_frame(scenario, s1, s2).is_some())
        })
    });

    if let Some(vmax) = spec.max_velocity {
        let worst = per_actor(
            scenario,
            |s| vmax - speed(s),
            |s| format!("|s_dot| = {:.9}", speed(s)),
        );
        let bound = format!("|s_dot| <= {vmax} m/s");
        judge(
            scenario,
            out,
            "max_velocity",
            modes.max_velocity(),
            &bound,
            worst,
        );
    }
    if let Some(vmin) = spec.min_velocity {
        let worst = per_actor(
            scenario,
            |s| speed(s) - vmin,
            |s| format!("|s_dot| = {:.9}", speed(s)),
        );
        let bound = format!("|s_dot| >= {vmin} m/s");
        judge(
            scenario,
            out,
            "min_velocity",
            modes.min_velocity(),
            &bound,
            worst,
        );
    }
    if let Some(dvmax) = spec.max_relative_velocity.filter(|_| has_pair_on_one_frame) {
        let worst = per_pair(
            scenario,
            |s1, s2| Some(dvmax - relative_speed(s1, s2)?),
            |s1, s2| {
                format!(
                    "|s_dot1 - s_dot2| = {:.9}",
                    relative_speed(s1, s2).unwrap_or(f64::NAN)
                )
            },
        );
        let bound = format!("|s_dot1 - s_dot2| <= {dvmax} m/s");
        let mode = modes.max_relative_velocity();
        judge(scenario, out, "max_relative_velocity", mode, &bound, worst);
    }
    if let Some(dmin) = spec.min_lateral_distance.filter(|_| has_pair_on_one_frame) {
        // The guarded bound `|dx| < W  =>  |dy| >= d` is the box
        // `|dx| >= W  OR  |dy| >= d`, so its slack is the larger of the two
        // margins. A breach needs both `|dx| < W` and `|dy| < d`.
        let window = lateral_relevance_window(spec);
        let worst = per_pair(
            scenario,
            |s1, s2| {
                let (dx, dy) = dx_dy(s1, s2)?;
                Some((dx - window).max(dy - dmin))
            },
            |s1, s2| {
                let (dx, dy) = dx_dy(s1, s2).unwrap_or((f64::NAN, f64::NAN));
                format!("|dx| = {dx:.9}, |dy| = {dy:.9}")
            },
        );
        let bound = format!("|dx| < {window} m => |dy| >= {dmin} m");
        let mode = modes.min_lateral_distance();
        judge(scenario, out, "min_lateral_distance", mode, &bound, worst);
    }
}

/// The longitudinal window `W` of the guarded `min_lateral_distance` bound:
/// `max(min_ttc · ego top speed, min_distance / rules.pedestrian_box_divisors[0])`.
/// The top speed is `speed_limits.max()` when the ego sets `speed_limits`, else
/// `initial_speed.max()`.
///
/// `src/scenarios/mod.rs::lateral_relevance_window` gives the same number to
/// the encoder and to the validator. It is `pub(crate)`, so this test crate
/// derives the number again from the spec.
pub fn lateral_relevance_window(spec: &ScenarioSpec) -> f64 {
    let ego = spec.ego().expect("a validated spec has an ego");
    let top_speed = ego
        .speed_limits
        .as_ref()
        .map_or_else(|| ego.initial_speed.max(), |limits| limits.max());
    // A junction spec of a type other than `merge_conflict` has neither key, and the
    // window is 0 there.
    let box_threshold_x = spec.min_distance.unwrap_or(0.0) / spec.rules.pedestrian_box_divisors[0];
    (spec.min_ttc.unwrap_or(0.0) * top_speed).max(box_threshold_x)
}

/// Apply the decision rule of [`check_constraint_modes`] to one field.
fn judge(
    scenario: &Scenario,
    out: &mut Vec<Violation>,
    name: &str,
    mode: ConstraintMode,
    bound: &str,
    worst: Option<Worst>,
) {
    match (mode, worst) {
        (ConstraintMode::Ignore, _) => {}
        (ConstraintMode::Enforce, Some(w)) if w.slack >= -TOL => {}
        (ConstraintMode::Violate, Some(w)) if w.slack < -TOL => {}
        (mode, Some(w)) => push(
            out,
            Invariant::ConstraintModes,
            format!(
                "{name}: declared {mode:?} against {bound}; the worst step is {} \
                 (slack {:.3e}) — {}",
                w.at,
                w.slack,
                match mode {
                    ConstraintMode::Enforce => "enforce requires the bound at every step",
                    _ => "violate requires a strict breach at one step at least",
                }
            ),
        ),
        (mode, None) => push(
            out,
            Invariant::ConstraintModes,
            format!(
                "{name}: declared {mode:?} against {bound}, but the metric was never \
                 evaluated — a constraint the validator never evaluates is neither enforced \
                 nor violated (all_constraints_satisfied={}, safety_violations={:?})",
                scenario.validation.all_constraints_satisfied,
                scenario.validation.safety_violations
            ),
        ),
    }
}

/// [`check_constraint_modes`] for a spec on a junction, against `validation.pet`.
/// [`check_extraction_agreement`] derives each entry again from the trajectory.
///
/// | Field | `safe` formula (`crossing_conflict.rs`) | Measured here |
/// |---|---|---|
/// | `pet` | after `behavior.first` leaves its zone, `behavior.second` is out of its zone for `ceil(pet.min / time_step)` steps | smallest PET in steps of any pair, minus that number |
/// | `zone_order` | `G ¬(S ∧ F)` and `G (S → first past its zone)` | smallest PET in steps of any pair, or `-1` if `behavior.second` is in its zone first or at the same step |
///
/// A breach of `zone_order` needs `behavior.second` first in its zone, or the two actors
/// in their zones at the same step (a negative PET). A pair with no PET (an
/// actor never in its zone) or a spec with no pair whose paths cross has no
/// measurement, which is a breach under both modes, as in [`judge`].
fn check_junction_constraint_modes(
    scenario: &Scenario,
    spec: &ScenarioSpec,
    out: &mut Vec<Violation>,
) {
    let pets = &scenario.validation.pet;
    let second = spec.behavior.second.as_ref();
    let worst = |slack: &dyn Fn(i64, Option<&String>) -> f64| -> Option<Worst> {
        if pets.iter().any(|p| p.steps.is_none()) {
            return None;
        }
        worst_of(pets.iter().filter_map(|p| {
            let steps = p.steps?;
            Some((
                slack(steps, p.first.as_ref()),
                format!(
                    "{}-{}: PET {steps} steps, first in its zone {:?}",
                    p.actors[0], p.actors[1], p.first
                ),
            ))
        }))
    };

    if let Some(pet) = spec.pet {
        let min_steps = pet.min_steps(spec.time_step) as i64;
        let measured = worst(&|steps, _| (steps - min_steps) as f64);
        let bound = format!("PET >= {min_steps} steps");
        judge(
            scenario,
            out,
            "pet",
            spec.constraint_modes.pet(),
            &bound,
            measured,
        );
    }
    let measured = worst(&|steps, first| {
        if first.is_none() || first == second {
            -1.0
        } else {
            steps as f64
        }
    });
    let bound = "behavior.first out of its zone before behavior.second is in its zone";
    let mode = spec.constraint_modes.zone_order();
    judge(scenario, out, "zone_order", mode, bound, measured);
}

/// [`check_constraint_modes`] for `pedestrian_crossing`, against the
/// propositions that scenario type actually lowers.
///
/// `Enforce` means `compute_validation_metrics` reported no violation of the
/// field's own proposition; `Violate` means it reported at least one. The
/// check reads the [`ViolationKind`] of each entry of `validation.violations`
/// that the `pedestrian_pair` branch of `metrics.rs` gives:
///
/// | Field | Kinds |
/// |---|---|
/// | `min_distance` | `PedestrianDistanceBox` (the distance box), `PedestrianBoxTunnelling` (its between-steps guard) |
/// | `min_ttc` | `PedestrianTtc` (the guarded pedestrian TTC) |
/// | `min_lateral_distance` | `LateralDistance` (the guarded lateral distance) |
///
/// The kind is data, not text, so a new message text in `metrics.rs` does not
/// make this check blind.
fn check_pedestrian_constraint_modes(
    scenario: &Scenario,
    spec: &ScenarioSpec,
    out: &mut Vec<Violation>,
) {
    let violations = &scenario.validation.safety_violations;
    let matching = |kinds: &[ViolationKind]| -> Vec<String> {
        scenario
            .validation
            .violations
            .iter()
            .filter(|v| kinds.contains(&v.kind))
            .map(|v| v.message.clone())
            .collect()
    };

    let mut fields = vec![
        (
            "min_distance",
            spec.constraint_modes.min_distance(),
            matching(&[
                ViolationKind::PedestrianDistanceBox,
                ViolationKind::PedestrianBoxTunnelling,
            ]),
        ),
        (
            "min_ttc",
            spec.constraint_modes.min_ttc(),
            matching(&[ViolationKind::PedestrianTtc]),
        ),
    ];
    if spec.min_lateral_distance.is_some() {
        fields.push((
            "min_lateral_distance",
            spec.constraint_modes.min_lateral_distance(),
            matching(&[ViolationKind::LateralDistance]),
        ));
    }

    for (name, mode, found) in fields {
        match mode {
            ConstraintMode::Ignore => {}
            ConstraintMode::Enforce if found.is_empty() => {}
            ConstraintMode::Violate if !found.is_empty() => {}
            ConstraintMode::Enforce => push(
                out,
                Invariant::ConstraintModes,
                format!(
                    "{name}: declared Enforce, and the validator reported {} breach(es) of the \
                     proposition pedestrian_crossing.rs lowers for it: {found:?}",
                    found.len()
                ),
            ),
            ConstraintMode::Violate => push(
                out,
                Invariant::ConstraintModes,
                format!(
                    "{name}: declared Violate, and the validator reported no breach of the \
                     proposition pedestrian_crossing.rs lowers for it — a constraint the \
                     validator never finds broken is not violated, whatever the YAML says \
                     (safety_violations={violations:?})"
                ),
            ),
        }
    }
}

// ---------------------------------------------------------------------------
// 4. Lane / road containment
// ---------------------------------------------------------------------------

/// Every actor stays on the road surface, and the discrete `lane` it is
/// recorded in matches where it actually is.
///
/// The check reads `d` of the path frame. Lane `i` of [`ROAD_FWD`] is the band
/// `d ∈ [i·w, (i+1)·w]`, and lane `i` of [`ROAD_BWD`] is the band
/// `d ∈ [-(i+1)·w, -i·w]`. On `road_fwd` `d = y`, on `road_bwd` `d = -y`, and
/// [`Invariant::PathFrame`] checks that. Below, `py` means `d` on `road_fwd`.
///
/// The lane-centre form `|py − lane·w − w/2| ≤ w/2` is the relation an audit
/// proposed: `lane` must follow where the actor is. A `lane` pinned on a
/// schedule while `py` is pinned only at the endpoints of a lane change would
/// leave an actor physically in the ego's lane while `lane` still reads the
/// old one for one to three seconds (since fixed). Every
/// consumer keyed on `lane` — the TTC proposition's same-lane test,
/// `same_lane_gap`, `compute_validation_metrics` — then treats the two
/// actors as separated during exactly the window a cut-in scenario is about.
///
/// # Pedestrians
///
/// A pedestrian legitimately leaves `[0, road_top]`: that is what
/// `CrossingRoad`/`OnSidewalk` mean, and `src/solver/encoder.rs`'s
/// `SIDEWALK_WIDTH` strip is the bound on how far. So a pedestrian's `py` is
/// checked against `[-SIDEWALK_WIDTH, road_top + SIDEWALK_WIDTH]` instead —
/// the same envelope `encode_pedestrian_lateral_containment`
/// (`src/solver/encoders/pedestrian.rs`) now asserts at every step, and the
/// same floor `xodr_exporter::sidewalk_widths` measures the `.xodr` against.
/// The lane-centre check is skipped for pedestrians entirely: `lane` has no
/// semantic meaning for them (`pedestrian_crossing.rs` pins it to 0
/// throughout — only `py` carries position), so comparing it to a lane centre
/// tests an artifact of the encoding, not a property of the scenario.
fn check_containment(scenario: &Scenario, spec: &ScenarioSpec, out: &mut Vec<Violation>) {
    if let Some(RoadSpec::TJunction(junction)) = &spec.road {
        check_junction_containment(scenario, junction, out);
        return;
    }
    let w = spec.get_lane_width();
    let num_lanes = spec.get_num_lanes();
    let road_top = num_lanes as f64 * w;

    for traj in &scenario.actors {
        let is_ped = spec_actor(spec, traj).is_some_and(|a| a.role == ActorRole::Pedestrian);
        let (lower, upper) = if is_ped {
            (
                -spec.rules.sidewalk_width,
                road_top + spec.rules.sidewalk_width,
            )
        } else {
            (0.0, road_top)
        };

        for st in &traj.states {
            // A state with no path frame is reported by `check_path_frame`.
            let Some(frenet) = &st.frenet else {
                continue;
            };
            // `d` as on `road_fwd`: the bands of `road_bwd` are the bands of `road_fwd`
            // with the sign of `d` changed.
            let d = if frenet.path == ROAD_BWD {
                -frenet.d
            } else {
                frenet.d
            };
            let lane = st.lane();
            let at = format!("{} at t={:.2}s", traj.id, st.time);

            if d < lower - TOL || d > upper + TOL {
                push(
                    out,
                    Invariant::Containment,
                    format!(
                        "{at}: d = {d:.9} outside [{lower}, {upper}] \
                         ({num_lanes} lanes x {w} m{})",
                        if is_ped { " + sidewalk margin" } else { "" }
                    ),
                );
            }

            if is_ped {
                // `lane` carries no position information for pedestrians;
                // only `py`, already checked above.
                continue;
            }

            if lane >= num_lanes {
                push(
                    out,
                    Invariant::Containment,
                    format!("{at}: lane = {lane} but the road has {num_lanes} lanes"),
                );
                continue;
            }

            let centre = lane as f64 * w + w / 2.0;
            if (d - centre).abs() > w / 2.0 + TOL {
                push(
                    out,
                    Invariant::Containment,
                    format!(
                        "{at}: recorded lane {lane} (centre {centre:.9}, half-width {:.9}) \
                         but d = {d:.9}; |d - lane·w - w/2| = {:.9}",
                        w / 2.0,
                        (d - centre).abs()
                    ),
                );
            }
        }
    }
}

/// [`check_containment`] on a junction. Each path of the T-junction has lanes
/// that follow each other in `s`, in one band `d ∈ [-w/2, w/2]` about the
/// reference line (the lane centre). The encoder keeps `d` in that band and the
/// lane variable at one value (`LateralFrame::OneBand`). Thus each state has
/// `d` in the band, and the `lane` of step 0.
fn check_junction_containment(
    scenario: &Scenario,
    junction: &TJunctionSpec,
    out: &mut Vec<Violation>,
) {
    let half = junction.lane_width / 2.0;
    for traj in &scenario.actors {
        let Some(lane0) = traj.states.first().map(State::lane) else {
            continue;
        };
        for st in &traj.states {
            let at = format!("{} at t={:.2}s", traj.id, st.time);
            if let Some(f) = &st.frenet {
                if f.d.abs() > half + TOL {
                    push(
                        out,
                        Invariant::Containment,
                        format!(
                            "{at}: d = {:.9} on path '{}' outside the band [-{half}, {half}]",
                            f.d, f.path
                        ),
                    );
                }
            }
            if st.lane() != lane0 {
                push(
                    out,
                    Invariant::Containment,
                    format!(
                        "{at}: lane = {}, but a junction path keeps the lane of step 0 ({lane0})",
                        st.lane()
                    ),
                );
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 5. Forward progress
// ---------------------------------------------------------------------------

/// A scenario in which every vehicle is parked for most of the horizon is not
/// the scenario the YAML describes, however satisfiable it is.
///
/// `cut_in_left` once produced exactly that (since fixed): both vehicles at
/// `vx = 0` for seven seconds, and it reported `all_constraints_satisfied: true`, because a
/// stationary pair trivially satisfies every distance and TTC threshold.
///
/// Pedestrians are excluded: a pedestrian crossing perpendicular to the road
/// legitimately has `vx = 0` throughout.
///
/// The speed is `s_dot` of the path frame. On the straight road `s_dot = vx`.
/// On a junction the world `vx` of an actor on the north or the south arm is 0
/// while it moves.
fn check_forward_progress(scenario: &Scenario, spec: &ScenarioSpec, out: &mut Vec<Violation>) {
    let vehicles: Vec<&ActorTrajectory> = scenario
        .actors
        .iter()
        .filter(|t| spec_actor(spec, t).is_some_and(|a| a.role != ActorRole::Pedestrian))
        .collect();
    if vehicles.is_empty() {
        return;
    }

    let steps = vehicles[0].states.len();
    let stalled = (0..steps)
        .filter(|&i| {
            vehicles
                .iter()
                .all(|t| t.states.get(i).is_some_and(|s| path_speed(s).abs() <= TOL))
        })
        .count();

    if stalled * 2 > steps {
        let per_actor: Vec<String> = vehicles
            .iter()
            .map(|t| {
                let n = t
                    .states
                    .iter()
                    .filter(|s| path_speed(s).abs() <= TOL)
                    .count();
                format!("{}: {n}/{} steps at s_dot=0", t.id, t.states.len())
            })
            .collect();
        push(
            out,
            Invariant::ForwardProgress,
            format!(
                "every vehicle is stationary for {stalled} of {steps} steps \
                 ({:.1} s of a {:.1} s horizon), a majority — a parked pair satisfies every \
                 distance and TTC threshold trivially; all_constraints_satisfied={} [{}]",
                stalled as f64 * scenario.time_step,
                scenario.duration,
                scenario.validation.all_constraints_satisfied,
                per_actor.join(", ")
            ),
        );
    }
}

/// `s_dot` of the path frame of `state`, or the world `vx` for a state with no
/// path frame (`check_path_frame` reports it).
fn path_speed(state: &State) -> f64 {
    state
        .frenet
        .as_ref()
        .map_or(state.velocity().vx, |f| f.s_dot)
}

// ---------------------------------------------------------------------------
// 6. Model-vs-extraction agreement
// ---------------------------------------------------------------------------

/// Re-derive `scenario.validation` from the extracted trajectories and compare.
///
/// The point is *where* the numbers come from. `compute_validation_metrics`
/// runs inside the encoder with the Z3 model in hand; this re-derivation sees
/// only the `Scenario` struct that every output format is built from. Anything
/// `src/scenario/extractor.rs` loses, reorders or rounds between the two shows
/// up as a disagreement here. That file sits between the solver and every
/// exporter and is otherwise covered only by its own inline unit tests.
///
/// The gap and the TTC are measured from the path frame (`s`, `s_dot`, `d`) of the
/// pair on one frame ([`on_one_frame`]): a pair on one path, a pair on
/// [`ROAD_FWD`] and [`ROAD_BWD`] (`Opposing`), and a pair of the T-junction that merges,
/// after both merge points. A pair on two other paths has no gap and no TTC. On the
/// T-junction a pair that crosses or merges has a PET: [`check_pet_agreement`].
///
/// A pair with a pedestrian has a different distance and TTC: [`pedestrian_reading`].
fn check_extraction_agreement(scenario: &Scenario, spec: &ScenarioSpec, out: &mut Vec<Violation>) {
    let mut min_ttc: Option<f64> = None;
    let mut min_distance: Option<f64> = None;

    for (i, a1) in scenario.actors.iter().enumerate() {
        for a2 in scenario.actors.iter().skip(i + 1) {
            let steps = a1.states.len().min(a2.states.len());
            if a1.role == ActorRole::Pedestrian || a2.role == ActorRole::Pedestrian {
                let (pedestrian, other) = if a1.role == ActorRole::Pedestrian {
                    (a1, a2)
                } else {
                    (a2, a1)
                };
                for t in 0..steps {
                    // A state with no path frame is reported by `check_path_frame`.
                    let Some((distance, ttc)) = pedestrian_reading(scenario, pedestrian, other, t)
                    else {
                        continue;
                    };
                    min_distance = Some(min_distance.map_or(distance, |m: f64| m.min(distance)));
                    if let Some(ttc) = ttc {
                        min_ttc = Some(min_ttc.map_or(ttc, |m: f64| m.min(ttc)));
                    }
                }
                continue;
            }
            for t in 0..steps {
                // A state with no path frame is reported by `check_path_frame`.
                let Some([(s1, s_dot1, d1), (s2, s_dot2, d2)]) =
                    on_one_frame(scenario, &a1.states[t], &a2.states[t])
                else {
                    continue;
                };
                let (lane1, lane2) = (a1.states[t].lane(), a2.states[t].lane());
                // The library's own `f64` twin of
                // `encoder_utils::encode_same_lane_constraint`, which is what
                // both the encoder's propositions and
                // `compute_validation_metrics` use:
                //     lane1 == lane2  OR  |py1 - py2| < lane_overlap_threshold
                // The discrete half alone misses an actor that is physically
                // straddling the lane line mid-manoeuvre, and misses
                // opposite-direction actors entirely (their lanes never match).
                //
                // Called rather than re-typed: this check exists to
                // catch the extractor disagreeing with the encoder, so writing
                // out a third copy of the predicate here would make it a test
                // of whether three hand-copies of one formula still match.
                let same_lane = same_lane_f64(lane1, lane2, d1, d2, spec.get_lane_width());
                if !same_lane {
                    continue;
                }
                let distance = (s1 - s2).abs();
                min_distance = Some(min_distance.map_or(distance, |m: f64| m.min(distance)));

                // Mirrors the encoder: the actor behind must be closing on the
                // actor ahead by more than the floor for TTC to be defined.
                let rel_vel = if s1 > s2 {
                    s_dot2 - s_dot1
                } else if s2 > s1 {
                    s_dot1 - s_dot2
                } else {
                    continue;
                };
                if rel_vel > CLOSING_SPEED_FLOOR {
                    let ttc = distance / rel_vel;
                    min_ttc = Some(min_ttc.map_or(ttc, |m: f64| m.min(ttc)));
                }
            }
        }
    }

    for (name, recomputed, reported) in [
        ("min_ttc", min_ttc, scenario.validation.min_ttc),
        (
            "min_distance",
            min_distance,
            scenario.validation.min_distance,
        ),
    ] {
        match (recomputed, reported) {
            (Some(r), Some(g)) if (r - g).abs() <= TOL => {}
            (None, None) => {}
            (r, g) => push(
                out,
                Invariant::ExtractionAgreement,
                format!(
                    "validation.{name} = {g:?} but re-deriving it from the extracted \
                     trajectories gives {r:?}"
                ),
            ),
        }
    }

    check_pet_agreement(scenario, spec, out);

    let max_accel = scenario
        .actors
        .iter()
        .flat_map(|t| t.states.iter())
        .map(path_acceleration)
        .fold(0.0_f64, f64::max);
    let max_decel = scenario
        .actors
        .iter()
        .flat_map(|t| t.states.iter())
        .map(path_acceleration)
        .fold(0.0_f64, f64::min);

    for (name, recomputed, reported) in [
        (
            "max_acceleration",
            max_accel,
            scenario.validation.max_acceleration,
        ),
        (
            "max_deceleration",
            max_decel,
            scenario.validation.max_deceleration,
        ),
    ] {
        if (recomputed - reported).abs() > TOL {
            push(
                out,
                Invariant::ExtractionAgreement,
                format!(
                    "validation.{name} = {reported:.9} but the extracted trajectories give \
                     {recomputed:.9}"
                ),
            );
        }
    }

    // `all_constraints_satisfied` must be the conjunction of the two violation
    // lists actually attached to the scenario, not an independent claim.
    let expected = scenario.validation.safety_violations.is_empty()
        && scenario.validation.acceleration_violations.is_empty();
    if expected != scenario.validation.all_constraints_satisfied {
        push(
            out,
            Invariant::ExtractionAgreement,
            format!(
                "validation.all_constraints_satisfied = {} but safety_violations={:?} \
                 and acceleration_violations={:?}",
                scenario.validation.all_constraints_satisfied,
                scenario.validation.safety_violations,
                scenario.validation.acceleration_violations
            ),
        );
    }

    // The spec drives extraction, so the two actor lists must correspond.
    for traj in &scenario.actors {
        if spec_actor(spec, traj).is_none() {
            push(
                out,
                Invariant::ExtractionAgreement,
                format!("extracted actor {:?} is not in the spec", traj.id),
            );
        }
    }
    for actor in &spec.actors {
        if scenario.get_actor(&actor.id).is_none() {
            push(
                out,
                Invariant::ExtractionAgreement,
                format!("spec actor {:?} has no extracted trajectory", actor.id),
            );
        }
    }
}

/// The closing speed (m/s) above which a TTC has a value: `TTC_CLOSING_SPEED_EPSILON` of
/// `src/solver/encoder.rs`.
const CLOSING_SPEED_FLOOR: f64 = 0.01;

/// The distance and the TTC of a pair with a pedestrian at step `t`, from the JSON only.
/// `None` if a state has no path frame, thus no heading.
///
/// The distance is the clearance of the two bodies ([`body_gap`]), at each step, with no lane
/// test. The pedestrian crosses the road: a vehicle at the `x` of the pedestrian, with 0.4 m
/// between the two bodies, does not touch it.
///
/// The TTC is the one that `PedestrianTTCGT` limits (`src/ltl/encode.rs`): the gap in `x`
/// divided by `vx` of the other actor. It has a value only if the pedestrian is on the road
/// (`0 ≤ y ≤ lane_width · num_lanes`), the other actor is behind it, and the `vx` of the other
/// actor is above [`CLOSING_SPEED_FLOOR`].
fn pedestrian_reading(
    scenario: &Scenario,
    pedestrian: &ActorTrajectory,
    other: &ActorTrajectory,
    t: usize,
) -> Option<(f64, Option<f64>)> {
    let (ped, veh) = (&pedestrian.states[t], &other.states[t]);
    let distance = body_gap(&body_corners(pedestrian, ped)?, &body_corners(other, veh)?);
    let Some(road) = scenario.road.as_straight() else {
        return Some((distance, None));
    };
    let road_width = road.lane_width * road.num_lanes as f64;
    let (ped_x, ped_y) = (ped.position().x, ped.position().y);
    let (veh_x, veh_vx) = (veh.position().x, veh.velocity().vx);
    let ttc =
        ((0.0..=road_width).contains(&ped_y) && veh_x < ped_x && veh_vx > CLOSING_SPEED_FLOOR)
            .then(|| (ped_x - veh_x) / veh_vx);
    Some((distance, ttc))
}

/// The corners of the body of `traj` at `state`, counter-clockwise: the rectangle of
/// `dimensions`, centred on the position, with the length along `frenet.heading`. `None` if
/// the state has no path frame.
fn body_corners(traj: &ActorTrajectory, state: &State) -> Option<[(f64, f64); 4]> {
    let heading = state.frenet.as_ref()?.heading;
    let (half_length, half_width) = (traj.dimensions.length / 2.0, traj.dimensions.width / 2.0);
    // The unit vector along the heading, and the unit vector to its left.
    let (ux, uy) = (heading.cos(), heading.sin());
    let (lx, ly) = (-uy, ux);
    let p = state.position();
    Some(
        [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)].map(|(along, left)| {
            let (a, l) = (along * half_length, left * half_width);
            (p.x + a * ux + l * lx, p.y + a * uy + l * ly)
        }),
    )
}

/// The smallest distance between two rectangles with counter-clockwise corners, and 0 if they
/// touch or overlap.
///
/// Two rectangles overlap if one holds a corner of the other, or if an edge of one crosses an
/// edge of the other. Two rectangles that do not overlap have a corner of one as one of their
/// two closest points. Thus the distance is the smallest distance from a corner of one to an
/// edge of the other.
fn body_gap(a: &[(f64, f64); 4], b: &[(f64, f64); 4]) -> f64 {
    type Point = (f64, f64);
    let edges = |r: &[Point; 4]| -> [(Point, Point); 4] {
        [(r[0], r[1]), (r[1], r[2]), (r[2], r[3]), (r[3], r[0])]
    };
    // > 0 if `p` is on the left of the line from `from` to `to`.
    let side = |(from, to): (Point, Point), p: Point| {
        (to.0 - from.0) * (p.1 - from.1) - (to.1 - from.1) * (p.0 - from.0)
    };
    let holds = |r: &[Point; 4], p: Point| edges(r).iter().all(|&e| side(e, p) >= 0.0);
    let cross = |e: (Point, Point), f: (Point, Point)| {
        side(e, f.0) * side(e, f.1) < 0.0 && side(f, e.0) * side(f, e.1) < 0.0
    };
    let overlap = a.iter().any(|&p| holds(b, p))
        || b.iter().any(|&p| holds(a, p))
        || edges(a)
            .iter()
            .any(|&e| edges(b).iter().any(|&f| cross(e, f)));
    if overlap {
        return 0.0;
    }
    let corner_to_edge = |p: Point, (from, to): (Point, Point)| {
        let (ex, ey) = (to.0 - from.0, to.1 - from.1);
        let k = (((p.0 - from.0) * ex + (p.1 - from.1) * ey) / (ex * ex + ey * ey)).clamp(0.0, 1.0);
        (p.0 - from.0 - k * ex).hypot(p.1 - from.1 - k * ey)
    };
    let mut gap = f64::INFINITY;
    for (corners, other) in [(a, b), (b, a)] {
        for &p in corners {
            for e in edges(other) {
                gap = gap.min(corner_to_edge(p, e));
            }
        }
    }
    gap
}

/// The path of the ego on the T-junction: from the stem, a left turn onto the
/// north arm.
pub const LEFT_TURN: &str = "left_turn";
/// The path of an NPC on the T-junction: from the north arm, straight to the
/// south arm.
pub const STRAIGHT_SB: &str = "straight_sb";
/// The path from the south arm, a left turn into the stem.
pub const SOUTH_LEFT: &str = "south_left";
/// The path from the south arm, straight to the north arm. It merges with [`LEFT_TURN`].
pub const STRAIGHT_NB: &str = "straight_nb";
/// The path from the stem, a right turn onto the south arm. It merges with [`STRAIGHT_SB`].
pub const RIGHT_TURN: &str = "right_turn";

/// The conflict zone `[lo, hi]` of `path` against `other` on the T-junction,
/// in closed form, or `None` if the two paths do not cross or merge. The crossing pairs are
/// [`LEFT_TURN`] with [`STRAIGHT_SB`], [`LEFT_TURN`] with [`SOUTH_LEFT`] and
/// [`STRAIGHT_SB`] with [`SOUTH_LEFT`]. The merging pairs are [`LEFT_TURN`] with
/// [`STRAIGHT_NB`] and [`RIGHT_TURN`] with [`STRAIGHT_SB`]: their zone is the overlap of the
/// two lanes before the merge point, and it ends at the merge point ([`merge_point`]).
/// The derivation of the merging zones is in the notes of the
/// paths work.
///
/// The derivation is in
/// `src/road/mod.rs::t_junction_left_turn_crosses_the_south_bound_path_in_closed_form_zones`.
/// The zone of the left turn is the arc of radius `R = 1.5·w + c`, from the
/// angle at which its outer edge meets the south-bound lane to its end. The zone
/// of the south-bound path starts at the edge of the junction area and is
/// `2·sqrt(w·(w + c))` long. Both paths start `arm_length` before the junction
/// area.
pub fn junction_zone(junction: &TJunctionSpec, path: &str, other: &str) -> Option<(f64, f64)> {
    let (w, c, arm) = (junction.lane_width, junction.corner, junction.arm_length);
    match (path, other) {
        (LEFT_TURN, STRAIGHT_SB) => {
            let r = 1.5 * w + c;
            let start = arm + r * (c / (2.0 * w + c)).asin();
            Some((start, arm + r * std::f64::consts::FRAC_PI_2))
        }
        (STRAIGHT_SB, LEFT_TURN) => Some((arm, arm + 2.0 * (w * (w + c)).sqrt())),
        (STRAIGHT_SB, SOUTH_LEFT) => {
            let e = w + c;
            let through = arm + 2.0 * e;
            Some((through - 2.0 * (w * e).sqrt(), through))
        }
        (SOUTH_LEFT, STRAIGHT_SB) => {
            let big = 1.5 * w + c;
            let end = arm + big * (std::f64::consts::FRAC_PI_2 - (c / (2.0 * w + c)).asin());
            Some((arm, end))
        }
        (LEFT_TURN, SOUTH_LEFT) => {
            let (e, big) = (w + c, 1.5 * w + c);
            let k = (e + w) / (2.0 * e);
            Some((arm, arm + big * k.asin()))
        }
        (SOUTH_LEFT, LEFT_TURN) => {
            let (e, big) = (w + c, 1.5 * w + c);
            let k = (e + w) / (2.0 * e);
            Some((
                arm + big * k.acos(),
                arm + big * std::f64::consts::FRAC_PI_2,
            ))
        }
        // The arc band of the left turn is the annulus [w + c, 2w + c] about the centre of
        // the arc. It meets the band x in [0, w] of the north-bound lane from this angle on.
        (LEFT_TURN, STRAIGHT_NB) => {
            let big = 1.5 * w + c;
            let start = arm + big * ((w + c) / (2.0 * w + c)).asin();
            Some((start, merge_point(junction, path, other)?))
        }
        (STRAIGHT_NB, LEFT_TURN) => {
            let point = merge_point(junction, path, other)?;
            Some((point - (w * (3.0 * w + 2.0 * c)).sqrt(), point))
        }
        // The arc band of the right turn is the annulus [c, w + c] about the centre of the
        // arc.
        (RIGHT_TURN, STRAIGHT_SB) => {
            let small = 0.5 * w + c;
            let start = arm + small * (c / (w + c)).asin();
            Some((start, merge_point(junction, path, other)?))
        }
        (STRAIGHT_SB, RIGHT_TURN) => {
            let point = merge_point(junction, path, other)?;
            Some((point - (w * (w + 2.0 * c)).sqrt(), point))
        }
        _ => None,
    }
}

/// The merge point on `path` of its merge with `other` on the T-junction, in closed form:
/// the `s` at which `path` enters the lane that the two paths share to the end. `None` if
/// the two paths do not merge. The merging pairs are [`LEFT_TURN`] with [`STRAIGHT_NB`]
/// (on the north arm) and [`RIGHT_TURN`] with [`STRAIGHT_SB`] (on the south arm).
///
/// A straight path crosses the junction area in `2·(w + c)`. The left turn is the arc of
/// radius `1.5·w + c`, and the right turn is the arc of radius `0.5·w + c`, each a quarter
/// circle. Each path starts `arm_length` before the junction area.
pub fn merge_point(junction: &TJunctionSpec, path: &str, other: &str) -> Option<f64> {
    let (w, c, arm) = (junction.lane_width, junction.corner, junction.arm_length);
    let quarter = std::f64::consts::FRAC_PI_2;
    match (path, other) {
        (LEFT_TURN, STRAIGHT_NB) => Some(arm + (1.5 * w + c) * quarter),
        (RIGHT_TURN, STRAIGHT_SB) => Some(arm + (0.5 * w + c) * quarter),
        (STRAIGHT_NB, LEFT_TURN) | (STRAIGHT_SB, RIGHT_TURN) => Some(arm + 2.0 * (w + c)),
        _ => None,
    }
}

/// The steps at which `traj` is in the zone `[lo, hi]`, from `s` of its path
/// frame. The zone is closed. A state within [`TOL`] of an end is in the zone.
pub fn steps_in_zone(traj: &ActorTrajectory, (lo, hi): (f64, f64)) -> Vec<i64> {
    (0_i64..)
        .zip(&traj.states)
        .filter(|(_, st)| {
            st.frenet
                .as_ref()
                .is_some_and(|f| f.s >= lo - TOL && f.s <= hi + TOL)
        })
        .map(|(t, _)| t)
        .collect()
}

/// The PET in steps of a pair, from the steps of each actor in its zone: the
/// first step of the second actor in its zone minus the first step after the
/// last step of the first actor in its zone. `None` if an actor is never in its
/// zone.
pub fn pet_from_steps(in_a: &[i64], in_b: &[i64]) -> Option<i64> {
    let (first_a, last_a) = (*in_a.first()?, *in_a.last()?);
    let (first_b, last_b) = (*in_b.first()?, *in_b.last()?);
    Some((first_b - last_a - 1).max(first_a - last_b - 1))
}

/// `validation.pet` agrees with the PET from the trajectories. On the
/// T-junction each pair of actors on two paths that cross or merge has one
/// entry, with the zones of [`junction_zone`]. On each other road
/// `validation.pet` is empty.
fn check_pet_agreement(scenario: &Scenario, spec: &ScenarioSpec, out: &mut Vec<Violation>) {
    let junction = match &spec.road {
        Some(RoadSpec::TJunction(junction)) => Some(junction),
        _ => None,
    };
    let path = |traj: &ActorTrajectory| {
        traj.states
            .first()
            .and_then(|st| st.frenet.as_ref())
            .map(|f| f.path.clone())
    };
    let mut expected = Vec::new();
    for (i, a) in scenario.actors.iter().enumerate() {
        for b in scenario.actors.iter().skip(i + 1) {
            let (Some(path_a), Some(path_b)) = (path(a), path(b)) else {
                continue;
            };
            let zones = junction.and_then(|j| {
                junction_zone(j, &path_a, &path_b).zip(junction_zone(j, &path_b, &path_a))
            });
            let Some((zone_a, zone_b)) = zones else {
                continue;
            };
            let (in_a, in_b) = (steps_in_zone(a, zone_a), steps_in_zone(b, zone_b));
            let first = match (in_a.first(), in_b.first()) {
                (Some(x), Some(y)) if x < y => Some(a.id.clone()),
                (Some(x), Some(y)) if y < x => Some(b.id.clone()),
                _ => None,
            };
            expected.push((
                [a.id.clone(), b.id.clone()],
                pet_from_steps(&in_a, &in_b),
                first,
            ));
        }
    }

    let reported: Vec<_> = scenario
        .validation
        .pet
        .iter()
        .map(|p| (p.actors.clone(), p.steps, p.first.clone()))
        .collect();
    if reported != expected {
        push(
            out,
            Invariant::ExtractionAgreement,
            format!(
                "validation.pet (actors, steps, first) = {reported:?} but the trajectories \
                 give {expected:?}"
            ),
        );
    }
    for p in &scenario.validation.pet {
        let from_steps = p.steps.map(|steps| steps as f64 * scenario.time_step);
        let agrees = match (p.seconds, from_steps) {
            (Some(s), Some(e)) => (s - e).abs() <= TOL,
            (s, e) => s.is_none() && e.is_none(),
        };
        if !agrees {
            push(
                out,
                Invariant::ExtractionAgreement,
                format!(
                    "validation.pet {:?}: seconds = {:?}, but steps · time_step = {from_steps:?}",
                    p.actors, p.seconds
                ),
            );
        }
    }
}

// ---------------------------------------------------------------------------
// 7. Pedestrian crossing liveness
// ---------------------------------------------------------------------------

/// A `pedestrian_crossing` pedestrian must actually reach the sidewalk
/// opposite its declared crossing direction somewhere in the shipped
/// trajectory.
///
/// `pedestrian_crossing.rs`'s `generate_ltl` asserts exactly this as a hard
/// LTL goal (`on_opposite_sidewalk.eventually()`), so Z3 cannot return a
/// model that fails to satisfy it — but nothing before this check has ever
/// independently confirmed that the *shipped* trajectory (the JSON/XOSC a
/// user actually gets, built by `src/scenario/extractor.rs` from whatever
/// model Z3 found) is the same trajectory the encoder assumed it was
/// asserting. [`check_extraction_agreement`] catches the encoder and the
/// extractor disagreeing about a *number* (TTC, distance, acceleration);
/// this is the same category of gap for a *goal*. It belongs here rather
/// than in `compute_validation_metrics` for the same reason `Containment`
/// and `ForwardProgress` do: it is an unconditional structural property of
/// the scenario, not a spec threshold gated by `ConstraintMode`, and
/// `compute_validation_metrics`'s shape (a metric, a threshold, a polarity)
/// has nowhere to put a property that is simply "did this happen anywhere in
/// the trajectory".
///
/// [`check_containment`] alone cannot catch a pedestrian that never leaves
/// its starting kerb: it only bounds `py` to
/// `[-SIDEWALK_WIDTH, road_top + SIDEWALK_WIDTH]`, an envelope a stationary
/// pedestrian satisfies perfectly. This check is deliberately narrower and
/// scenario-type-specific — it reads the pedestrian's declared `direction`
/// (via its spec entry, the same field `pedestrian_crossing.rs::generate_ltl`
/// reads) and requires `py` to enter the sidewalk on the far side at at least
/// one time step, with the region boundaries of the encoder
/// (`src/ltl/encode.rs`, `Proposition::OnSidewalk`).
///
/// The `direction` names the sides as the ego sees them. The ego of
/// a `pedestrian_crossing` drives on `road_fwd` in `+x`, thus its left is
/// `+y` (ASAM OpenDRIVE, §8.3: `t` is positive to the left). The far side is:
///
/// - for `left_to_right`, the ego right: `py` in `[-SIDEWALK_WIDTH, 0)`;
/// - for `right_to_left`, the ego left: `py` in
///   `(road_width, road_width + SIDEWALK_WIDTH]`.
///
/// Only scoped to `ScenarioType::PedestrianCrossing`: it is the only scenario
/// type whose `generate_ltl` asserts this goal at all, and the only one
/// where `direction`/`OnSidewalk` are meaningful.
fn check_pedestrian_crossing_liveness(
    scenario: &Scenario,
    spec: &ScenarioSpec,
    out: &mut Vec<Violation>,
) {
    if spec.scenario_type != ScenarioType::PedestrianCrossing {
        return;
    }

    let lane_width = spec.get_lane_width();
    let num_lanes = spec.get_num_lanes();
    let road_width = lane_width * num_lanes as f64;
    let sidewalk = spec.rules.sidewalk_width;

    for traj in &scenario.actors {
        let Some(actor) = spec_actor(spec, traj) else {
            continue;
        };
        if actor.role != ActorRole::Pedestrian {
            continue;
        }
        let Some(direction) = actor.behavior.get("direction").and_then(|v| v.as_str()) else {
            continue;
        };
        // The far side, as the ego on `road_fwd` sees it.
        let far_side_is_ego_right = match direction {
            "left_to_right" => true,
            "right_to_left" => false,
            _ => continue,
        };

        let reached = traj.states.iter().any(|s| {
            let py = s.position().y;
            if far_side_is_ego_right {
                py < -TOL && py >= -sidewalk - TOL
            } else {
                py > road_width + TOL && py <= road_width + sidewalk + TOL
            }
        });

        if !reached {
            let py_values: Vec<f64> = traj.states.iter().map(|s| s.position().y).collect();
            let py_min = py_values.iter().copied().fold(f64::INFINITY, f64::min);
            let py_max = py_values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let (far_side, region) = if far_side_is_ego_right {
                ("ego right", format!("[{:.9}, 0)", -sidewalk))
            } else {
                (
                    "ego left",
                    format!("({road_width:.9}, {:.9}]", road_width + sidewalk),
                )
            };
            push(
                out,
                Invariant::Liveness,
                format!(
                    "{}: direction={direction:?} so it must reach the sidewalk on the \
                     {far_side} (py in {region}) at some point, but py stayed in \
                     [{py_min:.9}, {py_max:.9}] over the whole trajectory — it never crossed",
                    traj.id
                ),
            );
        }
    }
}
