//! Scenario model trait and per-scenario-type implementations.
//!
//! Each scenario type (cut-in, overtake, pedestrian crossing) implements
//! [`ScenarioModel`] to define its behavioral LTL formula and validation rules.

use std::collections::BTreeMap;

use crate::dsl::types::{ActorRole, ActorSpec, ConstraintMode, ScenarioSpec};
use crate::error::{Result, ScenarioGenError};
use crate::ltl::formula::{LTLFormula, LaneRef, Proposition};

/// The path of `actor` on the straight road when the YAML gives no `path:` (D8 (c)). A vehicle
/// that starts in a backward lane gets [`crate::road::STRAIGHT_BWD`], and each other actor
/// gets [`crate::road::STRAIGHT_FWD`]. A pedestrian crosses the road and gets `road_fwd`,
/// because the pedestrian atoms read `d` on the cross-section of `road_fwd`.
pub(crate) fn start_lane_path(
    graph: Option<&crate::road::LaneGraph>,
    actor: &crate::dsl::types::ActorSpec,
) -> crate::road::PathId {
    let backward = actor.role != ActorRole::Pedestrian
        && graph
            .and_then(|g| g.lane(&actor.lane.to_string()))
            .is_some_and(|lane| lane.direction == crate::road::Direction::Backward);
    if backward {
        crate::road::STRAIGHT_BWD
    } else {
        crate::road::STRAIGHT_FWD
    }
    .to_string()
}

/// The lane of `actor` after its first `changes` lane changes. The delta of each lane change
/// comes from the path of the actor, as in the kinematics encoder
/// (`LateralFrame::lane_change_delta`).
pub(crate) fn lane_after_changes(
    spec: &ScenarioSpec,
    actor: &crate::dsl::types::ActorSpec,
    changes: usize,
) -> usize {
    let frame = crate::solver::encoder_utils::actor_lateral_frame(spec, &actor.id);
    let delta: i64 = actor
        .lane_changes
        .iter()
        .take(changes)
        .map(|lc| frame.map_or(0, |frame| frame.lane_change_delta(lc.direction)))
        .sum();
    let lane = i64::try_from(actor.lane).unwrap_or(i64::MAX);
    usize::try_from(lane + delta).unwrap_or(0)
}

/// Trait for scenario-specific LTL generation and validation
///
/// Each scenario type implements this trait to define its behavior.
/// Most scenarios only need to implement validate() and generate_ltl().
/// The other methods have default implementations.
pub trait ScenarioModel: Send + Sync {
    /// Validate scenario-specific requirements
    ///
    /// Default implementation provides basic validation.
    /// Override to add scenario-specific checks (e.g., required behavior parameters).
    fn validate(&self, _spec: &ScenarioSpec) -> Result<()> {
        Ok(())
    }

    /// Generate behavioral LTL formula (required)
    ///
    /// Each scenario must implement this method to define its temporal logic.
    /// This should include initial conditions and scenario-specific behaviors,
    /// but NOT safety constraints (those are handled by generate_safety()).
    fn generate_ltl(&self, spec: &ScenarioSpec) -> Result<LTLFormula>;

    /// The path of each actor in the lane graph of the road, by actor id (D6). The relation
    /// check, the default safety set and the encoder read this map. Validation rejects a
    /// road whose lane graph does not have each of these paths.
    ///
    /// The default gives each actor the path of its `path:` key. Without the key, the path
    /// of the direction of travel on the straight road (D8 (c)) applies, see
    /// [`start_lane_path`]. A lane change does not change the path: an ego that overtakes in
    /// the oncoming lane stays on `road_fwd`.
    fn actor_paths(&self, spec: &ScenarioSpec) -> BTreeMap<String, crate::road::PathId> {
        let graph = crate::road::lane_graph(spec).ok();
        spec.actors
            .iter()
            .map(|a| {
                let path = a
                    .path
                    .clone()
                    .unwrap_or_else(|| start_lane_path(graph.as_ref(), a));
                (a.id.clone(), path)
            })
            .collect()
    }

    /// The conflict zone of each actor on its path, by actor id. The parser reads it to place
    /// an actor at its `distance_to_zone` on a `t_junction` road. The default gives no zone.
    ///
    /// # Errors
    /// `InvalidSpec` if the road does not compile.
    fn actor_zones(&self, _spec: &ScenarioSpec) -> Result<BTreeMap<String, crate::road::Zone>> {
        Ok(BTreeMap::new())
    }

    /// Generate safety constraints (optional, has default)
    ///
    /// Default implementation generates pairwise safety constraints for all actor pairs.
    /// Override if a scenario needs different safety behavior.
    fn generate_safety(&self, spec: &ScenarioSpec) -> Result<LTLFormula> {
        generate_default_safety(spec)
    }

    /// Add scenario-specific Z3 constraints (optional, has default)
    ///
    /// Default implementation does nothing.
    /// Override for scenarios needing custom Z3 assertions beyond the LTL encoding.
    fn add_z3_constraints(
        &self,
        _spec: &ScenarioSpec,
        _encoder: &dyn crate::solver::EncoderAccessor,
        _backend: &dyn crate::solver::Z3Backend,
        _horizon: usize,
    ) -> Result<()> {
        Ok(())
    }
}

/// The cut-in's *conflict*: while the NPC and the ego share the target lane, the NPC is
/// in front and the ego is gaining on it.
///
/// **Why a scenario model asserts anything about closing at all.** An `enforce`d
/// `min_ttc` lowers to `G(Ttcgt(ego, npc, T))`, and `Ttcgt` is a *guarded implication* —
/// "whenever this pair is converging, its TTC exceeds `T`". Nothing required a pair to
/// converge, so Z3 was free to answer with traffic that never does, and
/// `compute_validation_metrics` then reported `min_ttc: null`, "never evaluated" — every
/// `cut_in_left` and `cut_in_right` example in the corpus was affected, and no other
/// scenario type was.
///
/// The trajectories say why. In the old `cut_in_left` type (now `enter_lead`) the ego *overtook* the NPC in the adjacent
/// lane and the NPC then merged in **behind** it, slower and finally stationary — a lane
/// change into empty road, with no conflict anywhere in it. That is a defect in the
/// scenario model, not in the TTC bound: the old `cut_in_left` module doc said the NPC
/// "changes lanes to cut in front of the ego vehicle", and only the *initial*
/// `Ahead(npc, ego)` ever said so.
///
/// **Why this shape and not `F(approaching)`.** An existential — a `Closing`
/// proposition under `F(⋁ over pairs)` — works but is unaffordable: `cut_in_left` went
/// from 4 s to 12 s for one scenario, and >500 s for the five it declares. A disjunction
/// over the horizon asks Z3 to *search* for the instant. Here the antecedent is one the
/// template already forces — the `Until` of `EnterLeadModel::generate_ltl` makes
/// `InLane(npc, target_lane)` true at some step, and the ego, which has no lane changes, holds its lane — so
/// `G(antecedent → Approaching)` cannot be satisfied vacuously, and every conjunct is an
/// implication Z3 *propagates* rather than a disjunct it chooses between. That is the
/// same speed-bucket lesson (guards that partition, not selectors Z3 picks) applied to
/// the conflict itself.
///
/// **Both lane atoms are in the antecedent on purpose.** They are `Int` equalities, so as
/// hypotheses they are free, and together they imply `encode_same_lane_constraint`'s
/// discrete-match disjunct — which is what makes the validator measure a TTC here. Moving
/// either into the consequent turns it into something Z3 must *satisfy*: with the full
/// same-lane predicate as a consequent, `cut_in_left`'s five scenarios took 103 s against
/// a 15.0 s pre-fix baseline; this way they take 14.1 s, i.e. the conflict is free.
/// The price is a residual vacuity hole — an ego that left its lane would make the
/// antecedent false — which no cut-in spec can reach today, since the templates give the
/// ego no `lane_changes`, but which a future spec that did would silently re-open.
///
/// **The NPC ends in the lane of the ego.** The function has no argument for the target lane
/// of the NPC. `ScenarioSpec::validate` rejects an `enter_lead` spec whose NPC does not end
/// in the lane of the ego, because its `enforce`d `min_ttc` is never measured. Thus the
/// target lane is `ego_lane` for each spec that reaches this function.
///
/// **`exit_lead` uses the same term.** There the NPC starts in the lane of the ego, ahead,
/// and leaves it. `ExitLeadModel::validate` requires the start lanes to be one lane, thus the
/// antecedent is true at step 0, and the ego closes on the NPC until the NPC is out of the
/// lane. `ExitLeadModel::validate` also rejects a lane change of the ego.
///
/// **A pair on opposite paths is not valid.** `EnterLeadModel::validate` and
/// `ExitLeadModel::validate` require the relation `Parallel` (D9 (b)). An oncoming NPC that merges into the lane of the ego must
/// cross the ego, and after that it is not ahead. Thus this conflict is UNSAT for such a pair.
///
/// The two actors are on one path, and `Approaching`
/// compares `s` in the direction of travel. The ego is the follower on each path (D8 (c)).
fn cut_in_conflict(ego_id: &str, npc_id: &str, ego_lane: usize) -> LTLFormula {
    let both_in_lane = LTLFormula::Atom(Proposition::InLane {
        actor: npc_id.to_string(),
        lane: LaneRef::Index(ego_lane),
    })
    .and(LTLFormula::Atom(Proposition::InLane {
        actor: ego_id.to_string(),
        lane: LaneRef::Index(ego_lane),
    }));

    both_in_lane
        .implies(LTLFormula::Atom(Proposition::Approaching {
            follower: ego_id.to_string(),
            leader: npc_id.to_string(),
        }))
        .always()
}

/// Whether a safety atom already states the *safe* condition, or states the
/// *unsafe* one (so the safe condition is its negation).
///
/// Every safety atom below reduces to the same Enforce/Violate/
/// Ignore triple — `Enforce` keeps the safe formula, `Violate` demands its
/// negation eventually hold, `Ignore` adds nothing — except which of "the
/// atom" or "its negation" *is* the safe formula differs by atom. `Ttcgt`,
/// `DistanceGT`, `RectangularDistanceGT`, `VelocityLT` and `VelocityGT` all name
/// the safe condition directly (e.g. "TTC is greater than the minimum" is
/// safe). `RelativeVelocityGT` instead names the unsafe one — staying under
/// the limit is `NOT (relative velocity > max)` — so its polarity is
/// flipped. This type makes that one difference explicit at each call site
/// instead of six near-identical `match`es.
#[derive(Clone, Copy)]
enum AtomPolarity {
    /// The atom itself is the safe formula.
    Positive,
    /// The atom's negation is the safe formula.
    Negated,
}

/// The one real implementation behind every per-field safety constraint:
/// `atoms` holds one atom per actor (or pair) that the field bounds, and
/// `polarity` says whether the atom or its negation is the safe formula.
///
/// The field is a property of the scene, so the modes quantify over the
/// atoms as the docs promise (`docs/adversarial-generation.md`):
///
/// - `Enforce` is `G(safe)` for the scene, so one `G(safeᵢ)` per atom.
/// - `Violate` is `F(¬safe)` for the scene, so one `F(∨ᵢ ¬safeᵢ)`: one actor
///   (or pair) breaking the bound at one step is enough (SWT-26). One `F`
///   per atom would require every actor or pair to break it.
/// - `Ignore` adds nothing.
///
/// With no atoms (a pair field on a one-actor spec), nothing is asserted.
fn push_constraint(
    constraints: &mut Vec<LTLFormula>,
    mode: ConstraintMode,
    atoms: impl IntoIterator<Item = LTLFormula>,
    polarity: AtomPolarity,
) {
    let safe = |atom: LTLFormula| match polarity {
        AtomPolarity::Positive => atom,
        AtomPolarity::Negated => atom.negate(),
    };
    let breach = |atom: LTLFormula| match polarity {
        AtomPolarity::Positive => atom.negate(),
        AtomPolarity::Negated => atom,
    };
    match mode {
        ConstraintMode::Enforce => {
            constraints.extend(atoms.into_iter().map(|atom| safe(atom).always()));
        }
        ConstraintMode::Violate => {
            let breaches: Vec<_> = atoms.into_iter().map(breach).collect();
            if !breaches.is_empty() {
                constraints.push(LTLFormula::disjunction(breaches).eventually());
            }
        }
        ConstraintMode::Ignore => {}
    }
}

/// Every unordered actor pair of `spec`, in declaration order.
fn actor_pairs(spec: &ScenarioSpec) -> Vec<(&str, &str)> {
    spec.actors
        .iter()
        .enumerate()
        .flat_map(|(i, a1)| {
            spec.actors
                .iter()
                .skip(i + 1)
                .map(move |a2| (a1.id.as_str(), a2.id.as_str()))
        })
        .collect()
}

/// The longitudinal window inside which lateral separation between two actors
/// is a *safety* property, in metres (D11).
///
/// `min_lateral_distance` means `G( |dx| < W  =>  |dy| >= d )` for every actor
/// pair, vehicles and pedestrians alike. Without the guard the bound is
/// `|dy| >= d` at every step, and any pair that is ever in one lane breaks
/// it: a cut-in ends with the npc in the ego's lane, an overtake and a head-on
/// start the pair in one lane, and a crossing pedestrian passes through
/// `py_ego`. So an unguarded `enforce` was UNSAT on every built-in scenario
/// type (SWT-45). For the pedestrian it held only as an artifact of the
/// sampling rate: the largest `d` that could hold was the half-hop
/// `(v_ped × time_step) / 2` the pedestrian takes between two samples (SW-51).
/// Two actors that are far apart along the road can share a lane safely;
/// lateral clearance matters only while they are longitudinally close.
///
/// **Where the number comes from.** `min_ttc × the ego's declared top speed`
/// is the distance the ego can cover in its own time-to-collision budget, so
/// "longitudinally close" means "less than `min_ttc` away at the fastest the
/// spec allows". That is the notion of relevance `PedestrianTTCGT` uses
/// (`distance >= ttc · vx_ego`), with the *declared* speed bound in place of
/// the solver's `vx`, so the window is a constant: a product of two variables
/// would leave QF_LRA and break `Optimize`. The declared top speed is
/// `speed_limits.max()` when the ego sets `speed_limits`, because that bound holds
/// at every step. Else it is `initial_speed.max()` (D6).
///
/// **Floored at the pedestrian box's `threshold_x`** (`min_distance / 2`), so
/// a spec with `min_ttc: 0` still gets a window rather than a silently dropped
/// constraint. For a pedestrian pair, a window no wider than `threshold_x`
/// would make the guarded bound vacuous whenever the `min_distance` box is
/// enforced (the SW-22 "live but vacuous" failure mode). On the shipped
/// pedestrian examples `W` is 24.0 m against a `threshold_x` of 1.0 m
/// (`pedestrian_crossing.yaml`) and 18.0 m against 0.75 m
/// (`pedestrian_wide_road.yaml`).
///
/// The encoder ([`push_lateral_distance_bound`]) and the validator
/// (`scenario/metrics.rs`, `compute_validation_metrics`) both call this
/// function. Two copies of a number are one edit from disagreeing.
pub(crate) fn lateral_relevance_window(spec: &ScenarioSpec) -> Result<f64> {
    let ego = spec.ego().map_err(ScenarioGenError::InvalidSpec)?;
    // `speed_limits` holds at every step, so its max is the ego's top speed when the
    // ego sets it (D6). Without it, the start range is the only declared speed.
    let top_speed = ego
        .speed_limits
        .as_ref()
        .map_or_else(|| ego.initial_speed.max(), |limits| limits.max());
    // On a `t_junction` road only `merge_conflict` takes these keys, and it takes no
    // `min_lateral_distance`. Each other junction spec has neither key: the window is 0.
    let reachable_in_ttc = spec.min_ttc.unwrap_or(0.0) * top_speed;
    let box_threshold_x = spec.min_distance.unwrap_or(0.0) / spec.rules.pedestrian_box_divisors[0];
    Ok(reachable_in_ttc.max(box_threshold_x))
}

/// Lower `min_lateral_distance` over every actor pair, if the spec sets it.
///
/// The bound is guarded on longitudinal relevance, `|dx| < W => |dy| >= d`
/// with `W` from [`lateral_relevance_window`]. That implication is the box
/// `|dx| >= W OR |dy| >= d`, which is what
/// `RectangularDistanceGT { threshold_x: W, threshold_y: d }` lowers to
/// (`ltl/encode.rs`, both comparisons non-strict). `Violate` asserts its
/// negation, `|dx| < W AND |dy| < d`: a real near miss at one step.
pub(super) fn push_lateral_distance_bound(
    spec: &ScenarioSpec,
    constraints: &mut Vec<LTLFormula>,
) -> Result<()> {
    if let Some(min_lat_dist) = spec.min_lateral_distance {
        let window = lateral_relevance_window(spec)?;
        push_constraint(
            constraints,
            spec.constraint_modes.min_lateral_distance(),
            actor_pairs(spec).into_iter().map(|(a1, a2)| {
                LTLFormula::Atom(Proposition::RectangularDistanceGT {
                    actor1: a1.to_string(),
                    actor2: a2.to_string(),
                    threshold_x: window,
                    threshold_y: min_lat_dist,
                })
            }),
            AtomPolarity::Positive,
        );
    }
    Ok(())
}

/// Lower `max_relative_velocity` over every actor pair, and `max_velocity`
/// and `min_velocity` over every actor, for each one the spec sets.
///
/// The scenario types that override `generate_safety` call this too, so these
/// fields mean the same thing for every scenario type.
pub(super) fn push_speed_bounds(spec: &ScenarioSpec, constraints: &mut Vec<LTLFormula>) {
    // RelativeVelocityGT names the *unsafe* condition — staying under the
    // limit is `NOT (|vx1 - vx2| > max_relative_velocity)` — so this one is
    // `Negated`, not `Positive`.
    if let Some(max_rel_vel) = spec.max_relative_velocity {
        push_constraint(
            constraints,
            spec.constraint_modes.max_relative_velocity(),
            actor_pairs(spec).into_iter().map(|(a1, a2)| {
                LTLFormula::Atom(Proposition::RelativeVelocityGT {
                    actor1: a1.to_string(),
                    actor2: a2.to_string(),
                    velocity: max_rel_vel,
                })
            }),
            AtomPolarity::Negated,
        );
    }

    if let Some(max_vel) = spec.max_velocity {
        push_constraint(
            constraints,
            spec.constraint_modes.max_velocity(),
            spec.actors.iter().map(|actor| {
                LTLFormula::Atom(Proposition::VelocityLT {
                    actor: actor.id.clone(),
                    velocity: max_vel,
                })
            }),
            AtomPolarity::Positive,
        );
    }

    if let Some(min_vel) = spec.min_velocity {
        push_constraint(
            constraints,
            spec.constraint_modes.min_velocity(),
            spec.actors.iter().map(|actor| {
                LTLFormula::Atom(Proposition::VelocityGT {
                    actor: actor.id.clone(),
                    velocity: min_vel,
                })
            }),
            AtomPolarity::Positive,
        );
    }
}

/// Generate default safety constraints for all actor pairs
///
/// This function generates pairwise TTC and distance constraints based on
/// the constraint modes (Enforce/Violate/Ignore) specified in the scenario.
/// Also includes velocity and lateral distance constraints.
///
/// `Ttcgt` and `DistanceGT` go only on the pairs whose paths have a shared frame. On the
/// straight road this is each pair.
///
/// # Errors
/// `InvalidSpec` if the road does not compile.
fn generate_default_safety(spec: &ScenarioSpec) -> Result<LTLFormula> {
    let mut constraints = Vec::new();
    let graph = crate::road::lane_graph(spec)?;
    let paths = crate::solver::encoder::actor_paths(spec);
    let pairs: Vec<_> = actor_pairs(spec)
        .into_iter()
        .filter(|(a1, a2)| {
            graph
                .relation(&paths[*a1], &paths[*a2])
                .is_some_and(crate::road::PairRelation::has_shared_frame)
        })
        .collect();

    // A spec with no pair that has a shared frame needs neither key.
    let (min_ttc, min_distance) = if pairs.is_empty() {
        (0.0, 0.0)
    } else {
        (spec.straight_min_ttc()?, spec.straight_min_distance()?)
    };

    push_constraint(
        &mut constraints,
        spec.constraint_modes.min_ttc(),
        pairs.iter().map(|&(a1, a2)| {
            LTLFormula::Atom(Proposition::Ttcgt {
                actor1: a1.to_string(),
                actor2: a2.to_string(),
                ttc: min_ttc,
            })
        }),
        AtomPolarity::Positive,
    );

    push_constraint(
        &mut constraints,
        spec.constraint_modes.min_distance(),
        pairs.iter().map(|&(a1, a2)| {
            LTLFormula::Atom(Proposition::DistanceGT {
                actor1: a1.to_string(),
                actor2: a2.to_string(),
                distance: min_distance,
            })
        }),
        AtomPolarity::Positive,
    );

    push_lateral_distance_bound(spec, &mut constraints)?;
    push_speed_bounds(spec, &mut constraints);

    Ok(LTLFormula::conjunction(constraints))
}

/// Reject an actor with the role `pedestrian`. The scenario types that call this need a vehicle
/// (the role `npc`) or the ego. A pedestrian has no lane change, and the solver ignores it.
/// `family` is the scenario type name for the error text.
///
/// # Errors
/// `InvalidSpec` if the role of `actor` is `pedestrian`.
pub(super) fn reject_pedestrian(family: &str, actor: &ActorSpec) -> Result<()> {
    if actor.role == ActorRole::Pedestrian {
        return Err(ScenarioGenError::InvalidSpec(format!(
            "{family}: actor `{}` has the role {}, but {family} needs an actor with the role \
             npc (or the ego) in this place. Use `pedestrian_crossing` for a pedestrian",
            actor.id, actor.role
        )));
    }
    Ok(())
}

/// The first and the second actor of `spec`, from `behavior.first` and `behavior.second`.
/// `family` is the scenario type name for the error text.
///
/// # Errors
/// `InvalidSpec` if a key is missing, names no actor, or both keys name one actor.
pub(super) fn first_second_roles<'a>(
    family: &str,
    spec: &'a ScenarioSpec,
) -> Result<(&'a ActorSpec, &'a ActorSpec)> {
    two_roles(
        family,
        spec,
        ("first", spec.behavior.first.as_ref()),
        ("second", spec.behavior.second.as_ref()),
    )
}

/// The two actors that fill two role keys of `behavior`. Each role is a pair of the key name and
/// the actor id that the key holds. `family` is the scenario type name for the error text.
///
/// # Errors
/// `InvalidSpec` if an id is missing, names no actor, both roles name one actor, or an actor
/// has the role `pedestrian`.
pub(super) fn two_roles<'a>(
    family: &str,
    spec: &'a ScenarioSpec,
    (key_a, id_a): (&str, Option<&String>),
    (key_b, id_b): (&str, Option<&String>),
) -> Result<(&'a ActorSpec, &'a ActorSpec)> {
    let role = |key: &str, id: Option<&String>| {
        let id = id.ok_or_else(|| {
            ScenarioGenError::InvalidSpec(format!(
                "{family} requires `behavior.{key}`: the id of the actor in that role"
            ))
        })?;
        spec.actors.iter().find(|a| &a.id == id).ok_or_else(|| {
            ScenarioGenError::InvalidSpec(format!(
                "{family}: `behavior.{key}` is `{id}`, but no actor has that id"
            ))
        })
    };
    let a = role(key_a, id_a)?;
    let b = role(key_b, id_b)?;
    reject_pedestrian(family, a)?;
    reject_pedestrian(family, b)?;
    if a.id == b.id {
        return Err(ScenarioGenError::InvalidSpec(format!(
            "{family}: `behavior.{key_a}` and `behavior.{key_b}` are both `{}`; they must \
             name two actors",
            a.id
        )));
    }
    Ok((a, b))
}

/// `F ∧ X ¬F`: the first actor is in its zone at this step and out of it at the next step.
/// `first_in` is the atom "the first actor is in its zone".
pub(super) fn first_leaves(first_in: &LTLFormula) -> LTLFormula {
    first_in.clone().and(first_in.clone().negate().next())
}

/// `X(φ op X(φ op … X φ))` with `depth` nested `X`: `φ` at each of the next `depth` steps,
/// joined with `op`. Depth 0 gives `True`.
pub(super) fn nested_next(
    depth: usize,
    phi: &LTLFormula,
    op: fn(LTLFormula, LTLFormula) -> LTLFormula,
) -> LTLFormula {
    (0..depth)
        .fold(None, |inner: Option<LTLFormula>, _| {
            Some(match inner {
                None => phi.clone().next(),
                Some(inner) => op(phi.clone(), inner).next(),
            })
        })
        .unwrap_or(LTLFormula::True)
}

pub(crate) mod crossing_conflict;
pub(crate) mod enter_lead;
pub(crate) mod exit_lead;
pub(crate) mod longitudinal;
pub(crate) mod merge_conflict;
pub(crate) mod pass;
pub(crate) mod pedestrian_crossing;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::types::{ScenarioType, ValueOrRange};
    use crate::test_support::cut_in_left_spec;

    /// The window is `min_ttc` times the ego's top speed. `speed_limits` holds at
    /// every step, so its max is that top speed when the ego sets it (D6). The ego
    /// starts at 15 m/s and `min_ttc` is 3 s; `min_distance / 2` is 2.5 m.
    #[test]
    fn test_lateral_relevance_window_uses_ego_speed_limits() {
        for (speed_limits, expected) in [(None, 45.0), (Some([10.0, 20.0]), 60.0)] {
            let mut spec = cut_in_left_spec();
            spec.actors[0].speed_limits = speed_limits.map(ValueOrRange::Range);
            let Ok(window) = lateral_relevance_window(&spec) else {
                panic!("the spec has an ego, so the window must exist");
            };
            assert!(
                (window - expected).abs() < 1e-9,
                "speed_limits {speed_limits:?}: window {window}, expected {expected}"
            );
        }
    }

    /// A pedestrian cannot fill the second actor of these four types: the solver would ignore
    /// its lane change and report a spec that does not hold. The message names the scenario
    /// type, the actor and the role.
    #[test]
    fn test_pedestrian_is_rejected_as_second_actor() {
        use crate::test_support::pass_spec;

        let with_type = |scenario_type| ScenarioSpec {
            scenario_type,
            ..cut_in_left_spec()
        };
        let cases = [
            ("enter_lead", with_type(ScenarioType::EnterLead)),
            ("exit_lead", with_type(ScenarioType::ExitLead)),
            ("longitudinal", with_type(ScenarioType::Longitudinal)),
            ("pass", pass_spec()),
        ];
        for (family, mut spec) in cases {
            spec.actors[1].role = ActorRole::Pedestrian;
            let message = match spec.scenario_type.get_model().validate(&spec) {
                Ok(()) => panic!("{family}: a pedestrian as second actor must be rejected"),
                Err(error) => error.to_string(),
            };
            for needle in [family, "`npc`", "the role pedestrian"] {
                assert!(
                    message.contains(needle),
                    "{family}: the message must contain `{needle}`, got: {message}"
                );
            }
        }
    }
}
