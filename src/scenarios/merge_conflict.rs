//! The `merge_conflict` family: the paths of two actors merge.
//!
//! The YAML gives the path of each actor with the actor key `path:`. The two paths must have
//! the relation `Merge`: they share their lanes from a merge point on each path to the end.
//! The YAML also names the two roles at the top level (D20 (a)): `behavior.first` passes the
//! merge point first, and `behavior.second` follows it. The CRUISE base scenarios are the
//! merging conflicts (`merging_following_conflict`), for example
//! `left_turn_with_obj_from_right_passing_straight`.
//!
//! The measure is D22 (A). It uses the present atoms only:
//!
//! - Before the merge point, the lane bands of the two paths overlap
//!   (`LaneGraph::pre_merge_zones`). The overlap is one zone on each path, and each zone ends
//!   at the merge point. The zone formulas are the formulas of `crossing_conflict`, with
//!   `S` = `InLane(second, Z_second)` and `F` = `InLane(first, Z_first)`:
//!   - Exclusion: `G ¬(S ∧ F)`.
//!   - Order: `G (S → Past_first)`. `Past_x` is `InLane` on one of the lanes of the path of
//!     `x` from its merge point.
//!   - PET of `k` steps or more: `G ((F ∧ X ¬F) → X(¬S ∧ X(¬S ∧ …)))`, with `k` nested `X`.
//!   - PET of `m` steps or less: `G ((F ∧ X ¬F) → X(S ∨ X(S ∨ …)))`, with `m + 1` nested `X`.
//! - After the merge point, the two actors share the frame `PairFrame::Merge`. There the gap
//!   is at least `min_distance` (`G DistanceGT`). If the YAML gives `min_ttc`, the TTC is at
//!   least `min_ttc` (`G Ttcgt`), and the second actor closes on the first actor at each step
//!   at which both are past their merge points:
//!   `G ((Past_first ∧ Past_second) → Approaching(second, first))`. Without this conflict,
//!   an `enforce`d `min_ttc` is vacuous (see `cut_in_conflict` in `src/scenarios/mod.rs`).

use std::collections::BTreeMap;

use crate::dsl::types::{ActorRole, ActorSpec, ScenarioSpec};
use crate::error::{Result, ScenarioGenError};
use crate::ltl::formula::{LTLFormula, LaneRef, Proposition};
use crate::road::{LaneGraph, PairRelation, Zone};
use crate::scenarios::{push_constraint, push_speed_bounds, AtomPolarity, ScenarioModel};

/// A lane that starts closer than this to the merge point is after the merge point.
const AFTER_POINT_TOL: f64 = 1e-6;

/// The `merge_conflict` scenario model.
pub(crate) struct MergeConflictModel;

/// The atoms of the merge formulas, for the first and the second actor.
struct MergeAtoms {
    /// The id of the first actor.
    first: String,
    /// The id of the second actor.
    second: String,
    /// The first actor is in its zone before the merge point.
    first_in: LTLFormula,
    /// The second actor is in its zone before the merge point.
    second_in: LTLFormula,
    /// The first actor is on a lane of its path from its merge point.
    first_past: LTLFormula,
    /// The second actor is on a lane of its path from its merge point.
    second_past: LTLFormula,
}

/// The first and the second actor of `spec`, from `behavior.first` and `behavior.second`.
///
/// # Errors
/// `InvalidSpec` if a key is missing, names no actor, or both keys name one actor.
fn roles(spec: &ScenarioSpec) -> Result<(&ActorSpec, &ActorSpec)> {
    let role = |key: &str, id: Option<&String>| {
        let id = id.ok_or_else(|| {
            ScenarioGenError::InvalidSpec(format!(
                "merge_conflict requires `behavior.{key}`: the id of the actor in that role"
            ))
        })?;
        spec.actors.iter().find(|a| &a.id == id).ok_or_else(|| {
            ScenarioGenError::InvalidSpec(format!(
                "merge_conflict: `behavior.{key}` is `{id}`, but no actor has that id"
            ))
        })
    };
    let first = role("first", spec.behavior.first.as_ref())?;
    let second = role("second", spec.behavior.second.as_ref())?;
    if first.id == second.id {
        return Err(ScenarioGenError::InvalidSpec(format!(
            "merge_conflict: `behavior.first` and `behavior.second` are both `{}`; they must \
             name two actors",
            first.id
        )));
    }
    Ok((first, second))
}

/// The paths of the two roles, their merge points and their zones before the merge points.
struct Merge {
    first_path: String,
    second_path: String,
    first_point: f64,
    second_point: f64,
    first_zone: Zone,
    second_zone: Zone,
}

/// The [`Merge`] of the first and the second actor.
///
/// # Errors
/// `InvalidSpec` if the two paths do not have the relation `Merge`, or if their lane bands do
/// not overlap before the merge point. The message names the two paths and the relation that
/// the road compiler found.
fn merge(
    spec: &ScenarioSpec,
    graph: &LaneGraph,
    first: &ActorSpec,
    second: &ActorSpec,
) -> Result<Merge> {
    let paths = MergeConflictModel.actor_paths(spec);
    let (first_path, second_path) = (&paths[&first.id], &paths[&second.id]);
    let relation = graph.relation(first_path, second_path);
    let Some(&PairRelation::Merge { point_a, point_b }) = relation else {
        return Err(ScenarioGenError::InvalidSpec(format!(
            "merge_conflict needs the paths of `{}` and `{}` to merge (relation Merge), but \
             their paths `{first_path}` and `{second_path}` have the relation {}",
            first.id,
            second.id,
            relation.map_or("unknown", PairRelation::kind)
        )));
    };
    let (first_zone, second_zone) =
        graph
            .pre_merge_zones(first_path, second_path)
            .ok_or_else(|| {
                ScenarioGenError::InvalidSpec(format!(
                    "merge_conflict: the lanes of the paths `{first_path}` and `{second_path}` do \
                 not overlap before the merge point, thus the pair has no zone for the PET"
                ))
            })?;
    Ok(Merge {
        first_path: first_path.clone(),
        second_path: second_path.clone(),
        first_point: point_a,
        second_point: point_b,
        first_zone,
        second_zone,
    })
}

impl ScenarioModel for MergeConflictModel {
    fn validate(&self, spec: &ScenarioSpec) -> Result<()> {
        let roles_of_actors: Vec<ActorRole> = spec.actors.iter().map(|a| a.role).collect();
        if roles_of_actors.len() != 2
            || !roles_of_actors.contains(&ActorRole::Ego)
            || !roles_of_actors.contains(&ActorRole::Npc)
        {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "merge_conflict requires exactly 2 actors, one ego and one npc, found {}",
                spec.actors.len()
            )));
        }
        for (key, set, meaning) in [
            (
                "pet",
                spec.pet.is_some(),
                "pet: { min: <s> }`, the minimum post-encroachment time before the merge point",
            ),
            (
                "min_distance",
                spec.min_distance.is_some(),
                "min_distance: <m>`, the minimum gap after the merge point",
            ),
        ] {
            if !set {
                return Err(ScenarioGenError::InvalidSpec(format!(
                    "merge_conflict requires `{key}`: `{meaning}"
                )));
            }
        }
        // These two keys lower to pair atoms at each step. The two actors share a frame only
        // after the merge point, and the validator reads these keys at each step.
        for (key, set) in [
            ("min_lateral_distance", spec.min_lateral_distance.is_some()),
            (
                "max_relative_velocity",
                spec.max_relative_velocity.is_some(),
            ),
        ] {
            if set {
                return Err(ScenarioGenError::InvalidSpec(format!(
                    "merge_conflict takes no `{key}`: the two actors share a frame only after \
                     the merge point"
                )));
            }
        }
        let (first, second) = roles(spec)?;
        merge(spec, &crate::road::lane_graph(spec)?, first, second)?;
        Ok(())
    }

    fn actor_zones(&self, spec: &ScenarioSpec) -> Result<BTreeMap<String, Zone>> {
        let (first, second) = roles(spec)?;
        let graph = crate::road::lane_graph(spec)?;
        let merge = merge(spec, &graph, first, second)?;
        Ok(BTreeMap::from([
            (second.id.clone(), merge.second_zone),
            (first.id.clone(), merge.first_zone),
        ]))
    }

    /// Both actors reach their zones, and both pass their merge points. The PET is at most
    /// `pet.max` if the YAML gives it. Without the four `F`, an actor that stops before the
    /// merge point makes each `G` of the safety set true with no conflict.
    fn generate_ltl(&self, spec: &ScenarioSpec) -> Result<LTLFormula> {
        let atoms = merge_atoms(spec)?;
        let mut behaviour = vec![
            atoms.first_in.clone().eventually(),
            atoms.second_in.clone().eventually(),
            atoms.first_past.clone().eventually(),
            atoms.second_past.clone().eventually(),
        ];
        if let Some(max_steps) = spec.pet.and_then(|pet| pet.max_steps(spec.time_step)) {
            let enters = nested_next(max_steps + 1, &atoms.second_in, LTLFormula::or);
            behaviour.push(first_leaves(&atoms).implies(enters).always());
        }
        Ok(LTLFormula::conjunction(behaviour))
    }

    /// The merge formulas, each through `push_constraint`:
    ///
    /// - `constraint_modes.zone_order`: exclusion and order before the merge point.
    /// - `constraint_modes.pet`: the PET minimum before the merge point.
    /// - `constraint_modes.min_distance`: the gap after the merge point.
    /// - `constraint_modes.min_ttc`: the TTC after the merge point, if the YAML gives
    ///   `min_ttc`. Then the second actor also closes on the first actor after the point.
    ///
    /// The speed keys apply as for each other scenario type.
    fn generate_safety(&self, spec: &ScenarioSpec) -> Result<LTLFormula> {
        let atoms = merge_atoms(spec)?;
        let mut constraints = Vec::new();

        let exclusion = atoms.second_in.clone().and(atoms.first_in.clone()).negate();
        let order = atoms.second_in.clone().implies(atoms.first_past.clone());
        push_constraint(
            &mut constraints,
            spec.constraint_modes.zone_order(),
            [exclusion, order],
            AtomPolarity::Positive,
        );

        let min_steps = spec.pet.map_or(0, |pet| pet.min_steps(spec.time_step));
        let second_out = atoms.second_in.clone().negate();
        let pet =
            first_leaves(&atoms).implies(nested_next(min_steps, &second_out, LTLFormula::and));
        push_constraint(
            &mut constraints,
            spec.constraint_modes.pet(),
            [pet],
            AtomPolarity::Positive,
        );

        push_constraint(
            &mut constraints,
            spec.constraint_modes.min_distance(),
            [LTLFormula::Atom(Proposition::DistanceGT {
                actor1: atoms.second.clone(),
                actor2: atoms.first.clone(),
                distance: spec.straight_min_distance()?,
            })],
            AtomPolarity::Positive,
        );

        if let Some(min_ttc) = spec.min_ttc {
            let both_past = atoms.first_past.clone().and(atoms.second_past.clone());
            let approaching = LTLFormula::Atom(Proposition::Approaching {
                follower: atoms.second.clone(),
                leader: atoms.first.clone(),
            });
            constraints.push(both_past.implies(approaching).always());
            push_constraint(
                &mut constraints,
                spec.constraint_modes.min_ttc(),
                [LTLFormula::Atom(Proposition::Ttcgt {
                    actor1: atoms.second.clone(),
                    actor2: atoms.first.clone(),
                    ttc: min_ttc,
                })],
                AtomPolarity::Positive,
            );
        }

        push_speed_bounds(spec, &mut constraints);
        Ok(LTLFormula::conjunction(constraints))
    }
}

fn merge_atoms(spec: &ScenarioSpec) -> Result<MergeAtoms> {
    let (first, second) = roles(spec)?;
    let graph = crate::road::lane_graph(spec)?;
    let merge = merge(spec, &graph, first, second)?;
    let in_lane = |actor: &str, lane: &str| {
        LTLFormula::Atom(Proposition::InLane {
            actor: actor.to_string(),
            lane: LaneRef::Named(lane.to_string()),
        })
    };
    // `InLane` on each lane of `path` from `point` on.
    let past = |actor: &str, path: &str, point: f64| {
        let lanes = graph
            .path(path)
            .map(|path| path.lanes.as_slice())
            .unwrap_or_default()
            .iter()
            .filter(|band| band.s.lo >= point - AFTER_POINT_TOL)
            .map(|band| in_lane(actor, &band.lane))
            .collect();
        LTLFormula::disjunction(lanes)
    };
    Ok(MergeAtoms {
        first: first.id.clone(),
        second: second.id.clone(),
        first_in: in_lane(&first.id, &merge.first_zone.name),
        second_in: in_lane(&second.id, &merge.second_zone.name),
        first_past: past(&first.id, &merge.first_path, merge.first_point),
        second_past: past(&second.id, &merge.second_path, merge.second_point),
    })
}

/// `F ∧ X ¬F`: the first actor is in its zone at this step and out of it at the next step.
fn first_leaves(atoms: &MergeAtoms) -> LTLFormula {
    atoms
        .first_in
        .clone()
        .and(atoms.first_in.clone().negate().next())
}

/// `X(φ op X(φ op … X φ))` with `depth` nested `X`: `φ` at each of the next `depth` steps,
/// joined with `op`. Depth 0 gives `True`.
fn nested_next(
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
