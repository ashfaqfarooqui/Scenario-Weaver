//! The `crossing_conflict` family: the paths of two actors cross.
//!
//! The YAML gives the path of each actor with the actor key `path:`. The two paths must have
//! the relation `Crossing`: no shared frame, and one conflict zone on each path. The YAML also
//! names the two roles at the top level (D20 (a)): `behavior.first` passes its zone first, and
//! `behavior.second` enters its zone a post-encroachment time (PET) later. The CRUISE base
//! scenarios are the intersection conflicts of two paths that cross, for example
//! `left_turn_with_obj_from_left_passing_straight_intersecting`.
//!
//! The formulas use the present atoms only (DESIGN.md, *Zone order and PET*). `S` is
//! `InLane(second, Z_second)` and `F` is `InLane(first, Z_first)`, with the zone of each path:
//!
//! - Exclusion: `G ¬(S ∧ F)`.
//! - Order: `G (S → Past)`. `Past` is `InLane` on one of the lanes of the path of the first
//!   actor after its zone.
//! - PET of `k` steps or more: `G ((F ∧ X ¬F) → X(¬S ∧ X(¬S ∧ …)))`, with `k` nested `X`.
//!   The step after the last step of the first actor in its zone and the first step of the
//!   second actor in its zone are `k` steps apart or more.
//! - PET of `m` steps or less: `G ((F ∧ X ¬F) → X(S ∨ X(S ∨ …)))`, with `m + 1` nested `X`.

use std::collections::BTreeMap;

use crate::dsl::types::{ActorRole, ActorSpec, ScenarioSpec};
use crate::error::{Result, ScenarioGenError};
use crate::ltl::formula::{LTLFormula, LaneRef, Proposition};
use crate::road::{LaneGraph, PairRelation, Zone};
use crate::scenarios::{push_constraint, push_speed_bounds, AtomPolarity, ScenarioModel};

/// A lane that starts closer than this to the end of a zone is after the zone.
const AFTER_ZONE_TOL: f64 = 1e-6;

/// The `crossing_conflict` scenario model.
pub(crate) struct CrossingConflictModel;

/// The atoms of the zone formulas, for the first and the second actor.
struct ZoneAtoms {
    /// The second actor is in its zone.
    second_in: LTLFormula,
    /// The first actor is in its zone.
    first_in: LTLFormula,
    /// The first actor is on a lane of its path after its zone.
    first_past: LTLFormula,
}

/// The first and the second actor of `spec`, from `behavior.first` and `behavior.second`.
///
/// # Errors
/// `InvalidSpec` if a key is missing, names no actor, or both keys name one actor.
fn roles(spec: &ScenarioSpec) -> Result<(&ActorSpec, &ActorSpec)> {
    let role = |key: &str, id: Option<&String>| {
        let id = id.ok_or_else(|| {
            ScenarioGenError::InvalidSpec(format!(
                "crossing_conflict requires `behavior.{key}`: the id of the actor in that role"
            ))
        })?;
        spec.actors.iter().find(|a| &a.id == id).ok_or_else(|| {
            ScenarioGenError::InvalidSpec(format!(
                "crossing_conflict: `behavior.{key}` is `{id}`, but no actor has that id"
            ))
        })
    };
    let first = role("first", spec.behavior.first.as_ref())?;
    let second = role("second", spec.behavior.second.as_ref())?;
    if first.id == second.id {
        return Err(ScenarioGenError::InvalidSpec(format!(
            "crossing_conflict: `behavior.first` and `behavior.second` are both `{}`; they must \
             name two actors",
            first.id
        )));
    }
    Ok((first, second))
}

/// The conflict zone of the first actor and of the second actor, each on its own path, and
/// the path of the first actor.
///
/// # Errors
/// `InvalidSpec` if the two paths do not have the relation `Crossing`. The message names the
/// two paths and the relation that the road compiler found.
fn zones(
    spec: &ScenarioSpec,
    graph: &LaneGraph,
    first: &ActorSpec,
    second: &ActorSpec,
) -> Result<(Zone, Zone, String)> {
    let paths = CrossingConflictModel.actor_paths(spec);
    let (first_path, second_path) = (&paths[&first.id], &paths[&second.id]);
    match graph.relation(first_path, second_path) {
        Some(PairRelation::Crossing { zone_a, zone_b }) => {
            Ok((zone_a.clone(), zone_b.clone(), first_path.clone()))
        }
        relation => Err(ScenarioGenError::InvalidSpec(format!(
            "crossing_conflict needs the paths of `{}` and `{}` to cross (relation Crossing), \
             but their paths `{first_path}` and `{second_path}` have the relation {}",
            first.id,
            second.id,
            relation.map_or("unknown", PairRelation::kind)
        ))),
    }
}

impl ScenarioModel for CrossingConflictModel {
    fn validate(&self, spec: &ScenarioSpec) -> Result<()> {
        let roles_of_actors: Vec<ActorRole> = spec.actors.iter().map(|a| a.role).collect();
        if roles_of_actors.len() != 2
            || !roles_of_actors.contains(&ActorRole::Ego)
            || !roles_of_actors.contains(&ActorRole::Npc)
        {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "crossing_conflict requires exactly 2 actors, one ego and one npc, found {}",
                spec.actors.len()
            )));
        }
        if spec.pet.is_none() {
            return Err(ScenarioGenError::InvalidSpec(
                "crossing_conflict requires `pet: { min: <s> }`, the minimum post-encroachment \
                 time"
                    .to_string(),
            ));
        }
        // These two keys lower to pair atoms that need a shared frame. The two paths cross
        // and have none.
        for (key, set) in [
            ("min_lateral_distance", spec.min_lateral_distance.is_some()),
            (
                "max_relative_velocity",
                spec.max_relative_velocity.is_some(),
            ),
        ] {
            if set {
                return Err(ScenarioGenError::InvalidSpec(format!(
                    "crossing_conflict takes no `{key}`: the paths of the two actors cross and \
                     have no shared frame"
                )));
            }
        }
        let (first, second) = roles(spec)?;
        zones(spec, &crate::road::lane_graph(spec)?, first, second)?;
        Ok(())
    }

    fn actor_zones(&self, spec: &ScenarioSpec) -> Result<BTreeMap<String, Zone>> {
        let (first, second) = roles(spec)?;
        let graph = crate::road::lane_graph(spec)?;
        let (first_zone, second_zone, _) = zones(spec, &graph, first, second)?;
        Ok(BTreeMap::from([
            (second.id.clone(), second_zone),
            (first.id.clone(), first_zone),
        ]))
    }

    /// Both actors reach their zones, and the PET is at most `pet.max` if the YAML gives it.
    /// Without the two `F`, an actor that stops before its zone makes each `G` of the safety
    /// set true with no conflict.
    fn generate_ltl(&self, spec: &ScenarioSpec) -> Result<LTLFormula> {
        let atoms = zone_atoms(spec)?;
        let mut behaviour = vec![
            atoms.first_in.clone().eventually(),
            atoms.second_in.clone().eventually(),
        ];
        if let Some(max_steps) = spec.pet.and_then(|pet| pet.max_steps(spec.time_step)) {
            let enters = nested_next(max_steps + 1, &atoms.second_in, LTLFormula::or);
            behaviour.push(first_leaves(&atoms).implies(enters).always());
        }
        Ok(LTLFormula::conjunction(behaviour))
    }

    /// The zone formulas, each through `push_constraint`:
    ///
    /// - `constraint_modes.zone_order`: exclusion and order.
    /// - `constraint_modes.pet`: the PET minimum.
    ///
    /// The speed keys apply as for each other scenario type.
    fn generate_safety(&self, spec: &ScenarioSpec) -> Result<LTLFormula> {
        let atoms = zone_atoms(spec)?;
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

        push_speed_bounds(spec, &mut constraints);
        Ok(LTLFormula::conjunction(constraints))
    }
}

fn zone_atoms(spec: &ScenarioSpec) -> Result<ZoneAtoms> {
    let (first, second) = roles(spec)?;
    let graph = crate::road::lane_graph(spec)?;
    let (first_zone, second_zone, first_path) = zones(spec, &graph, first, second)?;
    let in_lane = |actor: &str, lane: &str| {
        LTLFormula::Atom(Proposition::InLane {
            actor: actor.to_string(),
            lane: LaneRef::Named(lane.to_string()),
        })
    };
    let after_zone: Vec<LTLFormula> = graph
        .path(&first_path)
        .map(|path| path.lanes.as_slice())
        .unwrap_or_default()
        .iter()
        .filter(|band| band.s.lo >= first_zone.s.hi - AFTER_ZONE_TOL)
        .map(|band| in_lane(&first.id, &band.lane))
        .collect();
    Ok(ZoneAtoms {
        second_in: in_lane(&second.id, &second_zone.name),
        first_in: in_lane(&first.id, &first_zone.name),
        first_past: LTLFormula::disjunction(after_zone),
    })
}

/// `F ∧ X ¬F`: the first actor is in its zone at this step and out of it at the next step.
fn first_leaves(atoms: &ZoneAtoms) -> LTLFormula {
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
