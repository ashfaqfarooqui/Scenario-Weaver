//! Turn-across-path scenario model.
//!
//! On a `t_junction` road, the ego comes from the stem and turns left onto the north arm (path
//! `left_turn`). An NPC comes from the north arm and goes straight to the south (path
//! `straight_sb`). The two paths have the relation `Crossing`: no shared frame, and one
//! conflict zone on each path. The NPC passes its zone first, and the ego enters its zone a
//! post-encroachment time (PET) later.
//!
//! The formulas use the present atoms only (DESIGN.md, *Zone order and PET*). `E` is
//! `InLane(ego, Z_ego)` and `N` is `InLane(npc, Z_npc)`, with the zone of each path:
//!
//! - Exclusion: `G ¬(E ∧ N)`.
//! - Order: `G (E → Past)`. `Past` is `InLane` on one of the lanes of the NPC path after its
//!   zone.
//! - PET of `k` steps or more: `G ((N ∧ X ¬N) → X(¬E ∧ X(¬E ∧ …)))`, with `k` nested `X`.
//!   The step after the last step of the NPC in its zone and the first step of the ego in its
//!   zone are `k` steps apart or more.
//! - PET of `m` steps or less: `G ((N ∧ X ¬N) → X(E ∨ X(E ∨ …)))`, with `m + 1` nested `X`.

use std::collections::BTreeMap;

use crate::dsl::types::{ActorRole, ScenarioSpec};
use crate::error::{Result, ScenarioGenError};
use crate::ltl::formula::{LTLFormula, LaneRef, Proposition};
use crate::road::{LaneGraph, PairRelation, PathId, Zone};
use crate::scenarios::{push_constraint, push_speed_bounds, AtomPolarity, ScenarioModel};

/// The path of the ego: from the stem, a left turn onto the north arm.
const EGO_PATH: &str = "left_turn";
/// The path of each NPC: from the north arm, straight to the south arm.
const NPC_PATH: &str = "straight_sb";

/// A lane that starts closer than this to the end of a zone is after the zone.
const AFTER_ZONE_TOL: f64 = 1e-6;

/// Turn-across-path scenario model.
pub(crate) struct TurnAcrossPathModel;

/// The atoms of the zone formulas, for one ego and one NPC.
struct ZoneAtoms {
    /// The ego is in its zone.
    ego_in: LTLFormula,
    /// The NPC is in its zone.
    npc_in: LTLFormula,
    /// The NPC is on a lane of its path after its zone.
    npc_past: LTLFormula,
}

impl ScenarioModel for TurnAcrossPathModel {
    fn validate(&self, spec: &ScenarioSpec) -> Result<()> {
        let roles: Vec<ActorRole> = spec.actors.iter().map(|a| a.role).collect();
        if roles.len() != 2 || !roles.contains(&ActorRole::Ego) || !roles.contains(&ActorRole::Npc)
        {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "turn_across_path requires exactly 2 actors, one ego and one npc, found {}",
                spec.actors.len()
            )));
        }
        if spec.pet.is_none() {
            return Err(ScenarioGenError::InvalidSpec(
                "turn_across_path requires `pet: { min: <s> }`, the minimum post-encroachment \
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
                    "turn_across_path takes no `{key}`: the paths of the ego and the npc \
                     cross and have no shared frame"
                )));
            }
        }
        Ok(())
    }

    /// The ego is on `left_turn`. Each other actor is on `straight_sb` (D6).
    fn actor_paths(&self, spec: &ScenarioSpec) -> BTreeMap<String, PathId> {
        spec.actors
            .iter()
            .map(|a| {
                let path = if a.role == ActorRole::Ego {
                    EGO_PATH
                } else {
                    NPC_PATH
                };
                (a.id.clone(), path.to_string())
            })
            .collect()
    }

    fn actor_zones(&self, spec: &ScenarioSpec) -> Result<BTreeMap<String, Zone>> {
        let (ego, npc) = ego_and_npc(spec)?;
        let (ego_zone, npc_zone) = zones(&crate::road::lane_graph(spec)?)?;
        Ok(BTreeMap::from([(ego, ego_zone), (npc, npc_zone)]))
    }

    /// Both actors reach their zones, and the PET is at most `pet.max` if the YAML gives it.
    /// Without the two `F`, an actor that stops before its zone makes each `G` of the safety
    /// set true with no conflict.
    fn generate_ltl(&self, spec: &ScenarioSpec) -> Result<LTLFormula> {
        let atoms = zone_atoms(spec)?;
        let mut behaviour = vec![
            atoms.npc_in.clone().eventually(),
            atoms.ego_in.clone().eventually(),
        ];
        if let Some(max_steps) = spec.pet.and_then(|pet| pet.max_steps(spec.time_step)) {
            let enters = nested_next(max_steps + 1, &atoms.ego_in, LTLFormula::or);
            behaviour.push(npc_leaves(&atoms).implies(enters).always());
        }
        Ok(LTLFormula::conjunction(behaviour))
    }

    /// The zone formulas, each through `push_constraint`:
    ///
    /// - `constraint_modes.min_distance`: exclusion and order.
    /// - `constraint_modes.min_ttc`: the PET minimum.
    ///
    /// The speed keys apply as for each other scenario type.
    fn generate_safety(&self, spec: &ScenarioSpec) -> Result<LTLFormula> {
        let atoms = zone_atoms(spec)?;
        let mut constraints = Vec::new();

        let exclusion = atoms.ego_in.clone().and(atoms.npc_in.clone()).negate();
        let order = atoms.ego_in.clone().implies(atoms.npc_past.clone());
        push_constraint(
            &mut constraints,
            spec.constraint_modes.min_distance(),
            [exclusion, order],
            AtomPolarity::Positive,
        );

        let min_steps = spec.pet.map_or(0, |pet| pet.min_steps(spec.time_step));
        let ego_out = atoms.ego_in.clone().negate();
        let pet = npc_leaves(&atoms).implies(nested_next(min_steps, &ego_out, LTLFormula::and));
        push_constraint(
            &mut constraints,
            spec.constraint_modes.min_ttc(),
            [pet],
            AtomPolarity::Positive,
        );

        push_speed_bounds(spec, &mut constraints);
        Ok(LTLFormula::conjunction(constraints))
    }
}

/// The ids of the ego and of the one NPC.
fn ego_and_npc(spec: &ScenarioSpec) -> Result<(String, String)> {
    let ego = spec.ego().map_err(ScenarioGenError::InvalidSpec)?;
    let npc = spec.npcs().first().map(|a| a.id.clone()).ok_or_else(|| {
        ScenarioGenError::InvalidSpec("turn_across_path requires one npc".to_string())
    })?;
    Ok((ego.id.clone(), npc))
}

/// The zone of the ego path and the zone of the NPC path.
fn zones(graph: &LaneGraph) -> Result<(Zone, Zone)> {
    match graph.relation(EGO_PATH, NPC_PATH) {
        Some(PairRelation::Crossing { zone_a, zone_b }) => Ok((zone_a.clone(), zone_b.clone())),
        relation => Err(ScenarioGenError::InvalidSpec(format!(
            "turn_across_path needs the paths `{EGO_PATH}` and `{NPC_PATH}` to cross, but \
             their relation is {}",
            relation.map_or("unknown", PairRelation::kind)
        ))),
    }
}

fn zone_atoms(spec: &ScenarioSpec) -> Result<ZoneAtoms> {
    let (ego, npc) = ego_and_npc(spec)?;
    let graph = crate::road::lane_graph(spec)?;
    let (ego_zone, npc_zone) = zones(&graph)?;
    let in_lane = |actor: &str, lane: &str| {
        LTLFormula::Atom(Proposition::InLane {
            actor: actor.to_string(),
            lane: LaneRef::Named(lane.to_string()),
        })
    };
    let after_zone: Vec<LTLFormula> = graph
        .path(NPC_PATH)
        .map(|path| path.lanes.as_slice())
        .unwrap_or_default()
        .iter()
        .filter(|band| band.s.lo >= npc_zone.s.hi - AFTER_ZONE_TOL)
        .map(|band| in_lane(&npc, &band.lane))
        .collect();
    Ok(ZoneAtoms {
        ego_in: in_lane(&ego, &ego_zone.name),
        npc_in: in_lane(&npc, &npc_zone.name),
        npc_past: LTLFormula::disjunction(after_zone),
    })
}

/// `N ∧ X ¬N`: the NPC is in its zone at this step and out of it at the next step.
fn npc_leaves(atoms: &ZoneAtoms) -> LTLFormula {
    atoms
        .npc_in
        .clone()
        .and(atoms.npc_in.clone().negate().next())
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
