//! The check of the pair atoms of a formula against the pair relations of the lane graph.
//!
//! A pair atom reads the `s` of two actors on one frame. Only a pair relation with a shared
//! frame gives that frame. Thus a pair atom on a pair with no shared frame has no meaning,
//! and the check stops with an error before the encoder runs (DESIGN.md, *Failure
//! behaviour*).

use std::collections::BTreeMap;

use crate::ltl::formula::{LTLFormula, LaneRef, Proposition};
use crate::road::{Interval, LaneGraph, PairRelation, PathId};

/// What a pair atom needs from the relation of the paths of its two actors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Needs {
    /// `Parallel`, `Merge` or `Opposing`: a shared `s` frame.
    SharedFrame,
    /// `Parallel` only. The pedestrian atoms also read `d` on the road cross-section.
    Parallel,
}

impl Needs {
    fn holds(self, relation: &PairRelation) -> bool {
        match self {
            Needs::SharedFrame => relation.has_shared_frame(),
            Needs::Parallel => matches!(relation, PairRelation::Parallel { .. }),
        }
    }

    fn describe(self) -> &'static str {
        match self {
            Needs::SharedFrame => "a shared frame (Parallel, Merge or Opposing)",
            Needs::Parallel => "the relation Parallel",
        }
    }
}

/// The name, the two actors and the need of a pair atom. `None` for an atom on one actor.
///
/// This `match` has no wildcard arm. A new `Proposition` variant must name its pair here.
fn pair_atom(prop: &Proposition) -> Option<(&'static str, &str, &str, Needs)> {
    match prop {
        Proposition::InLane { .. }
        | Proposition::OnSidewalk { .. }
        | Proposition::CrossingRoad { .. }
        | Proposition::VelocityGT { .. }
        | Proposition::VelocityLT { .. } => None,
        Proposition::Ahead { actor1, actor2 } => {
            Some(("Ahead", actor1, actor2, Needs::SharedFrame))
        }
        Proposition::DistanceGT { actor1, actor2, .. } => {
            Some(("DistanceGT", actor1, actor2, Needs::SharedFrame))
        }
        Proposition::Ttcgt { actor1, actor2, .. } => {
            Some(("Ttcgt", actor1, actor2, Needs::SharedFrame))
        }
        Proposition::Approaching { follower, leader } => {
            Some(("Approaching", follower, leader, Needs::SharedFrame))
        }
        Proposition::RectangularDistanceGT { actor1, actor2, .. } => {
            Some(("RectangularDistanceGT", actor1, actor2, Needs::SharedFrame))
        }
        Proposition::RelativeVelocityGT { actor1, actor2, .. } => {
            Some(("RelativeVelocityGT", actor1, actor2, Needs::SharedFrame))
        }
        Proposition::PedestrianTTCGT {
            ego, pedestrian, ..
        } => Some(("PedestrianTTCGT", ego, pedestrian, Needs::Parallel)),
        Proposition::PedestrianTTCGuard { ego, pedestrian } => {
            Some(("PedestrianTTCGuard", ego, pedestrian, Needs::Parallel))
        }
    }
}

/// Check each pair atom of `formula` against the relation of the paths of its two actors.
/// `paths` gives the path of each actor.
///
/// # Errors
/// A message for the first pair atom on a pair that does not have the relation the atom
/// needs. The message names the atom, the two actors, their paths and the relation. An
/// actor with no path, or a path that `graph` does not know, also gives an error.
pub(crate) fn check_pair_relations(
    formula: &LTLFormula,
    graph: &LaneGraph,
    paths: &BTreeMap<String, PathId>,
) -> Result<(), String> {
    match formula {
        LTLFormula::True | LTLFormula::False => Ok(()),
        LTLFormula::Atom(prop) => check_atom(prop, graph, paths),
        LTLFormula::Not(phi)
        | LTLFormula::Next(phi)
        | LTLFormula::Eventually(phi)
        | LTLFormula::Always(phi) => check_pair_relations(phi, graph, paths),
        LTLFormula::And(phi, psi)
        | LTLFormula::Or(phi, psi)
        | LTLFormula::Implies(phi, psi)
        | LTLFormula::Until(phi, psi) => {
            check_pair_relations(phi, graph, paths)?;
            check_pair_relations(psi, graph, paths)
        }
    }
}

/// The `s` interval on `path` of the lane or zone `name`: a lane of the lane graph on `path`,
/// or the conflict zone on `path` against one of `others` (`LaneGraph::conflict_zones`: the
/// zone of a `Crossing` pair, or the pre-merge zone of a `Merge` pair). `None` if `path` has
/// no such lane or zone.
pub(crate) fn named_interval<'a>(
    graph: &LaneGraph,
    path: &str,
    others: impl IntoIterator<Item = &'a str>,
    name: &str,
) -> Option<Interval> {
    if let Some(band) = graph
        .path(path)?
        .lanes
        .iter()
        .find(|band| band.lane == name)
    {
        return Some(band.s);
    }
    others.into_iter().find_map(|other| {
        let (zone, _) = graph.conflict_zones(path, other)?;
        (zone.name == name).then_some(zone.s)
    })
}

fn check_atom(
    prop: &Proposition,
    graph: &LaneGraph,
    paths: &BTreeMap<String, PathId>,
) -> Result<(), String> {
    if let Proposition::InLane {
        actor,
        lane: LaneRef::Named(name),
    } = prop
    {
        let path = paths
            .get(actor)
            .ok_or_else(|| format!("`InLane` names the actor `{actor}`, which has no path"))?;
        let others = paths.values().map(String::as_str);
        return match named_interval(graph, path, others, name) {
            Some(_) => Ok(()),
            None => Err(format!(
                "`InLane` on the actor `{actor}` names `{name}`, which is not a lane or a \
                 zone on its path `{path}`"
            )),
        };
    }
    let Some((atom, a, b, needs)) = pair_atom(prop) else {
        return Ok(());
    };
    let path_of = |actor: &str| {
        paths
            .get(actor)
            .ok_or_else(|| format!("`{atom}` names the actor `{actor}`, which has no path"))
    };
    let (path_a, path_b) = (path_of(a)?, path_of(b)?);
    let relation = graph.relation(path_a, path_b).ok_or_else(|| {
        format!(
            "`{atom}` on `{a}` and `{b}`: the lane graph has no paths `{path_a}` and `{path_b}`"
        )
    })?;
    if needs.holds(relation) {
        Ok(())
    } else {
        Err(format!(
            "`{atom}` on the actors `{a}` and `{b}` needs {}, but the relation of their \
             paths `{path_a}` and `{path_b}` is {}",
            needs.describe(),
            relation.kind()
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::road::{compile, RoadNetwork, STRAIGHT_FWD};

    fn atom(prop: Proposition) -> LTLFormula {
        LTLFormula::Atom(prop)
    }

    fn in_lane(actor: &str, lane: &str) -> LTLFormula {
        atom(Proposition::InLane {
            actor: actor.into(),
            lane: LaneRef::Named(lane.into()),
        })
    }

    fn distance(a: &str, b: &str) -> LTLFormula {
        atom(Proposition::DistanceGT {
            actor1: a.into(),
            actor2: b.into(),
            distance: 5.0,
        })
    }

    /// A pair atom on a pair with no shared frame stops with an error that names the atom,
    /// the actors and the relation. The T-junction of `RoadNetwork::t_junction` gives one
    /// relation of each kind. On the straight road every pair is `Parallel`, and each pair
    /// atom passes. An `InLane` that names a lane or zone not on the path of its actor stops
    /// with an error that names the lane and the path.
    #[test]
    fn a_pair_atom_on_a_pair_with_no_shared_frame_gives_an_error() {
        let junction =
            compile(&RoadNetwork::t_junction(3.5, 2.0, 50.0)).expect("the T-junction compiles");
        let on = |a: &str, b: &str| {
            BTreeMap::from([
                ("ego".to_string(), a.to_string()),
                ("npc".to_string(), b.to_string()),
            ])
        };
        let ped_ttc = atom(Proposition::PedestrianTTCGuard {
            ego: "ego".into(),
            pedestrian: "npc".into(),
        });
        // (formula, path of ego, path of npc, the words the error must hold, or None for Ok)
        let cases: Vec<(LTLFormula, &str, &str, Option<&[&str]>)> = vec![
            (
                distance("ego", "npc").always(),
                "left_turn",
                "straight_sb",
                Some(&["`DistanceGT`", "`ego`", "`npc`", "Crossing"]),
            ),
            (
                distance("ego", "npc").negate().eventually(),
                "straight_nb",
                "straight_sb",
                Some(&["`DistanceGT`", "`ego`", "`npc`", "None"]),
            ),
            (
                distance("ego", "npc").always(),
                "left_turn",
                "straight_nb",
                None,
            ),
            (
                ped_ttc.clone(),
                "left_turn",
                "straight_nb",
                Some(&["`PedestrianTTCGuard`", "`ego`", "`npc`", "Merge"]),
            ),
            (ped_ttc.clone(), "straight_nb", "straight_nb", None),
            // `InLane` names a lane or a zone on the path of its actor.
            (
                in_lane("ego", "left_turn~straight_sb"),
                "left_turn",
                "straight_sb",
                None,
            ),
            (
                in_lane("npc", "sb_through.1"),
                "left_turn",
                "straight_sb",
                None,
            ),
            (
                in_lane("ego", "sb_through.1"),
                "left_turn",
                "straight_sb",
                Some(&["`InLane`", "`ego`", "`sb_through.1`", "`left_turn`"]),
            ),
        ];
        for (formula, path_ego, path_npc, expected) in cases {
            let result = check_pair_relations(&formula, &junction, &on(path_ego, path_npc));
            match (expected, result) {
                (None, Ok(())) => {}
                (Some(words), Err(message)) => {
                    for word in words {
                        assert!(
                            message.contains(word),
                            "{formula} on {path_ego}/{path_npc}: `{message}` lacks {word}"
                        );
                    }
                }
                (expected, result) => panic!(
                    "{formula} on {path_ego}/{path_npc}: expected {expected:?}, got {result:?}"
                ),
            }
        }

        let straight = crate::road::straight_graph(&crate::test_support::cut_in_from_right_spec());
        let both = on(STRAIGHT_FWD, STRAIGHT_FWD);
        assert_eq!(
            check_pair_relations(
                &distance("ego", "npc").and(ped_ttc).always(),
                &straight,
                &both
            ),
            Ok(())
        );
    }
}
