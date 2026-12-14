//! The `longitudinal` family: the ego follows or approaches an object in its lane, and no actor
//! changes lane.
//!
//! The NPC (the object) starts ahead of the ego, in the lane of the ego. Each actor stays in its
//! start lane. The difference between follow, approach and a static object is data: the speed
//! ranges and the modes of `min_ttc` and `min_distance`. The CRUISE base scenarios are
//! `follow_lead`, `approach_lead`, `approach_static` and `approach_oncoming`.
//!
//! The two actors drive on one path (relation `Parallel`). `validate` rejects each other
//! relation. A pair that crosses or that has no shared frame has no meaning for "ahead". An
//! `Opposing` pair starts in two lanes, so no gap and no TTC are measured. For an oncoming
//! object, `pass` with `behavior.oncoming` is the way.

use crate::dsl::types::ScenarioSpec;
use crate::error::{Result, ScenarioGenError};
use crate::ltl::formula::{LTLFormula, LaneRef, Proposition};
use crate::road::PairRelation;
use crate::scenarios::ScenarioModel;

/// The `longitudinal` scenario model.
pub(crate) struct LongitudinalModel;

impl ScenarioModel for LongitudinalModel {
    fn validate(&self, spec: &ScenarioSpec) -> Result<()> {
        if spec.actors.len() != 2 {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "longitudinal requires exactly 2 actors (the ego and the object), found {}",
                spec.actors.len()
            )));
        }

        let ego = spec.ego().map_err(ScenarioGenError::InvalidSpec)?;
        let npc = spec.npcs()[0];
        super::reject_pedestrian("longitudinal", npc)?;

        for actor in [ego, npc] {
            if !actor.lane_changes.is_empty() {
                return Err(ScenarioGenError::InvalidSpec(format!(
                    "longitudinal takes no lane_changes, but actor `{}` has {}. Use enter_lead, \
                     pass or exit_lead for a lane change",
                    actor.id,
                    actor.lane_changes.len()
                )));
            }
        }

        let graph = crate::road::lane_graph(spec)?;
        let paths = self.actor_paths(spec);
        let (ego_path, npc_path) = (&paths[&ego.id], &paths[&npc.id]);
        match graph.relation(ego_path, npc_path) {
            Some(PairRelation::Parallel { .. }) => {}
            Some(PairRelation::Opposing { .. }) => {
                return Err(ScenarioGenError::InvalidSpec(format!(
                    "longitudinal needs the ego and the object `{}` on one path (relation \
                     Parallel), but their paths `{ego_path}` and `{npc_path}` have the \
                     relation Opposing. Two actors on opposite paths start in two lanes and \
                     never share one. To build an oncoming scenario, use pass with \
                     behavior.oncoming",
                    npc.id
                )));
            }
            relation => {
                return Err(ScenarioGenError::InvalidSpec(format!(
                    "longitudinal needs the ego and the object `{}` on one path (relation \
                     Parallel), but their paths `{ego_path}` and `{npc_path}` have the \
                     relation {}",
                    npc.id,
                    relation.map_or("unknown", PairRelation::kind)
                )));
            }
        }

        // With no lane change, two actors in two lanes never share a lane. Then no gap and no
        // TTC are measured, and an `enforce`d `min_ttc` or `min_distance` is vacuous.
        if npc.lane != ego.lane {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "longitudinal requires the object `{}` to start in the lane of the ego `{}`: \
                 lane {} is not lane {}. With no lane change, the two actors never share a \
                 lane, thus min_ttc and min_distance are never measured",
                npc.id, ego.id, npc.lane, ego.lane
            )));
        }

        Ok(())
    }

    fn generate_ltl(&self, spec: &ScenarioSpec) -> Result<LTLFormula> {
        let ego = spec.ego().map_err(ScenarioGenError::InvalidSpec)?;
        let npc = spec.npcs()[0];

        let in_lane = |actor: &str, lane: usize| {
            LTLFormula::Atom(Proposition::InLane {
                actor: actor.to_string(),
                lane: LaneRef::Index(lane),
            })
        };

        // The start: the object ahead of the ego, in the frame of the ego.
        let init = LTLFormula::Atom(Proposition::Ahead {
            actor1: npc.id.clone(),
            actor2: ego.id.clone(),
        });

        // Each actor stays in its start lane. `validate` makes the two lanes one lane.
        let stay = in_lane(&ego.id, ego.lane)
            .and(in_lane(&npc.id, npc.lane))
            .always();

        Ok(init.and(stay))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::types::{
        LaneChangeConfig, LaneChangeDirection, RoadSpec, ScenarioType, TJunctionSpec, ValueOrRange,
    };
    use crate::test_support::{road, two_actor_same_lane_spec};

    /// Ego and npc in lane 1 of a two-lane road, the npc ahead.
    fn longitudinal_spec() -> ScenarioSpec {
        ScenarioSpec {
            scenario_type: ScenarioType::Longitudinal,
            ..two_actor_same_lane_spec()
        }
    }

    fn one_lane_change() -> Vec<LaneChangeConfig> {
        vec![LaneChangeConfig {
            direction: LaneChangeDirection::Right,
            start_time: ValueOrRange::Value(1.0),
            duration: ValueOrRange::Value(2.0),
        }]
    }

    #[test]
    fn test_longitudinal_validate_success() {
        let result = LongitudinalModel.validate(&longitudinal_spec());
        assert!(result.is_ok(), "{:?}", result.err());
    }

    /// One row per rejection in `LongitudinalModel::validate`. Each row changes one part of a
    /// valid spec and names substrings of the message that only the intended check produces.
    #[test]
    fn test_longitudinal_validate_rejections() {
        type Mutate<'a> = &'a dyn Fn(&mut ScenarioSpec);
        fn t_junction() -> Option<RoadSpec> {
            Some(RoadSpec::TJunction(TJunctionSpec {
                lane_width: 3.5,
                corner: 5.0,
                arm_length: 50.0,
            }))
        }
        let rows: Vec<(&str, Mutate<'_>, &[&str])> = vec![
            (
                "three actors",
                &|s| {
                    let extra = s.actors[1].clone();
                    s.actors.push(extra);
                },
                &["longitudinal requires exactly 2 actors", "found 3"],
            ),
            (
                "npc with lane changes",
                &|s| s.actors[1].lane_changes = one_lane_change(),
                &["takes no lane_changes, but actor `npc` has 1"],
            ),
            (
                "ego with lane changes",
                &|s| s.actors[0].lane_changes = one_lane_change(),
                &["takes no lane_changes, but actor `ego` has 1"],
            ),
            (
                "crossing paths",
                &|s| {
                    s.road = t_junction();
                    s.actors[0].path = Some("left_turn".to_string());
                    s.actors[1].path = Some("straight_sb".to_string());
                },
                &["`left_turn`", "`straight_sb`", "the relation Crossing"],
            ),
            (
                "paths with no shared lane",
                &|s| {
                    s.road = t_junction();
                    s.actors[0].path = Some("straight_nb".to_string());
                    s.actors[1].path = Some("straight_sb".to_string());
                },
                &["`straight_nb`", "`straight_sb`", "the relation None"],
            ),
            (
                // Lane 0 of `[1, -1]` is forward, lane 1 is backward: an Opposing pair.
                "opposing paths",
                &|s| {
                    s.road = Some(road(vec![1, -1]));
                    s.actors[0].lane = 0;
                },
                &["relation Opposing", "use pass with behavior.oncoming"],
            ),
            (
                "npc in another lane",
                &|s| {
                    s.road = Some(road(vec![1, 1]));
                    s.actors[0].lane = 0;
                },
                &["object `npc` to start in the lane of the ego `ego`: lane 1 is not lane 0"],
            ),
        ];
        for (name, mutate, needles) in rows {
            let mut spec = longitudinal_spec();
            mutate(&mut spec);
            match LongitudinalModel.validate(&spec) {
                Err(ScenarioGenError::InvalidSpec(msg)) => {
                    for needle in needles {
                        assert!(
                            msg.contains(needle),
                            "{name}: message {msg:?} lacks {needle:?}"
                        );
                    }
                }
                other => {
                    panic!("{name}: expected InvalidSpec containing {needles:?}, got {other:?}")
                }
            }
        }
    }
}
