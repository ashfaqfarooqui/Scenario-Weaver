//! The `exit_lead` family: the lead vehicle in the lane of the ego leaves that lane.
//!
//! The NPC starts in the lane of the ego, ahead of the ego, and its `lane_changes` take it out
//! of that lane. The side (to the left or to the right) is data: the `direction` of each lane
//! change. The ego does not change lane. The CRUISE base scenarios are `exit_lead_l` and
//! `exit_lead_r`. This is the reverse of `enter_lead`: the lane-change order is the other way.
//!
//! The two actors drive on one path (relation `Parallel`). `validate` rejects each other
//! relation, because "ahead" and "closing" have no meaning for a pair that meets or crosses.

use crate::dsl::types::ScenarioSpec;
use crate::error::{Result, ScenarioGenError};
use crate::ltl::formula::{LTLFormula, LaneRef, Proposition};
use crate::road::PairRelation;
use crate::scenarios::{lane_after_changes, ScenarioModel};

/// The `exit_lead` scenario model.
pub(crate) struct ExitLeadModel;

impl ScenarioModel for ExitLeadModel {
    fn validate(&self, spec: &ScenarioSpec) -> Result<()> {
        if spec.actors.len() != 2 {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "exit_lead requires exactly 2 actors (the ego and the lead), found {}",
                spec.actors.len()
            )));
        }

        let ego = spec.ego().map_err(ScenarioGenError::InvalidSpec)?;
        let npc = spec.npcs()[0];
        super::reject_pedestrian("exit_lead", npc)?;

        if npc.lane_changes.is_empty() {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "exit_lead requires at least one lane_change for the lead `{}`, which leaves \
                 the lane of the ego",
                npc.id
            )));
        }

        // A lane change of the ego makes the antecedent of `cut_in_conflict` false, and then
        // an `enforce`d `min_ttc` is vacuous.
        if !ego.lane_changes.is_empty() {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "exit_lead takes no lane_changes for the ego `{}`, but it has {}. Use pass \
                 for an ego that changes lane",
                ego.id,
                ego.lane_changes.len()
            )));
        }

        let graph = crate::road::lane_graph(spec)?;
        let paths = self.actor_paths(spec);
        let (ego_path, npc_path) = (&paths[&ego.id], &paths[&npc.id]);
        match graph.relation(ego_path, npc_path) {
            Some(PairRelation::Parallel { .. }) => {}
            relation => {
                return Err(ScenarioGenError::InvalidSpec(format!(
                    "exit_lead needs the ego and the lead `{}` on one path (relation \
                     Parallel), but their paths `{ego_path}` and `{npc_path}` have the \
                     relation {}",
                    npc.id,
                    relation.map_or("unknown", PairRelation::kind)
                )));
            }
        }

        if npc.lane != ego.lane {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "exit_lead requires the lead `{}` to start in the lane of the ego `{}`: lane \
                 {} is not lane {}",
                npc.id, ego.id, npc.lane, ego.lane
            )));
        }

        let target = lane_after_changes(spec, npc, npc.lane_changes.len());
        if target == ego.lane {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "exit_lead requires the lane_changes of the lead `{}` to end out of the lane \
                 of the ego, but they end in lane {target}, the lane of the ego `{}`",
                npc.id, ego.id
            )));
        }

        Ok(())
    }

    fn generate_ltl(&self, spec: &ScenarioSpec) -> Result<LTLFormula> {
        let ego = spec.ego().map_err(ScenarioGenError::InvalidSpec)?;
        let npc = spec.npcs()[0];
        let (ego_id, npc_id) = (ego.id.as_str(), npc.id.as_str());

        // The lane of the NPC after its first lane change. With two or more lane changes, the
        // NPC is in a middle lane before it gets to its last lane. Thus the `Until` below
        // takes the lane after the first lane change, not the last lane.
        let exit_lane = lane_after_changes(spec, npc, 1);

        let in_lane = |actor: &str, lane: usize| {
            LTLFormula::Atom(Proposition::InLane {
                actor: actor.to_string(),
                lane: LaneRef::Index(lane),
            })
        };

        // The start: the two actors in the lane of the ego, and the NPC ahead of the ego.
        let init = in_lane(ego_id, ego.lane)
            .and(in_lane(npc_id, ego.lane))
            .and(LTLFormula::Atom(Proposition::Ahead {
                actor1: npc_id.to_string(),
                actor2: ego_id.to_string(),
            }));

        // The NPC stays in the lane of the ego until it is in the exit lane.
        let exit = in_lane(npc_id, ego.lane).until(in_lane(npc_id, exit_lane));

        // While the two share the lane of the ego, the ego closes on the NPC. The init makes
        // the antecedent true at step 0, thus an `enforce`d `min_ttc` is not vacuous.
        let conflict = crate::scenarios::cut_in_conflict(ego_id, npc_id, ego.lane);

        Ok(init.and(exit.and(conflict)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::types::{LaneChangeConfig, LaneChangeDirection, ScenarioType, ValueOrRange};
    use crate::test_support::{road, two_actor_same_lane_spec};

    fn lane_change(direction: LaneChangeDirection) -> LaneChangeConfig {
        LaneChangeConfig {
            direction,
            start_time: ValueOrRange::Value(1.0),
            duration: ValueOrRange::Value(1.0),
        }
    }

    /// Ego and npc in lane 1 of a two-lane road, the npc ahead. The npc changes right to lane 0.
    fn exit_lead_spec() -> ScenarioSpec {
        let mut spec = ScenarioSpec {
            scenario_type: ScenarioType::ExitLead,
            ..two_actor_same_lane_spec()
        };
        spec.actors[1].lane_changes = vec![lane_change(LaneChangeDirection::Right)];
        spec
    }

    #[test]
    fn test_exit_lead_validate_success() {
        let result = ExitLeadModel.validate(&exit_lead_spec());
        assert!(result.is_ok(), "{:?}", result.err());
    }

    /// One row per rejection in `ExitLeadModel::validate`. Each row changes one part of a
    /// valid spec and names substrings of the message that only the intended check produces.
    #[test]
    fn test_exit_lead_validate_rejections() {
        type Mutate<'a> = &'a dyn Fn(&mut ScenarioSpec);
        let rows: Vec<(&str, Mutate<'_>, &[&str])> = vec![
            (
                "three actors",
                &|s| {
                    let extra = s.actors[1].clone();
                    s.actors.push(extra);
                },
                &["exit_lead requires exactly 2 actors", "found 3"],
            ),
            (
                "npc with no lane change",
                &|s| s.actors[1].lane_changes = vec![],
                &["requires at least one lane_change for the lead `npc`"],
            ),
            (
                "ego with a lane change",
                &|s| s.actors[0].lane_changes = vec![lane_change(LaneChangeDirection::Right)],
                &["no lane_changes for the ego `ego`, but it has 1"],
            ),
            (
                // Lane 0 of `[1, -1]` is forward, lane 1 is backward: an Opposing pair.
                "npc on the oncoming path",
                &|s| {
                    s.road = Some(road(vec![1, -1]));
                    s.actors[0].lane = 0;
                },
                &["`road_fwd`", "`road_bwd`", "the relation Opposing"],
            ),
            (
                "npc starts in another lane",
                &|s| s.actors[1].lane = 0,
                &["lead `npc` to start in the lane of the ego `ego`: lane 0 is not lane 1"],
            ),
            (
                // Right to lane 0, then left back to lane 1.
                "lane changes end in the ego lane",
                &|s| {
                    s.actors[1]
                        .lane_changes
                        .push(lane_change(LaneChangeDirection::Left));
                },
                &["end in lane 1, the lane of the ego `ego`"],
            ),
        ];
        for (name, mutate, needles) in rows {
            let mut spec = exit_lead_spec();
            mutate(&mut spec);
            match ExitLeadModel.validate(&spec) {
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
