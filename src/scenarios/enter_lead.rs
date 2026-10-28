//! The `enter_lead` family: an NPC enters the lane of the ego, ahead of the ego.
//!
//! The NPC starts in another lane, ahead of the ego, and its `lane_changes` take it into the
//! lane of the ego. The side (from the left or from the right) is data: the `direction` of
//! each lane change. The CRUISE base scenarios are `enter_lead_l` and `enter_lead_r`.
//!
//! The two actors drive on one path (relation `Parallel`). `validate` rejects each other
//! relation, because "ahead" and "closing" have no meaning for a pair that meets or crosses.

use crate::dsl::types::ScenarioSpec;
use crate::error::{Result, ScenarioGenError};
use crate::ltl::formula::{LTLFormula, LaneRef, Proposition};
use crate::road::PairRelation;
use crate::scenarios::ScenarioModel;

/// The `enter_lead` scenario model.
pub(crate) struct EnterLeadModel;

impl ScenarioModel for EnterLeadModel {
    fn validate(&self, spec: &ScenarioSpec) -> Result<()> {
        if spec.actors.len() != 2 {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "enter_lead requires exactly 2 actors, found {}",
                spec.actors.len()
            )));
        }

        let ego = spec.ego().map_err(ScenarioGenError::InvalidSpec)?;
        let npc = spec.npcs()[0];

        if npc.lane_changes.is_empty() {
            return Err(ScenarioGenError::InvalidSpec(
                "enter_lead requires at least one lane_change in lane_changes".to_string(),
            ));
        }

        let graph = crate::road::lane_graph(spec)?;
        let paths = self.actor_paths(spec);
        let (ego_path, npc_path) = (&paths[&ego.id], &paths[&npc.id]);
        match graph.relation(ego_path, npc_path) {
            Some(PairRelation::Parallel { .. }) => Ok(()),
            relation => Err(ScenarioGenError::InvalidSpec(format!(
                "enter_lead needs the ego and the npc on one path (relation Parallel), but \
                 their paths `{ego_path}` and `{npc_path}` have the relation {}",
                relation.map_or("unknown", PairRelation::kind)
            ))),
        }
    }

    fn generate_ltl(&self, spec: &ScenarioSpec) -> Result<LTLFormula> {
        let ego = spec.ego().map_err(ScenarioGenError::InvalidSpec)?;
        let npc = spec.npcs()[0];
        let (ego_id, npc_id) = (ego.id.as_str(), npc.id.as_str());

        // The lane of the NPC after all its lane changes. The delta comes from the path of
        // the NPC, as in the kinematics encoder (`LateralFrame::lane_change_delta`).
        let frame = crate::solver::encoder_utils::actor_lateral_frame(spec, &npc.id);
        let total_delta: i64 = npc
            .lane_changes
            .iter()
            .map(|lc| frame.map_or(0, |frame| frame.lane_change_delta(lc.direction)))
            .sum();
        let target_lane = (npc.lane as i64 + total_delta).max(0) as usize;

        let in_lane = |actor: &str, lane: usize| {
            LTLFormula::Atom(Proposition::InLane {
                actor: actor.to_string(),
                lane: LaneRef::Index(lane),
            })
        };

        // The start: each actor in its lane, and the NPC ahead of the ego.
        let init = in_lane(ego_id, ego.lane)
            .and(in_lane(npc_id, npc.lane))
            .and(LTLFormula::Atom(Proposition::Ahead {
                actor1: npc_id.to_string(),
                actor2: ego_id.to_string(),
            }));

        // The NPC stays in its start lane until it is in the target lane.
        let merge = in_lane(npc_id, npc.lane).until(in_lane(npc_id, target_lane));

        // A lane change alone is not a cut-in: the NPC could merge behind an ego that
        // overtook it. `cut_in_conflict` requires the merge in front of a closing ego.
        let conflict = crate::scenarios::cut_in_conflict(ego_id, npc_id, ego.lane, target_lane);

        Ok(init.and(merge.and(conflict)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::test_support::{cut_in_left_spec, road};

    #[test]
    fn test_enter_lead_validate_success() {
        let spec = ScenarioSpec {
            road: None,
            ..cut_in_left_spec()
        };
        assert!(EnterLeadModel.validate(&spec).is_ok());
    }

    /// One row per rejection in `EnterLeadModel::validate`.
    #[test]
    fn test_enter_lead_validate_rejections() {
        type Mutate<'a> = &'a dyn Fn(&mut ScenarioSpec);
        let rows: Vec<(&str, Mutate<'_>, &[&str])> = vec![
            (
                "three actors",
                &|s| {
                    let extra = s.actors[1].clone();
                    s.actors.push(extra);
                },
                &["enter_lead requires exactly 2 actors, found 3"],
            ),
            (
                "one actor",
                &|s| {
                    s.actors.pop();
                },
                &["enter_lead requires exactly 2 actors, found 1"],
            ),
            (
                "NPC without lane changes",
                &|s| s.actors[1].lane_changes = vec![],
                &["enter_lead requires at least one lane_change"],
            ),
            (
                // The NPC starts in the backward lane 2, thus it drives on `road_bwd`.
                "NPC on the oncoming path",
                &|s| {
                    s.road = Some(road(vec![1, 1, -1]));
                    s.actors[1].lane = 2;
                },
                &["`road_fwd`", "`road_bwd`", "Opposing"],
            ),
        ];
        for (name, mutate, needles) in rows {
            let mut spec = cut_in_left_spec();
            mutate(&mut spec);
            match EnterLeadModel.validate(&spec) {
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
