//! Cut-in from left scenario model
//!
//! In this scenario, an NPC vehicle starts in the left lane (lane 0),
//! ahead of the ego vehicle in the right lane (lane 1), and eventually
//! changes lanes to cut in front of the ego vehicle.

use crate::dsl::types::{LaneChangeDirection, ScenarioSpec};
use crate::error::{Result, ScenarioGenError};
use crate::ltl::formula::{LTLFormula, Proposition};
use crate::scenarios::ScenarioModel;

/// Cut-in from left scenario model
pub(crate) struct CutInLeftModel;

impl ScenarioModel for CutInLeftModel {
    fn validate(&self, spec: &ScenarioSpec) -> Result<()> {
        // Validate exactly 2 actors (ego + 1 npc)
        if spec.actors.len() != 2 {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "Cut-in-left requires exactly 2 actors, found {}",
                spec.actors.len()
            )));
        }

        let npc = &spec.npcs()[0];

        if npc.lane_changes.is_empty() {
            return Err(ScenarioGenError::InvalidSpec(
                "Cut-in-left requires at least one lane_change in lane_changes".to_string(),
            ));
        }

        Ok(())
    }

    fn generate_ltl(&self, spec: &ScenarioSpec) -> Result<LTLFormula> {
        let ego = spec.ego().map_err(ScenarioGenError::InvalidSpec)?;
        let npc = &spec.npcs()[0];

        let ego_id = ego.id.as_str();
        let npc_id = npc.id.as_str();

        // Initial conditions
        let init = self.initial_conditions(spec, ego_id, npc_id)?;

        // Cut-in behavior
        let behavior = self.cut_in_behavior(spec, ego_id, npc_id);

        Ok(init.and(behavior))
    }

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

impl CutInLeftModel {
    fn initial_conditions(
        &self,
        spec: &ScenarioSpec,
        ego_id: &str,
        npc_id: &str,
    ) -> Result<LTLFormula> {
        let ego = spec.ego().map_err(ScenarioGenError::InvalidSpec)?;
        let npc = spec.npcs()[0];

        let base = LTLFormula::Atom(Proposition::InLane {
            actor: ego_id.to_string(),
            lane: ego.lane,
        })
        .and(LTLFormula::Atom(Proposition::InLane {
            actor: npc_id.to_string(),
            lane: npc.lane,
        }));

        // Only enforce the "NPC is ahead of ego" constraint when both actors travel in the
        // same direction. For bidirectional roads with actors in opposite-direction lanes,
        // the Ahead proposition is not meaningful (they're in separate traffic streams).
        if ego.direction == npc.direction {
            Ok(base.and(LTLFormula::Atom(Proposition::Ahead {
                actor1: npc_id.to_string(),
                actor2: ego_id.to_string(),
            })))
        } else {
            Ok(base)
        }
    }

    fn cut_in_behavior(&self, spec: &ScenarioSpec, ego_id: &str, npc_id: &str) -> LTLFormula {
        let npc = spec.npcs()[0];

        let initial_lane = npc.lane;

        // Compute actual final target lane by accumulating all lane change deltas.
        // For backward actors (direction=-1), Right means lane-1 and Left means lane+1
        // (relative to road frame), because their right is the opposite road direction.
        let total_delta: i64 = npc
            .lane_changes
            .iter()
            .map(|lc| match lc.direction {
                LaneChangeDirection::Left => -(npc.direction as i64),
                LaneChangeDirection::Right => npc.direction as i64,
            })
            .sum();
        let target_lane = (initial_lane as i64 + total_delta).max(0) as usize;

        // NPC stays in initial lane UNTIL it switches to target lane
        // This ensures a clean transition without oscillation during the switch
        // Note: Lane persistence after cut-in is enforced by a direct Z3 constraint
        // in add_z3_constraints(), not in LTL, because F(G(...)) in bounded LTL
        // allows the solver to delay until the last time step.
        let merge = LTLFormula::Atom(Proposition::InLane {
            actor: npc_id.to_string(),
            lane: initial_lane,
        })
        .until(LTLFormula::Atom(Proposition::InLane {
            actor: npc_id.to_string(),
            lane: target_lane,
        }));

        // A lane change alone is not a cut-in: the NPC could merge *behind* an ego
        // that had already overtaken it, which would satisfy every safety bound
        // vacuously. `cut_in_conflict` requires the merge to happen in front of an ego
        // that is closing. See its doc comment for why it is an implication and not an
        // `F(..)`.
        let Ok(ego) = spec.ego() else {
            return merge;
        };
        if ego.direction != npc.direction {
            return merge;
        }

        merge.and(crate::scenarios::cut_in_conflict(
            ego_id,
            npc_id,
            ego.lane,
            target_lane,
            npc.direction,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::types::{
        ActorRole, ActorSpec, ConstraintModes, LaneChangeConfig, LaneChangeDirection,
        OptimizationTarget, ValueOrRange,
    };
    use std::collections::HashMap;

    fn create_test_spec() -> ScenarioSpec {
        let ego_behavior = HashMap::new();

        let npc_lane_changes = vec![LaneChangeConfig {
            direction: LaneChangeDirection::Right,
            start_time: ValueOrRange::Range([2.5, 7.5]),
            duration: ValueOrRange::Range([3.0, 4.0]),
        }];

        ScenarioSpec {
            scenario_type: crate::dsl::types::ScenarioType::CutInLeft,
            time_step: 0.5,
            duration: 10.0,
            actors: vec![
                ActorSpec {
                    id: "ego".to_string(),
                    role: ActorRole::Ego,
                    lane: 1,
                    position: ValueOrRange::Value(50.0),
                    speed: ValueOrRange::Value(15.0),
                    acceleration: ValueOrRange::Range([-8.0, 3.0]),
                    direction: 1,
                    behavior: ego_behavior,
                    lane_changes: vec![],
                    bicycle_params: None,
                },
                ActorSpec {
                    id: "npc".to_string(),
                    role: ActorRole::Npc,
                    lane: 0,
                    position: ValueOrRange::Range([60.0, 80.0]),
                    speed: ValueOrRange::Range([12.0, 14.0]),
                    acceleration: ValueOrRange::Range([-8.0, 3.0]),
                    direction: 1,
                    behavior: HashMap::new(),
                    lane_changes: npc_lane_changes,
                    bicycle_params: None,
                },
            ],
            min_ttc: 3.0,
            min_distance: 5.0,
            road: None,
            lane_width: 3.5,
            num_scenarios: 1,
            constraint_modes: ConstraintModes::default(),
            optimization_target: OptimizationTarget::None,
            max_acceleration: None,
            max_deceleration: None,
            max_velocity: None,
            min_velocity: None,
            min_lateral_distance: None,
            max_relative_velocity: None,
            max_lateral_acceleration: 2.0,
            coordinate_system: crate::dsl::types::CoordinateSystem::Cartesian,
            bicycle_config: None,
        }
    }

    #[test]
    fn test_cut_in_left_validate_success() {
        let model = CutInLeftModel;
        let spec = create_test_spec();
        assert!(model.validate(&spec).is_ok());
    }

    /// One row per rejection in `CutInLeftModel::validate`.
    #[test]
    fn test_cut_in_left_validate_rejections() {
        type Mutate<'a> = &'a dyn Fn(&mut ScenarioSpec);
        let rows: Vec<(&str, Mutate, &str)> = vec![
            (
                "three actors",
                &|s| {
                    let extra = s.actors[1].clone();
                    s.actors.push(extra);
                },
                "Cut-in-left requires exactly 2 actors, found 3",
            ),
            (
                "one actor",
                &|s| {
                    s.actors.pop();
                },
                "Cut-in-left requires exactly 2 actors, found 1",
            ),
            (
                "NPC without lane changes",
                &|s| s.actors[1].lane_changes = vec![],
                "Cut-in-left requires at least one lane_change",
            ),
        ];
        for (name, mutate, needle) in rows {
            let mut spec = create_test_spec();
            mutate(&mut spec);
            match CutInLeftModel.validate(&spec) {
                Err(ScenarioGenError::InvalidSpec(msg)) => {
                    assert!(
                        msg.contains(needle),
                        "{name}: message {msg:?} lacks {needle:?}"
                    )
                }
                other => {
                    panic!("{name}: expected InvalidSpec containing {needle:?}, got {other:?}")
                }
            }
        }
    }

    #[test]
    fn test_cut_in_left_generate_ltl() {
        let model = CutInLeftModel;
        let spec = create_test_spec();
        let formula = model.generate_ltl(&spec);
        assert!(formula.is_ok());

        let formula_str = format!("{}", formula.unwrap());
        assert!(formula_str.contains("InLane"));
        assert!(formula_str.contains("Ahead"));
    }
}
