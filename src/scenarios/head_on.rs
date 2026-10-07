//! Head-on overtake scenario model
//!
//! In this scenario, the ego vehicle overtakes a slower vehicle on a two-lane
//! bidirectional road by temporarily entering the oncoming traffic lane. An
//! oncoming vehicle in that lane creates a head-on collision risk.
//!
//! The overtake is expressed as two sequential lane changes on the ego:
//! 1. Right lane change (into oncoming lane at higher index)
//! 2. Left lane change (back to original lane)
//!
//! Actors:
//!   - ego: overtaker, starts in forward lane, performs 2 lane changes
//!   - slow NPC: same lane as ego, same direction, ahead of ego
//!   - oncoming NPC: in the passing lane, opposite direction

use crate::dsl::types::{ConstraintMode, LaneChangeDirection, ScenarioSpec};
use crate::error::{Result, ScenarioGenError};
use crate::ltl::formula::{LTLFormula, Proposition};
use crate::scenarios::ScenarioModel;

/// Head-on overtake scenario model
pub(crate) struct HeadOnModel;

impl ScenarioModel for HeadOnModel {
    fn validate(&self, spec: &ScenarioSpec) -> Result<()> {
        // Require exactly 3 actors (ego + 2 NPCs)
        if spec.actors.len() != 3 {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "Head-on scenario requires exactly 3 actors (ego + 2 NPCs), found {}",
                spec.actors.len()
            )));
        }

        let ego = spec.ego().map_err(ScenarioGenError::InvalidSpec)?;
        let npcs = spec.npcs();

        if npcs.len() != 2 {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "Head-on scenario requires exactly 2 NPCs, found {}",
                npcs.len()
            )));
        }

        // Ego must have exactly 2 lane changes: right then left
        if ego.lane_changes.len() != 2 {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "Head-on scenario requires exactly 2 lane_changes on ego (right, left), found {}",
                ego.lane_changes.len()
            )));
        }

        if ego.lane_changes[0].direction != LaneChangeDirection::Right {
            return Err(ScenarioGenError::InvalidSpec(
                "Head-on scenario: ego's first lane change must be 'right' (into oncoming lane)"
                    .to_string(),
            ));
        }

        if ego.lane_changes[1].direction != LaneChangeDirection::Left {
            return Err(ScenarioGenError::InvalidSpec(
                "Head-on scenario: ego's second lane change must be 'left' (return to own lane)"
                    .to_string(),
            ));
        }

        // Passing lane must exist (ego.lane + 1 must be valid)
        let num_lanes = spec.road.as_ref().map_or(2, |r| r.num_lanes);
        if ego.lane + 1 >= num_lanes {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "Head-on scenario: no lane to the right of ego (lane {}). Need at least {} lanes.",
                ego.lane,
                ego.lane + 2
            )));
        }

        // Find the slow NPC (same lane, same direction as ego)
        let slow_npc = npcs
            .iter()
            .find(|n| n.lane == ego.lane && n.direction == ego.direction);

        if slow_npc.is_none() {
            return Err(ScenarioGenError::InvalidSpec(
                "Head-on scenario: one NPC must be in the same lane and direction as ego (slow vehicle)"
                    .to_string(),
            ));
        }

        // Find the oncoming NPC (in the passing lane, opposite direction)
        let passing_lane = ego.lane + 1;
        let oncoming_npc = npcs
            .iter()
            .find(|n| n.lane == passing_lane && n.direction != ego.direction);

        if oncoming_npc.is_none() {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "Head-on scenario: one NPC must be in lane {} (passing lane) with opposite direction",
                passing_lane
            )));
        }

        // Validate timing: first lane change must end before second starts
        let first_end_max =
            ego.lane_changes[0].start_time.max() + ego.lane_changes[0].duration.max();
        let second_start_min = ego.lane_changes[1].start_time.min();
        if first_end_max > second_start_min {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "Ego lane changes must not overlap: first ends at max {} but second starts at min {}",
                first_end_max, second_start_min
            )));
        }

        Ok(())
    }

    /// Require the ego to actually complete the overtake it is set up to
    /// attempt: end up back in its own lane, ahead of the slow NPC it is
    /// passing. Without this, only the timed lane changes and the pairwise
    /// TTC/distance modes constrain the scene, and nothing stops Z3 from
    /// returning a model where the ego dips into the oncoming lane and back
    /// without ever passing the slow vehicle — the same loose-goal class as
    /// SW-22/SW-23/SW-43. Mirrors `OvertakeLeftModel::overtake_behavior`
    /// (`src/scenarios/overtake_left.rs:147-183`), mirrored for the ego
    /// overtaking into the oncoming lane instead of an NPC overtaking the ego.
    fn generate_ltl(&self, spec: &ScenarioSpec) -> Result<LTLFormula> {
        let ego = spec.ego().map_err(ScenarioGenError::InvalidSpec)?;
        let npcs = spec.npcs();

        // Same lookup `generate_safety` uses for the vehicle being overtaken.
        // If a future head-on spec has no such NPC, there is nothing to
        // require an overtake of; `generate_safety` is where the "must have
        // a slow NPC" invariant is enforced, not here.
        let Some(slow_npc) = npcs
            .iter()
            .find(|n| n.lane == ego.lane && n.direction == ego.direction)
        else {
            return Ok(LTLFormula::True);
        };

        let ego_id = ego.id.as_str();
        let slow_id = slow_npc.id.as_str();

        let in_original = LTLFormula::Atom(Proposition::InLane {
            actor: ego_id.to_string(),
            lane: ego.lane,
        });
        let ego_ahead = LTLFormula::Atom(Proposition::Ahead {
            actor1: ego_id.to_string(),
            actor2: slow_id.to_string(),
        });

        // Eventually be back in the original lane AND ahead of the slow NPC
        // — this alone forbids weaving without completing the pass. The
        // mirror of `overtake_left`'s phase-1 conjunct ("stay in the original
        // lane until entering the passing lane") was tried and dropped: it is
        // already implied by `validate`'s exactly-two-lane-changes,
        // right-then-left requirement, and asserting it again in the LTL
        // changed which SAT model Z3 returns for both shipped examples (their
        // ego trajectories stopped being byte-identical before/after this
        // fix) for no behavioural gain. The return-and-ahead conjunct below
        // is the load-bearing one and is a pure tightening on its own.
        let return_ahead = in_original.and(ego_ahead).eventually();

        Ok(return_ahead)
    }

    /// Custom safety generation for head-on scenario.
    ///
    /// Applies the declared TTC/distance constraint modes to **every** actor
    /// pair, exactly as `generate_default_safety` does; the head-on model
    /// overrides `generate_safety` only to check that an oncoming actor is
    /// present at all.
    ///
    /// Constraining the ego ↔ oncoming pair alone is not enough, even though the
    /// kinematics for other pairs are already set by the encoder from the YAML
    /// config: `compute_validation_metrics` measures *every* pair, so distance and
    /// TTC breaches on, say, an ego ↔ slow_npc pair would be reported even though
    /// the encoder never asserted anything about that pair. Enforcing one thing and
    /// reporting on another is an encoder/validator disagreement in the scenario
    /// model rather than in the lowering, and it can leave an example with an entry
    /// in `MIN_DISTANCE_NOT_ASSERTED` that no change inside the encoder could clear.
    fn generate_safety(&self, spec: &ScenarioSpec) -> Result<LTLFormula> {
        let ego = spec.ego().map_err(ScenarioGenError::InvalidSpec)?;
        let npcs = spec.npcs();

        let passing_lane = ego.lane + 1;

        let ego_id = &ego.id;
        let oncoming_id = &npcs
            .iter()
            .find(|n| n.lane == passing_lane && n.direction != ego.direction)
            .ok_or_else(|| {
                ScenarioGenError::InvalidSpec(
                    "Head-on scenario requires an oncoming actor (direction=-1)".to_string(),
                )
            })?
            .id;

        let mut constraints = Vec::new();

        let ttc_mode = spec.constraint_modes.min_ttc();
        let dist_mode = spec.constraint_modes.min_distance();

        // `Enforce` is a property of the whole scene, so it goes on every
        // pair. `Violate` is not: "this scenario breaches its distance
        // threshold" is satisfied by one breach, and demanding that *every*
        // pair breach it makes `head_on_collision` — ego, oncoming and a slow
        // npc two lanes away, all three declared `violate` — UNSAT. The
        // adversarial pair a head-on scenario is about is ego <-> oncoming, so
        // that is the pair the violation is required of.
        for (i, actor1) in spec.actors.iter().enumerate() {
            for actor2 in spec.actors.iter().skip(i + 1) {
                let pair_is_conflict = (actor1.id == *ego_id && actor2.id == *oncoming_id)
                    || (actor2.id == *ego_id && actor1.id == *oncoming_id);
                let ttc_for_pair = if ttc_mode == ConstraintMode::Violate && !pair_is_conflict {
                    ConstraintMode::Ignore
                } else {
                    ttc_mode
                };
                let dist_for_pair = if dist_mode == ConstraintMode::Violate && !pair_is_conflict {
                    ConstraintMode::Ignore
                } else {
                    dist_mode
                };
                Self::add_pair_constraints(
                    &mut constraints,
                    &actor1.id,
                    &actor2.id,
                    spec.min_ttc,
                    spec.min_distance,
                    ttc_for_pair,
                    dist_for_pair,
                );
            }
        }

        Ok(LTLFormula::conjunction(constraints))
    }

    fn add_z3_constraints(
        &self,
        _spec: &ScenarioSpec,
        _encoder: &dyn crate::solver::EncoderAccessor,
        _backend: &dyn crate::solver::Z3Backend,
        _horizon: usize,
    ) -> Result<()> {
        // Lane change constraints are handled by the encoder based on
        // lane_changes config in the actor spec.
        Ok(())
    }
}

impl HeadOnModel {
    /// Add TTC and distance constraints for a single actor pair
    fn add_pair_constraints(
        constraints: &mut Vec<LTLFormula>,
        actor1: &str,
        actor2: &str,
        min_ttc: f64,
        min_distance: f64,
        ttc_mode: ConstraintMode,
        dist_mode: ConstraintMode,
    ) {
        match ttc_mode {
            ConstraintMode::Enforce => {
                constraints.push(
                    LTLFormula::Atom(Proposition::TTCGT {
                        actor1: actor1.to_string(),
                        actor2: actor2.to_string(),
                        ttc: min_ttc,
                    })
                    .always(),
                );
            }
            ConstraintMode::Violate => {
                constraints.push(
                    LTLFormula::Atom(Proposition::TTCGT {
                        actor1: actor1.to_string(),
                        actor2: actor2.to_string(),
                        ttc: min_ttc,
                    })
                    .negate()
                    .eventually(),
                );
            }
            ConstraintMode::Ignore => {}
        }

        match dist_mode {
            ConstraintMode::Enforce => {
                constraints.push(
                    LTLFormula::Atom(Proposition::DistanceGT {
                        actor1: actor1.to_string(),
                        actor2: actor2.to_string(),
                        distance: min_distance,
                    })
                    .always(),
                );
            }
            ConstraintMode::Violate => {
                constraints.push(
                    LTLFormula::Atom(Proposition::DistanceGT {
                        actor1: actor1.to_string(),
                        actor2: actor2.to_string(),
                        distance: min_distance,
                    })
                    .negate()
                    .eventually(),
                );
            }
            ConstraintMode::Ignore => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::types::{
        ActorRole, ActorSpec, ConstraintModes, LaneChangeConfig, LaneChangeDirection,
        OptimizationTarget, RoadSpec, ScenarioType, ValueOrRange,
    };
    use std::collections::HashMap;

    fn create_test_spec() -> ScenarioSpec {
        let ego_lane_changes = vec![
            LaneChangeConfig {
                direction: LaneChangeDirection::Right,
                start_time: ValueOrRange::Range([2.0, 3.0]),
                duration: ValueOrRange::Range([2.0, 3.0]),
            },
            LaneChangeConfig {
                direction: LaneChangeDirection::Left,
                start_time: ValueOrRange::Range([6.0, 7.0]),
                duration: ValueOrRange::Range([2.0, 3.0]),
            },
        ];

        ScenarioSpec {
            scenario_type: ScenarioType::HeadOn,
            time_step: 0.5,
            duration: 10.0,
            actors: vec![
                ActorSpec {
                    id: "ego".to_string(),
                    role: ActorRole::Ego,
                    lane: 0,
                    position: ValueOrRange::Value(0.0),
                    speed: ValueOrRange::Value(15.0),
                    acceleration: ValueOrRange::Range([-5.0, 3.0]),
                    direction: 1,
                    behavior: HashMap::new(),
                    lane_changes: ego_lane_changes,
                    bicycle_params: None,
                },
                ActorSpec {
                    id: "slow_npc".to_string(),
                    role: ActorRole::Npc,
                    lane: 0, // Same lane as ego
                    position: ValueOrRange::Range([40.0, 60.0]),
                    speed: ValueOrRange::Range([8.0, 10.0]),
                    acceleration: ValueOrRange::Range([-3.0, 1.0]),
                    direction: 1, // Same direction as ego
                    behavior: HashMap::new(),
                    lane_changes: vec![],
                    bicycle_params: None,
                },
                ActorSpec {
                    id: "oncoming_npc".to_string(),
                    role: ActorRole::Npc,
                    lane: 1, // Passing lane (oncoming)
                    position: ValueOrRange::Range([150.0, 180.0]),
                    speed: ValueOrRange::Range([12.0, 15.0]),
                    acceleration: ValueOrRange::Range([-2.0, 1.0]),
                    direction: -1, // Opposite direction
                    behavior: HashMap::new(),
                    lane_changes: vec![],
                    bicycle_params: None,
                },
            ],
            min_ttc: 2.0,
            min_distance: 5.0,
            road: Some(RoadSpec {
                num_lanes: 2,
                lane_width: 3.5,
                lane_directions: vec![1, -1],
                road_length: None,
            }),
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
    fn test_head_on_validate_success() {
        let model = HeadOnModel;
        let spec = create_test_spec();
        let result = model.validate(&spec);
        assert!(result.is_ok(), "Validation failed: {:?}", result.err());
    }

    /// One row per rejection in `HeadOnModel::validate`. Each row changes one
    /// field of a valid spec and names a substring of the message that only
    /// the intended check produces.
    #[test]
    fn test_head_on_validate_rejections() {
        fn swap_directions(
            s: &mut ScenarioSpec,
            first: LaneChangeDirection,
            second: LaneChangeDirection,
        ) {
            s.actors[0].lane_changes = vec![
                LaneChangeConfig {
                    direction: first,
                    start_time: ValueOrRange::Range([2.0, 3.0]),
                    duration: ValueOrRange::Range([2.0, 3.0]),
                },
                LaneChangeConfig {
                    direction: second,
                    start_time: ValueOrRange::Range([6.0, 7.0]),
                    duration: ValueOrRange::Range([2.0, 3.0]),
                },
            ];
        }
        type Mutate<'a> = &'a dyn Fn(&mut ScenarioSpec);
        let rows: Vec<(&str, Mutate, &str)> = vec![
            (
                "two actors",
                &|s| {
                    s.actors.pop();
                },
                "requires exactly 3 actors",
            ),
            (
                "two egos, so one NPC",
                &|s| s.actors[2].role = ActorRole::Ego,
                "requires exactly 2 NPCs, found 1",
            ),
            (
                "no ego lane changes",
                &|s| s.actors[0].lane_changes = vec![],
                "requires exactly 2 lane_changes on ego",
            ),
            (
                "left then right",
                &|s| swap_directions(s, LaneChangeDirection::Left, LaneChangeDirection::Right),
                "first lane change must be 'right'",
            ),
            (
                "right then right",
                &|s| swap_directions(s, LaneChangeDirection::Right, LaneChangeDirection::Right),
                "second lane change must be 'left'",
            ),
            (
                "ego in the last lane",
                &|s| s.actors[0].lane = 1,
                "no lane to the right of ego (lane 1)",
            ),
            (
                // Only the direction changes, so the lane check cannot fire.
                "slow NPC drives the other way",
                &|s| s.actors[1].direction = -1,
                "one NPC must be in the same lane and direction as ego",
            ),
            (
                "oncoming NPC drives the same way",
                &|s| s.actors[2].direction = 1,
                "(passing lane) with opposite direction",
            ),
            (
                // First ends at max 3 + 3 = 6; second starts at min 5.
                "overlapping lane changes",
                &|s| {
                    s.actors[0].lane_changes[1].start_time = ValueOrRange::Range([5.0, 6.0]);
                },
                "Ego lane changes must not overlap",
            ),
        ];
        for (name, mutate, needle) in rows {
            let mut spec = create_test_spec();
            mutate(&mut spec);
            match HeadOnModel.validate(&spec) {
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
    fn test_head_on_generate_safety_requires_an_oncoming_actor() {
        let mut spec = create_test_spec();
        spec.actors[2].direction = 1;
        match HeadOnModel.generate_safety(&spec) {
            Err(ScenarioGenError::InvalidSpec(msg)) => {
                assert!(msg.contains("requires an oncoming actor"), "got {msg:?}")
            }
            other => panic!("expected InvalidSpec, got {other:?}"),
        }
    }

    #[test]
    fn test_head_on_generate_ltl() {
        let model = HeadOnModel;
        let spec = create_test_spec();
        let formula = model.generate_ltl(&spec);
        assert!(formula.is_ok());

        // The overtake must now be enforced: the ego is required to return to
        // its own lane ahead of the slow NPC.
        let formula_str = format!("{}", formula.unwrap());
        assert!(formula_str.contains("InLane"));
        assert!(formula_str.contains("Ahead"));
    }
}
