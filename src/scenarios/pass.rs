//! The `pass` family: one actor passes another actor on one path.
//!
//! The passer starts behind the passed actor, in the same lane. Its two `lane_changes` take it
//! out of the lane and back. At the end it is in its start lane, ahead of the passed actor.
//! The side (left or right) is data: the `direction` of the first lane change. The CRUISE base
//! scenarios are `passing_l`, and passing with oncoming traffic.
//!
//! The YAML names the two roles with `behavior.passer` and `behavior.passed` at the top level.
//! Each other actor is traffic: the LTL does not name it, and only the safety bounds and the
//! measures read it. An oncoming vehicle in the passing lane is traffic of this kind.
//!
//! The passer and the passed actor drive on one path (relation `Parallel`). `validate` rejects
//! each other relation, because "behind" and "ahead" have no meaning for a pair that meets or
//! crosses.

use crate::dsl::types::{ActorSpec, ScenarioSpec};
use crate::error::{Result, ScenarioGenError};
use crate::ltl::formula::{LTLFormula, LaneRef, Proposition};
use crate::road::PairRelation;
use crate::scenarios::ScenarioModel;

/// The `pass` scenario model.
pub(crate) struct PassModel;

/// The passer and the passed actor of `spec`, from `behavior.passer` and `behavior.passed`.
///
/// # Errors
/// `InvalidSpec` if a key is missing, names no actor, or both keys name one actor.
fn roles(spec: &ScenarioSpec) -> Result<(&ActorSpec, &ActorSpec)> {
    let role = |key: &str, id: Option<&String>| {
        let id = id.ok_or_else(|| {
            ScenarioGenError::InvalidSpec(format!(
                "pass requires `behavior.{key}`: the id of the actor in that role"
            ))
        })?;
        spec.actors.iter().find(|a| &a.id == id).ok_or_else(|| {
            ScenarioGenError::InvalidSpec(format!(
                "pass: `behavior.{key}` is `{id}`, but no actor has that id"
            ))
        })
    };
    let passer = role("passer", spec.behavior.passer.as_ref())?;
    let passed = role("passed", spec.behavior.passed.as_ref())?;
    if passer.id == passed.id {
        return Err(ScenarioGenError::InvalidSpec(format!(
            "pass: `behavior.passer` and `behavior.passed` are both `{}`; they must name two actors",
            passer.id
        )));
    }
    Ok((passer, passed))
}

impl ScenarioModel for PassModel {
    fn validate(&self, spec: &ScenarioSpec) -> Result<()> {
        let (passer, passed) = roles(spec)?;

        let graph = crate::road::lane_graph(spec)?;
        let paths = self.actor_paths(spec);
        let (passer_path, passed_path) = (&paths[&passer.id], &paths[&passed.id]);
        match graph.relation(passer_path, passed_path) {
            Some(PairRelation::Parallel { .. }) => {}
            relation => {
                return Err(ScenarioGenError::InvalidSpec(format!(
                    "pass needs the passer `{}` and the passed actor `{}` on one path \
                     (relation Parallel), but their paths `{passer_path}` and `{passed_path}` \
                     have the relation {}",
                    passer.id,
                    passed.id,
                    relation.map_or("unknown", PairRelation::kind)
                )));
            }
        }

        if passer.lane != passed.lane {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "pass requires the passer `{}` to start in the lane of the passed actor `{}`: \
                 lane {} is not lane {}",
                passer.id, passed.id, passer.lane, passed.lane
            )));
        }

        let [out, back] = passer.lane_changes.as_slice() else {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "pass requires exactly 2 lane_changes on the passer `{}` (out and back), found {}",
                passer.id,
                passer.lane_changes.len()
            )));
        };
        if out.direction == back.direction {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "pass: the second lane change of the passer `{}` must go back to its lane, \
                 thus opposite to the first ({:?}), not {:?}",
                passer.id, out.direction, back.direction
            )));
        }

        let first_end_max = out.start_time.max() + out.duration.max();
        let second_start_min = back.start_time.min();
        if first_end_max > second_start_min {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "pass: the lane changes of the passer `{}` must not overlap: the first ends at \
                 max {first_end_max} but the second starts at min {second_start_min}",
                passer.id
            )));
        }

        Ok(())
    }

    fn generate_ltl(&self, spec: &ScenarioSpec) -> Result<LTLFormula> {
        let (passer, passed) = roles(spec)?;
        let (passer_id, passed_id) = (passer.id.as_str(), passed.id.as_str());

        // The passing lane: the start lane plus the delta of the first lane change. The delta
        // comes from the path of the passer, as in the kinematics encoder
        // (`LateralFrame::lane_change_delta`). `validate` requires two lane changes, and
        // `ScenarioSpec::validate` keeps each target lane on the road.
        let frame = crate::solver::encoder_utils::actor_lateral_frame(spec, &passer.id);
        let delta = passer.lane_changes.first().map_or(0, |lc| {
            frame.map_or(0, |frame| frame.lane_change_delta(lc.direction))
        });
        let original_lane = passer.lane;
        let passing_lane = usize::try_from(
            i64::try_from(original_lane)
                .unwrap_or(i64::MAX)
                .saturating_add(delta),
        )
        .unwrap_or(0);

        let in_lane = |actor: &str, lane: usize| {
            LTLFormula::Atom(Proposition::InLane {
                actor: actor.to_string(),
                lane: LaneRef::Index(lane),
            })
        };
        let ahead = |actor1: &str, actor2: &str| {
            LTLFormula::Atom(Proposition::Ahead {
                actor1: actor1.to_string(),
                actor2: actor2.to_string(),
            })
        };

        // The start: both actors in their lane, and the passed actor ahead of the passer.
        let init = in_lane(passed_id, passed.lane)
            .and(in_lane(passer_id, passer.lane))
            .and(ahead(passed_id, passer_id));

        // The passer stays in its lane until it is in the passing lane. Then it is eventually
        // back in its lane and ahead of the passed actor.
        let leave = in_lane(passer_id, original_lane).until(in_lane(passer_id, passing_lane));
        let return_ahead = in_lane(passer_id, original_lane)
            .and(ahead(passer_id, passed_id))
            .eventually();

        Ok(init.and(leave.and(return_ahead)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::types::{LaneChangeDirection, ValueOrRange};
    use crate::test_support::{pass_spec, pass_with_oncoming_spec, road};

    #[test]
    fn test_pass_validate_success() {
        for (name, spec) in [
            ("passer is an npc", pass_spec()),
            (
                "passer is the ego, oncoming traffic",
                pass_with_oncoming_spec(),
            ),
        ] {
            let result = PassModel.validate(&spec);
            assert!(result.is_ok(), "{name}: {:?}", result.err());
        }
    }

    /// One row per rejection in `PassModel::validate` and `roles`. Each row changes one field
    /// of a valid spec and names substrings of the message that only the intended check
    /// produces.
    #[test]
    fn test_pass_validate_rejections() {
        type Mutate<'a> = &'a dyn Fn(&mut ScenarioSpec);
        let rows: Vec<(&str, Mutate<'_>, &[&str])> = vec![
            (
                "no passer",
                &|s| s.behavior.passer = None,
                &["pass requires `behavior.passer`"],
            ),
            (
                "no passed actor",
                &|s| s.behavior.passed = None,
                &["pass requires `behavior.passed`"],
            ),
            (
                "passer names no actor",
                &|s| s.behavior.passer = Some("ghost".to_string()),
                &["`behavior.passer` is `ghost`, but no actor has that id"],
            ),
            (
                "one actor in both roles",
                &|s| s.behavior.passed = s.behavior.passer.clone(),
                &["are both `npc`"],
            ),
            (
                // The passed actor starts in the backward lane 2, thus it drives on `road_bwd`.
                "passer and passed on opposing paths",
                &|s| {
                    s.road = Some(road(vec![1, 1, -1]));
                    s.actors[0].lane = 2;
                },
                &["`road_fwd`", "`road_bwd`", "Opposing"],
            ),
            (
                "passer in another lane",
                &|s| s.actors[1].lane = 0,
                &["to start in the lane of the passed actor `ego`: lane 0 is not lane 1"],
            ),
            (
                "one lane change",
                &|s| s.actors[1].lane_changes.truncate(1),
                &["exactly 2 lane_changes on the passer `npc` (out and back), found 1"],
            ),
            (
                "left then left",
                &|s| s.actors[1].lane_changes[1].direction = LaneChangeDirection::Left,
                &["must go back to its lane", "(Left), not Left"],
            ),
            (
                // The first ends at max 3 + 2 = 5; the second starts at min 4.
                "overlapping lane changes",
                &|s| {
                    s.actors[1].lane_changes[1].start_time = ValueOrRange::Range([4.0, 5.0]);
                },
                &["must not overlap"],
            ),
        ];
        for (name, mutate, needles) in rows {
            let mut spec = pass_spec();
            mutate(&mut spec);
            match PassModel.validate(&spec) {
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

    /// The side is data: one skeleton for a pass on the left (`pass_spec`, the npc passes
    /// from lane 1 through lane 0) and on the right (`pass_with_oncoming_spec`, the ego passes
    /// from lane 0 through lane 1). The oncoming actor is traffic and is not in the formula.
    #[test]
    fn test_pass_generate_ltl_fills_in_roles_and_lanes() {
        let in_lane = |actor: &str, lane: usize| {
            format!("InLane {{ actor: \"{actor}\", lane: Index({lane}) }}")
        };
        let ahead = |a1: &str, a2: &str| format!("Ahead {{ actor1: \"{a1}\", actor2: \"{a2}\" }}");
        // (spec, passer, passed, start lane, passing lane)
        let rows = [
            (pass_spec(), "npc", "ego", 1, 0),
            (pass_with_oncoming_spec(), "ego", "slow_npc", 0, 1),
        ];
        let rows = rows.map(|(spec, passer, passed, lane, passing)| {
            let expected = format!(
                "((({} ∧ {}) ∧ {}) ∧ (({} U {}) ∧ F(({} ∧ {}))))",
                in_lane(passed, lane),
                in_lane(passer, lane),
                ahead(passed, passer),
                in_lane(passer, lane),
                in_lane(passer, passing),
                in_lane(passer, lane),
                ahead(passer, passed),
            );
            (spec, expected)
        });
        for (spec, expected) in rows {
            let formula = PassModel.generate_ltl(&spec).expect("a valid spec");
            assert_eq!(formula.to_string(), expected);
        }
    }
}
