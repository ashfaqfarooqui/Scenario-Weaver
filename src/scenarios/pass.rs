//! The `pass` family: one actor passes another actor on one path.
//!
//! The passer starts behind the passed actor, in the same lane. Its two `lane_changes` take it
//! out of the lane and back. At the end it is in its start lane, ahead of the passed actor.
//! The side (left or right) is data: the `direction` of the first lane change. The CRUISE base
//! scenarios are `passing_l`, and passing with oncoming traffic.
//!
//! The YAML names the two roles with `behavior.passer` and `behavior.passed` at the top level.
//! Each other actor is traffic: the LTL does not name it, and only the safety bounds and the
//! measures read it.
//!
//! The optional role `behavior.oncoming` names the actor that comes toward the passer on the
//! opposite path (relation `Opposing`): the head-on risk (D17 (b)). The LTL does not name it
//! either. It fills in the pair of a `violate` mode, see [`PassModel::generate_safety`].
//!
//! The passer and the passed actor drive on one path (relation `Parallel`). `validate` rejects
//! each other relation, because "behind" and "ahead" have no meaning for a pair that meets or
//! crosses.

use crate::dsl::types::{ActorSpec, ConstraintMode, ScenarioSpec};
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

/// The oncoming actor of `spec`, from `behavior.oncoming`, or `None` if the key is not set.
///
/// # Errors
/// `InvalidSpec` if the key names no actor, or names the passer or the passed actor.
fn oncoming<'a>(
    spec: &'a ScenarioSpec,
    passer: &ActorSpec,
    passed: &ActorSpec,
) -> Result<Option<&'a ActorSpec>> {
    let Some(id) = spec.behavior.oncoming.as_ref() else {
        return Ok(None);
    };
    for (key, actor) in [("passer", passer), ("passed", passed)] {
        if &actor.id == id {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "pass: `behavior.{key}` and `behavior.oncoming` are both `{id}`; they must name \
                 two actors"
            )));
        }
    }
    let actor = spec.actors.iter().find(|a| &a.id == id).ok_or_else(|| {
        ScenarioGenError::InvalidSpec(format!(
            "pass: `behavior.oncoming` is `{id}`, but no actor has that id"
        ))
    })?;
    Ok(Some(actor))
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

        if let Some(oncoming) = oncoming(spec, passer, passed)? {
            let oncoming_path = &paths[&oncoming.id];
            match graph.relation(passer_path, oncoming_path) {
                Some(PairRelation::Opposing { .. }) => {}
                relation => {
                    return Err(ScenarioGenError::InvalidSpec(format!(
                        "pass needs the oncoming actor `{}` on the path opposite to the path of \
                         the passer `{}` (relation Opposing), but their paths `{oncoming_path}` \
                         and `{passer_path}` have the relation {}",
                        oncoming.id,
                        passer.id,
                        relation.map_or("unknown", PairRelation::kind)
                    )));
                }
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

    /// The safety set. Without `behavior.oncoming` it is the default set of each scenario
    /// type: one breach of any pair satisfies a `violate` mode of `min_ttc` or
    /// `min_distance`.
    ///
    /// With `behavior.oncoming`, a `violate` mode of `min_ttc` or `min_distance` applies to
    /// the pair passer and oncoming actor only (D17 (b)). The head-on risk is that pair. The
    /// other pairs get no bound of that field: a breach of another pair is permitted, and the
    /// solver does not have to find one. An `enforce` mode stays a property of the scene and
    /// applies to each pair. This is the rule of the old `head_on::generate_safety`
    /// (`4ecd8b0`). The role fills in the pair only; it selects no other event (D9).
    fn generate_safety(&self, spec: &ScenarioSpec) -> Result<LTLFormula> {
        let (passer, passed) = roles(spec)?;
        let Some(oncoming) = oncoming(spec, passer, passed)? else {
            return super::generate_default_safety(spec);
        };
        let head_on_pair = |a1: &str, a2: &str| {
            (a1 == passer.id && a2 == oncoming.id) || (a1 == oncoming.id && a2 == passer.id)
        };

        // The pairs of the default set: each pair whose paths have a shared frame.
        let graph = crate::road::lane_graph(spec)?;
        let paths = self.actor_paths(spec);
        let pairs: Vec<_> = super::actor_pairs(spec)
            .into_iter()
            .filter(|(a1, a2)| {
                graph
                    .relation(&paths[*a1], &paths[*a2])
                    .is_some_and(PairRelation::has_shared_frame)
            })
            .collect();
        let pairs_for = |mode: ConstraintMode| {
            pairs
                .iter()
                .copied()
                .filter(move |&(a1, a2)| mode != ConstraintMode::Violate || head_on_pair(a1, a2))
        };

        let (min_ttc, min_distance) = (spec.straight_min_ttc()?, spec.straight_min_distance()?);
        let mut constraints = Vec::new();
        let ttc_mode = spec.constraint_modes.min_ttc();
        super::push_constraint(
            &mut constraints,
            ttc_mode,
            pairs_for(ttc_mode).map(|(a1, a2)| {
                LTLFormula::Atom(Proposition::Ttcgt {
                    actor1: a1.to_string(),
                    actor2: a2.to_string(),
                    ttc: min_ttc,
                })
            }),
            super::AtomPolarity::Positive,
        );
        let dist_mode = spec.constraint_modes.min_distance();
        super::push_constraint(
            &mut constraints,
            dist_mode,
            pairs_for(dist_mode).map(|(a1, a2)| {
                LTLFormula::Atom(Proposition::DistanceGT {
                    actor1: a1.to_string(),
                    actor2: a2.to_string(),
                    distance: min_distance,
                })
            }),
            super::AtomPolarity::Positive,
        );

        // The other fields have no pair of their own. They are as in the default set.
        super::push_lateral_distance_bound(spec, &mut constraints)?;
        super::push_speed_bounds(spec, &mut constraints);

        Ok(LTLFormula::conjunction(constraints))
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
                "passer is the ego, oncoming actor on the opposite path",
                pass_with_oncoming_spec(),
            ),
        ] {
            let result = PassModel.validate(&spec);
            assert!(result.is_ok(), "{name}: {:?}", result.err());
        }
    }

    /// One row per rejection in `PassModel::validate`, `roles` and `oncoming`. Each row
    /// changes one field of a valid spec and names substrings of the message that only the
    /// intended check produces. The rows of `behavior.oncoming` start from
    /// `pass_with_oncoming_spec`, the other rows from `pass_spec`.
    #[test]
    fn test_pass_validate_rejections() {
        type Mutate<'a> = &'a dyn Fn(&mut ScenarioSpec);
        let oncoming_rows: Vec<(&str, Mutate<'_>, &[&str])> = vec![
            (
                "oncoming names no actor",
                &|s| s.behavior.oncoming = Some("ghost".to_string()),
                &["`behavior.oncoming` is `ghost`, but no actor has that id"],
            ),
            (
                "oncoming is the passer",
                &|s| s.behavior.oncoming = Some("ego".to_string()),
                &["`behavior.passer` and `behavior.oncoming` are both `ego`"],
            ),
            (
                "oncoming is the passed actor",
                &|s| s.behavior.oncoming = Some("slow_npc".to_string()),
                &["`behavior.passed` and `behavior.oncoming` are both `slow_npc`"],
            ),
            (
                // Lane 1 is a forward lane, thus the oncoming actor drives on `road_fwd`.
                "passer and oncoming actor on one path",
                &|s| s.road = Some(road(vec![1, 1])),
                &[
                    "the oncoming actor `oncoming_npc`",
                    "relation Opposing",
                    "have the relation Parallel",
                ],
            ),
        ];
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
        let rows = oncoming_rows
            .into_iter()
            .map(|row| (pass_with_oncoming_spec as fn() -> ScenarioSpec, row))
            .chain(rows.into_iter().map(|row| (pass_spec as fn() -> _, row)));
        for (base, (name, mutate, needles)) in rows {
            let mut spec = base();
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
    /// The safety set of `min_ttc` and `min_distance` on `pass_with_oncoming_spec` (actors
    /// `ego`, `slow_npc`, `oncoming_npc`; the ego is the passer). With `behavior.oncoming`, a
    /// `violate` mode applies to the pair passer and oncoming actor only, and an `enforce`
    /// mode applies to each pair. Without `behavior.oncoming`, one breach of any pair
    /// satisfies `violate`.
    #[test]
    fn test_pass_generate_safety_puts_violate_on_the_oncoming_pair() {
        use crate::dsl::types::{ConstraintMode, ConstraintModes};
        use ConstraintMode::{Enforce, Violate};

        let ttc = |a1: &str, a2: &str| {
            LTLFormula::Atom(Proposition::Ttcgt {
                actor1: a1.to_string(),
                actor2: a2.to_string(),
                ttc: 2.0,
            })
        };
        let dist = |a1: &str, a2: &str| {
            LTLFormula::Atom(Proposition::DistanceGT {
                actor1: a1.to_string(),
                actor2: a2.to_string(),
                distance: 5.0,
            })
        };
        let all_pairs = [
            ("ego", "slow_npc"),
            ("ego", "oncoming_npc"),
            ("slow_npc", "oncoming_npc"),
        ];
        let breach_any = |atom: &dyn Fn(&str, &str) -> LTLFormula| {
            LTLFormula::disjunction(all_pairs.iter().map(|(a, b)| atom(a, b).negate()).collect())
                .eventually()
        };

        // (name, oncoming role set, min_ttc mode, min_distance mode, expected formula)
        let rows = [
            (
                "oncoming, both violate",
                true,
                Violate,
                Violate,
                LTLFormula::conjunction(vec![
                    ttc("ego", "oncoming_npc").negate().eventually(),
                    dist("ego", "oncoming_npc").negate().eventually(),
                ]),
            ),
            (
                "oncoming, enforce ttc, violate distance",
                true,
                Enforce,
                Violate,
                LTLFormula::conjunction(
                    all_pairs
                        .iter()
                        .map(|(a, b)| ttc(a, b).always())
                        .chain([dist("ego", "oncoming_npc").negate().eventually()])
                        .collect(),
                ),
            ),
            (
                "no oncoming, both violate",
                false,
                Violate,
                Violate,
                LTLFormula::conjunction(vec![breach_any(&ttc), breach_any(&dist)]),
            ),
        ];
        for (name, with_oncoming, ttc_mode, dist_mode, expected) in rows {
            let mut spec = pass_with_oncoming_spec();
            if !with_oncoming {
                spec.behavior.oncoming = None;
            }
            spec.constraint_modes = ConstraintModes::Detailed {
                min_ttc: ttc_mode,
                min_distance: dist_mode,
                max_velocity: Enforce,
                min_velocity: Enforce,
                min_lateral_distance: Enforce,
                max_relative_velocity: Enforce,
                zone_order: Enforce,
                pet: Enforce,
            };
            let safety = PassModel.generate_safety(&spec).expect("a valid spec");
            assert_eq!(safety, expected, "{name}");
        }
    }
}
