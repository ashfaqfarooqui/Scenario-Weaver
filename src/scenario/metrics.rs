//! Scenario extraction and post-solve validation metrics.
//!
//! Converts a satisfying Z3 model into the [`Scenario`](crate::scenario::model::Scenario)
//! output structure, then independently re-derives the safety metrics (`min_distance`,
//! `min_ttc`, per-actor velocity/acceleration bounds, ...) from the extracted trajectories.
//! This is the only place a generated scenario is checked against its spec independently
//! of the solver that produced it — see `GenericEncoder::compute_validation_metrics`
//! for the full audit of which `Proposition` each check corresponds to.

use crate::road::{Interval, PairRelation};
use crate::scenario::model::{PairPet, Violation, ViolationKind};
use crate::scenario::visualization_common::vehicle_heading;
use crate::scenarios::lateral_relevance_window;
use crate::solver::backend::Z3Backend;
use crate::solver::encoder::{
    EncoderAccessor, GenericEncoder, METRIC_TOL, TTC_CLOSING_SPEED_EPSILON,
};
use crate::solver::encoder_utils::same_lane_f64;
use crate::solver::measures::{
    gap_f64, on_one_frame_f64, pet_steps_f64, relative_speed_f64, speed_f64, ttc_f64,
};

impl<B: Z3Backend + 'static> GenericEncoder<B> {
    /// Extract scenario from Z3 model
    ///
    /// Converts the Z3 solution (satisfying assignment) into a Scenario
    /// JSON structure with actor trajectories.
    pub fn extract_scenario(
        &self,
        model: &z3::Model,
    ) -> crate::error::Result<crate::scenario::model::Scenario> {
        use crate::dsl::types::ActorRole;

        // Get RoadSpec from ScenarioSpec (required, should always exist after validation)
        let mut road = self
            .spec
            .road
            .as_ref()
            .ok_or_else(|| {
                crate::error::ScenarioGenError::ExtractionFailed(
                    "RoadSpec is required - should be validated during spec parsing".to_string(),
                )
            })?
            .clone();
        // The scenario gives the length that the paths have (the `length` of the `Opposing`
        // relation). The world map of `road_bwd` reads it (`path_state_to_world`). A parsed
        // spec has the length already.
        if let RoadSpec::Straight(straight) = &mut road {
            if straight.road_length.is_none() {
                let relation = self
                    .road_graph()
                    .relation(crate::road::STRAIGHT_FWD, crate::road::STRAIGHT_BWD);
                if let Some(PairRelation::Opposing { length }) = relation {
                    straight.road_length = Some(*length);
                }
            }
        }

        let mut scenario = crate::scenario::model::Scenario::new(
            self.spec.scenario_type.to_string(),
            self.spec.time_step,
            self.spec.duration,
            road,
        );

        // Extract trajectory for each actor
        for actor in &self.spec.actors {
            let role_str = match actor.role {
                ActorRole::Ego => "ego",
                ActorRole::Npc => "npc",
                ActorRole::Pedestrian => "pedestrian",
            };

            let trajectory = self.extract_actor_trajectory(model, &actor.id, role_str)?;
            scenario.add_actor(trajectory);
        }

        // Compute validation metrics
        self.compute_validation_metrics(&mut scenario)?;

        Ok(scenario)
    }

    /// Extract trajectory for a single actor
    fn extract_actor_trajectory(
        &self,
        model: &z3::Model,
        actor_id: &str,
        role: &str,
    ) -> crate::error::Result<crate::scenario::model::ActorTrajectory> {
        self.coord_encoder
            .extract_actor_trajectory(model, actor_id, role)
    }

    /// Compute validation metrics from the scenario trajectories
    ///
    /// # Audit — every `Proposition` variant, what is encoded, what is measured
    ///
    /// This is the **only** place a generated scenario is checked against its
    /// spec independently of the solver that produced it. Measuring only a
    /// subset of fields (say, just `min_distance`, `min_ttc`,
    /// `min_lateral_distance`) would leave everything else a scenario model
    /// can lower a [`Proposition`](crate::ltl::formula::Proposition) to
    /// unchecked, making `all_constraints_satisfied` partly the encoder
    /// marking its own homework. Every row below states *encoded* and
    /// *measured* separately: a field can be lowered correctly and still be
    /// measured generically (or not at all), and the two failures look
    /// identical from the JSON output.
    ///
    /// | Proposition | Encoded (production caller) | Measured here | Verdict |
    /// |---|---|---|---|
    /// | `InLane` | every scenario type (lane bookkeeping) | — | not a spec field, no metric to check |
    /// | `Ahead` | `enter_lead.rs`, `exit_lead.rs`, `longitudinal.rs`, `pass.rs` | — | structural ordering, not a spec field |
    /// | `Approaching` | `scenarios/mod.rs::cut_in_conflict` | — | structural antecedent for `Ttcgt`'s reachability; its effect shows up in the TTC measurement below |
    /// | `OnSidewalk` / `CrossingRoad` | `pedestrian_crossing.rs::generate_ltl` | — | LTL goals, not spec thresholds |
    /// | `PedestrianTTCGuard` | `pedestrian_crossing.rs::generate_safety`, `Enforce` only | — | structural antecedent for `PedestrianTTCGT`'s reachability, the pedestrian twin of `Approaching`; it is *the same formula* as that proposition's own guard (one lowering, `encode_pedestrian_ttc_guard`), so its effect shows up in the pedestrian TTC check below rather than in a metric of its own |
    /// | **`DistanceGT`** | `scenarios/mod.rs::generate_default_safety` | `min_distance` block below, `same_lane`-gated `\|dx\|`, non-strict boundary | **agrees** — same guard predicate ([`encode_same_lane_constraint`](crate::solver::encoder_utils::encode_same_lane_constraint)/[`same_lane_f64`]), same boundary |
    /// | **`Ttcgt`** | `scenarios/mod.rs::generate_default_safety` | `min_ttc` block below, `same_lane` + closing-speed gated, same `TTC_CLOSING_SPEED_EPSILON` | **agrees** |
    /// | **`RectangularDistanceGT`** (`min_lateral_distance`) | `scenarios/mod.rs::push_lateral_distance_bound`, every pair of every scenario type, all three modes | `min_lateral_distance` block, **guarded**: `\|dy\| >= d` is required only where `\|dx\| < W`, `W = ` [`lateral_relevance_window`] | **agrees** — same window function, same non-strict boundary. Any pair that is ever in one lane (a cut-in, an overtake, a crossing pedestrian) breaks the unguarded reading, so the guard is the property, not a relaxation of it |
    /// | **`VelocityLT`** (`max_velocity`) | `scenarios/mod.rs::push_speed_bounds`, all actors, unguarded | per-actor `\|s_dot\|` check | measured (a test-only re-derivation also exists in `tests/common/invariants.rs`) |
    /// | **`VelocityGT`** (`min_velocity`) | `scenarios/mod.rs::push_speed_bounds`, all actors, unguarded | per-actor `\|s_dot\|` check | measured. No corpus example sets it; covered by a constructed test below |
    /// | **`RelativeVelocityGT`** (`max_relative_velocity`) | `scenarios/mod.rs::push_speed_bounds`, all pairs, no lane guard, negated polarity; `false` on a pair with no shared frame | per-pair `\|s_dot1-s_dot2\|` check, on a pair with a shared frame only | measured — `unsafe_following.yaml` is an adversarial corpus example built to violate exactly this field. A `Crossing` pair gets no check: the encoder does not bound it, and `crossing_conflict` rejects the key |
    /// | **`RectangularDistanceGT`** (pedestrian `min_distance`) | `pedestrian_crossing.rs::generate_safety`, `Enforce` only | box check for pairs containing a pedestrian, rather than the generic `same_lane`-gated `\|dx\|` — a pedestrian's lane is pinned to 0 (`pedestrian_crossing.rs::add_z3_constraints`) and so is the ego's, making `same_lane` structurally true. The scalar `min_distance` of the pair is the clearance of the bodies, not the box | **measured differently from the generic pair check** — see doc note on the pedestrian branch below |
    /// | **`PedestrianTTCGT`** (pedestrian `min_ttc`) | `pedestrian_crossing.rs::generate_safety`, `Enforce` only | guarded ego-behind/on-road TTC check, mirroring the encoder's own guard. The scalar `min_ttc` of the pair is this TTC | **measured differently**, same root cause as the row above |
    ///
    /// `Distance2DGT`, `ManhattanDistanceGT`, `OnLeftOf`, and `OnRightOf` have no
    /// non-test caller in `src/scenarios/` and no validator check, so they are
    /// not kept as permanent "unmeasured" bookkeeping for code nothing emits.
    /// If a future scenario type needs 2D/Manhattan distance or lateral
    /// ordering, reintroduce the proposition alongside its row here and a
    /// check above, not before.
    ///
    /// ## Pairs with no shared frame
    ///
    /// The pair checks above read a gap in `x` and a lane from `y`. They apply only to a pair
    /// whose paths have a shared frame (`PairRelation::has_shared_frame`), which is each pair
    /// on the straight road. A pair whose paths cross (`Crossing`, the T-junction) has no gap
    /// and no TTC. It gets an entry in `validation.pet` instead, with the PET of
    /// [`pet_steps_f64`] in whole steps, and a `Pet` violation if the PET is below
    /// `pet.min`. This is the `f64` form of the formula that `crossing_conflict` asserts for
    /// `constraint_modes.pet`. A pair whose paths do not meet gets no pair check.
    ///
    /// ## The pedestrian branch, in detail
    ///
    /// `pedestrian_crossing.rs` only lowers `RectangularDistanceGT` /
    /// `PedestrianTTCGT` when `min_distance`/`min_ttc` are `Enforce` (there is
    /// no `Violate` lowering at all for either — flagged below, since fixing
    /// it means editing a fenced file). The box's thresholds
    /// (`min_distance / rules.pedestrian_box_divisors[0]`, `min_distance /
    /// rules.pedestrian_box_divisors[1]`) live in `spec.rules`; the defaults are
    /// `DEFAULT_PEDESTRIAN_BOX_LONGITUDINAL_DIVISOR` and
    /// `DEFAULT_PEDESTRIAN_BOX_LATERAL_DIVISOR` in `src/dsl/types.rs`, so
    /// there is exactly one copy of each number. Kept as
    /// divisors rather than multiplied ratios: `x / 1.5` and `x * (1.0/1.5)`
    /// are not bit-identical in IEEE-754. This measurement is what makes a
    /// mismatch between the two files visible at all — a pedestrian pair
    /// that only satisfies the box's longitudinal branch (large `\|dx\|`,
    /// small `\|dy\|`) must not be reported as a `min_distance` *violation*
    /// by the generic check when the encoded box is genuinely satisfied —
    /// that would be a false positive, not just a blind spot. See
    /// `test_pedestrian_box_is_measured_not_the_longitudinal_proxy`.
    ///
    /// For a pedestrian pair, the scalars `scenario.validation.min_distance` and
    /// `min_ttc` also have their own reading ([`pedestrian_step_metrics`]), not the
    /// same-lane longitudinal reading of the other pairs:
    ///
    /// - `min_distance` is the smallest clearance of the two bodies: the rectangles of
    ///   the `dimensions` of the actors, centred on their positions, along their
    ///   headings ([`body_clearance`]). It is 0 if the bodies touch. The longitudinal
    ///   gap is not a distance for a pedestrian that crosses the road: a vehicle at the
    ///   `x` of the pedestrian can pass it with 0.4 m between the bodies.
    /// - `min_ttc` is the smallest TTC of `PedestrianTTCGT`, the measure that the
    ///   `min_ttc` of the spec limits for this pair, and that the `pedestrian_ttc`
    ///   violations report.
    ///
    /// The clearance is not the box that `min_distance` gives in the encoder. The box
    /// reads the reference points and no `dimensions`. Thus `min_distance` below the
    /// `min_distance` of the spec is not a violation for a pedestrian pair, and a
    /// clearance of 0 can occur with no `pedestrian_distance_box` violation.
    /// `tests/common/invariants.rs::check_extraction_agreement` derives both scalars
    /// again from the actor boxes of the JSON.
    fn compute_validation_metrics(
        &self,
        scenario: &mut crate::scenario::model::Scenario,
    ) -> crate::error::Result<()> {
        use crate::dsl::types::ActorRole;

        let mut min_ttc: Option<f64> = None;
        let mut min_distance: Option<f64> = None;
        let mut violations = Vec::new();
        let mut pets = Vec::new();

        // The validator's "same lane" test must be the *same*
        // predicate the encoder asserts, or the tool enforces one thing and
        // reports another. `encode_same_lane_constraint` (and the TTC /
        // distance propositions built on it) is
        //     lane1 == lane2  OR  |py1 - py2| < lane_width / 2
        // — the discrete match alone misses actors that are laterally
        // overlapping mid-manoeuvre or travelling in opposite directions.
        //
        // It is not enough to write the same formula here; it has to
        // be the same *function*. Re-typed as a bare `f64` `<`, this would
        // disagree with the exact evaluation on the boundary — exactly where
        // adjacent lane centres sit — and report gaps the encoder never
        // constrained as breaches. `same_lane_f64` is the one `f64` reading of
        // the predicate, with the rounding budget the exact side does not
        // need; see `encoder_utils::LANE_OVERLAP_EPS`.
        let lane_width = self.spec.get_lane_width();

        // The longitudinal window inside which `min_lateral_distance` is a
        // safety property for any pair, from the one definition the encoder
        // also uses (`scenarios::lateral_relevance_window`). Hoisted out of
        // the per-step loop: it depends only on the spec. The only way it
        // fails is a spec with no ego, which validation already rejects.
        let lateral_window = lateral_relevance_window(&self.spec)?;

        // Compute pairwise metrics for all actor combinations
        for (i, actor1) in self.spec.actors.iter().enumerate() {
            for actor2 in self.spec.actors.iter().skip(i + 1) {
                let id1 = &actor1.id;
                let id2 = &actor2.id;
                let traj1 = scenario.get_actor(id1).ok_or_else(|| {
                    crate::error::ScenarioGenError::ActorNotFound(format!("Actor {} missing", id1))
                })?;
                let traj2 = scenario.get_actor(id2).ok_or_else(|| {
                    crate::error::ScenarioGenError::ActorNotFound(format!("Actor {} missing", id2))
                })?;

                // The measures below read the straight road: a gap in `x` and a lane from
                // `y`. They need a shared frame. A pair whose paths cross has a PET instead,
                // and a pair whose paths do not meet has no pair measure.
                let relation = self
                    .road_graph()
                    .relation(self.actor_path(id1), self.actor_path(id2));
                // A pair whose paths merge has a PET on the overlap before the merge point,
                // and a gap and a TTC on the frame of the merge after it.
                if let Some(merge @ PairRelation::Merge { .. }) = relation {
                    if let Some((zone_a, zone_b)) = self
                        .road_graph()
                        .conflict_zones(self.actor_path(id1), self.actor_path(id2))
                    {
                        let (pet, violation) = self.pair_pet([traj1, traj2], [zone_a.s, zone_b.s]);
                        violations.extend(violation);
                        pets.push(pet);
                    }
                    for t in 0..=self.horizon {
                        let step = merge_step_metrics(
                            merge,
                            &traj1.states[t],
                            &traj2.states[t],
                            lane_width,
                        );
                        if let Some(d) = step.distance {
                            min_distance = Some(min_distance.map_or(d, |m: f64| m.min(d)));
                        }
                        if let Some(ttc) = step.ttc {
                            min_ttc = Some(min_ttc.map_or(ttc, |m: f64| m.min(ttc)));
                        }
                        let time = t as f64 * self.spec.time_step;
                        violations.extend(gap_violations(
                            time,
                            [id1, id2],
                            step,
                            self.spec.min_distance,
                            self.spec.min_ttc,
                        ));
                    }
                    continue;
                }
                if !relation.is_some_and(PairRelation::has_shared_frame) {
                    if let Some(PairRelation::Crossing { zone_a, zone_b }) = relation {
                        let (pet, violation) = self.pair_pet([traj1, traj2], [zone_a.s, zone_b.s]);
                        violations.extend(violation);
                        pets.push(pet);
                    }
                    continue;
                }
                // A pair with a shared frame is on a straight road, which gives both limits.
                let ttc_limit = self.spec.straight_min_ttc()?;
                let distance_limit = self.spec.straight_min_distance()?;

                // `RectangularDistanceGT`/`PedestrianTTCGT` are the only
                // propositions any scenario type lowers for a pair involving a
                // pedestrian (see the audit above); the generic same-lane
                // longitudinal model is the wrong one for a perpendicular
                // crossing, so pairs like this take a different branch below
                // rather than silently reusing it.
                let pedestrian_pair =
                    actor1.role == ActorRole::Pedestrian || actor2.role == ActorRole::Pedestrian;

                for t in 0..=self.horizon {
                    let state1 = &traj1.states[t];
                    let state2 = &traj2.states[t];

                    // The longitudinal gap, with no lane test: the lateral check below reads it.
                    let distance = gap_f64(state1.position().x, state2.position().x);

                    // `pair_step_metrics` is the one per-step reading of the
                    // pair. The GIF overlay calls it too, so the two cannot
                    // disagree. For a pedestrian pair it gives the clearance of
                    // the two bodies and the TTC of `PedestrianTTCGT`
                    // (`pedestrian_step_metrics`), not the longitudinal gap.
                    // `tests/common/invariants.rs::check_extraction_agreement`
                    // derives both again from the actor boxes of the JSON.
                    // The distance violations of a pedestrian pair come from
                    // the box below, not from the clearance.
                    let step = pair_step_metrics([traj1, traj2], t, &scenario.road);
                    if let Some(d) = step.distance {
                        min_distance = Some(min_distance.map_or(d, |m: f64| m.min(d)));
                    }
                    if let Some(ttc) = step.ttc {
                        min_ttc = Some(min_ttc.map_or(ttc, |m: f64| m.min(ttc)));
                    }

                    if pedestrian_pair {
                        // Mirrors `Proposition::RectangularDistanceGT`
                        // (encoder.rs, `encode_proposition`) and
                        // `Proposition::PedestrianTTCGT`, both lowered only by
                        // `pedestrian_crossing.rs`. See the doc note above for
                        // why the thresholds are reproduced rather than
                        // shared. This *replaces* the generic longitudinal
                        // violation check for this pair — the generic
                        // `distance < min_distance` reading has no bearing on
                        // whether the box the encoder actually asserted was
                        // satisfied, and reporting it anyway is exactly the
                        // false-positive this issue's deliverable 3 exists to
                        // remove (see `test_pedestrian_box_is_measured_not_the_longitudinal_proxy`).
                        let (ped_state, other_state, ped_id, other_id, traj_ped, traj_other) =
                            if actor1.role == ActorRole::Pedestrian {
                                (state1, state2, id1, id2, traj1, traj2)
                            } else {
                                (state2, state1, id2, id1, traj2, traj1)
                            };

                        // Box: |dx| > min_distance/LONGITUDINAL OR
                        // |dy| > min_distance/LATERAL, sharing divisors
                        // with `pedestrian_crossing.rs` rather than reproducing
                        // literals. Both comparisons are strict in the
                        // encoding (no `.ge`), so — matching the tolerance
                        // direction used everywhere else in this function —
                        // a measurement within METRIC_TOL of clearing a side
                        // counts as clearing it.
                        let [divisor_x, divisor_y] = self.spec.rules.pedestrian_box_divisors;
                        let threshold_x = distance_limit / divisor_x;
                        let threshold_y = distance_limit / divisor_y;
                        let dx = (other_state.position().x - ped_state.position().x).abs();
                        let dy = (other_state.position().y - ped_state.position().y).abs();
                        let box_safe =
                            dx > threshold_x - METRIC_TOL || dy > threshold_y - METRIC_TOL;
                        if !box_safe {
                            let time = t as f64 * self.spec.time_step;
                            violations.push(Violation {
                                time,
                                actors: vec![other_id.clone(), ped_id.clone()],
                                kind: ViolationKind::PedestrianDistanceBox,
                                message: format!(
                                    "Pedestrian distance-box violation at t={:.1}s: {}-{}: \
                                     |dx|={:.2}m (limit {:.2}m), |dy|={:.2}m (limit {:.2}m)",
                                    time, other_id, ped_id, dx, threshold_x, dy, threshold_y
                                ),
                            });
                        }

                        // The box above is *sampled*, and the ego covers
                        // far more ground in one `time_step` than the box is
                        // long: at 20 m/s and `time_step: 0.5` it moves 10 m
                        // against a `threshold_x` of 1 m for the usual
                        // `min_distance: 2.0`. So a trajectory can satisfy the
                        // box at every step and still drive straight through
                        // the pedestrian in between, and — because this
                        // function samples exactly the way the encoder asserts
                        // — be reported safe: an `enforce`d single-lane
                        // spec with `min_distance: 6.0` could come back
                        // `all_constraints_satisfied: true` with `dx` going
                        // `-3.000 → +7.375` across one step at `|dy| = 1.875`
                        // against a `threshold_y` of 4.0.
                        //
                        // `pedestrian_crossing.rs::add_z3_constraints` now
                        // forbids that in the encoding; this is the same guard
                        // re-derived on the shipped trajectory, so a scenario
                        // that reaches a user by any other route is still
                        // checked. See that constraint's comment for what the
                        // guard does and does not cover.
                        //
                        // Deliberately unconditional, like every other check in
                        // this function: `ConstraintModes` are the business of
                        // `tests/common/invariants.rs`, and the three
                        // `examples/pedestrian_*.yaml` pass it as they stand —
                        // each does cross the pedestrian's `px` exactly once,
                        // and each is laterally clear at both ends when it does
                        // (`|dy|` = 4.2/4.8, 5.5/6.1 and 2.9/3.7 against
                        // thresholds of 1.33, 1.33 and 1.0).
                        if t < self.horizon {
                            let next_ped = &traj_ped.states[t + 1];
                            let next_other = &traj_other.states[t + 1];
                            let dx_signed = other_state.position().x - ped_state.position().x;
                            let dx_next = next_other.position().x - next_ped.position().x;
                            let dy_signed = other_state.position().y - ped_state.position().y;
                            let dy_next = next_other.position().y - next_ped.position().y;

                            let passes = dx_signed * dx_next < 0.0;
                            // Same tolerance direction as `box_safe` above:
                            // a measurement within METRIC_TOL of clearing the
                            // lateral half-box counts as clearing it.
                            let clear = |d: f64| d > threshold_y - METRIC_TOL;
                            let laterally_clear = (clear(dy_signed) && clear(dy_next))
                                || (clear(-dy_signed) && clear(-dy_next));
                            if passes && !laterally_clear {
                                let time = t as f64 * self.spec.time_step;
                                violations.push(Violation {
                                    time,
                                    actors: vec![other_id.clone(), ped_id.clone()],
                                    kind: ViolationKind::PedestrianBoxTunnelling,
                                    message: format!(
                                        "Pedestrian box tunnelling between t={:.1}s and \
                                         t={:.1}s: {}-{}: dx {:.2}m → {:.2}m crosses the \
                                         pedestrian with dy {:.2}m → {:.2}m inside the {:.2}m \
                                         lateral half-box",
                                        time,
                                        (t + 1) as f64 * self.spec.time_step,
                                        other_id,
                                        ped_id,
                                        dx_signed,
                                        dx_next,
                                        dy_signed,
                                        dy_next,
                                        threshold_y
                                    ),
                                });
                            }
                        }

                        // PedestrianTTCGT: `step.ttc` has a value only if the
                        // pedestrian is on the road and the other actor is behind
                        // it and moving forward — same guard as the encoder's
                        // `ped_on_road` / `approaching` (`pedestrian_step_metrics`).
                        // `ttc_safe` there is non-strict
                        // (`.ge`), matching this check's own boundary
                        // (`ttc < min_ttc - METRIC_TOL` calls `ttc == min_ttc`
                        // safe) the same way `.ge` does for the
                        // vehicle-vehicle `Ttcgt`.
                        if let Some(ttc) = step.ttc {
                            if ttc < ttc_limit - METRIC_TOL {
                                let time = t as f64 * self.spec.time_step;
                                violations.push(Violation {
                                    time,
                                    actors: vec![other_id.clone(), ped_id.clone()],
                                    kind: ViolationKind::PedestrianTtc,
                                    message: format!(
                                        "Pedestrian TTC violation at t={:.1}s: {}-{}: \
                                         {:.2}s < {:.2}s",
                                        time, other_id, ped_id, ttc, ttc_limit
                                    ),
                                });
                            }
                        }
                    } else {
                        let time = t as f64 * self.spec.time_step;
                        violations.extend(gap_violations(
                            time,
                            [id1, id2],
                            step,
                            Some(distance_limit),
                            Some(ttc_limit),
                        ));
                    }

                    // Lateral separation, guarded on longitudinal relevance
                    // for every pair, exactly as `push_lateral_distance_bound`
                    // lowers it: `|dx| < W => |dy| >= d`, the box
                    // `RectangularDistanceGT { threshold_x: W, threshold_y: d }`.
                    // An unguarded `|dy| >= d` would report every step on
                    // which a pair shares a lane far apart (the end of a
                    // cut-in, the start of an overtake, a pedestrian on the
                    // far side of the crossing) as a breach of a constraint
                    // the solver was never asked to satisfy. (Before, the validator did not check it, it
                    // was not checked at all, so `multi_lane_safety` could
                    // report `all_constraints_satisfied: true` with 0.000 m of
                    // lateral separation.)
                    //
                    // The tolerance runs toward "safe" on both terms, matching
                    // every other check in this function and keeping the
                    // `Violate` negation (`|dx| < W AND |dy| < d`, both strict
                    // in the encoding) strictly inside what is reported here.
                    if let Some(min_lat) = self.spec.min_lateral_distance {
                        let lateral = (state1.position().y - state2.position().y).abs();
                        let laterally_relevant = distance <= lateral_window - METRIC_TOL;
                        if laterally_relevant && lateral < min_lat - METRIC_TOL {
                            let time = t as f64 * self.spec.time_step;
                            violations.push(Violation {
                                time,
                                actors: vec![id1.clone(), id2.clone()],
                                kind: ViolationKind::LateralDistance,
                                message: format!(
                                    "Lateral distance violation at t={:.1}s: {}-{}: {:.2}m < \
                                     {:.2}m while longitudinally within {:.2}m (|dx|={:.2}m)",
                                    time, id1, id2, lateral, min_lat, lateral_window, distance
                                ),
                            });
                        }
                    }

                    // `RelativeVelocityGT` (`max_relative_velocity`).
                    // `scenarios/mod.rs` lowers this for every pair,
                    // unguarded by lane, with `Negated` polarity: the safe
                    // condition is `|s_dot1 - s_dot2| <= max_relative_velocity`
                    // (non-strict — the negation of the encoder's strict
                    // `.gt`). See `unsafe_following.yaml`, an adversarial
                    // corpus example built to violate exactly this field.
                    // The speeds are `s_dot` on one frame (`on_one_frame_f64`), as in
                    // `measures::relative_speed_above`. On `road_fwd` `s_dot = vx`. A pair
                    // with no shared frame does not get to this check: the atom is `false`
                    // there.
                    if let (Some(max_rel_vel), Some(relation)) =
                        (self.spec.max_relative_velocity, relation)
                    {
                        let ((_, s_dot1, _), (_, s_dot2, _)) =
                            on_one_frame_f64(relation, path_values(state1), path_values(state2));
                        let rel_vel = relative_speed_f64(s_dot1, s_dot2);
                        if rel_vel > max_rel_vel + METRIC_TOL {
                            let time = t as f64 * self.spec.time_step;
                            violations.push(Violation {
                                time,
                                actors: vec![id1.clone(), id2.clone()],
                                kind: ViolationKind::RelativeVelocity,
                                message: format!(
                                    "Relative velocity violation at t={:.1}s: {}-{}: \
                                     {:.2}m/s > {:.2}m/s",
                                    time, id1, id2, rel_vel, max_rel_vel
                                ),
                            });
                        }
                    }
                }
            }
        }

        // `VelocityLT`/`VelocityGT` (`max_velocity`/`min_velocity`).
        // `scenarios/mod.rs` lowers both per-actor, unguarded, for every
        // actor including pedestrians (no scenario type currently sets
        // either field for a pedestrian, but the lowering does not exclude
        // one, so neither does this check). Both encoder-side comparisons
        // are strict (no `.ge`/`.le`), matching the `+ TOL` boundary used
        // here — a measurement within `METRIC_TOL` of the limit is not
        // flagged, the same direction `check_envelope` in
        // `tests/common/invariants.rs` already uses for the same fields.
        // That test-side check only ever saw the raw trajectories; this is
        // the first time either bound is measured into the shipped
        // `scenario.validation` output.
        //
        // The speed is `|s_dot|`, the speed along the path, as in
        // `measures::speed_at_least`. On the straight road `s_dot = vx`. The
        // message names `|vx|` there, thus the straight output does not change.
        let speed_name = if matches!(self.spec.road, Some(RoadSpec::TJunction(_))) {
            "|s_dot|"
        } else {
            "|vx|"
        };
        for actor in &self.spec.actors {
            let Some(traj) = scenario.get_actor(&actor.id) else {
                continue;
            };
            for state in &traj.states {
                let speed = speed_f64(path_position_and_speed(state).1);
                let t = state.time;

                if let Some(max_vel) = self.spec.max_velocity {
                    if speed > max_vel + METRIC_TOL {
                        violations.push(Violation {
                            time: t,
                            actors: vec![actor.id.clone()],
                            kind: ViolationKind::Velocity,
                            message: format!(
                                "Velocity violation at t={:.1}s: {}: {}={:.2}m/s > {:.2}m/s",
                                t, actor.id, speed_name, speed, max_vel
                            ),
                        });
                    }
                }
                if let Some(min_vel) = self.spec.min_velocity {
                    if speed < min_vel - METRIC_TOL {
                        violations.push(Violation {
                            time: t,
                            actors: vec![actor.id.clone()],
                            kind: ViolationKind::Velocity,
                            message: format!(
                                "Velocity violation at t={:.1}s: {}: {}={:.2}m/s < {:.2}m/s",
                                t, actor.id, speed_name, speed, min_vel
                            ),
                        });
                    }
                }

                // `speed_limits` (`GenericEncoder::encode_speed_limits`,
                // `src/solver/encoder.rs`): the encoder asserts `min <= s_dot <= max`
                // at every step with non-strict bounds, for an actor that is not a
                // pedestrian. A `Value` has `min() == max()`. The boundary is the same
                // `METRIC_TOL` as above.
                if actor.role != ActorRole::Pedestrian {
                    if let Some(limits) = &actor.speed_limits {
                        let (floor, ceiling) = (limits.min(), limits.max());
                        if speed > ceiling + METRIC_TOL || speed < floor - METRIC_TOL {
                            violations.push(Violation {
                                time: t,
                                actors: vec![actor.id.clone()],
                                kind: ViolationKind::Velocity,
                                message: format!(
                                    "Velocity violation at t={:.1}s: {}: {}={:.2}m/s outside \
                                     speed_limits [{:.2}, {:.2}]m/s",
                                    t, actor.id, speed_name, speed, floor, ceiling
                                ),
                            });
                        }
                    }
                }
            }
        }

        // Compute acceleration metrics. The acceleration is `s_ddot`, the
        // acceleration along the path. On the straight road `s_ddot = ax`.
        let mut max_accel = 0.0;
        let mut max_decel = 0.0;
        let mut accel_violations = Vec::new();

        for actor_traj in &scenario.actors {
            for state in &actor_traj.states {
                let ax = state
                    .frenet
                    .as_ref()
                    .map_or(state.acceleration().ax, |frenet| frenet.s_ddot);

                // Track maximum values
                if ax > max_accel {
                    max_accel = ax;
                }
                if ax < max_decel {
                    max_decel = ax;
                }

                // Check for global constraint violations
                if let Some(max_a) = self.spec.max_acceleration {
                    if ax > max_a {
                        accel_violations.push(format!(
                            "{} harsh acceleration at t={:.1}s: {:.2} m/s² > {:.2} m/s²",
                            actor_traj.id, state.time, ax, max_a
                        ));
                    }
                }

                if let Some(max_d) = self.spec.max_deceleration {
                    if ax < max_d {
                        accel_violations.push(format!(
                            "{} harsh braking at t={:.1}s: {:.2} m/s² < {:.2} m/s²",
                            actor_traj.id, state.time, ax, max_d
                        ));
                    }
                }
            }
        }

        scenario.validation.max_acceleration = max_accel;
        scenario.validation.max_deceleration = max_decel;
        let has_accel_violations = !accel_violations.is_empty();
        scenario.validation.acceleration_violations = accel_violations;

        // Update validation info. `None` means the metric was never evaluated —
        // it must not be conflated with a large (i.e. safe) measurement.
        scenario.validation.min_ttc = min_ttc;
        scenario.validation.min_distance = min_distance;
        scenario.validation.all_constraints_satisfied =
            violations.is_empty() && !has_accel_violations;
        scenario.validation.safety_violations =
            violations.iter().map(ToString::to_string).collect();
        scenario.validation.violations = violations;
        scenario.validation.pet = pets;

        Ok(())
    }

    /// The PET of a pair whose paths cross or merge, from `s` of the path frame of each actor,
    /// and the violation of `pet.min`, if there is one.
    ///
    /// `zones` are the zones of the two paths, from `LaneGraph::conflict_zones`. The PET is
    /// [`pet_steps_f64`]. The actor that is in its zone first is the one with the lower first
    /// step in its zone. The PET violates `pet.min` if the spec has a `pet` key and the PET
    /// is below `pet.min` in whole steps. The time of the violation is the first step
    /// of the second actor in its zone. A pair with an actor that is never in its zone has no
    /// PET and no violation.
    fn pair_pet(
        &self,
        trajectories: [&crate::scenario::model::ActorTrajectory; 2],
        zones: [Interval; 2],
    ) -> (PairPet, Option<Violation>) {
        // `s` at each step. The extraction always gives a path frame. A state with no path
        // frame has no `s` (NaN), and NaN is in no zone.
        let s = |traj: &crate::scenario::model::ActorTrajectory| -> Vec<f64> {
            traj.states
                .iter()
                .map(|state| state.frenet.as_ref().map_or(f64::NAN, |f| f.s))
                .collect()
        };
        let [traj_a, traj_b] = trajectories;
        let [zone_a, zone_b] = zones;
        let (s_a, s_b) = (s(traj_a), s(traj_b));
        let steps = pet_steps_f64(&s_a, zone_a, &s_b, zone_b);
        let first_in =
            |s: &[f64], zone: Interval| s.iter().position(|&s| zone.lo <= s && s <= zone.hi);
        let entries = first_in(&s_a, zone_a).zip(first_in(&s_b, zone_b));
        let first = entries.and_then(|(a, b)| match a.cmp(&b) {
            std::cmp::Ordering::Less => Some(traj_a.id.clone()),
            std::cmp::Ordering::Greater => Some(traj_b.id.clone()),
            std::cmp::Ordering::Equal => None,
        });
        let dt = self.spec.time_step;
        let pet = PairPet {
            actors: [traj_a.id.clone(), traj_b.id.clone()],
            first,
            steps,
            seconds: steps.map(|steps| steps as f64 * dt),
        };

        let min_steps = self.spec.pet.map(|pet| pet.min_steps(dt));
        // A negative PET is below each minimum.
        let below = |steps: i64, min: usize| usize::try_from(steps).map_or(true, |s| s < min);
        let violation = match (steps, min_steps, entries) {
            (Some(steps), Some(min_steps), Some((a, b))) if below(steps, min_steps) => {
                let time = a.max(b) as f64 * dt;
                let (id_a, id_b) = (&traj_a.id, &traj_b.id);
                Some(Violation {
                    time,
                    actors: vec![id_a.clone(), id_b.clone()],
                    kind: ViolationKind::Pet,
                    message: format!(
                        "PET violation at t={time:.1}s: {id_a}-{id_b}: {steps} steps \
                         ({:.2}s) < {min_steps} steps ({:.2}s)",
                        steps as f64 * dt,
                        min_steps as f64 * dt
                    ),
                })
            }
            _ => None,
        };
        (pet, violation)
    }
}

/// The distance and the TTC of one actor pair at one time step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct PairStepMetrics {
    /// For a pair with a pedestrian, the clearance of the two bodies ([`body_clearance`]).
    /// For other pairs, the longitudinal gap `|x1 - x2|`, and `None` if the pair is not in
    /// the same lane.
    pub(crate) distance: Option<f64>,
    /// For a pair with a pedestrian, the TTC of `PedestrianTTCGT`
    /// ([`pedestrian_step_metrics`]). For other pairs, the gap divided by the closing speed
    /// of the rear actor, and `None` if the pair is not in the same lane, or if the rear
    /// actor does not close faster than [`TTC_CLOSING_SPEED_EPSILON`].
    pub(crate) ttc: Option<f64>,
}

/// Measures the distance and the TTC of the pair `actors` at step `t`.
///
/// The validator (`compute_validation_metrics`) and the GIF overlay both use this
/// function. A pair with a pedestrian gets [`pedestrian_step_metrics`]. Each other pair gets
/// [`same_lane_step_metrics`].
pub(crate) fn pair_step_metrics(
    actors: [&crate::scenario::model::ActorTrajectory; 2],
    t: usize,
    road: &RoadSpec,
) -> PairStepMetrics {
    use crate::dsl::types::ActorRole;

    let [actor1, actor2] = actors;
    if actor1.role == ActorRole::Pedestrian {
        return pedestrian_step_metrics(actor1, actor2, t, road);
    }
    if actor2.role == ActorRole::Pedestrian {
        return pedestrian_step_metrics(actor2, actor1, t, road);
    }
    same_lane_step_metrics(&actor1.states[t], &actor2.states[t], road.lane_width())
}

/// The distance and the TTC of a pair of two vehicles at one time step.
///
/// "Same lane" is [`same_lane_f64`]: a lane match or a lateral overlap.
/// The distance is [`gap_f64`] and the TTC is [`ttc_f64`], the `f64` forms of the
/// measures of `src/solver/measures.rs`. If the two actors are at the same `x`, the pair
/// has no TTC.
///
/// The function reads the world values `x`, `y` and `vx`. On the straight road these are the
/// values on `road_fwd` for an actor on each of its two paths. Thus an `Opposing` pair is
/// already on one frame here, and the map of `measures::on_one_frame_f64` does not apply.
fn same_lane_step_metrics(
    state1: &crate::scenario::model::State,
    state2: &crate::scenario::model::State,
    lane_width: f64,
) -> PairStepMetrics {
    if !same_lane_f64(
        state1.lane(),
        state2.lane(),
        state1.position().y,
        state2.position().y,
        lane_width,
    ) {
        return PairStepMetrics {
            distance: None,
            ttc: None,
        };
    }

    let x1 = state1.position().x;
    let x2 = state2.position().x;
    let distance = gap_f64(x1, x2);
    let ttc = ttc_f64(x1, state1.velocity().vx, x2, state2.velocity().vx);

    PairStepMetrics {
        distance: Some(distance),
        ttc,
    }
}

/// The distance and the TTC of the pair of `pedestrian` and `other` at step `t`.
///
/// The distance is the clearance of the two bodies ([`body_clearance`]), at each step. The
/// lane does not gate it: the lane of a pedestrian is always 0 and tells nothing. The
/// longitudinal gap is not the distance of a pedestrian pair, because the pedestrian crosses
/// the road. A vehicle can be at the `x` of the pedestrian and pass it 0.4 m to the side.
///
/// The TTC is the TTC that `PedestrianTTCGT` limits (`src/ltl/encode.rs`), with the guard
/// of that proposition: the gap in `x` divided by `vx` of the other actor. It has a value
/// only if the pedestrian is on the road (`0 <= y <= lane_width * num_lanes`), the other
/// actor is behind it, and the `vx` of the other actor is above
/// [`TTC_CLOSING_SPEED_EPSILON`]. It is the time until the other actor gets to the `x` of
/// the pedestrian. It is not the time until the two bodies touch. This TTC is the measure
/// that the `min_ttc` of the spec limits for this pair. The `pedestrian_ttc` violations
/// report it too, thus `min_ttc` and those violations give one measure. A time until the
/// bodies touch has no constraint that limits it, and no value (`None`) would disagree with
/// the `pedestrian_ttc` violations of the same scenario.
///
/// A road that is not straight has no TTC for the pair: the pedestrian crosses a straight
/// road only.
fn pedestrian_step_metrics(
    pedestrian: &crate::scenario::model::ActorTrajectory,
    other: &crate::scenario::model::ActorTrajectory,
    t: usize,
    road: &RoadSpec,
) -> PairStepMetrics {
    let (ped_state, other_state) = (&pedestrian.states[t], &other.states[t]);
    let distance = body_clearance(
        &body_corners(ped_state, &pedestrian.dimensions),
        &body_corners(other_state, &other.dimensions),
    );

    let ttc = road.as_straight().and_then(|straight| {
        let road_width = straight.lane_width * straight.num_lanes as f64;
        let ped_on_road = ped_state.position().y >= 0.0 && ped_state.position().y <= road_width;
        let other_behind = other_state.position().x < ped_state.position().x;
        let other_vx = other_state.velocity().vx;
        (ped_on_road && other_behind && other_vx > TTC_CLOSING_SPEED_EPSILON)
            .then(|| (other_state.position().x - ped_state.position().x).abs() / other_vx)
    });

    PairStepMetrics {
        distance: Some(distance),
        ttc,
    }
}

/// The corners of the body of an actor at `state`, in the world frame. The body is the
/// rectangle of `dimensions`, centred on the position, with its length along the heading
/// ([`vehicle_heading`]).
fn body_corners(
    state: &crate::scenario::model::State,
    dimensions: &crate::dsl::types::ActorDimensions,
) -> [(f64, f64); 4] {
    let (sin, cos) = vehicle_heading(state).sin_cos();
    let (half_length, half_width) = (dimensions.length / 2.0, dimensions.width / 2.0);
    let position = state.position();
    [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)].map(|(along, across)| {
        let (u, v) = (along * half_length, across * half_width);
        (
            position.x + u * cos - v * sin,
            position.y + u * sin + v * cos,
        )
    })
}

/// The clearance of two bodies: the smallest distance from a point of one body to a point of
/// the other. It is 0 if the bodies touch or overlap.
///
/// Two convex polygons do not overlap if the normal of an edge of one of them separates
/// them: the separating axis theorem. If they do not overlap, a corner of one of them is one
/// of the two closest points. Thus the clearance is the smallest distance from a corner of
/// one body to an edge of the other.
fn body_clearance(a: &[(f64, f64); 4], b: &[(f64, f64); 4]) -> f64 {
    let edges = |body: &[(f64, f64); 4]| [0, 1, 2, 3].map(|i| (body[i], body[(i + 1) % 4]));
    let interval = |body: &[(f64, f64); 4], (nx, ny): (f64, f64)| {
        body.iter()
            .map(|&(x, y)| x * nx + y * ny)
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                (lo.min(p), hi.max(p))
            })
    };
    let separates = |(p, q): ((f64, f64), (f64, f64))| {
        let normal = (q.1 - p.1, p.0 - q.0);
        let ((lo_a, hi_a), (lo_b, hi_b)) = (interval(a, normal), interval(b, normal));
        hi_a < lo_b || hi_b < lo_a
    };
    if !edges(a).into_iter().chain(edges(b)).any(separates) {
        return 0.0;
    }
    let corner_to_edge = |(cx, cy): (f64, f64), ((px, py), (qx, qy)): ((f64, f64), (f64, f64))| {
        let (ex, ey) = (qx - px, qy - py);
        let k = (((cx - px) * ex + (cy - py) * ey) / (ex * ex + ey * ey)).clamp(0.0, 1.0);
        (cx - px - k * ex).hypot(cy - py - k * ey)
    };
    let mut clearance = f64::INFINITY;
    for (corners, body) in [(a, b), (b, a)] {
        for &corner in corners {
            for edge in edges(body) {
                clearance = clearance.min(corner_to_edge(corner, edge));
            }
        }
    }
    clearance
}

/// The distance and the TTC of a pair whose paths merge, at one time step.
///
/// The pair has a shared frame only when both actors are at or past their merge points, as
/// in `PairFrame::Merge`. Then the values are on one frame ([`on_one_frame_f64`]): the
/// distance is [`gap_f64`] and the TTC is [`ttc_f64`] of `s` and `s_dot`. "Same lane" is
/// [`same_lane_f64`] of the lanes and of `d` on that frame. Both values are `None` before the
/// merge point, in two lanes, or for a relation that is not `Merge`.
fn merge_step_metrics(
    relation: &PairRelation,
    state1: &crate::scenario::model::State,
    state2: &crate::scenario::model::State,
    lane_width: f64,
) -> PairStepMetrics {
    let none = PairStepMetrics {
        distance: None,
        ttc: None,
    };
    let PairRelation::Merge { point_a, point_b } = relation else {
        return none;
    };
    let (a, b) = (path_values(state1), path_values(state2));
    if a.0 < *point_a || b.0 < *point_b {
        return none;
    }
    let ((s1, s_dot1, d1), (s2, s_dot2, d2)) = on_one_frame_f64(relation, a, b);
    if !same_lane_f64(state1.lane(), state2.lane(), d1, d2, lane_width) {
        return none;
    }
    PairStepMetrics {
        distance: Some(gap_f64(s1, s2)),
        ttc: ttc_f64(s1, s_dot1, s2, s_dot2),
    }
}

/// The breaches of `min_distance` and `min_ttc` by one pair `[id1, id2]` at one step, at
/// `time`. `step` gives the distance and the TTC of the step. A limit of `None` is not
/// checked. A value within [`METRIC_TOL`] of its limit is not a breach.
fn gap_violations(
    time: f64,
    [id1, id2]: [&String; 2],
    step: PairStepMetrics,
    distance_limit: Option<f64>,
    ttc_limit: Option<f64>,
) -> Vec<Violation> {
    let mut violations = Vec::new();
    // `step.distance` is `Some` only if the pair is in the same lane.
    if let (Some(d), Some(limit)) = (step.distance, distance_limit) {
        if d < limit - METRIC_TOL {
            violations.push(Violation {
                time,
                actors: vec![id1.clone(), id2.clone()],
                kind: ViolationKind::Distance,
                message: format!(
                    "Distance violation at t={:.1}s: {}-{}: {:.2}m < {:.2}m",
                    time, id1, id2, d, limit
                ),
            });
        }
    }
    // `step.ttc` is `Some` only if the pair is in the same lane and the rear actor is closing.
    if let (Some(ttc), Some(limit)) = (step.ttc, ttc_limit) {
        if ttc < limit - METRIC_TOL {
            violations.push(Violation {
                time,
                actors: vec![id1.clone(), id2.clone()],
                kind: ViolationKind::Ttc,
                message: format!(
                    "TTC violation at t={:.1}s: {}-{}: {:.2}s < {:.2}s",
                    time, id1, id2, ttc, limit
                ),
            });
        }
    }
    violations
}

// ---------------------------------------------------------------------------
// Cross-scenario diversity
// ---------------------------------------------------------------------------
//
// `-n N` is documented (`docs/architecture.md:249`, `docs/authoring-scenarios.md:209`)
// as producing scenarios that "spread across the feasible region", but nothing
// measured that claim: the one test that looked like it did
// (`tests/integration_test.rs`, before this metric existed) asserted two exported XOSC strings were
// `!=`, which could never fail — every `Scenario` embedded a random UUID then
// (`Scenario::new`) regardless of whether the underlying trajectories differ at all.
//
// This is the ruler, not the fix: it reports how diverse a batch actually is, at
// whatever value that turns out to be today. Raising the number is the job of the
// sampling strategy in `solver::multi_solve`; nothing here may assume,
// or be tuned to expect, any particular value.

use crate::dsl::types::{RoadSpec, ScenarioSpec, ValueOrRange};

/// Cross-scenario diversity, computed over a batch of scenarios generated from the
/// same [`ScenarioSpec`] (so every scenario has the same actors, in the same order,
/// over the same horizon).
#[derive(Debug, Clone)]
#[non_exhaustive]
pub struct DiversityReport {
    /// Number of scenarios the report was computed over.
    pub scenario_count: usize,
    /// Smallest pairwise L∞ distance between any two scenarios' normalized continuous
    /// feature vectors. `None` when `scenario_count < 2` — a batch of one has no pair
    /// to compare, and reporting `0.0` would read as "identical", not "unmeasured".
    pub min_pairwise_distance: Option<f64>,
    /// Mean pairwise L∞ distance over all pairs. Same `None` rule as above.
    pub mean_pairwise_distance: Option<f64>,
    /// Number of distinct per-scenario lane-sequence signatures in the batch (see
    /// `lane_signature`) — a discrete companion to the continuous distance above,
    /// since e.g. two scenarios that both cut in at a slightly different time but
    /// into the same lane on the same sampled step read as "different" continuously
    /// but identical here.
    pub distinct_lane_sequences: usize,
}

impl std::fmt::Display for DiversityReport {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if self.scenario_count < 2 {
            write!(
                f,
                "scenario diversity: n/a ({} scenario in the batch, need >= 2 to compare)",
                self.scenario_count
            )
        } else {
            write!(
                f,
                "scenario diversity over {} scenarios: min pairwise L∞={:.4}, mean pairwise \
                 L∞={:.4}, distinct lane-sequence signatures={}/{}",
                self.scenario_count,
                self.min_pairwise_distance.unwrap_or(0.0),
                self.mean_pairwise_distance.unwrap_or(0.0),
                self.distinct_lane_sequences,
                self.scenario_count
            )
        }
    }
}

/// One scenario's discrete lane-change fingerprint: each actor's `lane()` at every
/// state (`t = 0..=H`), in spec actor order. Two scenarios with equal signatures took
/// structurally the same lane sequence for every actor, whatever their continuous
/// differences.
///
/// Reported as one composite signature per *scenario* rather than decomposed per
/// actor: the count of distinct lane sequences is wanted as a single
/// batch-level number, and a composite is the natural reading of "distinct" applied
/// to a whole scenario.
///
/// Each entry is the lane and the id of the path of the state. A junction actor has the same
/// lane at every state, thus its path tells its route.
fn lane_signature(scenario: &crate::scenario::model::Scenario) -> Vec<Vec<(usize, Option<&str>)>> {
    scenario
        .actors
        .iter()
        .map(|actor| {
            actor
                .states
                .iter()
                .map(|state| {
                    (
                        state.lane(),
                        state.frenet.as_ref().map(|frenet| frenet.path.as_str()),
                    )
                })
                .collect()
        })
        .collect()
}

/// `(s, s_dot, d)` of `state` on its path: the `frenet` values. A state with no path frame
/// has the world `(x, vx, y)`, which are the values on `road_fwd`.
fn path_values(state: &crate::scenario::model::State) -> crate::solver::measures::PathValues {
    state.frenet.as_ref().map_or_else(
        || (state.position().x, state.velocity().vx, state.position().y),
        |frenet| (frenet.s, frenet.s_dot, frenet.d),
    )
}

/// The position along the path and the speed along the path of `state`: `s` and `s_dot` of
/// its path frame. A state with no path frame has the world `x` and `vx`, which are `s` and
/// `s_dot` on the straight road.
fn path_position_and_speed(state: &crate::scenario::model::State) -> (f64, f64) {
    state.frenet.as_ref().map_or_else(
        || (state.position().x, state.velocity().vx),
        |frenet| (frenet.s, frenet.s_dot),
    )
}

/// This scenario's normalized continuous feature vector: for every actor whose
/// `position` or `speed` is a declared [`ValueOrRange::Range`] in `spec`, the actor's
/// position `s` and speed `|s_dot|` along its path at t=0 and at four points sampled across the trajectory
/// (`H/4, H/2, 3H/4, H`, with `H` the last state index — the same four indices for
/// every scenario in the batch, since they share `spec` and therefore a horizon).
///
/// An actor whose `position`/`speed` is a pinned [`ValueOrRange::Value`] contributes
/// nothing for that dimension: there is no declared spread to normalize against, and
/// an unnormalized difference would arbitrarily dominate (or be swamped by) the
/// normalized ones. This is the issue's own instruction — leave pinned fields out of
/// the continuous distance entirely, not folded in as a fixed 0.
fn continuous_features(
    spec: &ScenarioSpec,
    scenario: &crate::scenario::model::Scenario,
) -> Vec<f64> {
    let mut features = Vec::new();

    for actor_spec in &spec.actors {
        let Some(traj) = scenario.get_actor(&actor_spec.id) else {
            continue;
        };
        let n = traj.states.len();
        if n == 0 {
            continue;
        }
        let last = n - 1;
        // Same four fractions of the horizon for every scenario in the batch: they
        // all share `spec`, and therefore `n`.
        let sample_indices = [0, last / 4, last / 2, (3 * last) / 4, last];

        if let ValueOrRange::Range([lo, hi]) = actor_spec.position {
            let range = hi - lo;
            if range > 0.0 {
                for idx in sample_indices {
                    features.push(path_position_and_speed(&traj.states[idx]).0 / range);
                }
            }
        }

        if let ValueOrRange::Range([lo, hi]) = actor_spec.initial_speed {
            let range = hi - lo;
            if range > 0.0 {
                for idx in sample_indices {
                    features.push(path_position_and_speed(&traj.states[idx]).1.abs() / range);
                }
            }
        }
    }

    features
}

/// Measure how diverse a batch of scenarios generated from the same `spec` actually
/// is — see [`DiversityReport`]. Deliberately additive and read-only: this computes a
/// number, it does not change what the solver generates. See the module-level note
/// above for why that split matters: measuring diversity and producing it are
/// deliberately separate concerns.
#[must_use]
pub fn scenario_diversity(
    spec: &ScenarioSpec,
    scenarios: &[crate::scenario::model::Scenario],
) -> DiversityReport {
    let scenario_count = scenarios.len();

    let feature_vectors: Vec<Vec<f64>> = scenarios
        .iter()
        .map(|s| continuous_features(spec, s))
        .collect();

    let (min_pairwise_distance, mean_pairwise_distance) = if scenario_count < 2 {
        (None, None)
    } else {
        let mut min_dist = f64::INFINITY;
        let mut sum_dist = 0.0;
        let mut pair_count: usize = 0;

        for (i, a) in feature_vectors.iter().enumerate() {
            for b in feature_vectors.iter().skip(i + 1) {
                let l_inf = a
                    .iter()
                    .zip(b.iter())
                    .map(|(x, y)| (x - y).abs())
                    .fold(0.0_f64, f64::max);
                min_dist = min_dist.min(l_inf);
                sum_dist += l_inf;
                pair_count += 1;
            }
        }

        // `pair_count` is `scenario_count choose 2`, always > 0 here since
        // `scenario_count >= 2`.
        (Some(min_dist), Some(sum_dist / pair_count as f64))
    };

    let distinct_lane_sequences = scenarios
        .iter()
        .map(lane_signature)
        .collect::<std::collections::HashSet<_>>()
        .len();

    DiversityReport {
        scenario_count,
        min_pairwise_distance,
        mean_pairwise_distance,
        distinct_lane_sequences,
    }
}

#[cfg(test)]
mod tests {
    use crate::dsl::types::{ActorRole, ScenarioSpec, ScenarioType};
    use crate::solver::encoder::Z3Encoder;
    use crate::solver::multi_solve::test_support::standard_encoder;
    use crate::test_support::{cut_in_from_right_spec, pedestrian_boundary_spec};

    use z3::{Config, SatResult};

    #[test]
    fn test_scenario_extraction() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let spec = cut_in_from_right_spec();
            let encoder = standard_encoder(spec.clone());

            // Check satisfiability
            assert_eq!(encoder.check(), SatResult::Sat, "Should be satisfiable");

            let model = encoder.get_model().unwrap();

            // Extract scenario
            let scenario = encoder.extract_scenario(&model).unwrap();

            // Verify basic structure
            assert_eq!(scenario.actors.len(), 2);
            assert_eq!(scenario.time_step, 0.5);
            assert_eq!(scenario.duration, 10.0);

            // Verify ego trajectory
            let ego = scenario.get_actor("ego").expect("Ego missing");
            assert_eq!(ego.id, "ego");
            assert_eq!(ego.states.len(), 21); // 0..=20

            // Verify NPC trajectory
            let npc = scenario.get_actor("npc").expect("NPC missing");
            assert_eq!(npc.id, "npc");
            assert_eq!(npc.states.len(), 21);

            // Verify initial conditions
            assert_eq!(ego.states[0].lane(), 1);
            assert_eq!(npc.states[0].lane(), 0);

            // Verify NPC position is ahead initially
            assert!(npc.states[0].position().x > ego.states[0].position().x);

            // Test JSON serialization
            let json = serde_json::to_string_pretty(&scenario).unwrap();

            // Verify it can be deserialized
            let _deserialized: crate::scenario::model::Scenario =
                serde_json::from_str(&json).unwrap();
        });
    }

    // ===== Group 3: Validation metrics =====

    #[test]
    fn test_validation_metrics_safe_scenario() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let spec = cut_in_from_right_spec();
            let encoder = standard_encoder(spec.clone());

            assert_eq!(encoder.check(), SatResult::Sat);
            let model = encoder.get_model().unwrap();
            let scenario = encoder.extract_scenario(&model).unwrap();

            assert!(
                scenario.validation.all_constraints_satisfied,
                "Safe scenario should satisfy all constraints"
            );
            // `None` = never evaluated, which is the same escape hatch the old
            // `== f64::INFINITY` disjunct provided.
            //
            // The 1e-6 slack is the same rational-to-double rounding error
            // `compute_validation_metrics` allows for (see `METRIC_TOL`
            // there): the encoder asserts `gap >= min_ttc *
            // closing_speed` non-strictly and Z3 answers on the boundary, and
            // recovering a TTC by dividing two rounded `f64`s lands a ULP low
            // — 2.999999999999991 against a threshold of 3.
            let (spec_ttc, spec_distance) = (spec.min_ttc.unwrap(), spec.min_distance.unwrap());
            assert!(
                scenario
                    .validation
                    .min_ttc
                    .is_none_or(|ttc| ttc >= spec_ttc - 1e-6),
                "Min TTC {:?} should be >= {}",
                scenario.validation.min_ttc,
                spec_ttc
            );
            assert!(
                scenario
                    .validation
                    .min_distance
                    .is_none_or(|d| d >= spec_distance),
                "Min distance {:?} should be >= {}",
                scenario.validation.min_distance,
                spec_distance
            );
        });
    }

    #[test]
    fn test_validation_metrics_detects_violations() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            // Use adversarial mode: violate TTC
            let mut spec = cut_in_from_right_spec();
            spec.constraint_modes = crate::dsl::types::ConstraintModes::Shorthand(
                crate::dsl::types::ConstraintShorthand::ViolateAll,
            );

            let encoder = standard_encoder(spec.clone());

            assert_eq!(encoder.check(), SatResult::Sat);
            let model = encoder.get_model().unwrap();
            let scenario = encoder.extract_scenario(&model).unwrap();

            // `ViolateAll` asks for a breach, so the validator must report one.
            assert!(!scenario.validation.all_constraints_satisfied);
            assert!(
                !scenario.validation.safety_violations.is_empty(),
                "ViolateAll must produce at least one safety violation"
            );
            for v in &scenario.validation.safety_violations {
                assert!(!v.is_empty(), "Violation string should not be empty");
            }
        });
    }

    /// `min_velocity` (`Proposition::VelocityGT`) is lowered by
    /// `scenarios/mod.rs` and measured by `compute_validation_metrics`.
    /// No shipped corpus example sets `min_velocity`, so this constructs the
    /// violation directly: a single decelerating actor under `Violate` mode,
    /// which must end up slower than the floor at some point.
    #[test]
    fn test_validation_metrics_detects_min_velocity_violation() {
        use crate::dsl::types::ConstraintMode;

        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let mut spec = cut_in_from_right_spec();
            spec.min_velocity = Some(10.0);
            spec.constraint_modes = crate::dsl::types::ConstraintModes::Detailed {
                min_ttc: ConstraintMode::Enforce,
                min_distance: ConstraintMode::Enforce,
                max_velocity: ConstraintMode::Enforce,
                min_velocity: ConstraintMode::Violate,
                min_lateral_distance: ConstraintMode::Enforce,
                max_relative_velocity: ConstraintMode::Enforce,
                zone_order: ConstraintMode::Enforce,
                pet: ConstraintMode::Enforce,
            };

            let encoder = standard_encoder(spec.clone());

            assert_eq!(
                encoder.check(),
                SatResult::Sat,
                "min_velocity: violate on a decelerating actor should be satisfiable"
            );
            let model = encoder.get_model().unwrap();
            let scenario = encoder.extract_scenario(&model).unwrap();

            assert!(
                !scenario.validation.all_constraints_satisfied,
                "a constructed min_velocity violation must now surface in \
                 all_constraints_satisfied, got violations={:?}",
                scenario.validation.safety_violations
            );
            assert!(
                scenario
                    .validation
                    .safety_violations
                    .iter()
                    .any(|v| v.contains("Velocity violation") && v.contains('<')),
                "expected a min_velocity-shaped violation in {:?}",
                scenario.validation.safety_violations
            );
        });
    }

    /// The encoder holds the speed of an actor with `speed_limits` inside `[min, max]`
    /// at every step (`GenericEncoder::encode_speed_limits`, non-strict). The validator
    /// must report a speed outside the range as a `Velocity` violation that names the
    /// actor, and must not report the boundary or an actor with no `speed_limits`.
    #[test]
    fn test_validation_metrics_reports_speed_outside_actor_speed_limits() {
        use crate::dsl::types::ValueOrRange;
        use crate::scenario::model::{
            Acceleration, ActorTrajectory, Position, Scenario, State, Velocity,
        };

        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let mut spec = cut_in_from_right_spec();
            spec.actors[0].speed_limits = Some(ValueOrRange::Range([10.0, 12.0]));
            let encoder = Z3Encoder::new(spec.clone());
            let steps = (spec.duration / spec.time_step).round() as usize;

            // (ego speed, is it reported?). The npc has no `speed_limits` and drives at 30 m/s.
            let rows = [
                (9.5, true),   // below the floor
                (10.0, false), // on the floor
                (12.0, false), // on the ceiling
                (14.0, true),  // above the ceiling
            ];
            for (ego_speed, reported) in rows {
                let mut scenario = Scenario::new(
                    "cut_in_left".to_string(),
                    spec.time_step,
                    spec.duration,
                    spec.road.clone().unwrap(),
                );
                for (id, x, speed) in [("ego", 0.0, ego_speed), ("npc", 100.0, 30.0)] {
                    let mut traj = ActorTrajectory::new(id.to_string(), id.to_string());
                    for t in 0..=steps {
                        let time = t as f64 * spec.time_step;
                        traj.add_state(State::new(
                            time,
                            Position::new(x + speed * time, 0.0),
                            Velocity::new(speed, 0.0),
                            Acceleration::new(0.0, 0.0),
                            0,
                        ));
                    }
                    scenario.add_actor(traj);
                }

                encoder.compute_validation_metrics(&mut scenario).unwrap();
                let found: Vec<_> = scenario
                    .validation
                    .safety_violations
                    .iter()
                    .filter(|v| v.contains("speed_limits"))
                    .collect();
                assert_eq!(
                    !found.is_empty(),
                    reported,
                    "ego speed {ego_speed} in speed_limits [10, 12]: {found:?}"
                );
                assert!(
                    found.iter().all(|v| v.contains("ego")),
                    "only the ego has speed_limits: {found:?}"
                );
            }
        });
    }

    /// `pedestrian_crossing.rs` lowers `min_distance` to
    /// `Proposition::RectangularDistanceGT` (a box: `|dx| > d/2 OR |dy| >
    /// d/1.5`), not the longitudinal-only model `compute_validation_metrics`
    /// uses for every other scenario type. Because a pedestrian's lane is
    /// pinned to 0 and so is the ego's in this scenario type, `same_lane` is
    /// structurally true, so the generic check must not disagree with the
    /// box in either direction. This constructs the direction that matters
    /// most: a pair the box calls safe (cleared on the longitudinal branch)
    /// that a longitudinal-only check would call a *violation* — a false
    /// positive, not just a blind spot.
    #[test]
    fn test_pedestrian_box_is_measured_not_the_longitudinal_proxy() {
        use crate::scenario::model::{
            Acceleration, ActorTrajectory, Position, Scenario, State, Velocity,
        };

        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let spec = pedestrian_boundary_spec(0.0);

            let encoder = Z3Encoder::new(spec.clone());

            let build = |ego_x: f64, ped_y: f64| -> Scenario {
                let mut scenario = Scenario::new(
                    "pedestrian_crossing".to_string(),
                    spec.time_step,
                    spec.duration,
                    spec.road.clone().unwrap(),
                );
                let mut ego_traj = ActorTrajectory::new("ego".to_string(), "ego".to_string());
                let mut ped_traj =
                    ActorTrajectory::new("pedestrian".to_string(), "pedestrian".to_string());
                for t in 0..=1 {
                    ego_traj.add_state(State::new(
                        t as f64,
                        Position::new(ego_x, 0.0),
                        Velocity::new(0.0, 0.0),
                        Acceleration::new(0.0, 0.0),
                        0,
                    ));
                    ped_traj.add_state(State::new(
                        t as f64,
                        Position::new(0.0, ped_y),
                        Velocity::new(0.0, 0.0),
                        Acceleration::new(0.0, 0.0),
                        0,
                    ));
                }
                scenario.add_actor(ego_traj);
                scenario.add_actor(ped_traj);
                scenario
            };

            // dx = 1.5 > threshold_x (1.0): box's longitudinal branch alone
            // clears it, so the box is satisfied regardless of dy. The old
            // longitudinal-only check (same_lane true, since both actors are
            // pinned to lane 0) would compare 1.5 against min_distance (2.0)
            // and call it a violation.
            let mut safe = build(1.5, 0.2);
            encoder.compute_validation_metrics(&mut safe).unwrap();
            assert!(
                !safe
                    .validation
                    .safety_violations
                    .iter()
                    .any(|v| v.contains("distance-box")),
                "|dx|=1.5 clears threshold_x=1.0, the box is satisfied, this must not be \
                 reported as a distance-box violation; got {:?}",
                safe.validation.safety_violations
            );

            // dx = 0.5, dy = 0.5: both inside their thresholds (1.0 and
            // 1.333), so the box is genuinely violated.
            let mut unsafe_ = build(0.5, 0.5);
            encoder.compute_validation_metrics(&mut unsafe_).unwrap();
            assert!(
                unsafe_
                    .validation
                    .safety_violations
                    .iter()
                    .any(|v| v.contains("distance-box")),
                "|dx|=0.5 <= threshold_x=1.0 and |dy|=0.5 <= threshold_y=1.333 must be \
                 reported as a distance-box violation; got {:?}",
                unsafe_.validation.safety_violations
            );
        });
    }

    /// The tunnelling guard reports an ego that crosses the pedestrian's `x` between two
    /// samples unless it is laterally clear of the half-box at both ends, on the same
    /// side. The pedestrian sits at `y = 2.0` and the half-box is 1.333 m, so the rows
    /// cover clear on each side, clear on one end only, and clear on opposite sides.
    #[test]
    fn test_tunnelling_needs_lateral_clearance_on_one_side_at_both_ends() {
        use crate::scenario::model::{
            Acceleration, ActorTrajectory, Position, Scenario, State, Velocity,
        };

        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let spec = pedestrian_boundary_spec(0.0);
            let encoder = Z3Encoder::new(spec.clone());
            let ped_y = 2.0;

            // (ego y before, ego y after, is it tunnelling?)
            let rows = [
                (7.0, 7.0, false),   // clear above at both ends
                (-3.0, -3.0, false), // clear below at both ends
                (-0.5, -0.5, false), // clear below again, where y / ped_y is small
                (7.0, 2.5, true),    // clear above before, inside after
                (2.5, 7.0, true),    // inside before, clear above after
                (-3.0, 2.5, true),   // clear below before, inside after
                (2.5, -3.0, true),   // inside before, clear below after
                (7.0, -3.0, true),   // clear above before, clear below after
            ];
            for (y_before, y_after, tunnels) in rows {
                let mut scenario = Scenario::new(
                    "pedestrian_crossing".to_string(),
                    spec.time_step,
                    spec.duration,
                    spec.road.clone().unwrap(),
                );
                let mut ego_traj = ActorTrajectory::new("ego".to_string(), "ego".to_string());
                let mut ped_traj =
                    ActorTrajectory::new("pedestrian".to_string(), "pedestrian".to_string());
                // The ego goes from 3 m behind the pedestrian to 3 m ahead of it.
                for (t, (ego_x, ego_y)) in
                    [(-3.0, y_before), (3.0, y_after)].into_iter().enumerate()
                {
                    ego_traj.add_state(State::new(
                        t as f64,
                        Position::new(ego_x, ego_y),
                        Velocity::new(0.0, 0.0),
                        Acceleration::new(0.0, 0.0),
                        0,
                    ));
                    ped_traj.add_state(State::new(
                        t as f64,
                        Position::new(0.0, ped_y),
                        Velocity::new(0.0, 0.0),
                        Acceleration::new(0.0, 0.0),
                        0,
                    ));
                }
                scenario.add_actor(ego_traj);
                scenario.add_actor(ped_traj);

                encoder.compute_validation_metrics(&mut scenario).unwrap();
                let reported = scenario
                    .validation
                    .safety_violations
                    .iter()
                    .any(|v| v.contains("tunnelling"));
                assert_eq!(
                    reported, tunnels,
                    "ego y {y_before} -> {y_after} past a pedestrian at y {ped_y}: {:?}",
                    scenario.validation.safety_violations
                );
            }
        });
    }

    /// The pedestrian safety box's two ratios must not be independent
    /// `f64` literals in `pedestrian_crossing.rs::generate_safety` (what gets
    /// asserted) and here in `compute_validation_metrics` (what gets
    /// measured) — that shape is one edit away from disagreeing silently.
    /// Instead both read `rules.pedestrian_box_divisors` (defaults
    /// `DEFAULT_PEDESTRIAN_BOX_LONGITUDINAL_DIVISOR` and
    /// `DEFAULT_PEDESTRIAN_BOX_LATERAL_DIVISOR`).
    /// This test pins that coupling down: it computes the
    /// box thresholds from the shared divisors exactly as
    /// `compute_validation_metrics` does, and cross-checks them, bit for
    /// bit, against the `threshold_x`/`threshold_y` the encoder actually
    /// asserts (extracted from the `RectangularDistanceGT` atom
    /// `generate_safety` produces). If the shared constants this test names
    /// did not exist, it would not even compile against that code — a
    /// stronger failure than a numeric mismatch, and the reason this is a
    /// coupling test rather than a tolerance-based one.
    #[test]
    fn test_pedestrian_box_thresholds_share_one_definition() {
        use crate::ltl::formula::{LTLFormula, Proposition};
        use crate::scenarios::ScenarioModel;

        let mut spec = cut_in_from_right_spec();
        spec.scenario_type = ScenarioType::PedestrianCrossing;
        spec.min_distance = Some(2.6);
        spec.actors[1].role = ActorRole::Pedestrian;
        spec.rules.pedestrian_box_divisors = [2.5, 1.25];

        // What `compute_validation_metrics` measures against, computed from
        // the divisors of the spec.
        let [divisor_x, divisor_y] = spec.rules.pedestrian_box_divisors;
        let measured_threshold_x = spec.min_distance.unwrap() / divisor_x;
        let measured_threshold_y = spec.min_distance.unwrap() / divisor_y;

        // What `generate_safety` actually asserts.
        let model = crate::scenarios::pedestrian_crossing::PedestrianCrossingModel;
        let formula = model.generate_safety(&spec).unwrap();
        let asserted = find_rectangular_distance_gt(&formula)
            .expect("generate_safety must emit a RectangularDistanceGT atom");

        assert_eq!(
            asserted.0, measured_threshold_x,
            "asserted threshold_x must equal the shared constant \
             compute_validation_metrics measures against, bit for bit"
        );
        assert_eq!(
            asserted.1, measured_threshold_y,
            "asserted threshold_y must equal the shared constant \
             compute_validation_metrics measures against, bit for bit"
        );

        // Helper: find the (threshold_x, threshold_y) of the first
        // RectangularDistanceGT atom in a formula tree.
        fn find_rectangular_distance_gt(formula: &LTLFormula) -> Option<(f64, f64)> {
            match formula {
                LTLFormula::Atom(Proposition::RectangularDistanceGT {
                    threshold_x,
                    threshold_y,
                    ..
                }) => Some((*threshold_x, *threshold_y)),
                LTLFormula::Always(inner)
                | LTLFormula::Eventually(inner)
                | LTLFormula::Not(inner) => find_rectangular_distance_gt(inner),
                LTLFormula::And(lhs, rhs) | LTLFormula::Or(lhs, rhs) => {
                    find_rectangular_distance_gt(lhs).or_else(|| find_rectangular_distance_gt(rhs))
                }
                _ => None,
            }
        }
    }

    #[test]
    fn test_validation_acceleration_metrics() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let spec = cut_in_from_right_spec();
            let encoder = standard_encoder(spec.clone());

            assert_eq!(encoder.check(), SatResult::Sat);
            let model = encoder.get_model().unwrap();
            let scenario = encoder.extract_scenario(&model).unwrap();

            // Check that acceleration metrics are computed from trajectory
            let ego = scenario.get_actor("ego").unwrap();
            // Compute acceleration from velocity differences
            let mut max_accel = 0.0_f64;
            let mut max_decel = 0.0_f64;
            for i in 1..ego.states.len() {
                let dv = ego.states[i].velocity().vx - ego.states[i - 1].velocity().vx;
                let accel = dv / spec.time_step;
                if accel > max_accel {
                    max_accel = accel;
                }
                if accel < max_decel {
                    max_decel = accel;
                }
            }
            // Acceleration should be within bounds [-8, 3]
            assert!(
                max_accel <= 3.0 + 0.1,
                "Max acceleration {} should be <= 3.0",
                max_accel
            );
            assert!(
                max_decel >= -8.0 - 0.1,
                "Max deceleration {} should be >= -8.0",
                max_decel
            );
        });
    }

    /// Runs `compute_validation_metrics` on a hand-built, solver-free scenario of
    /// two states (`t = 0` and `t = 1`) for `ego` and `npc`, both in lane 1.
    /// Each state is `(x, vx, ax)`.
    fn validate_hand_built(
        configure: fn(&mut ScenarioSpec),
        ego: [(f64, f64, f64); 2],
        npc: [(f64, f64, f64); 2],
    ) -> crate::scenario::model::Scenario {
        use crate::scenario::model::{
            Acceleration, ActorTrajectory, Position, Scenario, State, Velocity,
        };

        let mut result = None;
        z3::with_z3_config(&Config::new(), || {
            let mut spec = cut_in_from_right_spec();
            spec.time_step = 1.0;
            spec.duration = 1.0;
            spec.actors[0].lane = 1;
            spec.actors[1].lane = 1;
            spec.actors[1].lane_changes = vec![];
            configure(&mut spec);
            let encoder = Z3Encoder::new(spec.clone());

            let mut scenario = Scenario::new(
                "hand_built".to_string(),
                spec.time_step,
                spec.duration,
                spec.road.clone().unwrap(),
            );
            for (id, states) in [("ego", ego), ("npc", npc)] {
                let mut traj = ActorTrajectory::new(id.to_string(), id.to_string());
                for (t, (x, vx, ax)) in states.into_iter().enumerate() {
                    traj.add_state(State::new(
                        t as f64,
                        Position::new(x, 5.25),
                        Velocity::new(vx, 0.0),
                        Acceleration::new(ax, 0.0),
                        1,
                    ));
                }
                scenario.add_actor(traj);
            }
            encoder.compute_validation_metrics(&mut scenario).unwrap();
            result = Some(scenario);
        });
        result.unwrap()
    }

    /// The ego is ahead (`actor1.x > actor2.x`) and the npc closes at 10 m/s over
    /// a 20 m gap: TTC is 2 s, below `min_ttc` 3 s. This is the "state1 ahead,
    /// state2 catching up" branch; no solver test builds that ordering.
    #[test]
    fn test_validation_reports_ttc_violation_when_actor1_is_ahead_and_actor2_closes() {
        let scenario = validate_hand_built(
            |_| {},
            [(20.0, 0.0, 0.0), (20.0, 0.0, 0.0)],
            [(0.0, 10.0, 0.0), (10.0, 10.0, 0.0)],
        );

        assert!(
            scenario
                .validation
                .safety_violations
                .contains(&"TTC violation at t=0.0s: ego-npc: 2.00s < 3.00s".to_string()),
            "got {:?}",
            scenario.validation.safety_violations
        );
        assert!(!scenario.validation.all_constraints_satisfied);
    }

    /// Acceleration above `max_acceleration` and below `max_deceleration` each give
    /// one entry in `acceleration_violations`. The positions and speeds are safe,
    /// so the acceleration list alone makes `all_constraints_satisfied` false.
    #[test]
    fn test_validation_reports_harsh_acceleration_and_harsh_braking() {
        let scenario = validate_hand_built(
            |spec| {
                spec.max_acceleration = Some(2.0);
                spec.max_deceleration = Some(-3.0);
            },
            [(100.0, 10.0, 3.5), (110.0, 10.0, -4.0)],
            [(0.0, 10.0, 0.0), (10.0, 10.0, 0.0)],
        );

        assert_eq!(
            scenario.validation.acceleration_violations,
            vec![
                "ego harsh acceleration at t=0.0s: 3.50 m/s² > 2.00 m/s²".to_string(),
                "ego harsh braking at t=1.0s: -4.00 m/s² < -3.00 m/s²".to_string(),
            ]
        );
        assert!(
            scenario.validation.safety_violations.is_empty(),
            "got {:?}",
            scenario.validation.safety_violations
        );
        assert!(!scenario.validation.all_constraints_satisfied);
    }

    /// The one per-step reading of a pair, which the validator and the GIF overlay
    /// share. Each row is `(name, actor 1, actor 2, expected distance, expected ttc)`.
    /// An actor is `(role, x, y, vx, vy, lane)`, with the default `dimensions` of its
    /// role: a vehicle is 4.5 m × 1.8 m and a pedestrian is 0.6 m × 0.6 m. The road has
    /// 2 lanes of 3.5 m, thus it is 7 m wide. A state with no path frame has the heading
    /// of its velocity, and 0 at rest.
    ///
    /// The expected clearance of a pedestrian pair comes from the rectangles, by hand.
    /// The vehicle at (10, 1.75) with heading 0 covers x 7.75..12.25 and y 0.85..2.65.
    #[test]
    fn test_pair_step_metrics_of_vehicle_and_pedestrian_pairs() {
        use super::{pair_step_metrics, PairStepMetrics};
        use crate::dsl::types::{RoadSpec, StraightRoadSpec};
        use crate::scenario::model::{Acceleration, ActorTrajectory, Position, State, Velocity};
        use ActorRole::{Ego, Npc, Pedestrian};

        type Actor = (ActorRole, f64, f64, f64, f64, usize);
        type Row = (&'static str, Actor, Actor, Option<f64>, Option<f64>);
        let road = RoadSpec::Straight(StraightRoadSpec {
            num_lanes: 2,
            lane_width: 3.5,
            lane_directions: vec![1, 1],
            road_length: None,
        });
        let trajectory = |(role, x, y, vx, vy, lane): Actor| {
            let mut traj = ActorTrajectory::new(role.to_string(), role.to_string());
            traj.add_state(State::new(
                0.0,
                Position::new(x, y),
                Velocity::new(vx, vy),
                Acceleration::new(0.0, 0.0),
                lane,
            ));
            traj
        };
        let rows: [Row; 9] = [
            // Rear actor 2 is 5 m/s faster over a 20 m gap.
            (
                "same lane, rear closes",
                (Ego, 40.0, 5.25, 10.0, 0.0, 1),
                (Npc, 20.0, 5.25, 15.0, 0.0, 1),
                Some(20.0),
                Some(4.0),
            ),
            // Rear actor 2 is 5 m/s slower: the gap opens, so there is no TTC.
            (
                "same lane, move apart",
                (Ego, 40.0, 5.25, 15.0, 0.0, 1),
                (Npc, 20.0, 5.25, 10.0, 0.0, 1),
                Some(20.0),
                None,
            ),
            // Lanes differ, but |dy| = 0.5 m < 3.5 / 2: a lateral overlap mid lane change.
            // Here actor 1 is the rear actor.
            (
                "lateral overlap, rear closes",
                (Ego, 30.0, 4.75, 15.0, 0.0, 0),
                (Npc, 40.0, 5.25, 10.0, 0.0, 1),
                Some(10.0),
                Some(2.0),
            ),
            // Adjacent lane centres, |dy| = 3.5 m: not the same lane.
            (
                "different lanes",
                (Ego, 40.0, 5.25, 10.0, 0.0, 1),
                (Npc, 30.0, 1.75, 15.0, 0.0, 0),
                None,
                None,
            ),
            // The pedestrian covers y 3.075..3.675: the gap is 3.075 - 2.65 = 0.425 m, at
            // a centre distance of 1.70 m. The vehicle is 0.5 m behind it at 10 m/s.
            (
                "pedestrian beside the vehicle",
                (Ego, 10.0, 1.75, 10.0, 0.0, 0),
                (Pedestrian, 10.5, 3.375, 0.0, 1.0, 0),
                Some(0.425),
                Some(0.05),
            ),
            // The pedestrian covers x 12.7..13.3 and y 3.45..4.05: the closest points are
            // two corners, 0.45 m apart in x and 0.8 m in y. The order of the pair does
            // not change the reading.
            (
                "pedestrian off a corner, pedestrian first",
                (Pedestrian, 13.0, 3.75, 0.0, 1.0, 0),
                (Ego, 10.0, 1.75, 10.0, 0.0, 0),
                Some(0.45_f64.hypot(0.8)),
                Some(0.3),
            ),
            // The pedestrian covers x 11.7..12.3 and y 1.7..2.3: the bodies overlap.
            (
                "bodies overlap",
                (Ego, 10.0, 1.75, 10.0, 0.0, 0),
                (Pedestrian, 12.0, 2.0, 0.0, 1.0, 0),
                Some(0.0),
                Some(0.2),
            ),
            // The pedestrian is on the sidewalk (y < 0) and in front of the vehicle: no
            // TTC. It covers x 14.7..15.3 and y -1.3..-0.7: the gap is 2.45 m in x and
            // 1.55 m in y.
            (
                "pedestrian on the sidewalk",
                (Ego, 10.0, 1.75, 10.0, 0.0, 0),
                (Pedestrian, 15.0, -1.0, 0.0, 1.0, 0),
                Some(2.45_f64.hypot(1.55)),
                None,
            ),
            // The vehicle heads along +y, thus it covers x 9.1..10.9: the gap to the
            // pedestrian at x 11.2..11.8 is 0.3 m. With its length along x, the two bodies
            // overlap. The vehicle does not move along x: no TTC.
            (
                "vehicle across the road",
                (Npc, 10.0, 1.75, 0.0, 1.0, 0),
                (Pedestrian, 11.5, 1.75, 0.0, 0.0, 0),
                Some(0.3),
                None,
            ),
        ];
        let close = |got: Option<f64>, want: Option<f64>| match (got, want) {
            (Some(got), Some(want)) => (got - want).abs() <= 1e-12,
            (got, want) => got == want,
        };
        for (name, a1, a2, distance, ttc) in rows {
            let (a1, a2) = (trajectory(a1), trajectory(a2));
            let got = pair_step_metrics([&a1, &a2], 0, &road);
            assert!(
                close(got.distance, distance) && close(got.ttc, ttc),
                "{name}: got {got:?}, want {:?}",
                PairStepMetrics { distance, ttc }
            );
        }
    }
}
