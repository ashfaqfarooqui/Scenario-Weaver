//! Bounded LTL encoding and atomic-proposition lowering.
//!
//! This is the "encode an LTL formula/proposition as Z3 constraints" half of
//! `src/solver/encoder.rs`: bounded model checking expands
//! temporal operators over the finite time horizon, and proposition lowering
//! converts each atomic [`Proposition`] into a Z3 boolean at a specific time
//! step. Both only need read-only access to the encoder's Z3 variables (the
//! [`EncoderAccessor`] getters) and the scenario spec, so they are free
//! functions rather than methods on `GenericEncoder`.

use z3::ast::{Int, Real};

use crate::dsl::types::ScenarioSpec;
use crate::ltl::formula::{LTLFormula, LaneRef, Proposition};
use crate::road::{STRAIGHT_BWD, STRAIGHT_FWD};
use crate::solver::encoder::{pair_frame, EncoderAccessor, PairFrame, TTC_CLOSING_SPEED_EPSILON};
use crate::solver::encoder_utils::real_from_f64;
use crate::solver::measures;

/// Bounded LTL encoding: expand temporal operators over [time, horizon]
///
/// This implements bounded model checking for LTL:
/// - Eventually(φ): φ\[t\] ∨ φ\[t+1\] ∨ ... ∨ φ\[horizon\]
/// - Always(φ): φ\[t\] ∧ φ\[t+1\] ∧ ... ∧ φ\[horizon\]
/// - Until(φ, ψ): ψ\[t\] ∨ (φ\[t\] ∧ Until(φ,ψ)\[t+1\])
/// - Atom(p): encode proposition at time t
pub(crate) fn encode_ltl_bounded(
    accessor: &dyn EncoderAccessor,
    spec: &ScenarioSpec,
    formula: &crate::ltl::formula::LTLFormula,
    time: usize,
    horizon: usize,
) -> z3::ast::Bool {
    match formula {
        // Boolean literals
        LTLFormula::True => z3::ast::Bool::from_bool(true),
        LTLFormula::False => z3::ast::Bool::from_bool(false),

        // Atomic proposition - encode at specific time
        LTLFormula::Atom(prop) => encode_proposition(accessor, spec, prop, time),

        // Boolean operators - recursive encoding
        LTLFormula::Not(phi) => encode_ltl_bounded(accessor, spec, phi, time, horizon).not(),

        LTLFormula::And(phi, psi) => {
            let left = encode_ltl_bounded(accessor, spec, phi, time, horizon);
            let right = encode_ltl_bounded(accessor, spec, psi, time, horizon);
            z3::ast::Bool::and(&[&left, &right])
        }

        LTLFormula::Or(phi, psi) => {
            let left = encode_ltl_bounded(accessor, spec, phi, time, horizon);
            let right = encode_ltl_bounded(accessor, spec, psi, time, horizon);
            z3::ast::Bool::or(&[&left, &right])
        }

        LTLFormula::Implies(phi, psi) => {
            let left = encode_ltl_bounded(accessor, spec, phi, time, horizon);
            let right = encode_ltl_bounded(accessor, spec, psi, time, horizon);
            left.implies(&right)
        }

        // Temporal operators - bounded expansion

        // Next: X(φ) = φ[time+1] (if within horizon)
        LTLFormula::Next(phi) => {
            if time < horizon {
                encode_ltl_bounded(accessor, spec, phi, time + 1, horizon)
            } else {
                // At the horizon there is no next state. Yielding `false`
                // here would be wrong: because `Always` expands
                // over `time..=horizon` *inclusive*, that would make every
                // `G(X phi)` unsatisfiable regardless of `phi` — the
                // conjunct at `t = horizon` would be the literal `false`.
                //
                // Bounded model checking has no information about what
                // happens after the bound, so the honest reading of `X`
                // past the end is "not refuted by this trace". `true` is
                // the standard weak/optimistic semantics for safety
                // properties and is what makes `G(X phi)` mean "phi holds
                // at every step from 1 to the horizon", which is what a
                // caller writing it means. It is unsound for liveness —
                // `F(G(X phi))` becomes trivially satisfiable at the last
                // step — but bounded `F(G(...))` already has that defect
                // independently.
                z3::ast::Bool::from_bool(true)
            }
        }

        // Eventually: F(φ) = φ[time] ∨ φ[time+1] ∨ ... ∨ φ[horizon]
        LTLFormula::Eventually(phi) => {
            let mut disjuncts = Vec::new();
            for t in time..=horizon {
                disjuncts.push(encode_ltl_bounded(accessor, spec, phi, t, horizon));
            }
            let refs: Vec<&z3::ast::Bool> = disjuncts.iter().collect();
            z3::ast::Bool::or(&refs)
        }

        // Always: G(φ) = φ[time] ∧ φ[time+1] ∧ ... ∧ φ[horizon]
        LTLFormula::Always(phi) => {
            let mut conjuncts = Vec::new();
            for t in time..=horizon {
                conjuncts.push(encode_ltl_bounded(accessor, spec, phi, t, horizon));
            }
            let refs: Vec<&z3::ast::Bool> = conjuncts.iter().collect();
            z3::ast::Bool::and(&refs)
        }

        // Until: φ U ψ = ψ[time] ∨ (φ[time] ∧ (φ U ψ)[time+1])
        // Bounded version: must happen within horizon
        LTLFormula::Until(phi, psi) => {
            let mut disjuncts = Vec::new();

            for t in time..=horizon {
                // ψ happens at time t, and φ holds from time to t-1
                let psi_at_t = encode_ltl_bounded(accessor, spec, psi, t, horizon);

                if t == time {
                    // Base case: ψ holds now
                    disjuncts.push(psi_at_t);
                } else {
                    // φ must hold from time to t-1
                    let mut phi_conjuncts = Vec::new();
                    for s in time..t {
                        phi_conjuncts.push(encode_ltl_bounded(accessor, spec, phi, s, horizon));
                    }
                    let phi_refs: Vec<&z3::ast::Bool> = phi_conjuncts.iter().collect();
                    let phi_holds = z3::ast::Bool::and(&phi_refs);

                    // (φ[time] ∧ ... ∧ φ[t-1]) ∧ ψ[t]
                    let both = z3::ast::Bool::and(&[&phi_holds, &psi_at_t]);
                    disjuncts.push(both);
                }
            }

            let refs: Vec<&z3::ast::Bool> = disjuncts.iter().collect();
            z3::ast::Bool::or(&refs)
        }
    }
}
/// The state in which a pedestrian time-to-collision is defined:
///
/// ```text
/// 0 <= d_ped <= road_width  ∧  s_ego < s_ped  ∧  s_dot_ego > TTC_CLOSING_SPEED_EPSILON
/// ```
///
/// One definition, two callers: `PedestrianTTCGT`'s antecedent and the
/// `PedestrianTTCGuard` atom `pedestrian_crossing.rs` asserts to keep that
/// antecedent from being false at every step. They must be the same formula —
/// if the guard the scenario model forces were even slightly weaker than the
/// one the TTC is conditioned on, forcing it would prove nothing about the TTC
/// — so there is exactly one copy of the three comparisons here rather than a
/// second set in a different file that could drift out of sync.
///
/// The speed floor is the one of the validator (`pedestrian_step_metrics`) and of
/// `encode_approaching`: an ego that crawls at or below it has no pedestrian TTC.
///
/// `road_width` is `lane_width * num_lanes`, the same formula `CrossingRoad`
/// and `compute_validation_metrics` use.
fn encode_pedestrian_ttc_guard(
    accessor: &dyn EncoderAccessor,
    ego: &str,
    pedestrian: &str,
    time: usize,
) -> z3::ast::Bool {
    // The pedestrian atoms need `Parallel`: they also read `d` on the road cross-section.
    // `ltl::pairs::check_pair_relations` rejects them on another relation.
    let frame = pair_frame(accessor, ego, pedestrian, time);
    if !matches!(frame, PairFrame::Parallel { .. }) {
        return z3::ast::Bool::from_bool(false);
    }
    // `ego_s` and `ped_s` on one frame.
    let (ego_s, ped_s) = &frame.s(accessor.get_s(ego, time), accessor.get_s(pedestrian, time));
    let ego_s_dot = accessor.get_s_dot(ego, time);
    let ped_d = accessor.get_d(pedestrian, time);

    let road_width = accessor.road_graph().cross_section_width(STRAIGHT_FWD);
    let road_width_real = real_from_f64(road_width);
    let zero = Real::from_rational(0_i64, 1_i64);

    // Pedestrian on road: 0 <= d <= road_width
    let ped_on_road = z3::ast::Bool::and(&[&ped_d.ge(&zero), &ped_d.le(&road_width_real)]);

    // Ego behind the pedestrian's crossing point and still moving toward it.
    let ego_behind = ego_s.lt(ped_s);
    let ego_moving_forward = ego_s_dot.gt(real_from_f64(TTC_CLOSING_SPEED_EPSILON));

    z3::ast::Bool::and(&[&ped_on_road, &ego_behind, &ego_moving_forward])
}

/// Encode atomic propositions as Z3 constraints at a specific time
fn encode_proposition(
    accessor: &dyn EncoderAccessor,
    spec: &ScenarioSpec,
    prop: &crate::ltl::formula::Proposition,
    time: usize,
) -> z3::ast::Bool {
    match prop {
        // InLane(actor, Index(lane)): lane_var[t] == lane
        Proposition::InLane {
            actor,
            lane: LaneRef::Index(lane),
        } => {
            let lane_var = accessor.get_lane_var(actor, time);
            let lane_val = Int::from_i64(*lane as i64);
            lane_var.eq(&lane_val)
        }

        // InLane(actor, Named(name)): lo <= s[t] <= hi, with `[lo, hi]` the `s` interval of
        // the lane or zone `name` on the path of the actor. `ltl::pairs::check_pair_relations`
        // rejects a name that is not on that path; here such a name gives `false`.
        Proposition::InLane {
            actor,
            lane: LaneRef::Named(name),
        } => {
            let others = spec.actors.iter().map(|a| accessor.actor_path(&a.id));
            let Some(interval) = crate::ltl::pairs::named_interval(
                accessor.road_graph(),
                accessor.actor_path(actor),
                others,
                name,
            ) else {
                return z3::ast::Bool::from_bool(false);
            };
            let s = accessor.get_s(actor, time);
            z3::ast::Bool::and(&[
                &s.ge(real_from_f64(interval.lo)),
                &s.le(real_from_f64(interval.hi)),
            ])
        }

        // Ahead(actor1, actor2): actor1 is ahead of actor2.
        //
        // `s1` and `s2` are on one frame (`PairFrame::s`), in the direction of travel of
        // actor1. With no shared frame the atom is `false`.
        //
        // On one path, or on two paths in one direction (`Parallel`, `Merge`), the two
        // actors travel in one direction, and "ahead" is `s1 > s2` in that direction.
        //
        // On `Opposing` the two actors travel in opposite directions. "Ahead in the
        // direction of travel of actor1" would then be "past each other" for both orders of
        // the pair: `Ahead(a, b)` and `Ahead(b, a)` would be the same constraint, thus both
        // could hold at once. `pass.rs` applies `Ahead` to such a
        // pair. Thus the atom is judged in one frame for the pair, the frame of `road_fwd`
        // (the `+x` direction of the road), which is the frame of the old shared path. An
        // actor1 on `road_bwd` is ahead in that frame when `s1 < s2`. This keeps
        // `Ahead(a, b) => !Ahead(b, a)`.
        Proposition::Ahead { actor1, actor2 } => {
            let frame = pair_frame(accessor, actor1, actor2, time);
            let (s1, s2) = &frame.s(accessor.get_s(actor1, time), accessor.get_s(actor2, time));
            let against_road_fwd = matches!(frame, PairFrame::Opposing { .. })
                && accessor.actor_path(actor1) == STRAIGHT_BWD;
            frame.and(if against_road_fwd {
                s1.lt(s2)
            } else {
                s1.gt(s2)
            })
        }

        // DistanceGT(actor1, actor2, dist): same_lane ⟹ |s1[t] - s2[t]| >= dist. The gap measure;
        // see `measures::gap_at_least` for the guard and the strictness.
        Proposition::DistanceGT {
            actor1,
            actor2,
            distance,
        } => measures::gap_at_least(accessor, actor1, actor2, *distance, time),

        // Ttcgt(actor1, actor2, ttc): TTC > ttc (if collision possible)
        Proposition::Ttcgt {
            actor1,
            actor2,
            ttc,
        } => measures::encode_ttc_constraint(accessor, actor1, actor2, *ttc, time),

        // Approaching(follower, leader): leader in front, follower gaining — the
        // lane-free half of the state in which a TTC exists at all. See the
        // proposition's doc comment for why `Ttcgt` needs this to mean
        // anything, and why the lane test is the caller's antecedent, not part of
        // this atom.
        Proposition::Approaching { follower, leader } => {
            measures::encode_approaching(accessor, follower, leader, time)
        }

        // CrossingRoad(actor): 0 <= d <= road_width
        Proposition::CrossingRoad { actor } => {
            let d = accessor.get_d(actor, time);
            let zero = Real::from_rational(0_i64, 1_i64);

            let road_width = accessor.road_graph().cross_section_width(STRAIGHT_FWD);
            let road_width_real = real_from_f64(road_width);

            let on_road_start = d.ge(&zero);
            let on_road_end = d.le(&road_width_real);
            z3::ast::Bool::and(&[&on_road_start, &on_road_end])
        }

        // RectangularDistanceGT: Rectangular safety box
        // Simplest linear encoding: |dx| > threshold_x OR |dy| > threshold_y
        Proposition::RectangularDistanceGT {
            actor1,
            actor2,
            threshold_x,
            threshold_y,
        } => {
            let frame = pair_frame(accessor, actor1, actor2, time);
            // `s` and `d` of the two actors on one frame.
            let (s1, s2) = &frame.s(accessor.get_s(actor1, time), accessor.get_s(actor2, time));
            let (d1, d2) = &frame.d(accessor.get_d(actor1, time), accessor.get_d(actor2, time));

            let dx = s1 - s2;
            let dy = d1 - d2;
            let threshold_x_real = real_from_f64(*threshold_x);
            let threshold_y_real = real_from_f64(*threshold_y);

            // |dx| >= threshold_x: dx >= threshold_x OR dx <= -threshold_x
            //
            // Checking this negation is not vacuous
            // for `Violate`: with a strict `>`/`<` here,
            // `.negate()` (De Morgan) would give the *non-strict* conjunction
            // `dx <= tx AND dy <= ty` — satisfiable with `dx == tx`
            // exactly, which `compute_validation_metrics`'s
            // `box_safe = dx > tx - METRIC_TOL || ...` calls safe (the
            // same tolerance-buffered-toward-safe boundary every other
            // proposition in this file uses). Z3 does return that exact
            // witness in practice (verified: an isolated `min_distance:
            // violate` spec settled on `dx == threshold_x` for several
            // consecutive steps), so `Violate` could produce a scenario
            // reporting no box violation at all — the same
            // boundary shape as the other propositions in this file.
            // Non-strict here makes the negation
            // strict (`dx < tx AND dy < ty`), so `Violate` can no longer
            // settle on the exact boundary the validator calls safe.
            let dx_positive = dx.ge(&threshold_x_real);
            let neg_threshold_x = real_from_f64(-threshold_x);
            let dx_negative = dx.le(&neg_threshold_x);
            let dx_outside = z3::ast::Bool::or(&[&dx_positive, &dx_negative]);

            // |dy| >= threshold_y: dy >= threshold_y OR dy <= -threshold_y
            let dy_positive = dy.ge(&threshold_y_real);
            let neg_threshold_y = real_from_f64(-threshold_y);
            let dy_negative = dy.le(&neg_threshold_y);
            let dy_outside = z3::ast::Bool::or(&[&dy_positive, &dy_negative]);

            // At least one dimension must be outside the box. With no shared frame the
            // box does not apply.
            frame.implies(z3::ast::Bool::or(&[&dx_outside, &dy_outside]))
        }

        // PedestrianTTCGT: Time-to-collision for perpendicular crossing
        //
        // This is the same boundary shape as `DistanceGT` above, in a
        // guarded implication rather than a plain comparison.
        // `¬(A ⟹ B)` is `A ∧ ¬B`; the antecedent `A`
        // (`ped_on_road ∧ approaching`) is unaffected by the strictness
        // of the consequent, so the question reduces to the same one
        // answered for `B` (`ttc_safe`) alone.
        // `compute_validation_metrics` (below, the `pedestrian_pair`
        // branch) calls `ttc == min_ttc` safe (it flags a violation only
        // at `ttc < min_ttc - METRIC_TOL`). If `ttc_safe` were the strict
        // `distance > ttc * ego_s_dot`, `Violate`'s negation
        // `A ∧ ¬ttc_safe` would have `¬ttc_safe` as the non-strict
        // `distance <= ttc * ego_s_dot`, satisfiable at exactly
        // `distance == ttc * ego_s_dot` — the boundary the validator calls
        // safe. Non-strict here (`.ge`) makes `¬ttc_safe` strict
        // (`distance < ttc * ego_s_dot`), matching the validator's boundary
        // exactly.
        Proposition::PedestrianTTCGT {
            ego,
            pedestrian,
            ttc,
        } => {
            // `ego_s` and `ped_s` on one frame. The guard below is `false` on a relation
            // other than `Parallel`.
            let (ego_s, ped_s) = &pair_frame(accessor, ego, pedestrian, time)
                .s(accessor.get_s(ego, time), accessor.get_s(pedestrian, time));
            let ego_s_dot = accessor.get_s_dot(ego, time);

            // The guard is built by the shared helper, not inline, so
            // `PedestrianTTCGuard` — the atom `pedestrian_crossing.rs` asserts
            // to stop this implication being vacuous — is *the same formula*
            // as this implication's antecedent by construction rather than by
            // a comment claiming two copies agree.
            let guard = encode_pedestrian_ttc_guard(accessor, ego, pedestrian, time);

            // TTC = (ped_s - ego_s) / ego_s_dot
            // Safe if: (ped_s - ego_s) > ttc * ego_s_dot
            let distance = ped_s - ego_s;
            let ttc_val = real_from_f64(*ttc);
            let ttc_safe = distance.ge(&(&ttc_val * ego_s_dot));

            // Overall: NOT (ped_on_road AND approaching) OR ttc_safe
            guard.implies(&ttc_safe)
        }

        // PedestrianTTCGuard: the `PedestrianTTCGT` antecedent, on its own.
        //
        // See the doc comment on the variant (`ltl/formula.rs`) for why
        // a guard is worth naming, and `pedestrian_crossing.rs::generate_safety`
        // for the one place it is asserted.
        Proposition::PedestrianTTCGuard { ego, pedestrian } => {
            encode_pedestrian_ttc_guard(accessor, ego, pedestrian, time)
        }

        // VelocityGT: |s_dot| >= velocity (min_velocity). The speed measure; see
        // `measures::speed_at_least` for the strictness.
        Proposition::VelocityGT { actor, velocity } => {
            measures::speed_at_least(accessor, actor, *velocity, time)
        }

        // VelocityLT: |s_dot| <= velocity (max_velocity). See `measures::speed_at_most`.
        Proposition::VelocityLT { actor, velocity } => {
            measures::speed_at_most(accessor, actor, *velocity, time)
        }

        // RelativeVelocityGT: |s_dot1 - s_dot2| > velocity. With no shared frame the atom is
        // `false`. See `measures::relative_speed_above`.
        Proposition::RelativeVelocityGT {
            actor1,
            actor2,
            velocity,
        } => measures::relative_speed_above(accessor, actor1, actor2, *velocity, time),
    }
}

// Test-only: the classification below exists purely to drive
// `test_strictness_coverage_is_exhaustive_and_documented` and
// `test_measured_propositions_agree_with_validator_at_the_boundary`, so it is
// `#[cfg(test)]` rather than `pub(crate)` in the production build — the
// no-wildcard-`match` guarantee only needs to hold when the test suite
// compiles, and gating it out of non-test builds keeps it off the clippy
// ratchet.
#[cfg(test)]
use self::strictness_coverage_impl::{strictness_coverage, StrictnessCoverage};

#[cfg(test)]
mod strictness_coverage_impl {
    use super::Proposition;

    /// Whether a `Proposition` variant's Enforce/Violate boundary is
    /// checked against `compute_validation_metrics` at all, and if so, whether
    /// that check has been confirmed to agree with the encoder's strictness at
    /// the exact numeric boundary — the shape multiple propositions in this
    /// file guard against independently (`Violate` settling on `distance == threshold`
    /// exactly, and the validator, testing non-strictly, calling that safe).
    ///
    /// This `match` has **no wildcard arm** on purpose: adding a 14th
    /// `Proposition` variant without adding a line here is a compile error, not
    /// a silently-skipped case. See `test_strictness_coverage_is_exhaustive_and_documented`
    /// for the classification of every current variant, and
    /// `test_measured_propositions_agree_with_validator_at_the_boundary` for the
    /// actual boundary check on every `Measured` one.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub(crate) enum StrictnessCoverage {
        /// `compute_validation_metrics` derives a numeric safe/unsafe boundary
        /// from this proposition's threshold, and the boundary test confirms the
        /// encoder's safe formula (the one `Violate` negates) holds — non-strict
        /// — exactly at that boundary, agreeing with the validator.
        Measured,
        /// No validator-side check exists for this proposition's threshold at
        /// all. Not a defect by itself — `Violate` still asserts something, Z3
        /// still solves it — but the strict/non-strict question is *unreachable*
        /// here: nothing independently measures whether the encoder and the
        /// reported scenario agree, which is exactly the kind of gap where the
        /// boundary defect shape above could hide undetected.
        Unmeasured,
        /// Not a thresholded safety comparison that a spec-level `Enforce`/
        /// `Violate` polarity is ever applied to (a discrete equality, a
        /// positional ordering, or a guard term used only as an antecedent) —
        /// the "boundary satisfied exactly, reported as safe" defect shape does
        /// not apply because there is no min/max threshold whose boundary the
        /// validator could disagree with the encoder about.
        NotApplicable,
    }

    /// The exhaustive classification driving [`StrictnessCoverage`]. Matches on
    /// the variant shape only (`{ .. }`), so it says nothing about a
    /// proposition's field values — only whether *this kind* of proposition is
    /// in scope for the boundary invariant.
    pub(crate) fn strictness_coverage(prop: &Proposition) -> StrictnessCoverage {
        use StrictnessCoverage::{Measured, NotApplicable, Unmeasured};
        match prop {
            // Discrete equality / positional ordering: no numeric threshold, so
            // no boundary for `Violate` to land on exactly. The named form of `InLane`
            // compares `s` with the ends of a lane or zone of the lane graph, not with a
            // YAML threshold.
            Proposition::InLane { .. } | Proposition::Ahead { .. } => NotApplicable,

            // Region-membership predicates used only inside `eventually()` goals
            // in `pedestrian_crossing.rs` (cross the road),
            // never through `generate_default_safety`'s Enforce/Violate
            // machinery, and never independently re-measured by
            // `compute_validation_metrics`.
            Proposition::CrossingRoad { .. } => Unmeasured,

            // The lane-free guard half of a directed conflict. Its own
            // boundary (closing speed exactly at `TTC_CLOSING_SPEED_EPSILON`) is
            // deliberately strict and matches `compute_validation_metrics`'s own
            // `rel_vel > epsilon` exactly (see `encode_approaching`'s doc
            // comment) — but it is never itself the subject of an Enforce/
            // Violate polarity; it is always an antecedent. The invariant this
            // sweep is about does not apply to an antecedent.
            Proposition::Approaching { .. } => NotApplicable,

            // The pedestrian analogue of `Approaching`: the `PedestrianTTCGT`
            // antecedent named on its own so `pedestrian_crossing.rs` can force
            // it. Like `Approaching` it carries no threshold of its own and is
            // never given an Enforce/Violate polarity — it is only ever the
            // consequent of an implication whose antecedent the crossing
            // template already forces — so there is no boundary for `Violate` to
            // settle on. Its own comparisons are exactly the ones
            // `PedestrianTTCGT` is measured against in
            // `compute_validation_metrics`, which is the row above.
            Proposition::PedestrianTTCGuard { .. } => NotApplicable,

            // Every one of these has a spec-level threshold, is asserted through
            // `generate_default_safety`'s `push_constraint` (Enforce/Violate
            // polarity) or the pedestrian equivalent in `pedestrian_crossing.rs`,
            // and has a corresponding numeric check in
            // `compute_validation_metrics`. See the boundary test for the
            // per-proposition setup and the doc comment on each arm of
            // `encode_proposition` for why its strictness is what it is.
            Proposition::DistanceGT { .. }
            | Proposition::Ttcgt { .. }
            | Proposition::RelativeVelocityGT { .. }
            | Proposition::RectangularDistanceGT { .. }
            | Proposition::PedestrianTTCGT { .. }
            | Proposition::VelocityGT { .. }
            | Proposition::VelocityLT { .. } => Measured,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::types::{RoadSpec, StraightRoadSpec, ValueOrRange};
    use crate::solver::backend::SolverBackend;
    use crate::solver::encoder::{Z3Encoder, METRIC_TOL};
    use crate::solver::encoder_utils::extract_real;
    use crate::solver::multi_solve::test_support::encoder_with_formula;
    use crate::test_support::{
        cut_in_from_right_spec, pedestrian_boundary_spec, single_ego_spec,
        two_actor_diff_lane_spec, two_actor_same_lane_spec,
    };

    use z3::{Config, SatResult};

    /// Solve the full pipeline with `prop` as the only goal. Call it inside
    /// `z3::with_z3_config`. The initial conditions pin every quantity at t = 0, so the
    /// answer depends only on how the atom is encoded.
    fn check_atom(spec: crate::dsl::types::ScenarioSpec, prop: Proposition) -> SatResult {
        encoder_with_formula(spec, SolverBackend::new(), &LTLFormula::Atom(prop)).check()
    }

    /// An atom holds at t = 0: the ego starts in lane 1, so `InLane(ego, 1)` is SAT
    /// and `InLane(ego, 0)` is UNSAT.
    #[test]
    fn test_ltl_encoding_simple() {
        for (lane, expected) in [(1, SatResult::Sat), (0, SatResult::Unsat)] {
            let cfg = Config::new();
            z3::with_z3_config(&cfg, || {
                let formula = LTLFormula::Atom(Proposition::InLane {
                    actor: "ego".to_string(),
                    lane: LaneRef::Index(lane),
                });
                let encoder =
                    encoder_with_formula(cut_in_from_right_spec(), SolverBackend::new(), &formula);
                assert_eq!(encoder.check(), expected, "InLane(ego, {lane}) at t = 0");
            });
        }
    }

    #[test]
    fn test_ltl_encoding_eventually() {
        use crate::ltl::formula::{LTLFormula, Proposition};

        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            // Test Eventually: F(InLane(npc, 1))
            // NPC should eventually be in lane 1
            let formula = LTLFormula::Atom(Proposition::InLane {
                actor: "npc".to_string(),
                lane: LaneRef::Index(1),
            })
            .eventually();

            let encoder =
                encoder_with_formula(cut_in_from_right_spec(), SolverBackend::new(), &formula);
            assert_eq!(encoder.check(), SatResult::Sat);

            let model = encoder.get_model().unwrap();

            // Check that NPC is in lane 1 at some point
            let mut found_lane_1 = false;
            for t in 0..=encoder.horizon {
                let lane = model.eval(encoder.get_lane_var("npc", t), true).unwrap();
                if lane.to_string() == "1" {
                    found_lane_1 = true;
                    println!("NPC in lane 1 at time {}", t);
                    break;
                }
            }
            assert!(found_lane_1, "NPC should eventually be in lane 1");
        });
    }

    #[test]
    fn test_ltl_encoding_always() {
        use crate::ltl::formula::{LTLFormula, Proposition};

        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            // Test Always: G(InLane(ego, 1))
            // Ego should always be in lane 1
            let formula = LTLFormula::Atom(Proposition::InLane {
                actor: "ego".to_string(),
                lane: LaneRef::Index(1),
            })
            .always();

            let encoder =
                encoder_with_formula(cut_in_from_right_spec(), SolverBackend::new(), &formula);
            assert_eq!(encoder.check(), SatResult::Sat);

            let model = encoder.get_model().unwrap();

            // Check that ego is in lane 1 at all times
            for t in 0..=encoder.horizon {
                let lane = model.eval(encoder.get_lane_var("ego", t), true).unwrap();
                assert_eq!(lane.to_string(), "1", "Ego should always be in lane 1");
            }
        });
    }

    #[test]
    fn test_ltl_encoding_until() {
        use crate::ltl::formula::{LTLFormula, Proposition};

        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            // Test Until: InLane(npc, 0) U InLane(npc, 1)
            // NPC stays in lane 0 until it moves to lane 1
            let formula = LTLFormula::Atom(Proposition::InLane {
                actor: "npc".to_string(),
                lane: LaneRef::Index(0),
            })
            .until(LTLFormula::Atom(Proposition::InLane {
                actor: "npc".to_string(),
                lane: LaneRef::Index(1),
            }));

            let encoder =
                encoder_with_formula(cut_in_from_right_spec(), SolverBackend::new(), &formula);
            assert_eq!(encoder.check(), SatResult::Sat);

            let model = encoder.get_model().unwrap();

            // Find when NPC transitions to lane 1
            let mut transition_time = None;
            for t in 0..=encoder.horizon {
                let lane = model.eval(encoder.get_lane_var("npc", t), true).unwrap();
                if lane.to_string() == "1" {
                    transition_time = Some(t);
                    break;
                }
            }

            // `Until` requires the right side to hold at some step.
            let trans_t = transition_time.expect("NPC must reach lane 1: Until requires it");
            // Before transition, should be in lane 0
            for t in 0..trans_t {
                let lane = model.eval(encoder.get_lane_var("npc", t), true).unwrap();
                assert_eq!(
                    lane.to_string(),
                    "0",
                    "NPC should be in lane 0 before transition"
                );
            }
        });
    }

    /// The ego starts at 20 m/s. `VelocityGT` and `VelocityLT` must hold below and above
    /// that speed, and must fail on the other side of it. A solve decides each case, so a
    /// non-linear or reversed encoding shows as the wrong answer or as `Unknown`.
    #[test]
    fn test_velocity_propositions_decide_against_the_initial_speed() {
        let spec = || {
            let mut spec = single_ego_spec();
            spec.actors[0].lane = 0;
            spec.actors[0].position = ValueOrRange::Value(0.0);
            spec.actors[0].initial_speed = ValueOrRange::Value(20.0);
            spec.max_velocity = Some(25.0);
            spec.min_velocity = Some(10.0);
            spec
        };
        let gt = |velocity| Proposition::VelocityGT {
            actor: "ego".to_string(),
            velocity,
        };
        let lt = |velocity| Proposition::VelocityLT {
            actor: "ego".to_string(),
            velocity,
        };
        let rows = [
            ("VelocityGT(15)", gt(15.0), SatResult::Sat),
            ("VelocityGT(25)", gt(25.0), SatResult::Unsat),
            ("VelocityLT(30)", lt(30.0), SatResult::Sat),
            ("VelocityLT(15)", lt(15.0), SatResult::Unsat),
        ];
        for (name, prop, expected) in rows {
            let cfg = Config::new();
            z3::with_z3_config(&cfg, || {
                assert_eq!(check_atom(spec(), prop), expected, "{name} at 20 m/s");
            });
        }
    }

    /// `Ahead(a, b)` and `Ahead(b, a)` must not both hold.
    ///
    /// The failing case would be a *mixed-direction* pair, if "ahead" were judged in the
    /// direction of travel of actor1. The ego is on `road_fwd` and the oncoming npc on
    /// `road_bwd`, an `Opposing` pair. In the frame of actor1, `Ahead(ego, npc)` is
    /// `s_ego > L - s_npc` and `Ahead(npc, ego)` is `s_npc > L - s_ego`: the same
    /// constraint, so asserting both would be satisfiable and "ahead" would not be a strict
    /// order. `pass.rs` applies `Ahead` to this kind of pair.
    ///
    /// Asserting the conjunction and requiring UNSAT is the test: it holds for
    /// any lowering that is genuinely antisymmetric, and fails for any that
    /// collapses the two directions into one comparison.
    #[test]
    fn test_ahead_is_antisymmetric_for_a_mixed_direction_pair() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            use crate::ltl::formula::Proposition;

            let mut spec = two_actor_same_lane_spec();
            spec.road = Some(RoadSpec::Straight(StraightRoadSpec {
                num_lanes: 2,
                lane_width: 3.5,
                lane_directions: vec![1, -1],
                road_length: None,
            }));
            // The ego in the forward lane (`road_fwd`), the npc in the backward lane
            // (`road_bwd`).
            spec.actors[0].lane = 0;
            spec.actors[1].lane = 1;

            // Variables only: the UNSAT must come from the two `Ahead` terms alone.
            let mut encoder = Z3Encoder::new(spec);
            encoder.create_variables();

            let ahead = |a: &str, b: &str| Proposition::Ahead {
                actor1: a.to_string(),
                actor2: b.to_string(),
            };
            let fwd = encode_proposition(&encoder, &encoder.spec, &ahead("ego", "npc"), 0);
            let rev = encode_proposition(&encoder, &encoder.spec, &ahead("npc", "ego"), 0);
            let both = z3::ast::Bool::and(&[&fwd, &rev]);
            encoder.assert_constraint(&both);

            assert_eq!(
                encoder.check(),
                SatResult::Unsat,
                "Ahead(ego, npc) and Ahead(npc, ego) must not be simultaneously \
                 satisfiable for a mixed-direction pair"
            );
        });
    }

    /// The same-direction case must keep working, and must still be decided in
    /// the actors' own travel direction rather than the road frame.
    #[test]
    fn test_ahead_is_antisymmetric_for_a_same_direction_pair() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            use crate::ltl::formula::Proposition;

            // Variables only: the UNSAT must come from the two `Ahead` terms alone.
            let mut encoder = Z3Encoder::new(two_actor_same_lane_spec());
            encoder.create_variables();

            let ahead = |a: &str, b: &str| Proposition::Ahead {
                actor1: a.to_string(),
                actor2: b.to_string(),
            };
            let fwd = encode_proposition(&encoder, &encoder.spec, &ahead("ego", "npc"), 0);
            let rev = encode_proposition(&encoder, &encoder.spec, &ahead("npc", "ego"), 0);
            encoder.assert_constraint(&z3::ast::Bool::and(&[&fwd, &rev]));

            assert_eq!(encoder.check(), SatResult::Unsat);
        });
    }

    // ===== Group 1: Proposition encoding correctness =====

    #[test]
    fn test_proposition_distance_gt() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            use crate::ltl::formula::{LTLFormula, Proposition};

            // Encode: DistanceGT(ego, npc, 30.0) at time 0
            let formula = LTLFormula::Atom(Proposition::DistanceGT {
                actor1: "ego".to_string(),
                actor2: "npc".to_string(),
                distance: 30.0,
            });
            let encoder =
                encoder_with_formula(two_actor_same_lane_spec(), SolverBackend::new(), &formula);

            assert_eq!(encoder.check(), SatResult::Sat);

            let model = encoder.get_model().unwrap();
            let ego_val = extract_real(&model, encoder.get_s("ego", 0)).unwrap();
            let npc_val = extract_real(&model, encoder.get_s("npc", 0)).unwrap();

            // Verify |px_ego - px_npc| > 30
            let dist = (ego_val - npc_val).abs();
            assert!(dist > 30.0, "Distance {} should be > 30.0", dist);

            // The actors are 50 m apart, so a threshold of 60 m must not hold.
            let farther = Proposition::DistanceGT {
                actor1: "ego".to_string(),
                actor2: "npc".to_string(),
                distance: 60.0,
            };
            assert_eq!(
                check_atom(two_actor_same_lane_spec(), farther),
                SatResult::Unsat
            );
        });
    }

    /// `PedestrianTTCGT` lowers to a guarded implication,
    /// `ped_on_road ∧ approaching ⟹ ttc_safe`, and `ttc_safe` is the
    /// non-strict `distance >= ttc * ego_vx` (encoder.rs `encode_proposition`).
    /// The guard changes the *shape* of the negation relative to
    /// `DistanceGT`, which negates a plain
    /// comparison, but not the conclusion: `¬(A ⟹ B)` is `A ∧ ¬B`, and the
    /// antecedent `A` (`ped_on_road ∧ approaching`) is untouched by the
    /// strictness of `B` (`ttc_safe`) — so once `A` holds, whether the
    /// negation is satisfiable at the boundary reduces to exactly the same
    /// question: is `¬ttc_safe` `<=` (non-strict,
    /// satisfiable at the boundary) or `<` (strict, not)?
    ///
    /// `compute_validation_metrics` (encoder.rs, the `pedestrian_pair`
    /// branch) flags a TTC violation only at `ttc < min_ttc - METRIC_TOL`,
    /// i.e. it calls `ttc == min_ttc` safe. If `ttc_safe` were strict
    /// `>`, `Violate`'s negation `¬ttc_safe` would be the non-strict
    /// `distance <= ttc * ego_vx`, satisfiable at exactly `distance == ttc *
    /// ego_vx` — the point the validator calls safe. This test guards
    /// against that same defect shape for this proposition.
    ///
    /// Every quantity here is pinned by `ValueOrRange::Value`, so the
    /// antecedent (`ped_on_road`, `ego_behind`, `ego_moving_forward`) is true
    /// by construction and the boundary is exact, with no solver freedom to
    /// launder the result: ego at `px=0`, `vx=10`; pedestrian at `px=20`,
    /// lane 0 (so `py = 1.75`, inside the 3.5 m road); `min_ttc = 2.0`, so
    /// `distance (20) == ttc * ego_vx (2.0 * 10)` exactly.
    #[test]
    fn test_pedestrian_ttc_violate_mode_is_strict_at_the_boundary() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            use crate::ltl::formula::{LTLFormula, Proposition};

            let spec = pedestrian_boundary_spec(20.0);

            // Variables and initial conditions only: the UNSAT must come from the
            // boundary alone, not from a constraint of a later step.
            let mut encoder = Z3Encoder::new(spec);
            encoder.create_variables();
            encoder.encode_initial_conditions();

            // `Violate` asserts the negation of `PedestrianTTCGT`. A
            // non-strict `ttc_safe` would make that negation's `¬ttc_safe` half
            // `distance <= ttc * ego_vx`, satisfied by the pinned boundary
            // (`20 <= 2.0 * 10`) exactly.
            let formula = LTLFormula::Atom(Proposition::PedestrianTTCGT {
                ego: "ego".to_string(),
                pedestrian: "pedestrian".to_string(),
                ttc: 2.0,
            })
            .negate();
            encoder.encode_ltl(&formula);

            // The actual lowering makes `¬ttc_safe` `distance < ttc * ego_vx`, strict,
            // which the pinned boundary (`20 == 2.0 * 10`) cannot satisfy —
            // correctly UNSAT, rather than accepting the exact threshold as
            // a violation the validator would go on to call safe.
            assert_eq!(
                encoder.check(),
                SatResult::Unsat,
                "violate mode must not be satisfiable by the exact \
                 TTC boundary — that is the boundary the validator calls \
                 safe, not a breach"
            );
        });
    }

    #[test]
    fn test_proposition_relative_velocity_gt() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            use crate::ltl::formula::{LTLFormula, Proposition};

            // ego speed=20, npc speed=15, so |20-15|=5 > 3

            let formula = LTLFormula::Atom(Proposition::RelativeVelocityGT {
                actor1: "ego".to_string(),
                actor2: "npc".to_string(),
                velocity: 3.0,
            });
            let encoder =
                encoder_with_formula(two_actor_same_lane_spec(), SolverBackend::new(), &formula);

            assert_eq!(encoder.check(), SatResult::Sat);

            let model = encoder.get_model().unwrap();
            let ego_v = extract_real(&model, encoder.get_s_dot("ego", 0)).unwrap();
            let npc_v = extract_real(&model, encoder.get_s_dot("npc", 0)).unwrap();

            let rel_vel = (ego_v - npc_v).abs();
            assert!(
                rel_vel > 3.0,
                "Relative velocity {} should be > 3.0",
                rel_vel
            );

            // The speeds differ by 5 m/s, so a threshold of 7 m/s must not hold.
            let faster = Proposition::RelativeVelocityGT {
                actor1: "ego".to_string(),
                actor2: "npc".to_string(),
                velocity: 7.0,
            };
            assert_eq!(
                check_atom(two_actor_same_lane_spec(), faster),
                SatResult::Unsat
            );
        });
    }

    #[test]
    fn test_proposition_rectangular_distance_gt() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            use crate::ltl::formula::{LTLFormula, Proposition};

            let formula = LTLFormula::Atom(Proposition::RectangularDistanceGT {
                actor1: "ego".to_string(),
                actor2: "npc".to_string(),
                threshold_x: 30.0,
                threshold_y: 2.0,
            });
            let encoder =
                encoder_with_formula(two_actor_diff_lane_spec(), SolverBackend::new(), &formula);

            assert_eq!(encoder.check(), SatResult::Sat);

            let model = encoder.get_model().unwrap();
            let ex = extract_real(&model, encoder.get_s("ego", 0)).unwrap();
            let ey = extract_real(&model, encoder.get_d("ego", 0)).unwrap();
            let nx = extract_real(&model, encoder.get_s("npc", 0)).unwrap();
            let ny = extract_real(&model, encoder.get_d("npc", 0)).unwrap();

            let dx = (ex - nx).abs();
            let dy = (ey - ny).abs();
            assert!(
                dx > 30.0 || dy > 2.0,
                "Rectangular: |dx|={} should be > 30 OR |dy|={} should be > 2",
                dx,
                dy
            );

            // Both offsets stay under these larger thresholds, so the atom must not hold.
            let larger = Proposition::RectangularDistanceGT {
                actor1: "ego".to_string(),
                actor2: "npc".to_string(),
                threshold_x: 60.0,
                threshold_y: 5.0,
            };
            assert_eq!(
                check_atom(two_actor_diff_lane_spec(), larger),
                SatResult::Unsat
            );
        });
    }

    /// Checking `RectangularDistanceGT`'s negation is not
    /// vacuous for `Violate` — same boundary shape as `DistanceGT`
    /// and `PedestrianTTCGT` above. If the box's `dx`/`dy` comparisons were
    /// strict `>`/`<`, `.negate()` (De Morgan) would give the non-strict
    /// conjunction `dx <= tx AND dy <= ty`, satisfiable with `dx == tx`
    /// exactly — a point `compute_validation_metrics`'s
    /// `box_safe = dx > tx - METRIC_TOL || ...` calls safe.
    ///
    /// Both actors pinned to lane 0 (so `dy = 0`, comfortably inside `ty`)
    /// and `px` pinned by `ValueOrRange::Value` so `dx == threshold_x`
    /// exactly, with no solver freedom: `min_distance = 2.0` gives
    /// `threshold_x = 1.0` (`rules.pedestrian_box_divisors[0]`, default
    /// `DEFAULT_PEDESTRIAN_BOX_LONGITUDINAL_DIVISOR`), and
    /// `ego.px = 0.0`, `pedestrian.px = 1.0`.
    #[test]
    fn test_rectangular_distance_violate_mode_is_strict_at_the_boundary() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            use crate::ltl::formula::{LTLFormula, Proposition};

            let spec = pedestrian_boundary_spec(1.0);

            // Variables and initial conditions only: the UNSAT must come from the
            // boundary alone, not from a constraint of a later step.
            let mut encoder = Z3Encoder::new(spec);
            encoder.create_variables();
            encoder.encode_initial_conditions();

            // `Violate` asserts the negation of `RectangularDistanceGT`.
            // A non-strict lowering would make that negation
            // `dx <= 1.0 AND dy <= 1.333`, satisfied by the pinned boundary
            // (`dx == 1.0` exactly, `dy == 0`).
            let formula = LTLFormula::Atom(Proposition::RectangularDistanceGT {
                actor1: "ego".to_string(),
                actor2: "pedestrian".to_string(),
                threshold_x: 1.0,
                threshold_y: 2.0 / 1.5,
            })
            .negate();
            encoder.encode_ltl(&formula);

            // The actual lowering makes the negation `dx < 1.0 AND dy < 1.333`, strict,
            // which the pinned `dx == 1.0` cannot satisfy — correctly
            // UNSAT, rather than accepting the exact threshold as a
            // violation the validator would go on to call safe.
            assert_eq!(
                encoder.check(),
                SatResult::Unsat,
                "violate mode must not be satisfiable by the exact \
                 box boundary — that is the boundary the validator calls \
                 safe, not a breach"
            );
        });
    }

    // ===== Group 5: Edge cases =====

    #[test]
    fn test_ltl_next_at_horizon_boundary() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            use crate::ltl::formula::{LTLFormula, Proposition};

            // Create a very short scenario (2 time steps: horizon=2)
            let mut spec = two_actor_same_lane_spec();
            spec.duration = 1.0;
            spec.time_step = 0.5; // horizon = 2
                                  // The default road is `duration * 30` = 30 m, shorter than the start positions.
            if let Some(crate::dsl::types::RoadSpec::Straight(road)) = &mut spec.road {
                road.road_length = Some(300.0);
            }

            // Encode: X(X(X(InLane(ego, 1)))) with horizon = 2, so the
            // innermost X is taken at the horizon and has no next state.
            let inner = LTLFormula::Atom(Proposition::InLane {
                actor: "ego".to_string(),
                lane: LaneRef::Index(1),
            });
            let formula = LTLFormula::Next(Box::new(LTLFormula::Next(Box::new(LTLFormula::Next(
                Box::new(inner),
            )))));
            let encoder = encoder_with_formula(spec, SolverBackend::new(), &formula);

            // If `X` past the bound lowered to the literal
            // `false`, then because `Always` expands over `time..=horizon`
            // *inclusive*, every `G(X phi)` would be unsatisfiable no matter what
            // `phi` said — see `test_always_next_is_satisfiable` below.
            // Bounded model checking knows nothing about states after the
            // bound, so the honest reading is "not refuted by this trace".
            assert_eq!(
                encoder.check(),
                SatResult::Sat,
                "X past the horizon must not refute the formula by itself"
            );
        });
    }

    /// `G(X phi)` must be satisfiable.
    ///
    /// `Always` expands over
    /// `time..=horizon` inclusive, so its last conjunct is `X` evaluated *at*
    /// the horizon. If `X` past the bound lowered to `false`, that conjunct
    /// would be the literal `false` and every `G(X phi)` in the language would be
    /// unsatisfiable regardless of `phi`.
    #[test]
    fn test_always_next_is_satisfiable() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            use crate::ltl::formula::{LTLFormula, Proposition};

            let mut spec = two_actor_same_lane_spec();
            spec.duration = 1.0;
            spec.time_step = 0.5; // horizon = 2
                                  // The default road is `duration * 30` = 30 m, shorter than the start positions.
            if let Some(crate::dsl::types::RoadSpec::Straight(road)) = &mut spec.road {
                road.road_length = Some(300.0);
            }

            let ego_lane = spec.ego().unwrap().lane;
            let formula = LTLFormula::Atom(Proposition::InLane {
                actor: "ego".to_string(),
                lane: LaneRef::Index(ego_lane),
            })
            .next()
            .always();
            let encoder = encoder_with_formula(spec, SolverBackend::new(), &formula);

            assert_eq!(
                encoder.check(),
                SatResult::Sat,
                "G(X phi) must be satisfiable for every phi"
            );
        });
    }

    // ------------------------------------------------------------------------
    //
    // The durable check for the boundary-strictness defect shape: an encoder
    // comparison lowered strictly where `compute_validation_metrics` tests it
    // non-strictly, so `Violate` mode can satisfy its negation exactly on the
    // boundary (`distance == threshold`) and the validator — testing `>=` —
    // reports no violation. Every `Measured` proposition (per
    // `strictness_coverage`) gets one boundary setup below: pin every free
    // variable the proposition reads to an exact value that puts the raw
    // quantity (a distance, a TTC, a relative speed) exactly at its
    // threshold, then assert the formula `Violate` would actually use — the
    // *unsafe* one, `atom.negate()` for `AtomPolarity::Positive` propositions
    // and the bare atom for `AtomPolarity::Negated` ones (`RelativeVelocityGT`,
    // see `scenarios::mod::AtomPolarity`) — and require it UNSAT. If it is
    // satisfiable, the encoder let `Violate` land exactly where the validator
    // calls the state safe.
    //
    // `test_strictness_coverage_is_exhaustive_and_documented` is the other
    // half: it pins down, per variant, whether this test below applies at
    // all — so a 14th `Proposition` variant either gets a `Measured` boundary
    // case here or is explicitly filed as `Unmeasured`/`NotApplicable`,
    // never silently skipped.

    /// Pin every per-actor Z3 variable this file's boundary tests read to an
    /// exact concrete value at `time`. Deliberately does not call
    /// `encode_initial_conditions`/`encode_kinematics`: the boundary tests
    /// want *only* the values below constrained, nothing else, so a
    /// proposition that (incorrectly) read a variable this helper did not
    /// pin would leave it free rather than silently inheriting some other
    /// encoder's defaults.
    #[allow(clippy::too_many_arguments)]
    fn pin_actor(
        encoder: &mut Z3Encoder,
        actor: &str,
        time: usize,
        lane: i64,
        px: f64,
        py: f64,
        vx: f64,
    ) {
        let lane_eq = encoder.get_lane_var(actor, time).eq(&Int::from_i64(lane));
        let px_eq = encoder.get_s(actor, time).eq(&real_from_f64(px));
        let py_eq = encoder.get_d(actor, time).eq(&real_from_f64(py));
        let vx_eq = encoder.get_s_dot(actor, time).eq(&real_from_f64(vx));
        encoder.assert_constraint(&lane_eq);
        encoder.assert_constraint(&px_eq);
        encoder.assert_constraint(&py_eq);
        encoder.assert_constraint(&vx_eq);
    }

    /// The `Violate`-mode formula for a `Measured` proposition: the atom's
    /// negation for `AtomPolarity::Positive`, the bare atom for
    /// `AtomPolarity::Negated`. Mirrors the `breach` closure in
    /// `scenarios::mod::push_constraint` exactly (minus the disjunction and
    /// the `.eventually()`, irrelevant to a single-step ground check).
    fn violate_formula(atom: z3::ast::Bool, negated_polarity: bool) -> z3::ast::Bool {
        if negated_polarity {
            atom
        } else {
            atom.not()
        }
    }

    #[test]
    fn test_measured_propositions_agree_with_validator_at_the_boundary() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            type Pin = (&'static str, i64, f64, f64, f64); // actor, lane, px, py, vx

            // (name, proposition, negated_polarity, pins, measure)
            //
            // `measure` is the `f64` form of the measure (`solver::measures`) that the
            // validator reads for this proposition, and the threshold of the proposition. At
            // the pins the Z3 form is exactly at the boundary, so the `f64` form must give the
            // threshold. `None`: the validator reads the proposition with no measure of
            // `solver::measures`.
            struct Case {
                name: &'static str,
                prop: Proposition,
                negated_polarity: bool,
                pins: Vec<Pin>,
                measure: Option<(fn(&[Pin]) -> Option<f64>, f64)>,
            }
            fn gap(p: &[Pin]) -> Option<f64> {
                Some(measures::gap_f64(p[0].2, p[1].2))
            }
            fn ttc(p: &[Pin]) -> Option<f64> {
                measures::ttc_f64(p[0].2, p[0].4, p[1].2, p[1].4)
            }
            fn relative_speed(p: &[Pin]) -> Option<f64> {
                Some(measures::relative_speed_f64(p[0].4, p[1].4))
            }
            fn speed(p: &[Pin]) -> Option<f64> {
                Some(measures::speed_f64(p[0].4))
            }

            let cases = vec![
                // DistanceGT (min_distance, Positive). Same lane, |px1-px2|
                // exactly at the threshold.
                Case {
                    name: "DistanceGT",
                    prop: Proposition::DistanceGT {
                        actor1: "ego".to_string(),
                        actor2: "npc".to_string(),
                        distance: 5.0,
                    },
                    negated_polarity: false,
                    pins: vec![("ego", 0, 105.0, 0.0, 0.0), ("npc", 0, 100.0, 0.0, 0.0)],
                    measure: Some((gap, 5.0)),
                },
                // DistanceGT with actor1 behind: the other branch of `|s1 - s2|`.
                Case {
                    name: "DistanceGT, actor1 behind",
                    prop: Proposition::DistanceGT {
                        actor1: "ego".to_string(),
                        actor2: "npc".to_string(),
                        distance: 5.0,
                    },
                    negated_polarity: false,
                    pins: vec![("ego", 0, 100.0, 0.0, 0.0), ("npc", 0, 105.0, 0.0, 0.0)],
                    measure: Some((gap, 5.0)),
                },
                // Ttcgt (min_ttc, Positive). Same lane, ego ahead by 9 m,
                // npc closing at 3 m/s: TTC = 9/3 = 3.0 s exactly.
                Case {
                    name: "Ttcgt",
                    prop: Proposition::Ttcgt {
                        actor1: "ego".to_string(),
                        actor2: "npc".to_string(),
                        ttc: 3.0,
                    },
                    negated_polarity: false,
                    pins: vec![("ego", 0, 109.0, 0.0, 10.0), ("npc", 0, 100.0, 0.0, 13.0)],
                    measure: Some((ttc, 3.0)),
                },
                // Ttcgt with actor1 behind and closing: the second case of the atom, and
                // the other branch of the closing speed. TTC = 9/3 = 3.0 s exactly.
                Case {
                    name: "Ttcgt, actor1 behind",
                    prop: Proposition::Ttcgt {
                        actor1: "ego".to_string(),
                        actor2: "npc".to_string(),
                        ttc: 3.0,
                    },
                    negated_polarity: false,
                    pins: vec![("ego", 0, 100.0, 0.0, 13.0), ("npc", 0, 109.0, 0.0, 10.0)],
                    measure: Some((ttc, 3.0)),
                },
                // RelativeVelocityGT (max_relative_velocity, Negated — the
                // atom names the unsafe condition). |vx1-vx2| exactly at the
                // threshold.
                Case {
                    name: "RelativeVelocityGT",
                    prop: Proposition::RelativeVelocityGT {
                        actor1: "ego".to_string(),
                        actor2: "npc".to_string(),
                        velocity: 5.0,
                    },
                    negated_polarity: true,
                    pins: vec![("ego", 0, 0.0, 0.0, 15.0), ("npc", 0, 0.0, 0.0, 10.0)],
                    measure: Some((relative_speed, 5.0)),
                },
                // RelativeVelocityGT with actor1 slower: the other branch of the absolute
                // value.
                Case {
                    name: "RelativeVelocityGT, actor1 slower",
                    prop: Proposition::RelativeVelocityGT {
                        actor1: "ego".to_string(),
                        actor2: "npc".to_string(),
                        velocity: 5.0,
                    },
                    negated_polarity: true,
                    pins: vec![("ego", 0, 0.0, 0.0, 10.0), ("npc", 0, 0.0, 0.0, 15.0)],
                    measure: Some((relative_speed, 5.0)),
                },
                // RectangularDistanceGT (pedestrian box, Positive). dx
                // exactly at threshold_x, dy well inside threshold_y.
                Case {
                    name: "RectangularDistanceGT",
                    prop: Proposition::RectangularDistanceGT {
                        actor1: "ego".to_string(),
                        actor2: "npc".to_string(),
                        threshold_x: 1.0,
                        threshold_y: 1.5,
                    },
                    negated_polarity: false,
                    pins: vec![("ego", 0, 1.0, 0.0, 0.0), ("npc", 0, 0.0, 0.0, 0.0)],
                    measure: None,
                },
                // PedestrianTTCGT (min_ttc, pedestrian pair, Positive). Ego
                // (misused here as the vehicle role) 10 m behind the
                // pedestrian, closing at 5 m/s: TTC = 10/5 = 2.0 s exactly.
                // Pedestrian on the road (0 <= py <= road_width = 7.0).
                Case {
                    name: "PedestrianTTCGT",
                    prop: Proposition::PedestrianTTCGT {
                        ego: "ego".to_string(),
                        pedestrian: "npc".to_string(),
                        ttc: 2.0,
                    },
                    negated_polarity: false,
                    pins: vec![("ego", 0, 90.0, 0.0, 5.0), ("npc", 0, 100.0, 3.5, 0.0)],
                    measure: None,
                },
                // VelocityGT (min_velocity, Positive). |vx| exactly at the
                // threshold.
                Case {
                    name: "VelocityGT",
                    prop: Proposition::VelocityGT {
                        actor: "ego".to_string(),
                        velocity: 10.0,
                    },
                    negated_polarity: false,
                    pins: vec![("ego", 0, 0.0, 0.0, 10.0)],
                    measure: Some((speed, 10.0)),
                },
                // VelocityGT with a negative speed: the other branch of `|s_dot|`.
                Case {
                    name: "VelocityGT, negative speed",
                    prop: Proposition::VelocityGT {
                        actor: "ego".to_string(),
                        velocity: 10.0,
                    },
                    negated_polarity: false,
                    pins: vec![("ego", 0, 0.0, 0.0, -10.0)],
                    measure: Some((speed, 10.0)),
                },
                // VelocityLT (max_velocity, Positive). |vx| exactly at the
                // threshold.
                Case {
                    name: "VelocityLT",
                    prop: Proposition::VelocityLT {
                        actor: "ego".to_string(),
                        velocity: 10.0,
                    },
                    negated_polarity: false,
                    pins: vec![("ego", 0, 0.0, 0.0, 10.0)],
                    measure: Some((speed, 10.0)),
                },
            ];

            for case in cases {
                assert_eq!(
                    strictness_coverage(&case.prop),
                    StrictnessCoverage::Measured,
                    "{}: test case is for a proposition `strictness_coverage` does not call \
                     Measured — fix the classification or the test case",
                    case.name
                );

                if let Some((measure, threshold)) = case.measure {
                    let value = measure(&case.pins);
                    assert!(
                        value.is_some_and(|v| (v - threshold).abs() <= METRIC_TOL),
                        "{}: the f64 form of the measure gives {value:?} at the pins, where \
                         the Z3 form is at the threshold {threshold}",
                        case.name
                    );
                }

                let spec = two_actor_same_lane_spec();
                // Variables only, each pinned by `pin_actor`: see its doc comment.
                let mut encoder = Z3Encoder::new(spec);
                encoder.create_variables();

                for (actor, lane, px, py, vx) in &case.pins {
                    pin_actor(&mut encoder, actor, 0, *lane, *px, *py, *vx);
                }

                let atom = encode_proposition(&encoder, &encoder.spec, &case.prop, 0);
                let violate = violate_formula(atom, case.negated_polarity);
                encoder.assert_constraint(&violate);

                assert_eq!(
                    encoder.check(),
                    SatResult::Unsat,
                    "{}: Violate settled exactly on the boundary the validator calls safe \
                     (SAT when it must be UNSAT) — the encoder's comparison is strict where \
                     compute_validation_metrics tests it non-strictly",
                    case.name
                );
            }
        });
    }

    /// The Z3 guard of the pedestrian TTC must hold only where the validator measures a
    /// pedestrian TTC. The validator (`pedestrian_step_metrics`, `src/scenario/metrics.rs`)
    /// gives a TTC only for `vx > 0.01 m/s` (`TTC_CLOSING_SPEED_EPSILON`). The ego is 10 m
    /// behind a pedestrian on the road. At 0.005 m/s the validator gives no TTC. At 0.02 m/s
    /// it gives 10 / 0.02 = 500 s. The expected values are these two validator outcomes,
    /// written out here: `metrics` is a private module, so the test cannot call the validator.
    #[test]
    fn test_pedestrian_ttc_guard_agrees_with_validator_at_the_speed_floor() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            // (ego vx, the validator measures a pedestrian TTC)
            for (ego_vx, validator_measures_ttc) in [(0.005, false), (0.02, true)] {
                let mut encoder = Z3Encoder::new(two_actor_same_lane_spec());
                encoder.create_variables();
                pin_actor(&mut encoder, "ego", 0, 0, 90.0, 0.0, ego_vx);
                pin_actor(&mut encoder, "npc", 0, 0, 100.0, 3.5, 0.0);
                let guard = encode_proposition(
                    &encoder,
                    &encoder.spec,
                    &Proposition::PedestrianTTCGuard {
                        ego: "ego".to_string(),
                        pedestrian: "npc".to_string(),
                    },
                    0,
                );
                encoder.assert_constraint(&guard);
                assert_eq!(
                    encoder.check() == SatResult::Sat,
                    validator_measures_ttc,
                    "ego at {ego_vx} m/s: the guard holds exactly where the validator \
                     measures a pedestrian TTC"
                );
            }
        });
    }

    /// Every `Proposition` variant must be classified — this is the
    /// compiler-enforced half of the invariant. If this test compiles, the
    /// `match` in `strictness_coverage` has no wildcard arm covering it, so a
    /// 14th variant added without a corresponding line here is a build
    /// failure, not a silent gap. The assertions pin down *today's*
    /// classification so a change to it is a deliberate, reviewed edit.
    #[test]
    fn test_strictness_coverage_is_exhaustive_and_documented() {
        use StrictnessCoverage::{Measured, NotApplicable, Unmeasured};

        let s = |s: &str| s.to_string();
        let cases: Vec<(Proposition, StrictnessCoverage)> = vec![
            (
                Proposition::InLane {
                    actor: s("a"),
                    lane: LaneRef::Index(0),
                },
                NotApplicable,
            ),
            (
                Proposition::Ahead {
                    actor1: s("a"),
                    actor2: s("b"),
                },
                NotApplicable,
            ),
            (
                Proposition::DistanceGT {
                    actor1: s("a"),
                    actor2: s("b"),
                    distance: 1.0,
                },
                Measured,
            ),
            (
                Proposition::Ttcgt {
                    actor1: s("a"),
                    actor2: s("b"),
                    ttc: 1.0,
                },
                Measured,
            ),
            (Proposition::CrossingRoad { actor: s("a") }, Unmeasured),
            (
                Proposition::PedestrianTTCGuard {
                    ego: s("a"),
                    pedestrian: s("b"),
                },
                NotApplicable,
            ),
            (
                Proposition::RectangularDistanceGT {
                    actor1: s("a"),
                    actor2: s("b"),
                    threshold_x: 1.0,
                    threshold_y: 1.0,
                },
                Measured,
            ),
            (
                Proposition::PedestrianTTCGT {
                    ego: s("a"),
                    pedestrian: s("b"),
                    ttc: 1.0,
                },
                Measured,
            ),
            (
                Proposition::VelocityGT {
                    actor: s("a"),
                    velocity: 1.0,
                },
                Measured,
            ),
            (
                Proposition::VelocityLT {
                    actor: s("a"),
                    velocity: 1.0,
                },
                Measured,
            ),
            (
                Proposition::Approaching {
                    follower: s("a"),
                    leader: s("b"),
                },
                NotApplicable,
            ),
            (
                Proposition::RelativeVelocityGT {
                    actor1: s("a"),
                    actor2: s("b"),
                    velocity: 1.0,
                },
                Measured,
            ),
        ];

        for (prop, expected) in &cases {
            assert_eq!(
                strictness_coverage(prop),
                *expected,
                "{prop:?} classified as {:?}, expected {:?}",
                strictness_coverage(prop),
                expected
            );
        }

        let measured_count = cases.iter().filter(|(_, c)| *c == Measured).count();
        assert_eq!(
            measured_count, 7,
            "expected exactly 7 Measured propositions today (DistanceGT, Ttcgt, \
             RelativeVelocityGT, RectangularDistanceGT, \
             PedestrianTTCGT, VelocityGT, VelocityLT); if this \
             assertion fails because that number changed, update it deliberately, \
             not by deleting the assertion"
        );
    }
}
