//! The measures of a pair or of one actor: gap, closing speed, TTC, PET and speed.
//!
//! Each measure has one definition here. A measure has up to three forms:
//!
//! | Measure | Z3 atom, with its guard (`src/ltl/encode.rs`) | Optimizer form (`src/solver/objectives.rs`) | `f64` form (validator, GIF overlay) |
//! |---|---|---|---|
//! | Gap | [`gap_at_least`] (`DistanceGT`) | [`same_lane_gap`], [`GAP_SENTINEL`] | [`gap_f64`] |
//! | Relative speed | [`relative_speed_above`] (`RelativeVelocityGT`) | [`relative_speed`] | [`relative_speed_f64`] |
//! | Closing speed | [`encode_approaching`] (`Approaching`) | [`DirectedConflict::closing`], [`same_lane_closing_speed`] | [`closing_speed_f64`] |
//! | TTC | [`encode_ttc_constraint`] (`Ttcgt`) | [`directed_conflict`] | [`ttc_f64`] |
//! | PET | none: no atom reads a PET (`crossing_conflict` and `merge_conflict` write it with `InLane` and `X`) | [`pet_steps`] | [`pet_steps_f64`] |
//! | Speed | [`speed_at_least`] (`VelocityGT`), [`speed_at_most`] (`VelocityLT`) | none: no objective reads a speed | [`speed_f64`] |
//!
//! The validator reads the `f64` forms through
//! `crate::scenario::metrics::pair_step_metrics` and `compute_validation_metrics`.
//!
//! Each Z3 form except `same_lane_closing_speed` gives the same Z3 term as the code it
//! replaced, built in the same order.
//! Do not change a formula or the strictness of a comparison here without the equal-output
//! check: the two sides must agree at the boundary
//! (`test_measured_propositions_agree_with_validator_at_the_boundary`).

use z3::ast::{Bool, Real};

use crate::road::{Interval, PairRelation};
use crate::solver::encoder::TTC_CLOSING_SPEED_EPSILON;
use crate::solver::encoder::{pair_frame, same_lane_guard, EncoderAccessor};
use crate::solver::encoder_utils::{rational_from_f64, real_from_f64};

// ---------------------------------------------------------------------------
// Frame
// ---------------------------------------------------------------------------

/// The values `(s, s_dot, d)` of one actor on its path.
pub(crate) type PathValues = (f64, f64, f64);

/// The `f64` form of the map of [`PairFrame`](crate::solver::encoder::PairFrame): the values
/// `a` and `b` of two actors on one frame, for the relation of the path of `a` to the path of
/// `b`. `Parallel` and `Merge` add the offset to `s` of `a`. `Opposing { length }` maps `b` to
/// `(length - s, -s_dot, -d)`. `Crossing` and `None` change nothing, because they have no
/// shared frame.
pub(crate) fn on_one_frame_f64(
    relation: &PairRelation,
    a: PathValues,
    b: PathValues,
) -> (PathValues, PathValues) {
    let (s_a, s_dot_a, d_a) = a;
    let (s_b, s_dot_b, d_b) = b;
    match relation {
        PairRelation::Parallel { offset } => ((s_a + offset, s_dot_a, d_a), b),
        PairRelation::Merge { point_a, point_b } => ((s_a + (point_b - point_a), s_dot_a, d_a), b),
        PairRelation::Opposing { length } => (a, (length - s_b, -s_dot_b, -d_b)),
        PairRelation::Split { .. } | PairRelation::Crossing { .. } | PairRelation::None => (a, b),
    }
}

// ---------------------------------------------------------------------------
// Gap
// ---------------------------------------------------------------------------

/// The gap that the optimizer gives a pair that is not in the same lane, in metres.
///
/// [`same_lane_gap`] gives this value when the same-lane guard is false. It is larger than
/// each gap on a road, so `MinimizeDistance` never selects it while a same-lane pair exists.
pub(crate) const GAP_SENTINEL: f64 = 9999.0;

/// The `DistanceGT` atom: `same_lane ⟹ |s1 - s2| >= distance`, with `s1` and `s2` on one
/// frame ([`PairFrame::s`](crate::solver::encoder::PairFrame::s)).
///
/// A bare `|s1 - s2| > d` with no lane
/// guard would force two vehicles in physically different lanes
/// to keep `min_distance` apart longitudinally — over-constraining
/// every multi-lane spec, and disagreeing with
/// `compute_validation_metrics`, which gates the metric
/// on the actors sharing a lane. The guarded form is the one the
/// docs describe and the one the validator checks; it also matches
/// what `encode_distance_constraint` in both
/// coordinate encoders implements.
///
/// The guard matters just as much in `Violate` mode: the negation
/// `¬(same_lane ⟹ safe)` is `same_lane ∧ ¬safe`, i.e. "get close
/// *in the same lane*", which is the adversarial event the feature
/// is for. The unguarded negation was satisfiable by two cars
/// passing in adjacent lanes.
pub(crate) fn gap_at_least(
    accessor: &dyn EncoderAccessor,
    actor1: &str,
    actor2: &str,
    distance: f64,
    time: usize,
) -> Bool {
    let frame = pair_frame(accessor, actor1, actor2, time);
    let (s1, s2) = &frame.s(accessor.get_s(actor1, time), accessor.get_s(actor2, time));
    let dist_val = real_from_f64(distance);

    // |s1 - s2| >= d, as (s1 - s2 >= d) OR (s2 - s1 >= d).
    //
    // The comparison is deliberately non-strict.
    // `compute_validation_metrics`
    // reports a breach when `distance < min_distance`, so "safe"
    // for the validator is `distance >= min_distance`. Asserting the
    // strict `>` here instead would make `Violate` mode assert the negation
    // of that: `!(d > 5)` is `d <= 5`,
    // which is satisfied by `d == 5` exactly — a solution the
    // validator would then report as *satisfying* the constraint the
    // spec asked to have violated.
    // `test_violate_mode_negates_constraint` measures exactly
    // 5.0000 against a threshold of 5.00, which only passes because
    // its assertion is `<=`.
    //
    // With `>=` here the two agree: enforce asserts what the
    // validator calls safe, and violate asserts its exact
    // negation, `distance < min_distance`, strictly.
    let diff_pos = s1 - s2;
    let diff_neg = s2 - s1;

    let pos_case = diff_pos.ge(&dist_val);
    let neg_case = diff_neg.ge(&dist_val);
    let distance_safe = Bool::or(&[&pos_case, &neg_case]);

    let same_lane = same_lane_guard(accessor, &frame, actor1, actor2, time);

    same_lane.implies(&distance_safe)
}

/// The optimizer form of the gap: `|s_a - s_b|` when the pair is in the same lane,
/// `sentinel` (the Z3 value of [`GAP_SENTINEL`]) when it is not.
///
/// "Same lane" is [`same_lane_guard`] — the same predicate `compute_validation_metrics`
/// uses to decide which gaps enter the reported `min_distance`. Using `lane_a == lane_b`
/// alone here would score a narrower set of states than the tool reports on.
pub(crate) fn same_lane_gap(
    accessor: &dyn EncoderAccessor,
    a: &str,
    b: &str,
    time: usize,
    sentinel: &Real,
) -> Real {
    let frame = pair_frame(accessor, a, b, time);
    let (s_a, s_b) = &frame.s(accessor.get_s(a, time), accessor.get_s(b, time));

    let same_lane = same_lane_guard(accessor, &frame, a, b, time);
    let abs_dist = s_a.gt(s_b).ite(&(s_a - s_b), &(s_b - s_a));
    same_lane.ite(&abs_dist, sentinel)
}

/// The `f64` form of the gap: `|s_a - s_b|`. The caller applies the same-lane test.
pub(crate) fn gap_f64(s_a: f64, s_b: f64) -> f64 {
    (s_a - s_b).abs()
}

// ---------------------------------------------------------------------------
// Relative speed and closing speed
// ---------------------------------------------------------------------------

/// The `RelativeVelocityGT` atom: `|s_dot1 - s_dot2| > velocity`. It has no lane guard.
/// With no shared frame the atom is `false`.
pub(crate) fn relative_speed_above(
    accessor: &dyn EncoderAccessor,
    actor1: &str,
    actor2: &str,
    velocity: f64,
    time: usize,
) -> Bool {
    let frame = pair_frame(accessor, actor1, actor2, time);
    let (s_dot1, s_dot2) = &frame.s_dot(
        accessor.get_s_dot(actor1, time),
        accessor.get_s_dot(actor2, time),
    );
    let vel_val = real_from_f64(velocity);

    // |s_dot1 - s_dot2| > v is equivalent to: (s_dot1 - s_dot2 > v) OR (s_dot2 - s_dot1 > v)
    let diff_pos = s_dot1 - s_dot2;
    let diff_neg = s_dot2 - s_dot1;

    let pos_case = diff_pos.gt(&vel_val);
    let neg_case = diff_neg.gt(&vel_val);

    frame.and(Bool::or(&[&pos_case, &neg_case]))
}

/// The optimizer form of the relative speed: `|s_dot_a - s_dot_b|`, with the two speeds on
/// one frame ([`PairFrame::s_dot`](crate::solver::encoder::PairFrame::s_dot)). Linear (LRA),
/// with no division.
pub(crate) fn relative_speed(
    accessor: &dyn EncoderAccessor,
    a: &str,
    b: &str,
    time: usize,
) -> Real {
    let frame = pair_frame(accessor, a, b, time);
    let (s_dot_a, s_dot_b) = &frame.s_dot(accessor.get_s_dot(a, time), accessor.get_s_dot(b, time));
    let v_rel = s_dot_a - s_dot_b;
    let zero = Real::from_rational(0, 1);
    v_rel.gt(&zero).ite(&v_rel, &(-&v_rel))
}

/// The closing speed of the pair when the two actors are in the same lane and one gains on
/// the other, 0 when not. The `MaximizeSeverity` objective maximizes it.
///
/// The guard is the guard of [`directed_conflict`] in the two orders of the pair: "same
/// lane" ([`same_lane_guard`]) and [`encode_approaching`]. Under `Approaching(f, l)`, the
/// closing speed `s_dot_f - s_dot_l` is more than [`TTC_CLOSING_SPEED_EPSILON`]. Thus it is
/// equal to the relative speed `|s_dot_a - s_dot_b|` ([`relative_speed`]). A pair that moves
/// apart gets 0. The objective thus scores the steps at which the validator measures a TTC
/// ([`ttc_f64`]), and no other step.
pub(crate) fn same_lane_closing_speed(
    accessor: &dyn EncoderAccessor,
    a: &str,
    b: &str,
    time: usize,
) -> Real {
    let a_closes = directed_conflict(accessor, a, b, time).guard;
    let b_closes = directed_conflict(accessor, b, a, time).guard;
    let zero = Real::from_rational(0, 1);
    Bool::or(&[&a_closes, &b_closes]).ite(&relative_speed(accessor, a, b, time), &zero)
}

/// The `f64` form of the relative speed: `|s_dot_a - s_dot_b|`.
pub(crate) fn relative_speed_f64(s_dot_a: f64, s_dot_b: f64) -> f64 {
    (s_dot_a - s_dot_b).abs()
}

/// The lane-free half of a directed conflict: `follower` is strictly behind `leader`
/// and gaining on it.
///
/// Two inequalities between existing variables and nothing else — in particular **no
/// `same_lane` disjunction**, which is what makes it cheap enough to assert 101 times.
/// The lane test belongs in the *antecedent* of whatever implication uses this: a
/// disjunction in a consequent Z3 must satisfy is a choice it searches over, one per
/// step, while the same disjunction as a hypothesis is propagation.
/// Measured on `cut_in_left`'s five scenarios against a 15.0 s pre-fix baseline: with
/// `same_lane` in the consequent, 103 s; with the lane match hoisted into the
/// antecedent, 14.1 s.
///
/// Both comparisons are strict, matching [`closing_speed_f64`] (`s_a > s_b`) and
/// [`ttc_f64`] (`closing > epsilon`) exactly. A non-strict `>=` on the
/// closing floor would let Z3 answer *on* it, which the validator then declines to
/// measure — the same enforce-one-thing/report-another boundary mismatch that
/// `DistanceGT` and `METRIC_TOL` document elsewhere.
pub(crate) fn encode_approaching(
    accessor: &dyn EncoderAccessor,
    follower: &str,
    leader: &str,
    time: usize,
) -> Bool {
    let frame = pair_frame(accessor, follower, leader, time);
    let (s_follow, s_lead) = frame.s(accessor.get_s(follower, time), accessor.get_s(leader, time));
    let (s_dot_follow, s_dot_lead) = frame.s_dot(
        accessor.get_s_dot(follower, time),
        accessor.get_s_dot(leader, time),
    );
    let closing = s_dot_follow - s_dot_lead;

    frame.and(Bool::and(&[
        &s_lead.gt(&s_follow),
        &closing.gt(real_from_f64(TTC_CLOSING_SPEED_EPSILON)),
    ]))
}

/// The `f64` form of the closing speed: the speed of the rear actor minus the speed of the
/// front actor. `None` if the two actors are at the same `s`.
pub(crate) fn closing_speed_f64(s_a: f64, s_dot_a: f64, s_b: f64, s_dot_b: f64) -> Option<f64> {
    if s_a > s_b {
        Some(s_dot_b - s_dot_a)
    } else if s_b > s_a {
        Some(s_dot_a - s_dot_b)
    } else {
        None
    }
}

// ---------------------------------------------------------------------------
// TTC
// ---------------------------------------------------------------------------

/// The `Ttcgt` atom: in each direction of the pair, `same_lane ∧ approaching ⟹
/// gap >= min_ttc · closing`.
pub(crate) fn encode_ttc_constraint(
    accessor: &dyn EncoderAccessor,
    actor1: &str,
    actor2: &str,
    min_ttc: f64,
    time: usize,
) -> Bool {
    let frame = pair_frame(accessor, actor1, actor2, time);
    let (s1, s2) = &frame.s(accessor.get_s(actor1, time), accessor.get_s(actor2, time));
    let (s_dot1, s_dot2) = &frame.s_dot(
        accessor.get_s_dot(actor1, time),
        accessor.get_s_dot(actor2, time),
    );

    let min_ttc_val = real_from_f64(min_ttc);
    // 0.01 m/s, to avoid division by zero. `real_from_f64(0.01)` is
    // `Real::from_rational(1, 100)`, the literal this line used before.
    let epsilon = real_from_f64(TTC_CLOSING_SPEED_EPSILON);

    // "Same lane" condition for TTC — one predicate, shared with the
    // `DistanceGT` lowering and with `compute_validation_metrics`:
    // `lane1 == lane2 OR |d1 - d2| < lane_width`.
    //
    // The predicate does not special-case direction: it does not use
    // y-proximity for opposite-direction pairs and a bare discrete lane
    // match for same-direction pairs. Such a split would only be safe if
    // `lane` were trustworthy for both, but `lane` is derived from `d`, so
    // the disjunct means something precise for every pair: either the two
    // occupy the same lane strip, or one of them is mid-manoeuvre and they
    // are laterally within a lane width of each other. Both are conflicts.
    //
    // A discrete-lane-only same-direction case would leave the validator
    // stricter than the encoder: with the widened validator predicate,
    // the old `overtake_left` type reported `TTC 0.28 s < 2.00 s` at t=7.5 on a spec that
    // declares min_ttc *enforce* — a violation the encoder must assert
    // against even while the merge happens with the discrete lanes still
    // differing.
    let same_lane = same_lane_guard(accessor, &frame, actor1, actor2, time);

    // Determine who is ahead and who is behind
    // If s1 > s2, then actor1 is ahead (lead), actor2 is behind (follow)
    // If s2 > s1, then actor2 is ahead (lead), actor1 is behind (follow)

    // Case 1: actor1 ahead, actor2 behind, actor2 faster
    // TTC = (s1 - s2) / (s_dot2 - s_dot1)
    let actor1_ahead = s1.gt(s2);
    let actor2_faster = s_dot2.gt(s_dot1);
    let rel_vel_1 = s_dot2 - s_dot1;
    let distance_1 = s1 - s2;
    let collision_possible_1 = Bool::and(&[&actor1_ahead, &actor2_faster, &rel_vel_1.gt(&epsilon)]);
    // TTC >= min_ttc means: distance / rel_vel >= min_ttc, i.e.
    // distance >= min_ttc * rel_vel (rel_vel > 0 on this branch).
    //
    // Non-strict for the same reason as `DistanceGT` ([`gap_at_least`]):
    // `compute_validation_metrics` calls `ttc < min_ttc` a violation, so
    // safe is `ttc >= min_ttc`, and `Violate` mode — the negation of what
    // the encoder asserts — then means `ttc < min_ttc` strictly rather
    // than the boundary-satisfying `ttc <= min_ttc`. A strict form would
    // wrongly reject `cut_in_left_adversarial_all`, which reports
    // `min_ttc = 3.0` against a threshold of exactly 3.0.
    let ttc_safe_1 = distance_1.ge(&(&min_ttc_val * &rel_vel_1));

    // Case 2: actor2 ahead, actor1 behind, actor1 faster
    // TTC = (s2 - s1) / (s_dot1 - s_dot2)
    let actor2_ahead = s2.gt(s1);
    let actor1_faster = s_dot1.gt(s_dot2);
    let rel_vel_2 = s_dot1 - s_dot2;
    let distance_2 = s2 - s1;
    let collision_possible_2 = Bool::and(&[&actor2_ahead, &actor1_faster, &rel_vel_2.gt(&epsilon)]);
    let ttc_safe_2 = distance_2.ge(&(&min_ttc_val * &rel_vel_2));

    // Overall constraint:
    // If same_lane AND collision_possible_1, then ttc_safe_1
    // If same_lane AND collision_possible_2, then ttc_safe_2
    // Otherwise, true (no collision risk)

    let case1 = Bool::and(&[&same_lane, &collision_possible_1]).implies(&ttc_safe_1);
    let case2 = Bool::and(&[&same_lane, &collision_possible_2]).implies(&ttc_safe_2);

    Bool::and(&[&case1, &case2])
}

/// One directed conflict: actor `follow` is behind actor `lead`, in the same lane, and
/// gaining on it.
///
/// `gap` and `closing` are only meaningful under `guard`; outside it the pair contributes
/// no TTC at all, exactly as in [`ttc_f64`].
pub(crate) struct DirectedConflict {
    /// `same_lane ∧ s_lead > s_follow ∧ (s_dot_follow - s_dot_lead) > ε`
    pub(crate) guard: Bool,
    /// `s_lead - s_follow` — positive under `guard`
    pub(crate) gap: Real,
    /// `s_dot_follow - s_dot_lead` — larger than `ε` under `guard`
    pub(crate) closing: Real,
}

/// The single directed conflict `follower` → `leader` at step `time`: the optimizer form
/// of the TTC.
///
/// This is the one place the "a TTC exists here" predicate is built for the optimizer, and
/// it is the encoder-side twin of [`ttc_f64`]: the same
/// "same lane" test ([`same_lane_guard`] — discrete lane match *or*
/// lateral overlap), the same requirement that the follower be strictly behind, and
/// the same closing-speed floor. The optimizer objectives
/// (`collect_directed_conflicts`) go through it, and its guard uses
/// [`encode_approaching`], the `Approaching` proposition, so an objective, an assertion and
/// a reported metric cannot drift apart.
///
/// Every term is a difference of existing variables — no products, so QF_LRA.
pub(crate) fn directed_conflict(
    accessor: &dyn EncoderAccessor,
    follower: &str,
    leader: &str,
    time: usize,
) -> DirectedConflict {
    let frame = pair_frame(accessor, follower, leader, time);
    let same_lane = same_lane_guard(accessor, &frame, follower, leader, time);

    let (s_follow, s_lead) = frame.s(accessor.get_s(follower, time), accessor.get_s(leader, time));
    let gap = s_lead - &s_follow;
    let (s_dot_follow, s_dot_lead) = frame.s_dot(
        accessor.get_s_dot(follower, time),
        accessor.get_s_dot(leader, time),
    );
    let closing = s_dot_follow - s_dot_lead;

    let approaching = encode_approaching(accessor, follower, leader, time);
    let guard = Bool::and(&[&same_lane, &approaching]);

    DirectedConflict {
        guard,
        gap,
        closing,
    }
}

/// The `f64` form of the TTC: the gap divided by the closing speed. `None` if the rear
/// actor does not close faster than [`TTC_CLOSING_SPEED_EPSILON`], or if the two actors
/// are at the same `s`. The caller applies the same-lane test.
pub(crate) fn ttc_f64(s_a: f64, s_dot_a: f64, s_b: f64, s_dot_b: f64) -> Option<f64> {
    closing_speed_f64(s_a, s_dot_a, s_b, s_dot_b)
        .filter(|&speed| speed > TTC_CLOSING_SPEED_EPSILON)
        .map(|speed| gap_f64(s_a, s_b) / speed)
}

// ---------------------------------------------------------------------------
// PET
// ---------------------------------------------------------------------------

/// The PET of a pair, as Z3 terms. The values are only valid under `guard`.
pub(crate) struct PetSteps {
    /// Each actor of the pair is in its zone at one step or more.
    pub(crate) guard: Bool,
    /// The PET in whole steps of `time_step`. See [`pet_steps_f64`].
    pub(crate) steps: Real,
}

/// The Z3 form of the post-encroachment time (PET) of a pair whose paths cross or merge, in
/// whole steps, from step 0 to step `horizon`. `None` if the pair has no conflict zones
/// (`LaneGraph::conflict_zones`): then it has no PET.
///
/// The zone test is the one of the named `InLane` atom (`src/ltl/encode.rs`): `lo <= s <=
/// hi`, closed, with the zone of each path from `LaneGraph::conflict_zones`: the zones of a
/// `Crossing` pair, or the overlap before the merge point of a `Merge` pair. The value is the
/// formula of [`pet_steps_f64`]. The first and the last step of each actor in its zone are
/// `ite` chains over constant step numbers, thus the term is linear (QF_LRA). It does not
/// need `s` to increase.
pub(crate) fn pet_steps(
    accessor: &dyn EncoderAccessor,
    a: &str,
    b: &str,
    horizon: usize,
) -> Option<PetSteps> {
    let (zone_a, zone_b) = accessor
        .road_graph()
        .conflict_zones(accessor.actor_path(a), accessor.actor_path(b))?;
    // The zone test at each step, with the step number.
    let in_zone = |actor: &str, zone: Interval| -> Vec<(i64, Bool)> {
        let (lo, hi) = (real_from_f64(zone.lo), real_from_f64(zone.hi));
        (0_i64..)
            .zip(0..=horizon)
            .map(|(n, t)| {
                let s = accessor.get_s(actor, t);
                (n, Bool::and(&[&s.ge(&lo), &s.le(&hi)]))
            })
            .collect()
    };
    let (in_a, in_b) = (in_zone(a, zone_a.s), in_zone(b, zone_b.s));

    let step = |t: i64| Real::from_rational(t, 1);
    // The first step in the zone: `ite(in[0], 0, ite(in[1], 1, …, H + 1))`.
    let first = |in_zone: &[(i64, Bool)]| {
        let after = in_zone.last().map_or(0, |(t, _)| t + 1);
        in_zone
            .iter()
            .rev()
            .fold(step(after), |rest, (t, in_t)| in_t.ite(&step(*t), &rest))
    };
    // The last step in the zone: `ite(in[H], H, ite(in[H-1], H-1, …, -1))`.
    let last = |in_zone: &[(i64, Bool)]| {
        in_zone
            .iter()
            .fold(step(-1), |rest, (t, in_t)| in_t.ite(&step(*t), &rest))
    };
    let one = step(1);
    // The PET if `b` passes first, and the PET if `a` passes first.
    let b_passes_first = &first(&in_a) - &last(&in_b) - &one;
    let a_passes_first = &first(&in_b) - &last(&in_a) - &one;
    let steps = b_passes_first
        .ge(&a_passes_first)
        .ite(&b_passes_first, &a_passes_first);

    let ever = |in_zone: &[(i64, Bool)]| {
        Bool::or(&in_zone.iter().map(|(_, in_t)| in_t).collect::<Vec<_>>())
    };
    Some(PetSteps {
        guard: Bool::and(&[&ever(&in_a), &ever(&in_b)]),
        steps,
    })
}

/// An edge as Z3 sees it, in `f64`. Z3 sees `edge` as `real_from_f64(edge)`, which
/// `rational_from_f64` rounds to 12 decimals. A test of an `f64` against an edge of the Z3
/// form uses this value, so that the two forms judge a state on the same side of the edge.
pub(crate) fn z3_edge(edge: f64) -> f64 {
    let (num, den) = rational_from_f64(edge);
    num as f64 / den as f64
}

/// The zone test `lo <= s <= hi` of the Z3 form, in `f64`. It uses the edges as Z3 sees them
/// ([`z3_edge`]). An `s` that is on the Z3 edge is in the zone, also if the `f64` edge is a
/// little further out.
pub(crate) fn in_zone_f64(s: f64, zone: Interval) -> bool {
    z3_edge(zone.lo) <= s && s <= z3_edge(zone.hi)
}

/// The `f64` form of the PET of a pair whose paths cross or merge, in whole steps.
///
/// `s_a` and `s_b` give `s` of each actor at each step. `zone_a` and `zone_b` are the zones
/// of the two paths. An actor is in its zone at a step if [`in_zone_f64`]. Let
/// `first_x` and `last_x` be the first and the last step of the actor `x` in its zone. Then
/// the PET is `max(first_b - last_a - 1, first_a - last_b - 1)`. If `a` passes first, this
/// is the first step of `b` in its zone minus the first step of `a` out of its zone after it
/// passed. A negative value means that the two actors are in their zones at the same step.
/// `None` if an actor is never in its zone.
pub(crate) fn pet_steps_f64(
    s_a: &[f64],
    zone_a: Interval,
    s_b: &[f64],
    zone_b: Interval,
) -> Option<i64> {
    let steps_in = |s: &[f64], zone: Interval| -> Vec<i64> {
        (0_i64..)
            .zip(s)
            .filter(|(_, &s)| in_zone_f64(s, zone))
            .map(|(t, _)| t)
            .collect()
    };
    let (in_a, in_b) = (steps_in(s_a, zone_a), steps_in(s_b, zone_b));
    let (first_a, last_a) = (*in_a.first()?, *in_a.last()?);
    let (first_b, last_b) = (*in_b.first()?, *in_b.last()?);
    Some((first_b - last_a - 1).max(first_a - last_b - 1))
}

// ---------------------------------------------------------------------------
// Speed
// ---------------------------------------------------------------------------

/// The `VelocityGT` atom: `|s_dot| >= velocity`.
///
/// `generate_default_safety` (scenarios/mod.rs) uses this atom
/// as `AtomPolarity::Positive` for `min_velocity`: the atom itself is
/// the safe condition, so `Violate` asserts its negation eventually.
/// `compute_validation_metrics` calls a step safe whenever
/// `vx_abs >= min_vel - METRIC_TOL`, i.e. it treats `vx_abs == min_vel`
/// exactly as satisfying the bound. Asserting the strict
/// `>` here instead would make `Violate`'s negation the non-strict `|s_dot| <= velocity`,
/// satisfiable at `s_dot == velocity` exactly — a point the validator
/// does not flag as a violation. Non-strict here (`.ge`/`.le`) makes
/// the negation strict, matching the boundary shape used for the
/// other propositions.
pub(crate) fn speed_at_least(
    accessor: &dyn EncoderAccessor,
    actor: &str,
    velocity: f64,
    time: usize,
) -> Bool {
    let s_dot = accessor.get_s_dot(actor, time);
    let threshold_val = real_from_f64(velocity);

    // |s_dot| >= threshold is equivalent to: (s_dot >= threshold) OR (s_dot <= -threshold)
    let pos_case = s_dot.ge(&threshold_val);
    let neg_threshold = real_from_f64(-velocity);
    let neg_case = s_dot.le(&neg_threshold);

    Bool::or(&[&pos_case, &neg_case])
}

/// The `VelocityLT` atom: `|s_dot| <= velocity`.
///
/// Same reasoning as [`speed_at_least`], mirrored: this atom is
/// `AtomPolarity::Positive` for `max_velocity`, and
/// `compute_validation_metrics` calls a step safe whenever
/// `vx_abs <= max_vel + METRIC_TOL`. A strict `<`
/// here instead would make `Violate`'s negation the non-strict `|s_dot| >= velocity`,
/// satisfiable at `s_dot == velocity` exactly, which the validator does
/// not flag. Non-strict here makes the negation strict.
pub(crate) fn speed_at_most(
    accessor: &dyn EncoderAccessor,
    actor: &str,
    velocity: f64,
    time: usize,
) -> Bool {
    let s_dot = accessor.get_s_dot(actor, time);
    let threshold_val = real_from_f64(velocity);
    let neg_threshold = real_from_f64(-velocity);

    // |s_dot| <= threshold is equivalent to: -threshold <= s_dot <= threshold
    let upper_bound = s_dot.le(&threshold_val);
    let lower_bound = s_dot.ge(&neg_threshold);

    Bool::and(&[&upper_bound, &lower_bound])
}

/// The `f64` form of the speed: `|s_dot|`.
pub(crate) fn speed_f64(s_dot: f64) -> f64 {
    s_dot.abs()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::solver::backend::SolverBackend;
    use crate::solver::encoder::GenericEncoder;
    use crate::solver::encoder_utils::extract_real;
    use z3::{Config, SatResult};

    /// A `crossing_conflict` spec of 2 s in steps of 0.25 s: steps 0 to 8.
    const JUNCTION: &str = r#"
scenario_type: crossing_conflict
time_step: 0.25
duration: 2.0
num_scenarios: 1
road:
  t_junction: { lane_width: 3.5, corner: 2.0, arm_length: 50.0 }
pet: { min: 1.0 }
behavior: { first: npc, second: ego }
actors:
  - id: ego
    role: ego
    path: left_turn
    distance_to_zone: 10.0
    initial_speed: [3.0, 5.0]
    acceleration: [-3.0, 2.0]
  - id: npc
    role: npc
    path: straight_sb
    distance_to_zone: 10.0
    initial_speed: [6.0, 9.0]
    acceleration: [-3.0, 2.0]
"#;

    /// A `merge_conflict` spec of the same size: the ego turns right, the npc drives
    /// straight, and the paths merge on the south arm. The ego zone starts at
    /// 50 + 3.75 * asin(2 / 5.5) = 51.39563200235122, which Z3 holds as 51.395632002351.
    const MERGE: &str = r#"
scenario_type: merge_conflict
time_step: 0.25
duration: 2.0
num_scenarios: 1
road:
  t_junction: { lane_width: 3.5, corner: 2.0, arm_length: 50.0 }
pet: { min: 0.5 }
behavior: { first: npc, second: ego }
actors:
  - id: ego
    role: ego
    path: right_turn
    distance_to_zone: 10.0
    initial_speed: [3.0, 5.0]
    acceleration: [-3.0, 2.0]
  - id: npc
    role: npc
    path: straight_sb
    distance_to_zone: 10.0
    initial_speed: [6.0, 9.0]
    acceleration: [-3.0, 2.0]
"#;

    /// `s` at one step, from a code: `b` before the zone, `l` on its start, `m` in it, `h` on
    /// its end, `a` after it.
    fn s_at(code: char, zone: Interval) -> f64 {
        match code {
            'b' => zone.lo - 1.0,
            'l' => zone.lo,
            'm' => zone.mid(),
            'h' => zone.hi,
            'a' => zone.hi + 1.0,
            _ => panic!("unknown code {code}"),
        }
    }

    /// The Z3 form [`pet_steps`] and the `f64` form [`pet_steps_f64`] give the same PET for
    /// each trajectory, also with an actor exactly on an end of its zone. Each row also
    /// gives the expected PET in steps, from the definition (first step of the second
    /// actor in its zone minus the first step of the first actor out of its zone).
    #[test]
    fn pet_z3_and_f64_forms_agree_at_the_zone_ends() {
        // (name, spec, codes of npc, codes of ego, PET in steps)
        let rows: [(&str, &str, &str, &str, Option<i64>); 7] = [
            (
                "npc first, ends exact",
                JUNCTION,
                "lmhaaaaaa",
                "bbbbblmha",
                Some(2),
            ),
            (
                "merge, ego zone start rounds down",
                MERGE,
                "lmhaaaaaa",
                "bbbbblmha",
                Some(2),
            ),
            (
                "npc first, ego next step",
                JUNCTION,
                "bmhaaaaaa",
                "bbblmhaaa",
                Some(0),
            ),
            ("ego first", JUNCTION, "bbbbbblmh", "lmhaaaaaa", Some(3)),
            (
                "both in the zone at step 2",
                JUNCTION,
                "bmmmaaaaa",
                "bbmmaaaaa",
                Some(-2),
            ),
            (
                "ego leaves and comes back",
                JUNCTION,
                "bbbmaaaaa",
                "mbbbbbbhb",
                Some(-4),
            ),
            (
                "ego never in its zone",
                JUNCTION,
                "lmhaaaaaa",
                "bbbbbbbbb",
                None,
            ),
        ];
        for (name, yaml, npc, ego, expected) in rows {
            let cfg = Config::new();
            z3::with_z3_config(&cfg, || {
                let spec = crate::dsl::parser::parse_yaml(yaml).expect("the spec parses");
                let mut encoder = GenericEncoder::with_backend(spec, SolverBackend::new());
                encoder.create_variables();
                let horizon = encoder.horizon();
                let (zone_a, zone_b) = encoder
                    .road_graph()
                    .conflict_zones(encoder.actor_path("npc"), encoder.actor_path("ego"))
                    .unwrap_or_else(|| panic!("{name}: the paths of npc and ego conflict"));
                let mut pin = |actor: &str, codes: &str, zone: Interval| {
                    assert_eq!(codes.len(), horizon + 1, "{name}: one code for each step");
                    for (t, c) in codes.chars().enumerate() {
                        let pinned = encoder.get_s(actor, t).eq(real_from_f64(s_at(c, zone)));
                        encoder.assert_constraint(&pinned);
                    }
                };
                pin("npc", npc, zone_a.s);
                pin("ego", ego, zone_b.s);

                // The `f64` form reads `s` as the solver model gives it, as the validator
                // reads the trajectory. Z3 holds a pinned edge rounded to 12 decimals.
                assert_eq!(encoder.check(), SatResult::Sat, "{name}: the pins are SAT");
                let model = encoder.get_model().expect("a model");
                let from_model = |actor: &str| -> Vec<f64> {
                    (0..=horizon)
                        .map(|t| extract_real(&model, &encoder.get_s(actor, t)).expect("s"))
                        .collect()
                };
                let (s_npc, s_ego) = (from_model("npc"), from_model("ego"));

                let f64_form = pet_steps_f64(&s_npc, zone_a.s, &s_ego, zone_b.s);
                assert_eq!(f64_form, expected, "{name}: f64 form");

                let pet = pet_steps(&encoder, "npc", "ego", horizon).expect("a conflict pair");
                encoder.assert_constraint(&pet.guard);
                match expected {
                    None => assert_eq!(encoder.check(), SatResult::Unsat, "{name}: Z3 guard"),
                    Some(steps) => {
                        assert_eq!(encoder.check(), SatResult::Sat, "{name}: Z3 guard");
                        let model = encoder.get_model().expect("a model");
                        let z3_form = extract_real(&model, &pet.steps).expect("a value");
                        assert_eq!(z3_form, steps as f64, "{name}: Z3 form");
                    }
                }
            });
        }
    }

    /// A world state on the straight road: lane, `x`, `y`, `vx`.
    type World = (usize, f64, f64, f64);

    /// Head-on pairs on the straight road, with the measures computed by hand in world
    /// coordinates (DESIGN.md, *Verification*). The ego is on `road_fwd`: `s = x`, `d = y`,
    /// `s_dot = vx`. The npc is on `road_bwd`: `s = L - x`, `d = -y`, `s_dot = -vx`. Thus the
    /// pair is `Opposing { length: L }`. The Z3 forms read the path values, in the two orders
    /// of the pair. The `f64` forms read the world values, as the validator does
    /// (`crate::scenario::metrics::pair_step_metrics`), and the path values through
    /// [`on_one_frame_f64`]. Each form must give the hand value.
    #[test]
    fn head_on_measures_agree_with_hand_values_in_world_coordinates() {
        use crate::road::{STRAIGHT_BWD, STRAIGHT_FWD};
        use crate::solver::encoder::EncoderAccessor;
        use crate::solver::encoder_utils::same_lane_f64;
        use z3::ast::Int;

        // Lane 0 has its centre at y = 1.75, lane 1 at y = 5.25 (w = 3.5).
        // (name, ego, npc, gap, relative speed, TTC). `None`: the measure does not apply.
        type Row = (&'static str, World, World, Option<f64>, f64, Option<f64>);
        let rows: [Row; 3] = [
            // 100 m apart, closing at 15 + 10 = 25 m/s: TTC = 100 / 25 = 4 s.
            (
                "approaching in one lane",
                (1, 10.0, 5.25, 15.0),
                (1, 110.0, 5.25, -10.0),
                Some(100.0),
                25.0,
                Some(4.0),
            ),
            // The ego is past the npc: 10 m apart, and they move apart. No TTC.
            (
                "past each other in one lane",
                (1, 120.0, 5.25, 15.0),
                (1, 110.0, 5.25, -10.0),
                Some(10.0),
                25.0,
                None,
            ),
            // Adjacent lanes: no gap and no TTC. The relative speed has no lane test.
            (
                "approaching in adjacent lanes",
                (1, 10.0, 5.25, 15.0),
                (0, 110.0, 1.75, -10.0),
                None,
                25.0,
                None,
            ),
        ];
        for (name, ego, npc, gap, relative, ttc) in rows {
            let cfg = Config::new();
            z3::with_z3_config(&cfg, || {
                // The npc starts in lane 2, a backward lane, so its path is `road_bwd`. The
                // lane variables are pinned below, as the path values are.
                let mut spec = crate::test_support::two_actor_same_lane_spec();
                spec.road = Some(crate::test_support::road(vec![1, 1, -1]));
                spec.actors[1].lane = 2;
                let mut encoder = GenericEncoder::with_backend(spec, SolverBackend::new());
                encoder.create_variables();
                let length = encoder
                    .road_graph()
                    .path(STRAIGHT_BWD)
                    .expect("road_bwd")
                    .length();
                assert_eq!(
                    encoder.road_graph().relation(STRAIGHT_FWD, STRAIGHT_BWD),
                    Some(&PairRelation::Opposing { length }),
                    "{name}: the pair is Opposing"
                );

                // The path values: `(s, s_dot, d)`.
                let ego_path = (ego.1, ego.3, ego.2);
                let npc_path = (length - npc.1, -npc.3, -npc.2);
                for (actor, (lane, ..), (s, s_dot, d)) in
                    [("ego", ego, ego_path), ("npc", npc, npc_path)]
                {
                    let lane_var = encoder.get_lane_var(actor, 0).clone();
                    encoder.assert_constraint(&lane_var.eq(Int::from_i64(lane as i64)));
                    for (var, value) in [
                        (encoder.get_s(actor, 0).clone(), s),
                        (encoder.get_s_dot(actor, 0).clone(), s_dot),
                        (encoder.get_d(actor, 0).clone(), d),
                    ] {
                        encoder.assert_constraint(&var.eq(real_from_f64(value)));
                    }
                }
                assert_eq!(encoder.check(), SatResult::Sat, "{name}: the pins are SAT");
                let model = encoder.get_model().expect("a model");
                let real = |term: &Real| extract_real(&model, term).expect("a value");
                let holds = |term: &Bool| {
                    model
                        .eval(term, true)
                        .and_then(|b| b.as_bool())
                        .expect("a Boolean value")
                };

                let sentinel = real_from_f64(GAP_SENTINEL);
                for (a, b) in [("ego", "npc"), ("npc", "ego")] {
                    let order = format!("{name}, ({a}, {b})");
                    assert_eq!(
                        real(&same_lane_gap(&encoder, a, b, 0, &sentinel)),
                        gap.unwrap_or(GAP_SENTINEL),
                        "{order}: Z3 gap"
                    );
                    assert_eq!(
                        real(&relative_speed(&encoder, a, b, 0)),
                        relative,
                        "{order}: Z3 relative speed"
                    );
                    let conflict = directed_conflict(&encoder, a, b, 0);
                    assert_eq!(
                        holds(&conflict.guard),
                        ttc.is_some(),
                        "{order}: Z3 conflict guard"
                    );
                    if let Some(ttc) = ttc {
                        assert_eq!(
                            real(&conflict.gap) / real(&conflict.closing),
                            ttc,
                            "{order}: Z3 TTC"
                        );
                    }
                    // The atoms: true at the hand value, false just past it.
                    let ttc_at = ttc.unwrap_or(1000.0);
                    assert!(
                        holds(&encode_ttc_constraint(&encoder, a, b, ttc_at, 0)),
                        "{order}: Ttcgt at {ttc_at}"
                    );
                    if let Some(ttc) = ttc {
                        assert!(
                            !holds(&encode_ttc_constraint(&encoder, a, b, ttc + 0.5, 0)),
                            "{order}: Ttcgt past {ttc}"
                        );
                    }
                    let gap_at = gap.unwrap_or(1000.0);
                    assert!(
                        holds(&gap_at_least(&encoder, a, b, gap_at, 0)),
                        "{order}: DistanceGT at {gap_at}"
                    );
                    if let Some(gap) = gap {
                        assert!(
                            !holds(&gap_at_least(&encoder, a, b, gap + 0.5, 0)),
                            "{order}: DistanceGT past {gap}"
                        );
                    }
                    assert!(
                        !holds(&relative_speed_above(&encoder, a, b, relative, 0)),
                        "{order}: RelativeVelocityGT at {relative}"
                    );
                    assert!(
                        holds(&relative_speed_above(&encoder, a, b, relative - 0.5, 0)),
                        "{order}: RelativeVelocityGT below {relative}"
                    );
                }

                // The `f64` forms. The validator reads the world values (`pair_step_metrics`),
                // which are on the frame of `road_fwd`.
                let same_lane = same_lane_f64(ego.0, npc.0, ego.2, npc.2, 3.5);
                assert_eq!(same_lane, gap.is_some(), "{name}: f64 lane test");
                if let Some(gap) = gap {
                    assert_eq!(gap_f64(ego.1, npc.1), gap, "{name}: f64 gap, world");
                    assert_eq!(
                        ttc_f64(ego.1, ego.3, npc.1, npc.3),
                        ttc,
                        "{name}: f64 TTC, world"
                    );
                }
                let opposing = PairRelation::Opposing { length };
                for (a, b) in [(ego_path, npc_path), (npc_path, ego_path)] {
                    let ((s_a, s_dot_a, _), (s_b, s_dot_b, _)) = on_one_frame_f64(&opposing, a, b);
                    assert_eq!(
                        relative_speed_f64(s_dot_a, s_dot_b),
                        relative,
                        "{name}: f64 relative speed"
                    );
                    // The caller applies the lane test of the gap and the TTC.
                    if let Some(gap) = gap {
                        assert_eq!(gap_f64(s_a, s_b), gap, "{name}: f64 gap");
                        assert_eq!(ttc_f64(s_a, s_dot_a, s_b, s_dot_b), ttc, "{name}: f64 TTC");
                    }
                }
            });
        }
    }
}
