//! Shared utilities for coordinate encoders
//!
//! This module provides common helper functions used by both CartesianEncoder
//! and BicycleEncoder to reduce code duplication.

use std::collections::{BTreeMap, HashMap};
use z3::ast::{Bool, Int, Real};
use z3::Model;

use crate::dsl::types::{
    lane_change_start_past_horizon, ActorRole, LaneChangeDirection, ScenarioSpec,
};
use crate::error::{Result, ScenarioGenError};
use crate::road::{Interval, LaneGraph, PairRelation, Path, STRAIGHT_FWD};
use crate::solver::backend::Z3Backend;

/// How the lanes of a path lie across it, in `d`.
#[derive(Debug, Clone, Copy)]
pub(crate) enum LateralFrame {
    /// The lanes are side by side (the straight road). `step` is the change of `d` from one
    /// lane index to the next: `w` on a path with its lanes to the left of the reference
    /// line (`road_fwd`, lane `i` is `[i·w, (i+1)·w]`), and `-w` on a path with its lanes to
    /// the right (`road_bwd`, lane `i` is `[-(i+1)·w, -i·w]`). The centre of lane `i` is
    /// `d = i·step + step/2`. The lane variable can change.
    SideBySide {
        lane_width: f64,
        lanes: usize,
        step: f64,
    },
    /// The lanes follow each other in `s`, in one band of `d` (a junction path). `d` stays
    /// in the band and the lane variable keeps one value. The encoder does not encode a lane
    /// change on such a path (DESIGN.md, *Scope -> Out*).
    OneBand { band: Interval },
}

/// How the lanes of `path` lie across it. `graph` is the lane graph that holds `path`.
pub(crate) fn lateral_frame(graph: &LaneGraph, path: &Path) -> LateralFrame {
    // A compiled path has at least one lane.
    let first = &path.lanes[0];
    if path.lanes.iter().all(|pl| pl.s == first.s) {
        let lane_width = graph.band_width(&path.id, 0);
        // The first band of a path with its lanes to the right ends at `d = 0`.
        let step = if first.d.hi <= 0.0 {
            -lane_width
        } else {
            lane_width
        };
        LateralFrame::SideBySide {
            lane_width,
            lanes: path.lanes.len(),
            step,
        }
    } else {
        LateralFrame::OneBand {
            band: path.lanes.iter().fold(first.d, |band, pl| band.hull(pl.d)),
        }
    }
}

impl LateralFrame {
    /// The change of the lane index for one lane change in `direction`. `d` is positive to the
    /// left of the path (ASAM OpenDRIVE, §8.3: `t` is positive to the left). Thus a `Left` lane
    /// change moves the actor to the lane at the larger `d` on its path, and a `Right` lane
    /// change to the lane at the smaller `d`. `Left` is the next lane index on `road_fwd`
    /// (`+y`) and the lane index before on `road_bwd` (`-y`). A path with one band has no lane
    /// change, and the change is 0.
    pub(crate) fn lane_change_delta(self, direction: LaneChangeDirection) -> i64 {
        let LateralFrame::SideBySide { step, .. } = self else {
            return 0;
        };
        let toward_larger_d = match direction {
            LaneChangeDirection::Left => 1,
            LaneChangeDirection::Right => -1,
        };
        if step > 0.0 {
            toward_larger_d
        } else {
            -toward_larger_d
        }
    }

    /// The interval of `d` that the lanes of the path cover: `[0, n·w]` on `road_fwd` and
    /// `[-n·w, 0]` on `road_bwd`, for `n` lanes side by side. On a path with one band, the band.
    pub(crate) fn cross_section(self) -> Interval {
        match self {
            LateralFrame::SideBySide {
                lane_width,
                lanes,
                step,
            } => {
                let width = lanes as f64 * lane_width;
                if step > 0.0 {
                    Interval::new(0.0, width)
                } else {
                    Interval::new(-width, 0.0)
                }
            }
            LateralFrame::OneBand { band } => band,
        }
    }
}

/// The [`LateralFrame`] of the path of the actor `actor_id` of `spec`. `None` if the road of
/// `spec` does not compile or the actor has no path. Validation rejects such a spec.
pub(crate) fn actor_lateral_frame(spec: &ScenarioSpec, actor_id: &str) -> Option<LateralFrame> {
    let graph = crate::road::lane_graph(spec).ok()?;
    let paths = crate::solver::encoder::actor_paths(spec);
    let path = graph.path(paths.get(actor_id)?)?;
    Some(lateral_frame(&graph, path))
}

/// The `s` interval on `path` of the YAML start position `[lo, hi]` of an actor.
///
/// On the straight road the YAML gives the position as the world `x`, which is `s` on
/// `road_fwd`. A path that is `Opposing { length }` to `road_fwd` (`road_bwd`) has
/// `s = length - x`, thus the interval is `[length - hi, length - lo]`. On each other path the
/// position is `s` already (on a junction path the parser gives it from `distance_to_zone`).
pub(crate) fn position_on_path(graph: &LaneGraph, path: &str, lo: f64, hi: f64) -> (f64, f64) {
    match graph.relation(STRAIGHT_FWD, path) {
        Some(PairRelation::Opposing { length }) => (length - hi, length - lo),
        _ => (lo, hi),
    }
}

/// Assert the bounds of the lane variable of one actor over `lanes[..=horizon]`. With lanes
/// side by side, the variable is in `0..=lanes-1`. In one band, it keeps the value of step 0.
pub(crate) fn assert_lane_bounds<B: Z3Backend>(
    backend: &B,
    frame: LateralFrame,
    lanes: &[Int],
    horizon: usize,
) {
    match frame {
        LateralFrame::SideBySide {
            lanes: num_lanes, ..
        } => {
            let zero_lane = Int::from_i64(0);
            let max_lane = Int::from_i64((num_lanes - 1) as i64);
            for lane_var in &lanes[..=horizon] {
                backend.assert(&lane_var.ge(&zero_lane));
                backend.assert(&lane_var.le(&max_lane));
            }
        }
        LateralFrame::OneBand { .. } => {
            for lane_var in &lanes[1..=horizon] {
                backend.assert(&lane_var.eq(&lanes[0]));
            }
        }
    }
}

/// Resolved lane change timing for an actor, expressed as discrete time-step indices.
#[derive(Debug, Clone)]
pub struct LaneChangeSteps {
    /// Direction of the lane change (left or right)
    pub direction: LaneChangeDirection,
    /// Time step when the lane change starts
    pub start_step: usize,
    /// Time step when the lane change ends
    pub end_step: usize,
}

/// Maximum number of digits kept after the decimal point by
/// [`rational_from_f64`].
///
/// Twelve is chosen to be wider than any literal a user writes in a
/// `ScenarioSpec` (positions, speeds and thresholds are quoted to one or two
/// decimals) while staying far inside `i64`: the largest denominator this can
/// produce is `10^12`, so any value up to ~9.2e6 in magnitude is always
/// representable at full precision, and gcd reduction means "nice" values
/// never get near that bound.
pub const MAX_DECIMAL_DIGITS: usize = 12;

/// Convert an `f64` to an exact `(numerator, denominator)` rational.
///
/// # Precision
///
/// The value is rendered with Rust's **shortest round-trip decimal**
/// representation and that decimal is converted exactly, then reduced by its
/// gcd. So `3.5` becomes `7/2`, `2.55` becomes `51/20` and `0.1` becomes
/// `1/10` — the number the user wrote, not a truncation of it.
///
/// This is deliberately *not* the exact binary value of the double. `2.55` as
/// an IEEE double is `2.549999999999999822...`, whose exact rational has a
/// 51-bit numerator over a power of two; feeding rationals of that size into
/// Z3 for every constant in the encoding costs solver time to represent an
/// artefact of binary floating point rather than anything the specification
/// says. The shortest round-trip decimal is the unique shortest decimal that
/// parses back to the same double, which is precisely "what the user typed".
///
/// Values that need more than [`MAX_DECIMAL_DIGITS`] digits after the point —
/// only ever intermediate results computed inside the encoder, never spec
/// literals — are **rounded** (not truncated) to that many digits, and the
/// precision is dropped further if the result would not fit in `i64`.
/// Non-finite inputs yield `(0, 1)`; `ScenarioSpec::validate` rejects them
/// upstream.
///
/// Replaces the previous `(x * 10.0) as i64 / 10` idiom, which truncated
/// *toward zero* — silently turning `min_ttc: 2.55` into 2.5 and, for negative
/// bounds, tightening rather than loosening them (`-2.75` into `-2.7`).
#[must_use]
pub fn rational_from_f64(value: f64) -> (i64, i64) {
    if !value.is_finite() {
        return (0, 1);
    }

    // Shortest round-trip decimal. `f64`'s `Display` never uses exponent
    // notation, but fall back to a fixed-precision rendering if that ever
    // changes so the digit-string parse below stays correct.
    let shortest = format!("{value}");
    let shortest = if shortest.contains(['e', 'E']) {
        format!("{:.*}", MAX_DECIMAL_DIGITS, value)
    } else {
        shortest
    };
    let frac_len = shortest.find('.').map_or(0, |dot| shortest.len() - dot - 1);
    let start = frac_len.min(MAX_DECIMAL_DIGITS);

    // Try the most precise rendering that fits in i64, giving up decimals one
    // at a time. Terminates: at zero decimals the numerator is the integer
    // part, and a finite f64 too large for i64 falls through to the clamp.
    for digits in (0..=start).rev() {
        // The shortest rendering is used as-is only when it is already within
        // the precision cap; otherwise it is re-rendered (and so rounded).
        let rendered = if digits == frac_len {
            shortest.clone()
        } else {
            format!("{:.*}", digits, value)
        };
        if let Some(pair) = parse_decimal_exact(&rendered) {
            return pair;
        }
    }

    // |value| exceeds i64::MAX; nothing sane reaches here.
    (value.clamp(i64::MIN as f64, i64::MAX as f64) as i64, 1)
}

/// Parse a plain decimal string into a gcd-reduced `(num, den)`, or `None` if
/// either part overflows `i64`.
fn parse_decimal_exact(s: &str) -> Option<(i64, i64)> {
    let negative = s.starts_with('-');
    let unsigned = s.trim_start_matches(['-', '+']);
    let (int_part, frac_part) = unsigned.split_once('.').unwrap_or((unsigned, ""));

    let mut digits = String::with_capacity(int_part.len() + frac_part.len());
    digits.push_str(int_part);
    digits.push_str(frac_part);
    let mut num: i128 = digits.parse().ok()?;
    let mut den: i128 = 10_i128.checked_pow(u32::try_from(frac_part.len()).ok()?)?;

    let divisor = gcd_i128(num, den);
    num /= divisor;
    den /= divisor;
    if negative {
        num = -num;
    }

    Some((i64::try_from(num).ok()?, i64::try_from(den).ok()?))
}

/// Greatest common divisor of two non-negative-after-abs `i128`s.
fn gcd_i128(a: i128, b: i128) -> i128 {
    let (mut a, mut b) = (a.abs(), b.abs());
    while b != 0 {
        let t = b;
        b = a % b;
        a = t;
    }
    if a == 0 {
        1
    } else {
        a
    }
}

/// Convert an `f64` into a Z3 `Real` exactly, via [`rational_from_f64`].
///
/// This is the single conversion point for every numeric constant that enters
/// the encoding. See [`rational_from_f64`] for the precision contract.
#[must_use]
pub fn real_from_f64(value: f64) -> Real {
    let (num, den) = rational_from_f64(value);
    // `from_rational` uses `Z3_mk_real_int64` in z3 0.21.1. Before that it
    // truncated both arguments to C `int`. The regression test is
    // `test_real_from_f64_survives_denominators_beyond_i32`.
    Real::from_rational(num, den)
}

/// Extract a real value from Z3 model
///
/// Handles rationals, with a fallback to Z3's decimal approximation for
/// values `Z3_get_numeral_small` cannot express in two `i64`s (an irrational
/// algebraic number, or a rational whose numerator or denominator overflows).
///
/// There used to be a second `if let Some((num, denom)) = ast.as_real()` branch
/// between the two below, repeating the same division. It was dead code:
/// `Real::as_real` is `#[deprecated]` and its body in z3 0.19.7 is exactly
/// `self.as_rational()`, so it re-called the function that had just returned
/// `None` one line above and could never itself return `Some`. That is why the
/// wave-1 mutation baseline found this function's division surviving mutation
/// to both `*` and `%` despite 26 live callers — the surviving mutants were in
/// the unreachable copy, and no test could have killed them. The reachable
/// division is pinned by `test_extract_real_division_not_product_or_remainder`.
pub fn extract_real(model: &Model, var: &Real) -> Result<f64> {
    let ast = model.eval(var, true).ok_or_else(|| {
        ScenarioGenError::Z3ModelParsing("Failed to evaluate real variable".to_string())
    })?;

    // Z3 hands back exact rationals for everything this encoder builds.
    if let Some((num, denom)) = ast.as_rational() {
        return Ok(num as f64 / denom as f64);
    }

    // As a last resort, use Z3's decimal approximation for complex expressions
    let decimal_str = ast.approx(10); // 10 decimal places precision
    decimal_str.parse::<f64>().map_err(|e| {
        ScenarioGenError::Z3ModelParsing(format!(
            "Failed to parse decimal approximation '{}' for expression {}: {}",
            decimal_str, ast, e
        ))
    })
}

/// Extract a non-negative integer value from a Z3 model variable.
pub fn extract_int(model: &Model, var: &Int) -> Result<usize> {
    let ast = model.eval(var, true).ok_or_else(|| {
        ScenarioGenError::Z3ModelParsing("Failed to evaluate int variable".to_string())
    })?;

    if let Some(val) = ast.as_i64() {
        if val < 0 {
            return Err(ScenarioGenError::Z3ModelParsing(format!(
                "Expected non-negative integer, got: {}",
                val
            )));
        }
        Ok(val as usize)
    } else {
        Err(ScenarioGenError::Z3ModelParsing(format!(
            "Expected integer value, got: {}",
            ast
        )))
    }
}

/// Collect lane change data for all actors, converting time ranges to step ranges
///
/// Returns a HashMap from actor_id to Vec of lane change steps.
/// Only includes actors that are not pedestrians and have lane changes configured.
pub fn collect_lane_change_data(
    spec: &ScenarioSpec,
    horizon: usize,
) -> HashMap<String, Vec<LaneChangeSteps>> {
    let dt = spec.time_step;

    spec.actors
        .iter()
        .filter(|a| a.role != ActorRole::Pedestrian)
        .filter(|a| !a.lane_changes.is_empty())
        .map(|a| {
            let changes: Vec<LaneChangeSteps> = a
                .lane_changes
                .iter()
                .filter_map(|lc| {
                    let start_min = lc.start_time.min();
                    let start_max = lc.start_time.max();
                    let duration_min = lc.duration.min();
                    let duration_max = lc.duration.max();

                    let start_step_min = (start_min / dt) as usize;
                    let start_step_max = (start_max / dt) as usize;
                    let duration_steps_min = (duration_min / dt) as usize;
                    let duration_steps_max = (duration_max / dt) as usize;

                    // Use midpoint for now (TODO: make solver variables)
                    let start_step = usize::midpoint(start_step_min, start_step_max);

                    // Skip lane changes that begin beyond the scenario horizon.
                    // Must match the `>=` used by `ScenarioSpec::validate` and by
                    // `CartesianEncoder::encode_smooth_lane_transition`'s own
                    // `start_step >= self.horizon` guard — a bare `>` here would be
                    // one off from those. This call and `ScenarioSpec::validate`
                    // share `lane_change_start_past_horizon` and cannot drift apart;
                    // `cartesian.rs`'s copy is still a separate `>=` literal —
                    // numerically identical today, but not wired to the shared
                    // predicate.
                    if lane_change_start_past_horizon(start_step, horizon) {
                        return None;
                    }

                    let duration_steps = usize::midpoint(duration_steps_min, duration_steps_max);
                    let end_step = (start_step + duration_steps).min(horizon);

                    Some(LaneChangeSteps {
                        direction: lc.direction,
                        start_step,
                        end_step,
                    })
                })
                .collect();
            (a.id.clone(), changes)
        })
        .collect()
}

/// One non-pedestrian actor's initial-condition fields, collected up front so
/// `encode_initial_conditions` can iterate them without holding a borrow of
/// `spec` across the `&mut self` calls that assert each actor's constraints
/// (the two coordinate encoders would otherwise each build this same 10-tuple
/// from the same filter independently; this is the shared extraction).
pub struct VehicleInitialState {
    pub actor_id: String,
    pub lane: usize,
    pub pos_min: f64,
    pub pos_max: f64,
    pub speed_min: f64,
    pub speed_max: f64,
    pub accel_min: f64,
    pub accel_max: f64,
    pub role: ActorRole,
}

/// Collect [`VehicleInitialState`] for every non-pedestrian actor in `spec`.
///
/// Pedestrians are excluded because both encoders route them through the
/// separate `encode_pedestrian_initial_state` path instead of
/// `encode_actor_initial_state`.
///
/// `pos_min` and `pos_max` are `s` on the path of the actor in `paths`
/// ([`position_on_path`]). The speeds are magnitudes: each vehicle has `s_dot >= 0` on its
/// path (D8 (c)).
pub(crate) fn collect_vehicle_initial_state(
    spec: &ScenarioSpec,
    graph: &LaneGraph,
    paths: &BTreeMap<String, Path>,
) -> Vec<VehicleInitialState> {
    spec.actors
        .iter()
        .filter(|actor| actor.role != ActorRole::Pedestrian)
        .map(|actor| {
            let (pos_min, pos_max) =
                paths
                    .get(&actor.id)
                    .map_or((actor.position.min(), actor.position.max()), |path| {
                        position_on_path(
                            graph,
                            &path.id,
                            actor.position.min(),
                            actor.position.max(),
                        )
                    });
            VehicleInitialState {
                actor_id: actor.id.clone(),
                lane: actor.lane,
                pos_min,
                pos_max,
                speed_min: actor.initial_speed.min(),
                speed_max: actor.initial_speed.max(),
                accel_min: actor.acceleration.min(),
                accel_max: actor.acceleration.max(),
                role: actor.role,
            }
        })
        .collect()
}

/// Rounding budget for evaluating the same-lane predicate in `f64`, in metres.
///
/// # The boundary, decided
///
/// The predicate is `lane1 == lane2 || |py1 - py2| < lane_width / 2`, and the
/// boundary is **excluded**. A vehicle at lane centre
/// `c = lane * lane_width + lane_width / 2` owns the strip
/// `(c - lane_width / 2, c + lane_width / 2) = [lane * lane_width,
/// (lane + 1) * lane_width)`; a second actor shares that lane exactly when it
/// lies inside that strip, i.e. `|py - c| < lane_width / 2`. Two actors at
/// *adjacent* lane centres are `lane_width` apart — twice the threshold — so
/// they are excluded by a wide margin, and the predicate fires for a
/// lane-changer only once it has crossed half a lane into the other's strip,
/// not merely edged off its own centre. (The previous form compared against a
/// full `lane_width`, which fired while the changer was still inside its own
/// lane strip — the defect this tightening fixes.)
///
/// # Which arithmetic is canonical
///
/// The **exact** one. [`encode_same_lane_constraint`] evaluates the predicate
/// over Z3's rationals and the solver's model is ground truth; everything else
/// — `Z3Encoder::compute_validation_metrics`, `tests/common/invariants.rs` —
/// is *checking* that model from an extracted trajectory that has already been
/// rounded to `f64`. So the exact side is left exactly as written, and the
/// `f64` side is the one that has to be taught to reproduce it.
///
/// # Why the `f64` side needs a band
///
/// A bare `f64` `<` against the threshold can disagree with the exact
/// evaluation *on the boundary*, because both `lane_width / 2` and the lateral
/// separation are rounded on their way into `f64`. The original full-lane-width
/// form of this predicate showed the mechanism concretely: at `lane_width = 3.2`
/// the lane centres are 1.6 and 4.8, exact arithmetic got `3.2 < 3.2` = false
/// and asserted no `min_distance`, while `4.8 - 1.6` in `f64` is
/// 3.1999999999999997, got `true`, and reported the untouched gap as a breach
/// (measured on `examples/cut_in_left.yaml` at `93f2ab2`: `min_distance` 2.02 m
/// against an enforced 5.0 m, `all_constraints_satisfied: false`). The threshold
/// has since been tightened to `lane_width / 2`, but the rounding hazard at the
/// boundary is identical, so the one-sided band is kept.
///
/// So [`same_lane_f64`] compares against `lane_width / 2 - LANE_OVERLAP_EPS`. This
/// is the same rounding budget, applied in the same one-sided way and for the
/// same reason, as `Z3Encoder::METRIC_TOL` and `tests/common/invariants.rs::TOL`:
/// the error it absorbs is rational-to-double rounding (~1e-15 here), nine
/// orders below the band, not modelling slack.
///
/// # The residual, stated
///
/// The band makes the `f64` overlap set a strict *subset* of the exact one:
/// they differ only for pairs whose lateral separation lies in
/// `[lane_width / 2 - 1e-6, lane_width / 2)`. That direction is deliberate. The
/// validator can no longer report a breach on a pair the encoder left
/// unconstrained, which is the defect above; what remains is that a `violate`
/// scenario whose *only* conflicting steps sat inside a one-micrometre lateral
/// band would go unreported — a state no example produces and none could
/// meaningfully distinguish from adjacent lanes.
///
/// Shifting the exact side by the same epsilon was measured as the alternative
/// and rejected: it turns every threshold literal Z3 sees from `7/4` into
/// `1749999/1000000` (against the whole rationale of [`MAX_DECIMAL_DIGITS`]),
/// and it churned the model of nearly every example in `examples/` — a
/// corpus-wide output change to fix a boundary nothing but the `f64` reader
/// ever got wrong.
pub const LANE_OVERLAP_EPS: f64 = 1e-6;

/// The lateral distance below which two actors count as sharing a lane, as the
/// `f64` side must test it.
///
/// See [`LANE_OVERLAP_EPS`]: the predicate's threshold is `lane_width / 2` with
/// the boundary excluded, and this is that threshold minus the `f64` rounding
/// budget. Every `f64` evaluation of the predicate must go through
/// [`same_lane_f64`] rather than re-typing the comparison.
#[must_use]
pub fn lane_overlap_threshold(lane_width: f64) -> f64 {
    lane_width / 2.0 - LANE_OVERLAP_EPS
}

/// The `f64` twin of [`encode_same_lane_constraint`], for code holding an
/// extracted trajectory rather than a Z3 model.
///
/// `lane1 == lane2 || |py1 - py2| < lane_overlap_threshold(lane_width)` — the
/// same disjunction and the same boundary policy as the exact side, so the
/// validator cannot report on a pair the encoder left unconstrained. See
/// [`LANE_OVERLAP_EPS`] for the boundary decision and the residual.
// Not API (D7): `pub` and hidden only for the test oracle. Users:
// `tests/common/invariants.rs` (`check_extraction_agreement`) and
// `tests/optimizer_test.rs` (`same_lane`).
#[doc(hidden)]
#[must_use]
pub fn same_lane_f64(lane1: usize, lane2: usize, py1: f64, py2: f64, lane_width: f64) -> bool {
    lane1 == lane2 || (py1 - py2).abs() < lane_overlap_threshold(lane_width)
}

/// Encode "same lane" check for two actors using y-position proximity
///
/// This function creates a Z3 Bool that is true when two actors are in the
/// same lateral space (i.e., |py1 - py2| < lane_width / 2, boundary excluded).
/// This is the **canonical** evaluation of the predicate, in exact rationals;
/// [`same_lane_f64`] is the `f64` twin that has to agree with it, and
/// [`LANE_OVERLAP_EPS`] documents the boundary and how the two are kept in
/// step.
///
/// IMPORTANT: This uses AND (not OR) to correctly check absolute value, with
/// the threshold `t = lane_width / 2`:
/// |py1 - py2| < t is equivalent to:
///   (py1 - py2 < t) AND (py2 - py1 < t)
///
/// Using OR would be incorrect because:
/// - If py1 - py2 = 5.0 and t = 1.75
/// - py_diff_pos = 5.0, so 5.0 < 1.75 is FALSE
/// - py_diff_neg = -5.0, so -5.0 < 1.75 is TRUE (always true for negative values!)
/// - OR would incorrectly return TRUE
///
/// With AND:
/// - Both conditions must be true
/// - This correctly requires the actual distance to be less than the threshold
pub fn encode_y_proximity_constraint(py1: &Real, py2: &Real, lane_width: f64) -> Bool {
    // Strict, against `lane_width / 2`: a vehicle at a lane centre owns the
    // strip half a lane width to either side, so a second actor shares that
    // lane exactly when `|py1 - py2| < lane_width / 2`. Exact rationals need no
    // guard band, and adjacent lane centres — which sit at exactly `lane_width`,
    // twice the threshold — are excluded by a wide margin. `same_lane_f64` is
    // what has to work to get the same answer. See `LANE_OVERLAP_EPS`. Note
    // `lane_width / 2` stays exactly representable for the corpus widths
    // (`3.5/2 = 7/4`, `3.2/2 = 8/5`), so the exact-rational rationale holds.
    let lane_width_real = real_from_f64(lane_width / 2.0);
    let py_diff_pos = py1 - py2;
    let py_diff_neg = py2 - py1;

    // Use AND to properly check |py1 - py2| < lane_width / 2
    // Both (py1-py2) < lane_width/2 AND (py2-py1) < lane_width/2 must be true
    Bool::and(&[
        &py_diff_pos.lt(&lane_width_real),
        &py_diff_neg.lt(&lane_width_real),
    ])
}

/// Encode combined "same lane" constraint (discrete lane match OR y-proximity)
///
/// Returns true if actors are in the same lane either by:
/// 1. Having the same discrete lane value, OR
/// 2. Having lateral positions strictly within half a lane width of each other
///
/// [`same_lane_f64`] is the `f64` twin of this predicate; the two must stay in
/// lockstep — see [`LANE_OVERLAP_EPS`].
pub fn encode_same_lane_constraint(
    lane1: &Int,
    lane2: &Int,
    py1: &Real,
    py2: &Real,
    lane_width: f64,
) -> Bool {
    let same_lane_discrete = lane1.eq(lane2);
    let y_proximity = encode_y_proximity_constraint(py1, py2, lane_width);

    // Consider "same lane" if either discrete lanes match OR y-positions are close
    Bool::or(&[&same_lane_discrete, &y_proximity])
}

/// The curve speed cap of one actor: for each curved segment `[lo, hi]` of curvature `κ` in
/// `profile` and each step pair `(t, t + 1)`, the rule
/// `[s[t], s[t+1]] ∩ [lo, hi] ≠ ∅ → s_dot[t] ≤ c ∧ s_dot[t+1] ≤ c`, with
/// `c = sqrt(a_lat_max / |κ|)`.
///
/// At the speed `c` on the reference line of the segment, the lateral acceleration is
/// `κ·c² = a_lat_max` (DESIGN.md, part 3). The rule reads the step pair and not one step: an
/// actor can enter the segment, or cross all of it, between two steps. In one step the speed
/// changes linearly, thus the two speeds of the pair bound the speed on the segment. The
/// interval test does not need `s` to increase. `c` is a constant for each segment, thus each
/// rule is linear (QF_LRA). With one step only, the pair is `(0, 0)`. A line (`κ = 0`) gives
/// no rule, so a straight road gives an empty list. `profile` is
/// [`Path::curvature_profile`](crate::road::Path::curvature_profile) of the path of the
/// actor, and `a_lat_max` is `rules.curve_lateral_acceleration`. The caller asserts each rule.
///
/// The rule bounds `s_dot` from above only. This is a bound in the correct direction for each
/// vehicle, because each vehicle has `s_dot >= 0` on its path (D8 (c)): an actor that travels
/// against the reference line of a road has a path of its own (`road_bwd`).
pub(crate) fn encode_curve_speed_cap(
    s: &[Real],
    s_dot: &[Real],
    profile: &[(Interval, f64)],
    a_lat_max: f64,
) -> Vec<Bool> {
    let last = s.len().min(s_dot.len()).saturating_sub(1);
    let pairs: Vec<(usize, usize)> = (0..last.max(1)).map(|t| (t, (t + 1).min(last))).collect();
    let mut rules = Vec::new();
    for (interval, curvature) in profile.iter().filter(|(_, k)| *k != 0.0) {
        let lo = real_from_f64(interval.lo);
        let hi = real_from_f64(interval.hi);
        let cap = real_from_f64((a_lat_max / curvature.abs()).sqrt());
        for &(t, u) in &pairs {
            let touches_segment = Bool::and(&[
                &Bool::or(&[&s[t].le(&hi), &s[u].le(&hi)]),
                &Bool::or(&[&s[t].ge(&lo), &s[u].ge(&lo)]),
            ]);
            let below_cap = Bool::and(&[&s_dot[t].le(&cap), &s_dot[u].le(&cap)]);
            rules.push(touches_segment.implies(below_cap));
        }
    }
    rules
}

#[cfg(test)]
mod tests {
    use super::*;
    use z3::{Config, SatResult, Solver};

    use crate::dsl::types::{
        ActorRole, ActorSpec, LaneChangeConfig, LaneChangeDirection, ScenarioSpec, ScenarioType,
        ValueOrRange,
    };

    // -----------------------------------------------------------------
    // rational_from_f64 / real_from_f64
    // -----------------------------------------------------------------

    #[test]
    fn test_rational_exact_for_spec_literals() {
        // Every one of these is a value the old `(x * 10.0) as i64 / 10`
        // idiom got wrong or represented at an inconsistent precision.
        for (value, expected) in [
            (3.5_f64, (7_i64, 2_i64)), // lane_width
            (1.75, (7, 4)),            // lane_width / 2 — was 1.7
            (3.25, (13, 4)),           // was 3.2
            (2.55, (51, 20)),          // min_ttc — was 2.5
            (60.07, (6007, 100)),      // position — was 60.0
            (0.1, (1, 10)),            // time_step
            (0.05, (1, 20)),           // time_step / 2
            (16.0, (16, 1)),
            (0.0, (0, 1)),
            (-0.0, (0, 1)),
        ] {
            assert_eq!(
                rational_from_f64(value),
                expected,
                "rational_from_f64({value})"
            );
        }
    }

    #[test]
    fn test_rational_negative_bounds_are_not_tightened() {
        // The old truncation moved negative bounds *inward*: -2.75 became
        // -2.7, a constraint tighter than the user asked for.
        assert_eq!(rational_from_f64(-2.75), (-11, 4));
        assert_eq!(rational_from_f64(-8.0), (-8, 1));
        assert_eq!(rational_from_f64(-0.15), (-3, 20));
        let (num, den) = rational_from_f64(-2.75);
        assert!((num as f64 / den as f64) <= -2.75, "bound must not tighten");
    }

    #[test]
    fn test_rational_round_trips_to_the_same_double() {
        for value in [
            3.5,
            3.25,
            2.55,
            -2.75,
            0.1,
            0.3,
            60.07,
            1e-6,
            1234.5678,
            -0.000_000_5,
        ] {
            let (num, den) = rational_from_f64(value);
            assert!(
                ((num as f64 / den as f64) - value).abs() <= value.abs() * 1e-12 + 1e-12,
                "{value} round-tripped as {num}/{den}"
            );
        }
    }

    /// Pins the fractional-digit count in `rational_from_f64`.
    ///
    /// Most values cannot detect an error there: when the count is at most
    /// `MAX_DECIMAL_DIGITS` the loop's first iteration reuses the shortest
    /// rendering verbatim, so any miscount is masked. This value is chosen so
    /// it cannot be: its shortest representation has 13 fractional digits, one
    /// past the cap, so the reuse shortcut cannot fire on the first iteration
    /// and the digit count actually selects the rendering precision. A count
    /// computed as `len / dot` instead of `len - dot` yields 3 here rather
    /// than 13, i.e. `1234.568` — off by 1.1e-4, far outside the tolerance.
    #[test]
    fn test_rational_digit_count_selects_the_rendering_precision() {
        let value = 1234.567_890_123_456_7_f64;
        assert_eq!(
            format!("{value}").split('.').nth(1).map(str::len),
            Some(13),
            "this test only bites while the value has one more fractional digit than the cap"
        );

        let (num, den) = rational_from_f64(value);
        let got = num as f64 / den as f64;
        assert!(
            (got - value).abs() < 1e-11,
            "{value} came back as {num}/{den} = {got}"
        );
        assert!(
            den > 1,
            "a fractional value must not be rounded to a whole number ({num}/{den})"
        );
    }

    #[test]
    fn test_rational_is_reduced() {
        // gcd reduction keeps the rationals handed to Z3 small.
        assert_eq!(rational_from_f64(2.5), (5, 2));
        assert_eq!(rational_from_f64(100.0), (100, 1));
        assert_eq!(rational_from_f64(0.125), (1, 8));
    }

    #[test]
    fn test_rational_beyond_max_decimals_is_rounded_not_truncated() {
        // 1/3 needs more digits than MAX_DECIMAL_DIGITS; the result is the
        // rounded 12-digit value, and rounding (not truncation) means the
        // error is at most half an ulp of the last kept digit.
        let (num, den) = rational_from_f64(1.0 / 3.0);
        assert!(den <= 10_i64.pow(MAX_DECIMAL_DIGITS as u32));
        assert!(((num as f64 / den as f64) - 1.0 / 3.0).abs() < 5e-13);

        // Rounding up, where truncation would have gone the other way.
        let (num, den) = rational_from_f64(0.999_999_999_999_9);
        assert!((num as f64 / den as f64 - 1.0).abs() < 1e-12);
    }

    #[test]
    fn test_rational_handles_non_finite_and_huge() {
        assert_eq!(rational_from_f64(f64::NAN), (0, 1));
        assert_eq!(rational_from_f64(f64::INFINITY), (0, 1));
        assert_eq!(rational_from_f64(f64::NEG_INFINITY), (0, 1));
        // Larger than i64 can hold at any precision: falls through to the
        // clamp rather than panicking or wrapping.
        let (_, den) = rational_from_f64(1e30);
        assert_eq!(den, 1);
    }

    #[test]
    fn test_real_from_f64_matches_the_rational_in_z3() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let solver = Solver::new();
            let x = Real::new_const("x");
            solver.assert(&x.eq(&real_from_f64(2.55)));
            // 2.55 exactly, not the 2.5 the old truncation produced.
            solver.assert(&x.eq(&Real::from_rational(51, 20)));
            assert_eq!(solver.check(), SatResult::Sat);
            let model = solver.get_model().unwrap();
            assert!((extract_real(&model, &x).unwrap() - 2.55).abs() < 1e-12);
        });
    }

    #[test]
    fn test_real_from_f64_lane_centres_are_exact() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let solver = Solver::new();
            // py = lane * lane_width + lane_width / 2, the cartesian encoder's
            // lane-position coupling, for lane_width = 3.5 and lane_width = 3.25.
            for (lane_width, lane, centre) in
                [(3.5_f64, 0_i64, 1.75_f64), (3.5, 1, 5.25), (3.25, 1, 4.875)]
            {
                let py = Real::new_const(format!("py_{lane_width}_{lane}"));
                let expected = Real::from_int(&Int::from_i64(lane)) * real_from_f64(lane_width)
                    + real_from_f64(lane_width / 2.0);
                solver.assert(&py.eq(&expected));
                assert_eq!(solver.check(), SatResult::Sat);
                let model = solver.get_model().unwrap();
                let got = extract_real(&model, &py).unwrap();
                assert!(
                    (got - centre).abs() < 1e-12,
                    "lane {lane} of width {lane_width}: got {got}, want {centre}"
                );
            }
        });
    }

    /// Guards against a `z3` downgrade. Before z3 0.21.1, `Real::from_rational`
    /// cast both `i64` arguments to C `int`, so a rational outside i32 wrapped
    /// silently. `pi/6` reduces to 261799387799/500000000000, and the wrapped
    /// heading bound turned `bicycle_lane_change` UNSAT. `real_from_f64` must
    /// keep every such value exact.
    #[test]
    fn test_real_from_f64_survives_denominators_beyond_i32() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            for value in [
                std::f64::consts::PI / 6.0, // 261799387799/500000000000
                1.0 / 3.0,
                15.0 * 0.6 / 2.7 * 0.1, // bicycle max heading change per step
                20.0 * 0.6 / 2.7 * 0.1,
            ] {
                let (num, den) = rational_from_f64(value);
                assert!(
                    den > i64::from(i32::MAX) || num.abs() > i64::from(i32::MAX),
                    "{value} = {num}/{den} does not exercise the i32 boundary"
                );
                let solver = Solver::new();
                let x = Real::new_const("x");
                solver.assert(&x.eq(&real_from_f64(value)));
                assert_eq!(solver.check(), SatResult::Sat);
                let model = solver.get_model().unwrap();
                let got = extract_real(&model, &x).unwrap();
                assert!(
                    (got - value).abs() < 1e-11,
                    "{value} came back from Z3 as {got}"
                );
            }
        });
    }

    // -----------------------------------------------------------------
    // extract_real
    // -----------------------------------------------------------------

    /// `extract_real` divides numerator by denominator. The wave-1 mutation
    /// baseline found that division surviving mutation to both `*` and `%`
    /// despite 26 live callers, because every existing test used a value
    /// where the three operators are hard to tell apart or the branch was
    /// never reached. These cases separate them: for 7/3, `/` gives 2.333…,
    /// `*` gives 21 and `%` gives 1.
    #[test]
    fn test_extract_real_division_not_product_or_remainder() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            for (num, den, expected) in [
                (7_i32, 3_i32, 7.0 / 3.0),
                (1, 8, 0.125),
                (-51, 20, -2.55),
                (0, 7, 0.0),
                (5, 1, 5.0),
            ] {
                let solver = Solver::new();
                let x = Real::new_const("x");
                solver.assert(&x.eq(&Real::from_rational(num.into(), den.into())));
                assert_eq!(solver.check(), SatResult::Sat);
                let model = solver.get_model().unwrap();
                let got = extract_real(&model, &x).unwrap();
                assert!(
                    (got - expected).abs() < 1e-12,
                    "{num}/{den}: got {got}, want {expected}"
                );
            }
        });
    }

    /// `extract_real` on a value the solver derives rather than one asserted
    /// verbatim, so the model holds a computed rational.
    #[test]
    fn test_extract_real_derived_rational() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let solver = Solver::new();
            let x = Real::new_const("x");
            let y = Real::new_const("y");
            // 3x = 1  and  y = x + 1/4  =>  x = 1/3, y = 7/12
            solver.assert(&(&x * Real::from_rational(3, 1)).eq(&Real::from_rational(1, 1)));
            solver.assert(&y.eq(&(&x + Real::from_rational(1, 4))));
            assert_eq!(solver.check(), SatResult::Sat);
            let model = solver.get_model().unwrap();
            assert!((extract_real(&model, &x).unwrap() - 1.0 / 3.0).abs() < 1e-12);
            assert!((extract_real(&model, &y).unwrap() - 7.0 / 12.0).abs() < 1e-12);
        });
    }

    /// Round-trip: an `f64` through [`real_from_f64`] and back out through
    /// [`extract_real`] is the same number.
    #[test]
    fn test_real_from_f64_extract_real_round_trip() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            for value in [3.5_f64, 1.75, 3.25, 2.55, -2.75, 0.1, 60.07, -0.15, 0.0] {
                let solver = Solver::new();
                let x = Real::new_const("x");
                solver.assert(&x.eq(&real_from_f64(value)));
                assert_eq!(solver.check(), SatResult::Sat);
                let model = solver.get_model().unwrap();
                let got = extract_real(&model, &x).unwrap();
                assert!(
                    (got - value).abs() < 1e-12,
                    "{value} round-tripped as {got}"
                );
            }
        });
    }

    fn make_spec(actors: Vec<ActorSpec>) -> ScenarioSpec {
        ScenarioSpec {
            time_step: 0.1,
            duration: 5.0,
            min_ttc: Some(2.0),
            ..crate::test_support::spec(ScenarioType::EnterLead, actors)
        }
    }

    fn make_actor(id: &str, role: ActorRole, lane_changes: Vec<LaneChangeConfig>) -> ActorSpec {
        ActorSpec {
            acceleration: ValueOrRange::Value(0.0),
            lane_changes,
            ..crate::test_support::actor(
                id,
                role,
                1,
                ValueOrRange::Value(0.0),
                ValueOrRange::Value(10.0),
            )
        }
    }

    #[test]
    fn test_collect_single_fixed_lane_change() {
        let lc = LaneChangeConfig {
            direction: LaneChangeDirection::Left,
            start_time: ValueOrRange::Value(1.0),
            duration: ValueOrRange::Value(2.0),
        };
        let actor = make_actor("npc1", ActorRole::Npc, vec![lc]);
        let spec = make_spec(vec![actor]);
        let result = collect_lane_change_data(&spec, 50);
        let steps = &result["npc1"];
        assert_eq!(steps.len(), 1);
        assert_eq!(steps[0].start_step, 10);
        assert_eq!(steps[0].end_step, 30);
        assert_eq!(steps[0].direction, LaneChangeDirection::Left);
    }

    /// This test records the SW-55 limit
    /// (`/home/ashfaqf/.claude/plans/scenario-weaver/SW-55-lane-change-timing-is-a-midpoint.md`):
    /// a range-valued lane change starts at the midpoint of the range. It is not a
    /// contract. A fix for SW-55 replaces this test.
    #[test]
    fn test_lane_change_range_collapses_to_midpoint_sw55_known_limit() {
        let lc = LaneChangeConfig {
            direction: LaneChangeDirection::Right,
            start_time: ValueOrRange::Range([1.0, 3.0]),
            duration: ValueOrRange::Range([1.0, 3.0]),
        };
        let actor = make_actor("npc1", ActorRole::Npc, vec![lc]);
        let spec = make_spec(vec![actor]);
        let result = collect_lane_change_data(&spec, 50);
        let steps = &result["npc1"];
        assert_eq!(steps[0].start_step, 20);
        assert_eq!(steps[0].end_step, 40);
    }

    #[test]
    fn test_collect_no_lane_changes_not_in_result() {
        let actor = make_actor("npc1", ActorRole::Npc, vec![]);
        let spec = make_spec(vec![actor]);
        let result = collect_lane_change_data(&spec, 50);
        assert!(result.is_empty());
    }

    #[test]
    fn test_collect_pedestrian_filtered_out() {
        let lc = LaneChangeConfig {
            direction: LaneChangeDirection::Left,
            start_time: ValueOrRange::Value(1.0),
            duration: ValueOrRange::Value(2.0),
        };
        let actor = make_actor("ped1", ActorRole::Pedestrian, vec![lc]);
        let spec = make_spec(vec![actor]);
        let result = collect_lane_change_data(&spec, 50);
        assert!(result.is_empty());
    }

    #[test]
    fn test_collect_end_step_clamped_to_horizon() {
        let lc = LaneChangeConfig {
            direction: LaneChangeDirection::Left,
            start_time: ValueOrRange::Value(4.0),
            duration: ValueOrRange::Value(3.0),
        };
        let actor = make_actor("npc1", ActorRole::Npc, vec![lc]);
        let spec = make_spec(vec![actor]);
        let result = collect_lane_change_data(&spec, 50);
        assert_eq!(result["npc1"][0].end_step, 50);
    }

    #[test]
    fn test_collect_multiple_lane_changes_one_actor() {
        let lc1 = LaneChangeConfig {
            direction: LaneChangeDirection::Left,
            start_time: ValueOrRange::Value(1.0),
            duration: ValueOrRange::Value(1.0),
        };
        let lc2 = LaneChangeConfig {
            direction: LaneChangeDirection::Right,
            start_time: ValueOrRange::Value(3.0),
            duration: ValueOrRange::Value(1.0),
        };
        let actor = make_actor("npc1", ActorRole::Npc, vec![lc1, lc2]);
        let spec = make_spec(vec![actor]);
        let result = collect_lane_change_data(&spec, 50);
        let steps = &result["npc1"];
        assert_eq!(steps.len(), 2);
        assert_eq!(steps[0].direction, LaneChangeDirection::Left);
        assert_eq!(steps[0].start_step, 10);
        assert_eq!(steps[0].end_step, 20);
        assert_eq!(steps[1].direction, LaneChangeDirection::Right);
        assert_eq!(steps[1].start_step, 30);
        assert_eq!(steps[1].end_step, 40);
    }

    #[test]
    fn test_collect_multiple_actors() {
        let lc1 = LaneChangeConfig {
            direction: LaneChangeDirection::Left,
            start_time: ValueOrRange::Value(1.0),
            duration: ValueOrRange::Value(1.0),
        };
        let lc2 = LaneChangeConfig {
            direction: LaneChangeDirection::Right,
            start_time: ValueOrRange::Value(2.0),
            duration: ValueOrRange::Value(1.5),
        };
        let actor1 = make_actor("npc1", ActorRole::Npc, vec![lc1]);
        let actor2 = make_actor("npc2", ActorRole::Npc, vec![lc2]);
        let spec = make_spec(vec![actor1, actor2]);
        let result = collect_lane_change_data(&spec, 50);
        assert_eq!(result.len(), 2);
        assert!(result.contains_key("npc1"));
        assert!(result.contains_key("npc2"));
    }

    #[test]
    fn test_extract_real_fixed_value() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let solver = Solver::new();
            let x = Real::new_const("x");
            let val = Real::from_rational(7, 2);
            solver.assert(&x.eq(&val));
            assert_eq!(solver.check(), SatResult::Sat);
            let model = solver.get_model().unwrap();
            let result = extract_real(&model, &x).unwrap();
            assert!((result - 3.5).abs() < 1e-9);
        });
    }

    #[test]
    fn test_extract_real_integer_value() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let solver = Solver::new();
            let x = Real::new_const("x");
            let val = Real::from_rational(5, 1);
            solver.assert(&x.eq(&val));
            assert_eq!(solver.check(), SatResult::Sat);
            let model = solver.get_model().unwrap();
            let result = extract_real(&model, &x).unwrap();
            assert!((result - 5.0).abs() < 1e-9);
        });
    }

    #[test]
    fn test_extract_int_positive() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let solver = Solver::new();
            let x = Int::new_const("x");
            let val = Int::from_i64(42);
            solver.assert(&x.eq(&val));
            assert_eq!(solver.check(), SatResult::Sat);
            let model = solver.get_model().unwrap();
            let result = extract_int(&model, &x).unwrap();
            assert_eq!(result, 42);
        });
    }

    #[test]
    fn test_extract_int_zero() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let solver = Solver::new();
            let x = Int::new_const("x");
            let val = Int::from_i64(0);
            solver.assert(&x.eq(&val));
            assert_eq!(solver.check(), SatResult::Sat);
            let model = solver.get_model().unwrap();
            let result = extract_int(&model, &x).unwrap();
            assert_eq!(result, 0);
        });
    }

    #[test]
    fn test_y_proximity_sat_when_close() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let solver = Solver::new();
            let py1 = Real::new_const("py1");
            let py2 = Real::new_const("py2");
            solver.assert(&py1.eq(&Real::from_rational(10, 10)));
            solver.assert(&py2.eq(&Real::from_rational(20, 10)));
            solver.assert(&encode_y_proximity_constraint(&py1, &py2, 3.5));
            assert_eq!(solver.check(), SatResult::Sat);
        });
    }

    /// The function's contract is `|py1 - py2| < lane_width / 2`, and the two
    /// subtractions are what implement it. `py1 = 2.5, py2 = 1.0` separates the
    /// operators — with a 3.5 m lane width the threshold is 1.75, and the
    /// difference is 1.5 (same lane) while the sum is 3.5 and the quotient 2.5,
    /// both outside 1.75, so this case is SAT only for the real operator.
    #[test]
    fn test_y_proximity_pins_the_difference_not_the_sum_or_quotient() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let solver = Solver::new();
            let py1 = Real::new_const("py1");
            let py2 = Real::new_const("py2");
            solver.assert(&py1.eq(&real_from_f64(2.5)));
            solver.assert(&py2.eq(&real_from_f64(1.0)));
            solver.assert(&encode_y_proximity_constraint(&py1, &py2, 3.5));
            assert_eq!(
                solver.check(),
                SatResult::Sat,
                "|2.5 - 1.0| = 1.5 is inside half a 3.5 m lane width (1.75)"
            );
        });
    }

    /// The mirror image: the difference is outside the threshold while the
    /// quotient is inside it, so this is UNSAT only for the real operator.
    #[test]
    fn test_y_proximity_unsat_when_difference_is_wide_but_quotient_is_not() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let solver = Solver::new();
            let py1 = Real::new_const("py1");
            let py2 = Real::new_const("py2");
            solver.assert(&py1.eq(&real_from_f64(8.0)));
            solver.assert(&py2.eq(&real_from_f64(6.0)));
            solver.assert(&encode_y_proximity_constraint(&py1, &py2, 3.5));
            assert_eq!(
                solver.check(),
                SatResult::Unsat,
                "|8.0 - 6.0| = 2.0 is outside half a 3.5 m lane width (1.75), though 8/6 = 1.33 is not"
            );
        });
    }

    #[test]
    fn test_y_proximity_unsat_when_far() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let solver = Solver::new();
            let py1 = Real::new_const("py1");
            let py2 = Real::new_const("py2");
            solver.assert(&py1.eq(&Real::from_rational(0, 1)));
            solver.assert(&py2.eq(&Real::from_rational(50, 10)));
            solver.assert(&encode_y_proximity_constraint(&py1, &py2, 3.5));
            assert_eq!(solver.check(), SatResult::Unsat);
        });
    }

    #[test]
    fn test_same_lane_discrete_match_sat() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let solver = Solver::new();
            let lane1 = Int::new_const("lane1");
            let lane2 = Int::new_const("lane2");
            let py1 = Real::new_const("py1");
            let py2 = Real::new_const("py2");
            solver.assert(&lane1.eq(&Int::from_i64(2)));
            solver.assert(&lane2.eq(&Int::from_i64(2)));
            solver.assert(&py1.eq(&Real::from_rational(0, 1)));
            solver.assert(&py2.eq(&Real::from_rational(100, 1)));
            solver.assert(&encode_same_lane_constraint(
                &lane1, &lane2, &py1, &py2, 3.5,
            ));
            assert_eq!(solver.check(), SatResult::Sat);
        });
    }

    #[test]
    fn test_same_lane_proximity_match_sat() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let solver = Solver::new();
            let lane1 = Int::new_const("lane1");
            let lane2 = Int::new_const("lane2");
            let py1 = Real::new_const("py1");
            let py2 = Real::new_const("py2");
            solver.assert(&lane1.eq(&Int::from_i64(1)));
            solver.assert(&lane2.eq(&Int::from_i64(2)));
            solver.assert(&py1.eq(&Real::from_rational(10, 10)));
            solver.assert(&py2.eq(&Real::from_rational(20, 10)));
            solver.assert(&encode_same_lane_constraint(
                &lane1, &lane2, &py1, &py2, 3.5,
            ));
            assert_eq!(solver.check(), SatResult::Sat);
        });
    }

    #[test]
    fn test_same_lane_different_lanes_far_y_unsat() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let solver = Solver::new();
            let lane1 = Int::new_const("lane1");
            let lane2 = Int::new_const("lane2");
            let py1 = Real::new_const("py1");
            let py2 = Real::new_const("py2");
            solver.assert(&lane1.eq(&Int::from_i64(1)));
            solver.assert(&lane2.eq(&Int::from_i64(3)));
            solver.assert(&py1.eq(&Real::from_rational(0, 1)));
            solver.assert(&py2.eq(&Real::from_rational(50, 1)));
            solver.assert(&encode_same_lane_constraint(
                &lane1, &lane2, &py1, &py2, 3.5,
            ));
            assert_eq!(solver.check(), SatResult::Unsat);
        });
    }

    /// The exact predicate and its `f64` twin must return the same
    /// answer for every lane centre in the corpus's lane-width range —
    /// including the widths where `f64` subtraction of two lane centres
    /// undershoots (3.2 is the one that broke: `4.8 - 1.6` is
    /// 3.1999999999999997, so a bare `<` called adjacent lanes "same lane"
    /// while Z3, in exact rationals, did not).
    #[test]
    fn test_same_lane_f64_agrees_with_exact_at_every_lane_centre() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            for width_tenths in 25_i64..=45 {
                let w = width_tenths as f64 / 10.0;
                for l1 in 0_usize..4 {
                    for l2 in 0_usize..4 {
                        let c1 = l1 as f64 * w + w / 2.0;
                        let c2 = l2 as f64 * w + w / 2.0;

                        let solver = Solver::new();
                        let lane1 = Int::new_const("lane1");
                        let lane2 = Int::new_const("lane2");
                        let py1 = Real::new_const("py1");
                        let py2 = Real::new_const("py2");
                        solver.assert(&lane1.eq(&Int::from_i64(l1 as i64)));
                        solver.assert(&lane2.eq(&Int::from_i64(l2 as i64)));
                        // The exact lane centre, as the encoder pins it:
                        // lane * w + w/2, not the f64 rounding of the product.
                        solver.assert(&py1.eq(&(Real::from_int(&Int::from_i64(l1 as i64))
                            * real_from_f64(w)
                            + real_from_f64(w / 2.0))));
                        solver.assert(&py2.eq(&(Real::from_int(&Int::from_i64(l2 as i64))
                            * real_from_f64(w)
                            + real_from_f64(w / 2.0))));
                        solver.assert(&encode_same_lane_constraint(&lane1, &lane2, &py1, &py2, w));
                        let exact = solver.check() == SatResult::Sat;

                        assert_eq!(
                            exact,
                            same_lane_f64(l1, l2, c1, c2, w),
                            "lane_width {w}: lanes {l1} (py {c1}) and {l2} (py {c2}) — \
                             exact says {exact}, f64 disagrees"
                        );
                    }
                }
            }
        });
    }

    /// The boundary itself, stated as a test: the threshold is `lane_width / 2`,
    /// so exactly half a lane width apart is excluded and anything strictly
    /// inside is an overlap, on both sides of the tool.
    #[test]
    fn test_same_lane_f64_excludes_exactly_half_a_lane_width() {
        assert!(
            !same_lane_f64(0, 1, 1.6, 3.2, 3.2),
            "|3.2 - 1.6| = 1.6 is exactly half a lane width at 3.2 m: the excluded boundary"
        );
        assert!(
            !same_lane_f64(0, 1, 1.6, 4.8, 3.2),
            "|4.8 - 1.6| = 3.2 is a full lane width — adjacent lane centres, well outside"
        );
        assert!(
            same_lane_f64(0, 1, 1.6, 3.19, 3.2),
            "1 cm inside half a lane width is an overlap"
        );
        assert!(
            same_lane_f64(2, 2, 0.0, 100.0, 3.2),
            "a discrete lane match is same-lane regardless of py"
        );
    }

    #[test]
    fn test_collect_lane_change_data_filters_beyond_horizon() {
        // Lane change starts at 6.0s with time_step=0.5 → start_step = 12
        // With horizon=10, start_step > horizon so filter_map returns None
        let lc = LaneChangeConfig {
            direction: LaneChangeDirection::Right,
            start_time: ValueOrRange::Value(6.0),
            duration: ValueOrRange::Value(1.0),
        };
        let mut spec = make_spec(vec![make_actor("npc1", ActorRole::Npc, vec![lc])]);
        spec.time_step = 0.5;
        let result = collect_lane_change_data(&spec, 10);
        // Actor appears in result (has lane_change config) but vec is empty
        // because start_step = 6.0/0.5 = 12 > 10 (horizon)
        assert!(
            result["npc1"].is_empty(),
            "Lane change starting at step 12 should be filtered when horizon=10"
        );
    }

    // -----------------------------------------------------------------
    // encode_curve_speed_cap
    // -----------------------------------------------------------------

    /// The cap on the `left_turn` path of the T-junction (`w = 3.5`, `corner = 2`, arms of
    /// 50 m): the arc has the radius `R = 7.25` m, thus with 3 m/s² the cap is
    /// `sqrt(3 · 7.25) ≈ 4.66` m/s. Each row fixes `s` and `s_dot` at the steps 0 and 1; a
    /// `None` is free. A row is unsat if and only if the `s` interval of the two steps
    /// touches the arc and one of the two speeds is above the cap. On the lines no cap
    /// applies. The two last rows have no step on the arc: the actor enters the arc, or
    /// crosses all of it, between the two steps (SWJ-36).
    #[test]
    fn test_curve_speed_cap_bounds_the_speed_on_the_arc_only() {
        use crate::road::{compile, RoadNetwork};

        let graph = compile(&RoadNetwork::t_junction(3.5, 2.0, 50.0)).expect("compiles");
        let profile = graph
            .path("left_turn")
            .expect("left-turn path")
            .curvature_profile();
        let (arm, r, a_lat): (f64, f64, f64) = (50.0, 7.25, 3.0);
        let cap = (a_lat * r).sqrt();
        let arc_end = arm + r * std::f64::consts::FRAC_PI_2;
        // (what, s at the steps 0 and 1, s_dot at the steps 0 and 1, expected)
        let rows = [
            (
                "above the cap on the arc",
                [None, Some(arm + 5.0)],
                [None, Some(cap + 0.1)],
                SatResult::Unsat,
            ),
            (
                "below the cap on the arc",
                [None, Some(arm + 5.0)],
                [None, Some(cap - 0.1)],
                SatResult::Sat,
            ),
            (
                "above the cap at the arc end",
                [None, Some(arc_end)],
                [None, Some(cap + 0.1)],
                SatResult::Unsat,
            ),
            (
                "above the cap on the stem line",
                [None, Some(arm - 5.0)],
                [None, Some(cap + 10.0)],
                SatResult::Sat,
            ),
            (
                "above the cap on the north line",
                [None, Some(arm + 20.0)],
                [None, Some(cap + 10.0)],
                SatResult::Sat,
            ),
            (
                "above the cap on the stem line, then below the cap on the arc",
                [Some(arm - 1.0), Some(arm + 1.0)],
                [Some(cap + 1.0), Some(cap - 0.1)],
                SatResult::Unsat,
            ),
            (
                "above the cap over all of the arc in one step",
                [Some(arm - 1.0), Some(arc_end + 1.0)],
                [Some(cap + 10.0), Some(cap + 10.0)],
                SatResult::Unsat,
            ),
        ];
        for (what, s_values, s_dot_values, expected) in rows {
            let cfg = Config::new();
            z3::with_z3_config(&cfg, || {
                let solver = Solver::new();
                let s = [Real::new_const("s_0"), Real::new_const("s_1")];
                let s_dot = [Real::new_const("s_dot_0"), Real::new_const("s_dot_1")];
                for (vars, values) in [(&s, s_values), (&s_dot, s_dot_values)] {
                    for (var, value) in vars.iter().zip(values) {
                        if let Some(value) = value {
                            solver.assert(&var.eq(&real_from_f64(value)));
                        }
                    }
                }
                for rule in encode_curve_speed_cap(&s, &s_dot, &profile, a_lat) {
                    solver.assert(&rule);
                }
                assert_eq!(
                    solver.check(),
                    expected,
                    "{what}: s = {s_values:?}, s_dot = {s_dot_values:?}"
                );
            });
        }
    }
}
