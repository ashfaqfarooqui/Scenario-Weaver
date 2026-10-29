//! Conflict zones: the `s` interval where the lane band of one path overlaps the lane band
//! of another path. Actor size is not part of a zone (stage 2 adds it).
//!
//! A path is cut into cells: one reference segment and one lane band, with an arc sweep of
//! at most 90°. For a pair of cells `(a, b)`, the zone on `a` is the set of `s` where the
//! cross-section of `a` (the segment of all `d` of its band at that `s`) meets the open
//! band of `b`.
//!
//! The ends of that set are where the cross-section of `a` passes an extreme point of the
//! overlap of the two bands. Such a point is a crossing of two boundary curves (lines and
//! circles), or a point of a circle where `s` of `a` is stationary. This module computes all
//! these points in closed form, cuts the `s` range of `a` at them, and tests the middle of
//! each piece. Thus each zone end is a closed-form value, not the result of a search.
//!
//! The test of the middle uses bands that are smaller by [`MARGIN`]. Two bands that only
//! touch along an edge (two adjacent lanes) thus do not make a zone.

use std::f64::consts::FRAC_PI_2;

use super::geometry::{Interval, Point, Segment};
use super::Path;

/// The amount by which the band of `b` gets smaller for the test of the middle of a piece.
const MARGIN: f64 = 1e-6;

/// A line and a circle (or two circles) with a squared half-chord below this value touch at
/// one point. This removes the two near-equal roots that rounding gives at a tangent point.
const TANGENT_TOL: f64 = 1e-12;

/// One reference segment of a path, with one lane band across it.
#[derive(Debug, Clone, Copy)]
pub(super) struct Cell {
    seg: Segment,
    /// The `s` of the path at the start of `seg`.
    s0: f64,
    d: Interval,
}

/// The cells of a path.
pub(super) fn cells(path: &Path) -> Vec<Cell> {
    let mut out = Vec::new();
    let mut start = 0.0;
    for seg in &path.reference {
        let end = start + seg.length;
        for lane in &path.lanes {
            let lo = start.max(lane.s.lo);
            let hi = end.min(lane.s.hi);
            if hi > lo {
                push_cells(seg.sub(lo - start, hi - start), lo, lane.d, &mut out);
            }
        }
        start = end;
    }
    out
}

/// Push `seg` as cells with an arc sweep of at most 90°. With that limit, the sector of an
/// arc is the intersection of two half-planes.
fn push_cells(seg: Segment, s0: f64, d: Interval, out: &mut Vec<Cell>) {
    let pieces = ((seg.curvature.abs() * seg.length) / FRAC_PI_2)
        .ceil()
        .max(1.0) as usize;
    let step = seg.length / pieces as f64;
    for k in 0..pieces {
        let from = k as f64 * step;
        out.push(Cell {
            seg: seg.sub(from, from + step),
            s0: s0 + from,
            d,
        });
    }
}

/// The zone on each of two paths, as the hull of all overlaps of their cells. `None` if the
/// bands do not overlap.
pub(super) fn overlap(a: &[Cell], b: &[Cell]) -> Option<(Interval, Interval)> {
    let mut zone_a: Option<Interval> = None;
    let mut zone_b: Option<Interval> = None;
    for ca in a {
        for cb in b {
            if let Some(i) = covered(ca, cb) {
                zone_a = Some(zone_a.map_or(i, |z| z.hull(i)));
            }
            if let Some(i) = covered(cb, ca) {
                zone_b = Some(zone_b.map_or(i, |z| z.hull(i)));
            }
        }
    }
    Some((zone_a?, zone_b?))
}

/// The hull, in `s` of the path of `a`, of the cross-sections of `a` that meet the band of `b`.
fn covered(a: &Cell, b: &Cell) -> Option<Interval> {
    let len = a.seg.length;
    let mut cuts: Vec<f64> = candidates(a, b)
        .into_iter()
        .map(|p| a.seg.local(p).0)
        .filter(|s| *s > 0.0 && *s < len)
        .collect();
    cuts.push(0.0);
    cuts.push(len);
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|x, y| (*x - *y).abs() < 1e-12);

    let mut hull: Option<Interval> = None;
    for piece in cuts.windows(2) {
        let mid = 0.5 * (piece[0] + piece[1]);
        let from = a.seg.offset_point(mid, a.d.lo);
        let to = a.seg.offset_point(mid, a.d.hi);
        if segment_meets(from, to, b) {
            let i = Interval::new(a.s0 + piece[0], a.s0 + piece[1]);
            hull = Some(hull.map_or(i, |h| h.hull(i)));
        }
    }
    hull
}

#[derive(Debug, Clone, Copy)]
enum Curve {
    /// The infinite line through `p` with the unit direction `dir`.
    Line {
        p: Point,
        dir: Point,
    },
    Circle {
        c: Point,
        r: f64,
    },
}

/// The four boundary curves of a cell: the two ends (`s` constant) and the two sides
/// (`d` constant).
fn boundary(cell: &Cell) -> [Curve; 4] {
    let seg = &cell.seg;
    let end = |s: f64| {
        let p = seg.point_at(s);
        Curve::Line {
            p: (p.x, p.y),
            dir: (-p.heading.sin(), p.heading.cos()),
        }
    };
    let side = |d: f64| match seg.centre() {
        None => {
            let h = seg.start.heading;
            Curve::Line {
                p: seg.offset_point(0.0, d),
                dir: (h.cos(), h.sin()),
            }
        }
        Some(c) => Curve::Circle {
            c,
            r: seg.radius_at(d),
        },
    };
    [end(0.0), end(seg.length), side(cell.d.lo), side(cell.d.hi)]
}

/// The points where `s` of either cell can start or stop to meet the other cell.
fn candidates(a: &Cell, b: &Cell) -> Vec<Point> {
    let curves: Vec<Curve> = boundary(a).into_iter().chain(boundary(b)).collect();
    let mut points = Vec::new();
    for (i, first) in curves.iter().enumerate() {
        for second in &curves[i + 1..] {
            points.extend(intersect(first, second));
        }
    }
    for (cell, other) in [(a, b), (b, a)] {
        for curve in boundary(other) {
            if let Curve::Circle { c, r } = curve {
                points.extend(stationary(cell, c, r));
            }
        }
    }
    points
}

/// The points of the circle `(c, r)` where `s` of `cell` is stationary.
fn stationary(cell: &Cell, c: Point, r: f64) -> Vec<Point> {
    match cell.seg.centre() {
        // `s` of a line is the projection on its direction: stationary at the two ends of
        // the diameter along that direction.
        None => {
            let h = cell.seg.start.heading;
            let dir = (h.cos(), h.sin());
            vec![
                (c.0 + r * dir.0, c.1 + r * dir.1),
                (c.0 - r * dir.0, c.1 - r * dir.1),
            ]
        }
        // `s` of an arc is the angle about its centre: stationary where the circle is
        // tangent to a ray from that centre. With `n = |c - centre|` and
        // `u = (c - centre) / n`, the two tangent points are
        // `c - (r²/n)·u ± (r·sqrt(n² - r²)/n)·u⊥`. If the centre is on or in the circle,
        // no ray is tangent to it.
        Some(centre) => {
            let (dx, dy) = (c.0 - centre.0, c.1 - centre.1);
            let n = dx.hypot(dy);
            if n <= r {
                return Vec::new();
            }
            let u = (dx / n, dy / n);
            let back = r * r / n;
            let foot = (c.0 - back * u.0, c.1 - back * u.1);
            chord(foot, (-u.1, u.0), r * r * (n * n - r * r) / (n * n))
        }
    }
}

fn intersect(first: &Curve, second: &Curve) -> Vec<Point> {
    match (*first, *second) {
        (Curve::Line { p, dir }, Curve::Line { p: q, dir: e }) => {
            let det = cross(dir, e);
            if det.abs() < 1e-12 {
                return Vec::new();
            }
            let t = cross((q.0 - p.0, q.1 - p.1), e) / det;
            vec![(p.0 + t * dir.0, p.1 + t * dir.1)]
        }
        (Curve::Line { p, dir }, Curve::Circle { c, r })
        | (Curve::Circle { c, r }, Curve::Line { p, dir }) => {
            let t = (c.0 - p.0) * dir.0 + (c.1 - p.1) * dir.1;
            let foot = (p.0 + t * dir.0, p.1 + t * dir.1);
            let dist2 = (c.0 - foot.0).powi(2) + (c.1 - foot.1).powi(2);
            chord(foot, dir, r * r - dist2)
        }
        (Curve::Circle { c, r }, Curve::Circle { c: k, r: q }) => {
            let (dx, dy) = (k.0 - c.0, k.1 - c.1);
            let dist = dx.hypot(dy);
            if dist == 0.0 {
                return Vec::new();
            }
            let u = (dx / dist, dy / dist);
            let along = (r * r - q * q + dist * dist) / (2.0 * dist);
            let foot = (c.0 + along * u.0, c.1 + along * u.1);
            chord(foot, (-u.1, u.0), r * r - along * along)
        }
    }
}

/// The points at `±sqrt(half2)` from `foot` along `dir`.
fn chord(foot: Point, dir: Point, half2: f64) -> Vec<Point> {
    if half2 < -TANGENT_TOL {
        Vec::new()
    } else if half2 <= TANGENT_TOL {
        vec![foot]
    } else {
        let h = half2.sqrt();
        vec![
            (foot.0 + h * dir.0, foot.1 + h * dir.1),
            (foot.0 - h * dir.0, foot.1 - h * dir.1),
        ]
    }
}

fn cross(a: Point, b: Point) -> f64 {
    a.0 * b.1 - a.1 * b.0
}

/// A union of open intervals of the parameter `t`.
type Set = Vec<(f64, f64)>;

fn meet(a: &Set, b: &Set) -> Set {
    let mut out = Vec::new();
    for &(a0, a1) in a {
        for &(b0, b1) in b {
            let (lo, hi) = (a0.max(b0), a1.min(b1));
            if lo < hi {
                out.push((lo, hi));
            }
        }
    }
    out
}

/// The `t` where `lo < f0 + t·(f1 - f0) < hi`.
fn linear_between(f0: f64, f1: f64, lo: f64, hi: f64) -> Set {
    let df = f1 - f0;
    if df == 0.0 {
        return if lo < f0 && f0 < hi {
            vec![(f64::NEG_INFINITY, f64::INFINITY)]
        } else {
            Vec::new()
        };
    }
    let (t0, t1) = ((lo - f0) / df, (hi - f0) / df);
    vec![(t0.min(t1), t0.max(t1))]
}

/// The `t` where `|v0 + t·e|` is in `(r_in, r_out)`.
fn radius_between(v0: Point, e: Point, r_in: f64, r_out: f64) -> Set {
    let qa = e.0 * e.0 + e.1 * e.1;
    let qb = 2.0 * (v0.0 * e.0 + v0.1 * e.1);
    let qc = v0.0 * v0.0 + v0.1 * v0.1;
    let roots = |r: f64| {
        let disc = qb * qb - 4.0 * qa * (qc - r * r);
        (disc > 0.0).then(|| {
            let s = disc.sqrt();
            ((-qb - s) / (2.0 * qa), (-qb + s) / (2.0 * qa))
        })
    };
    let inside = match roots(r_out) {
        Some(i) => vec![i],
        None => return Vec::new(),
    };
    let outside = match roots(r_in.max(0.0)) {
        Some((t0, t1)) => vec![(f64::NEG_INFINITY, t0), (t1, f64::INFINITY)],
        None => vec![(f64::NEG_INFINITY, f64::INFINITY)],
    };
    meet(&inside, &outside)
}

/// True if the closed segment from `p0` to `p1` meets the band of `cell`, made smaller by
/// [`MARGIN`] on each side.
fn segment_meets(p0: Point, p1: Point, cell: &Cell) -> bool {
    let seg = &cell.seg;
    let (s_lo, s_hi) = (MARGIN, seg.length - MARGIN);
    let (d_lo, d_hi) = (cell.d.lo + MARGIN, cell.d.hi - MARGIN);
    if s_lo >= s_hi || d_lo >= d_hi {
        return false;
    }
    let mut set: Set = vec![(0.0, 1.0)];
    match seg.centre() {
        None => {
            let (s0, d0) = seg.local(p0);
            let (s1, d1) = seg.local(p1);
            set = meet(&set, &linear_between(s0, s1, s_lo, s_hi));
            set = meet(&set, &linear_between(d0, d1, d_lo, d_hi));
        }
        Some(c) => {
            let v0 = (p0.0 - c.0, p0.1 - c.1);
            let v1 = (p1.0 - c.0, p1.1 - c.1);
            let e = (v1.0 - v0.0, v1.1 - v0.1);
            let (r0, r1) = (seg.radius_at(d_lo), seg.radius_at(d_hi));
            set = meet(&set, &radius_between(v0, e, r0.min(r1), r0.max(r1)));
            // The sector between the rays from the centre to `s_lo` and to `s_hi`.
            let sigma = seg.curvature.signum();
            let ray = |s: f64| {
                let p = seg.point_at(s);
                (p.x - c.0, p.y - c.1)
            };
            let (g_lo, g_hi) = (ray(s_lo), ray(s_hi));
            set = meet(
                &set,
                &linear_between(
                    sigma * cross(g_lo, v0),
                    sigma * cross(g_lo, v1),
                    0.0,
                    f64::INFINITY,
                ),
            );
            set = meet(
                &set,
                &linear_between(
                    sigma * cross(v0, g_hi),
                    sigma * cross(v1, g_hi),
                    0.0,
                    f64::INFINITY,
                ),
            );
        }
    }
    !set.is_empty()
}
