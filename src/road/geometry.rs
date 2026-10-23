//! Lines and arcs in the world frame, with the closed-form map from `(s, d)` to a point.
//!
//! The `opendrive` 0.1.0+1.7.0 crate has the data model of a line and an arc
//! (`src/road/geometry/{line,arc,mod}.rs` of the crate), but its functions only read and write
//! XML. It has no map from `(s, t)` to `(x, y)`. Thus this module has its own.

/// A point `(x, y)` in the world frame, in metres.
pub(crate) type Point = (f64, f64);

/// A closed interval `[lo, hi]` of `s` or `d`, in metres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Interval {
    pub lo: f64,
    pub hi: f64,
}

impl Interval {
    pub fn new(lo: f64, hi: f64) -> Self {
        Self { lo, hi }
    }

    /// The centre of the interval.
    #[cfg_attr(
        not(test),
        expect(dead_code, reason = "stage 2 of the junction work uses this")
    )]
    pub fn mid(&self) -> f64 {
        0.5 * (self.lo + self.hi)
    }

    /// The smallest interval that holds `self` and `other`.
    pub fn hull(&self, other: Interval) -> Interval {
        Interval::new(self.lo.min(other.lo), self.hi.max(other.hi))
    }
}

/// A position and a heading (radians, counter-clockwise from `+x`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Pose {
    pub x: f64,
    pub y: f64,
    pub heading: f64,
}

/// A line (curvature 0) or an arc of constant curvature.
///
/// `s` runs from 0 at `start` to `length`. `d` is the lateral offset, positive to the left of
/// the direction of travel. A positive curvature turns left.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Segment {
    pub start: Pose,
    pub length: f64,
    pub curvature: f64,
}

impl Segment {
    pub fn line(x: f64, y: f64, heading: f64, length: f64) -> Self {
        Self {
            start: Pose { x, y, heading },
            length,
            curvature: 0.0,
        }
    }

    pub fn arc(x: f64, y: f64, heading: f64, length: f64, curvature: f64) -> Self {
        Self {
            start: Pose { x, y, heading },
            length,
            curvature,
        }
    }

    /// The point and the heading at `s`, in closed form. A value of `s` outside
    /// `[0, length]` extends the line or the circle.
    pub fn point_at(&self, s: f64) -> Pose {
        let Pose { x, y, heading: h } = self.start;
        let k = self.curvature;
        if k == 0.0 {
            Pose {
                x: x + s * h.cos(),
                y: y + s * h.sin(),
                heading: h,
            }
        } else {
            let h1 = h + k * s;
            Pose {
                x: x + (h1.sin() - h.sin()) / k,
                y: y - (h1.cos() - h.cos()) / k,
                heading: h1,
            }
        }
    }

    /// The point at `s` and the lateral offset `d`, with the heading of the segment at `s`.
    pub fn pose_at(&self, s: f64, d: f64) -> Pose {
        let p = self.point_at(s);
        Pose {
            x: p.x - d * p.heading.sin(),
            y: p.y + d * p.heading.cos(),
            heading: p.heading,
        }
    }

    pub fn offset_point(&self, s: f64, d: f64) -> Point {
        let p = self.pose_at(s, d);
        (p.x, p.y)
    }

    pub fn end(&self) -> Pose {
        self.point_at(self.length)
    }

    /// The part of the segment from `from` to `to`, as a segment of its own.
    pub fn sub(&self, from: f64, to: f64) -> Segment {
        Segment {
            start: self.point_at(from),
            length: to - from,
            curvature: self.curvature,
        }
    }

    /// The centre of the circle of an arc. `None` for a line.
    pub fn centre(&self) -> Option<Point> {
        let k = self.curvature;
        if k == 0.0 {
            return None;
        }
        let Pose { x, y, heading: h } = self.start;
        Some((x - h.sin() / k, y + h.cos() / k))
    }

    /// The radius of the circle at the lateral offset `d` of an arc: `1/|k| - sign(k)·d`.
    pub fn radius_at(&self, d: f64) -> f64 {
        1.0 / self.curvature.abs() - self.curvature.signum() * d
    }

    /// The inverse of [`Self::offset_point`] for a point near the segment: `(s, d)`.
    ///
    /// For an arc, `s` is the angle about the centre, unwrapped around the middle of the
    /// arc, divided by the curvature.
    pub fn local(&self, point: Point) -> (f64, f64) {
        let start = self.start;
        match self.centre() {
            None => {
                let (dx, dy) = (point.0 - start.x, point.1 - start.y);
                let (sin, cos) = start.heading.sin_cos();
                (dx * cos + dy * sin, -dx * sin + dy * cos)
            }
            Some(centre) => {
                let curvature = self.curvature;
                let sigma = curvature.signum();
                let (vx, vy) = (point.0 - centre.0, point.1 - centre.1);
                let offset = sigma * (1.0 / curvature.abs() - vx.hypot(vy));
                let heading = (sigma * vx).atan2(-sigma * vy);
                let half_sweep = 0.5 * curvature * self.length;
                let delta = wrap_angle(heading - start.heading - half_sweep) + half_sweep;
                (delta / curvature, offset)
            }
        }
    }
}

/// The angle in `(-π, π]`.
fn wrap_angle(a: f64) -> f64 {
    use std::f64::consts::{PI, TAU};
    let w = a.rem_euclid(TAU);
    if w > PI {
        w - TAU
    } else {
        w
    }
}
