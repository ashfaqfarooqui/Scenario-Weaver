//! Shared visualization utilities for GIF and SVG exporters.
//!
//! Contains common logic for viewport computation, actor color mapping, and
//! projection into pixel/canvas space.
//!
//! `svg_visualizer.rs` and `gif_animator.rs` render the same trajectory data
//! into two different targets (an SVG `&str` colour and an `image::Rgb<u8>`
//! pixel, an `f64` and an `i32` coordinate space). Every value with visual
//! meaning is defined exactly once here, in a representation-neutral form,
//! and each renderer adapts it to its own type at the call site rather than
//! keeping a second copy of the literal.

use crate::dsl::types::RoadSpec;
use crate::road::{compile, PairRelation, RoadNetwork, Segment, Zone};
use crate::scenario::model::{ActorTrajectory, Scenario, State, ValidationInfo};

/// A colour defined once, in both forms its two consumers need:
/// an SVG hex string and an `[u8; 3]` RGB triple (the `image` crate's `Rgb<u8>`
/// is just `Rgb([u8; 3])`, so callers construct it with one wrapping step).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ColorDef {
    pub hex: &'static str,
    pub rgb: [u8; 3],
}

// The full visualization palette. Every colour used by either renderer is
// defined here exactly once; `svg_visualizer.rs` reads `.hex`, `gif_animator.rs`
// reads `.rgb`. Do not add a colour to either renderer directly.
pub const COLOR_EGO: ColorDef = ColorDef {
    hex: "#4CAF50",
    rgb: [76, 175, 80],
};
pub const COLOR_NPC: ColorDef = ColorDef {
    hex: "#2196F3",
    rgb: [33, 150, 243],
};
pub const COLOR_PEDESTRIAN: ColorDef = ColorDef {
    hex: "#FF9800",
    rgb: [255, 152, 0],
};
pub const COLOR_VIOLATION: ColorDef = ColorDef {
    hex: "#F44336",
    rgb: [244, 67, 54],
};
pub const COLOR_EGO_PATH: ColorDef = ColorDef {
    hex: "#8BC34A",
    rgb: [139, 195, 74],
};
pub const COLOR_NPC_PATH: ColorDef = ColorDef {
    hex: "#64B5F6",
    rgb: [100, 181, 246],
};
pub const COLOR_PEDESTRIAN_PATH: ColorDef = ColorDef {
    hex: "#FFB74D",
    rgb: [255, 183, 77],
};
pub const COLOR_ROAD: ColorDef = ColorDef {
    hex: "#2A2A2A",
    rgb: [42, 42, 42],
};
pub const COLOR_LANE_MARKING: ColorDef = ColorDef {
    hex: "#FFFFFF",
    rgb: [255, 255, 255],
};
pub const COLOR_TEXT: ColorDef = ColorDef {
    hex: "#333333",
    rgb: [51, 51, 51],
};
/// The fill of a conflict zone, drawn over the road surface with [`ZONE_OPACITY`].
pub const COLOR_CONFLICT_ZONE: ColorDef = ColorDef {
    hex: "#9C27B0",
    rgb: [156, 39, 176],
};
pub const COLOR_BACKGROUND: ColorDef = ColorDef {
    hex: "#F5F5F5",
    rgb: [245, 245, 245],
};

/// The opacity of the fill of a conflict zone, in both formats.
pub const ZONE_OPACITY: f32 = 0.45;

/// Vehicle marker footprint, in canvas/pixel units, shared by both renderers.
pub const VEHICLE_LENGTH: u32 = 12;
pub const VEHICLE_WIDTH: u32 = 6;

/// The smallest extent of a junction view on each axis, in metres.
const MIN_JUNCTION_SPAN: f64 = 20.0;

/// Viewport bounds computed from scenario trajectory data.
///
/// Used by both GIF and SVG visualizers to determine coordinate transformations.
#[derive(Debug, Clone)]
pub struct ViewportBounds {
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
}

impl ViewportBounds {
    /// Compute viewport bounds from all actor trajectories in a scenario.
    ///
    /// A straight road includes its extent. A junction holds the actors and the conflict zones
    /// only. Both have 10% padding on all sides.
    pub fn from_scenario(scenario: &Scenario) -> Self {
        let (mut x_min, mut x_max, mut y_min, mut y_max) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);

        for actor in &scenario.actors {
            for state in &actor.states {
                x_min = x_min.min(state.position().x);
                x_max = x_max.max(state.position().x);
                y_min = y_min.min(state.position().y);
                y_max = y_max.max(state.position().y);
            }
        }

        if scenario.road.as_straight().is_none() {
            // A junction view holds the actors and the conflict zones only. The lane outlines
            // are clipped to the view.
            for (x, y) in conflict_zones(scenario)
                .iter()
                .flat_map(|zone| &zone.points)
            {
                x_min = x_min.min(*x);
                x_max = x_max.max(*x);
                y_min = y_min.min(*y);
                y_max = y_max.max(*y);
            }
            // A view with no extent on one axis (one actor that does not move, no zone) has no
            // scale. Give each axis at least `MIN_JUNCTION_SPAN`, around its centre.
            for (lo, hi) in [(&mut x_min, &mut x_max), (&mut y_min, &mut y_max)] {
                let missing = MIN_JUNCTION_SPAN - (*hi - *lo);
                if missing > 0.0 {
                    *lo -= missing / 2.0;
                    *hi += missing / 2.0;
                }
            }
        } else {
            // Include road extent in bounds to ensure all lanes are visible
            y_min = y_min.min(0.0);
            let road = scenario.road.expect_straight();
            y_max = y_max.max(road.num_lanes as f64 * road.lane_width);
        }

        // Add padding (10% on each side)
        let x_range = x_max - x_min;
        let y_range = y_max - y_min;
        x_min -= x_range * 0.1;
        x_max += x_range * 0.1;
        y_min -= y_range * 0.1;
        y_max += y_range * 0.1;

        Self {
            x_min,
            x_max,
            y_min,
            y_max,
        }
    }

    /// Width of the viewport
    pub fn width(&self) -> f64 {
        self.x_max - self.x_min
    }

    /// Height of the viewport
    pub fn height(&self) -> f64 {
        self.y_max - self.y_min
    }
}

/// The smallest PET of the scenario in seconds, or `None` if no pair has a PET. The SVG header
/// and the GIF overlay show it for a scenario with crossing paths (see [`shows_pet`]).
pub(crate) fn smallest_pet(validation: &ValidationInfo) -> Option<f64> {
    validation
        .pet
        .iter()
        .filter_map(|pair| pair.seconds)
        .reduce(f64::min)
}

/// True if the SVG header and the GIF overlay show PET, false if they show TTC and distance.
///
/// The relation of the paths of each actor pair decides ([`crate::road::LaneGraph::relation`]).
/// A pair that has a shared frame (`Parallel`, `Merge`, `Opposing`) has a TTC and a distance.
/// A `Crossing` pair has only a PET. On a junction, PET is shown if no pair has a shared frame.
/// A straight road shows TTC and distance.
pub(crate) fn shows_pet(scenario: &Scenario) -> bool {
    let RoadSpec::TJunction(junction) = &scenario.road else {
        return false;
    };
    let Ok(graph) = compile(&RoadNetwork::t_junction(
        junction.lane_width,
        junction.corner,
        junction.arm_length,
    )) else {
        return false;
    };
    for (i, a) in scenario.actors.iter().enumerate() {
        for b in &scenario.actors[i + 1..] {
            for path_a in paths_of(a) {
                for path_b in paths_of(b) {
                    if graph
                        .relation(path_a, path_b)
                        .is_some_and(PairRelation::has_shared_frame)
                    {
                        return false;
                    }
                }
            }
        }
    }
    true
}

/// The frame delay of a GIF in centiseconds. One frame covers `time_step * frame_skip` seconds of
/// scenario time, so the GIF plays in real time. The GIF format stores whole centiseconds, so
/// the result is rounded and is at least 1.
pub(crate) fn gif_frame_delay_cs(time_step: f64, frame_skip: usize) -> u16 {
    (time_step * frame_skip as f64 * 100.0)
        .round()
        .clamp(1.0, u16::MAX as f64) as u16
}

/// Points on an arc of a lane edge. A line needs only its two ends.
const ARC_POINTS: usize = 16;

/// A lane of a junction as a closed polyline in world coordinates.
pub(crate) struct LaneOutline {
    pub id: String,
    pub points: Vec<(f64, f64)>,
}

/// The outline of each lane of a `t_junction` road, a closed
/// polyline in world coordinates: the left edge in the direction of travel, then the right edge back.
/// The order is the order of the lanes of the road network.
/// Arcs are polylines of [`ARC_POINTS`] segments. The result is `None` for a straight road.
///
/// The lanes are those of [`RoadNetwork::t_junction`], which the lane graph compiles
/// unchanged. This function needs no compiled graph, so it cannot fail.
pub(crate) fn junction_lane_outlines(road: &RoadSpec) -> Option<Vec<LaneOutline>> {
    let RoadSpec::TJunction(junction) = road else {
        return None;
    };
    let RoadNetwork::Lanes(network) =
        RoadNetwork::t_junction(junction.lane_width, junction.corner, junction.arm_length)
    else {
        unreachable!("the t_junction preset is a lane network");
    };
    let edge = |centreline: &[Segment], d: f64| -> Vec<(f64, f64)> {
        let mut points = Vec::new();
        for segment in centreline {
            let steps = if segment.curvature == 0.0 {
                1
            } else {
                ARC_POINTS
            };
            for i in 0..=steps {
                points.push(segment.offset_point(segment.length * i as f64 / steps as f64, d));
            }
        }
        points
    };
    Some(
        network
            .lanes
            .iter()
            .map(|lane| {
                let mut outline = edge(&lane.centreline, lane.width / 2.0);
                let mut right = edge(&lane.centreline, -lane.width / 2.0);
                right.reverse();
                outline.extend(right);
                LaneOutline {
                    id: lane.id.clone(),
                    points: outline,
                }
            })
            .collect(),
    )
}

/// A conflict zone of one path as a closed polyline in world coordinates.
pub(crate) struct ConflictZonePolygon {
    /// The id of the path that holds the zone. A second zone on one path gets the suffix `_2`,
    /// `_3` and so on.
    pub id: String,
    pub points: Vec<(f64, f64)>,
}

/// The conflict zones of the paths that the actors of `scenario` use, one polygon for each
/// zone. For each pair of actors, the lane graph of the road gives the relation of each pair
/// of their paths. A `Crossing` relation gives a zone on each path. The polygon is the
/// lane band of the path over the `s` interval of the zone, with the edges sampled in
/// [`ARC_POINTS`] steps. A zone that two pairs share gives one polygon. The result is empty for
/// a straight road, whose paths are `Parallel` or `Opposing`, and for a scenario with no
/// path states.
pub(crate) fn conflict_zones(scenario: &Scenario) -> Vec<ConflictZonePolygon> {
    let RoadSpec::TJunction(junction) = &scenario.road else {
        return Vec::new();
    };
    let Ok(graph) = compile(&RoadNetwork::t_junction(
        junction.lane_width,
        junction.corner,
        junction.arm_length,
    )) else {
        return Vec::new();
    };
    let mut zones: Vec<(String, Zone)> = Vec::new();
    for (i, a) in scenario.actors.iter().enumerate() {
        for b in &scenario.actors[i + 1..] {
            for path_a in paths_of(a) {
                for path_b in paths_of(b) {
                    let Some(PairRelation::Crossing { zone_a, zone_b }) =
                        graph.relation(path_a, path_b)
                    else {
                        continue;
                    };
                    for (path, zone) in [(path_a, zone_a), (path_b, zone_b)] {
                        if !zones.iter().any(|(p, z)| p == path && z == zone) {
                            zones.push((path.to_string(), zone.clone()));
                        }
                    }
                }
            }
        }
    }
    let mut polygons: Vec<ConflictZonePolygon> = Vec::new();
    for (i, (path_id, zone)) in zones.iter().enumerate() {
        let Some(path) = graph.path(path_id) else {
            continue;
        };
        let edge = |pick: fn(&crate::road::Interval) -> f64| -> Vec<(f64, f64)> {
            (0..=ARC_POINTS)
                .filter_map(|i| {
                    let s = zone.s.lo + (zone.s.hi - zone.s.lo) * i as f64 / ARC_POINTS as f64;
                    let d = pick(&path.d_band(s)?);
                    let pose = path.to_world(s, d);
                    Some((pose.x, pose.y))
                })
                .collect()
        };
        let mut points = edge(|band| band.hi);
        let mut right = edge(|band| band.lo);
        right.reverse();
        points.extend(right);
        let repeats = zones[..i].iter().filter(|(p, _)| p == path_id).count();
        let id = if repeats == 0 {
            path_id.clone()
        } else {
            format!("{path_id}_{}", repeats + 1)
        };
        polygons.push(ConflictZonePolygon { id, points });
    }
    polygons
}

/// The ids of the paths in the states of `actor`, in order of first use.
fn paths_of(actor: &ActorTrajectory) -> Vec<&str> {
    let mut paths: Vec<&str> = Vec::new();
    for frenet in actor
        .states
        .iter()
        .filter_map(|state| state.frenet.as_ref())
    {
        if !paths.contains(&frenet.path.as_str()) {
            paths.push(&frenet.path);
        }
    }
    paths
}

/// Actor role classification for color assignment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ActorVisualRole {
    Ego,
    Npc,
    Pedestrian,
}

/// Determine an actor's visual role from its `role` field.
///
/// Keys off the actor's declared role ("ego" / "npc" / "pedestrian",
/// case-insensitive), **not** the actor id. An id is free text chosen by the
/// scenario author — an actor named `npc_ego_follower` has "ego" as an id
/// substring while its role is `"npc"`; classifying by id substring drew it
/// green (as ego) while every other exporter tagged it NPC from its role.
/// Classifying by role keeps the visualizers consistent with
/// `openlabel_exporter.rs`, which has always read `actor.role`.
pub fn classify_actor(role: &str) -> ActorVisualRole {
    match role.to_lowercase().as_str() {
        "ego" => ActorVisualRole::Ego,
        "pedestrian" => ActorVisualRole::Pedestrian,
        _ => ActorVisualRole::Npc,
    }
}

/// Scenario-space-to-render-space affine projection, shared by both
/// renderers. `x_scale`/`y_scale` map scenario metres to canvas units.
///
/// An upright view anchors at `x_min` (left edge) and `y_max` (top edge): increasing scenario
/// `y` moves toward the canvas top. A turned view (`turned`) is the upright view turned 90
/// degrees clockwise, with no mirror: world north points to the right of the canvas and world
/// east points down. It anchors at `y_min` (left edge) and `x_min` (top edge).
#[derive(Debug, Clone, Copy)]
pub struct Projection {
    pub x_min: f64,
    pub y_min: f64,
    pub y_max: f64,
    pub x_scale: f64,
    pub y_scale: f64,
    pub turned: bool,
}

impl Projection {
    /// Build a projection that maps `bounds` onto a `drawable_width` x
    /// `drawable_height` render-space rectangle anchored at the caller's own
    /// origin (margins differ between the SVG and GIF canvases, so the
    /// origin is supplied at transform time, not baked in here).
    pub fn new(bounds: &ViewportBounds, drawable_width: f64, drawable_height: f64) -> Self {
        Self {
            x_min: bounds.x_min,
            y_min: bounds.y_min,
            y_max: bounds.y_max,
            x_scale: drawable_width / bounds.width(),
            y_scale: drawable_height / bounds.height(),
            turned: false,
        }
    }

    /// Like [`Projection::new`], but with one scale for both axes, so that a lane keeps its
    /// shape. The scale is the smaller of the two. The drawing is in the centre of the free
    /// axis: the unused width (or height) is split in two equal margins.
    pub fn new_uniform(bounds: &ViewportBounds, drawable_width: f64, drawable_height: f64) -> Self {
        let projection = Self::new(bounds, drawable_width, drawable_height);
        let scale = projection.x_scale.min(projection.y_scale);
        let free_width = drawable_width / scale - bounds.width();
        let free_height = drawable_height / scale - bounds.height();
        Self {
            x_min: bounds.x_min - free_width / 2.0,
            y_max: bounds.y_max + free_height / 2.0,
            x_scale: scale,
            y_scale: scale,
            ..projection
        }
    }

    /// Like [`Projection::new_uniform`], but the view is turned 90 degrees clockwise: world north
    /// points to the right and world east points down. The `y` range of `bounds` runs along the
    /// canvas width and the `x` range runs along the canvas height.
    pub fn new_turned(bounds: &ViewportBounds, drawable_width: f64, drawable_height: f64) -> Self {
        let scale = (drawable_width / bounds.height()).min(drawable_height / bounds.width());
        let free_width = drawable_width / scale - bounds.height();
        let free_height = drawable_height / scale - bounds.width();
        Self {
            x_min: bounds.x_min - free_height / 2.0,
            y_min: bounds.y_min - free_width / 2.0,
            y_max: bounds.y_max,
            x_scale: scale,
            y_scale: scale,
            turned: true,
        }
    }

    /// The projection of a road: the straight road fills the canvas. A junction keeps one scale
    /// on both axes, and turns the view if its bounds are taller than wide.
    pub(crate) fn for_road(
        road: &RoadSpec,
        bounds: &ViewportBounds,
        drawable_width: f64,
        drawable_height: f64,
    ) -> Self {
        if road.as_straight().is_some() {
            Self::new(bounds, drawable_width, drawable_height)
        } else if bounds.height() > bounds.width() {
            Self::new_turned(bounds, drawable_width, drawable_height)
        } else {
            Self::new_uniform(bounds, drawable_width, drawable_height)
        }
    }

    /// Map a scenario-space `(x, y)` into render space, offset from
    /// `(origin_x, origin_y)`.
    pub fn transform(&self, x: f64, y: f64, origin_x: f64, origin_y: f64) -> (f64, f64) {
        if self.turned {
            return (
                origin_x + (y - self.y_min) * self.x_scale,
                origin_y + (x - self.x_min) * self.y_scale,
            );
        }
        let out_x = origin_x + (x - self.x_min) * self.x_scale;
        // Flip Y-axis: higher scenario Y should be at the top (lower render Y).
        let out_y = origin_y + (self.y_max - y) * self.y_scale;
        (out_x, out_y)
    }

    /// Map a scenario-space direction `(dx, dy)` into a render-space direction of the same
    /// length. Use it for a heading arrow.
    pub fn direction(&self, dx: f64, dy: f64) -> (f64, f64) {
        if self.turned {
            (dy, dx)
        } else {
            (dx, -dy)
        }
    }
}

/// The heading of a vehicle in the world frame (radians, counter-clockwise from `+x`). It is
/// the heading of the Frenet state. A state with no Frenet part gives the direction of its
/// velocity, and `0` if the vehicle does not move.
pub fn vehicle_heading(state: &State) -> f64 {
    if let Some(frenet) = &state.frenet {
        return frenet.heading;
    }
    let velocity = state.velocity();
    if velocity.speed() < 1e-9 {
        0.0
    } else {
        velocity.vy.atan2(velocity.vx)
    }
}

/// The four corners of a vehicle rectangle on the canvas, in the order front left, front right,
/// rear right, rear left. `center` is the position of the vehicle on the canvas and `heading`
/// is its world heading. The long side of the rectangle lies along the heading, also on a
/// turned view.
pub fn vehicle_corners(
    projection: &Projection,
    center: (f64, f64),
    heading: f64,
) -> [(f64, f64); 4] {
    let (ux, uy) = projection.direction(heading.cos(), heading.sin());
    // The right side of the heading on the canvas, with the y axis down.
    let (vx, vy) = (-uy, ux);
    let half_length = f64::from(VEHICLE_LENGTH) / 2.0;
    let half_width = f64::from(VEHICLE_WIDTH) / 2.0;
    let corner = |along: f64, across: f64| {
        (
            center.0 + along * half_length * ux + across * half_width * vx,
            center.1 + along * half_length * uy + across * half_width * vy,
        )
    };
    [
        corner(1.0, -1.0),
        corner(1.0, 1.0),
        corner(-1.0, 1.0),
        corner(-1.0, -1.0),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_classify_actor_keys_off_role() {
        assert_eq!(classify_actor("ego"), ActorVisualRole::Ego);
        assert_eq!(classify_actor("Ego"), ActorVisualRole::Ego);
        assert_eq!(classify_actor("npc"), ActorVisualRole::Npc);
        assert_eq!(classify_actor("pedestrian"), ActorVisualRole::Pedestrian);
        assert_eq!(classify_actor("Pedestrian"), ActorVisualRole::Pedestrian);
        assert_eq!(classify_actor("unknown"), ActorVisualRole::Npc);
    }

    /// Regression test for M15: classification must not be fooled by an id
    /// substring. An actor named `npc_ego_follower` with role `"npc"` used to
    /// be drawn green (as ego) because `classify_actor` matched "ego" inside
    /// the id, while `openlabel_exporter.rs` tagged the same actor NPC from
    /// its role — the two artifacts disagreed about what the actor was.
    #[test]
    fn test_classify_actor_not_fooled_by_ego_substring_in_id() {
        // The id contains "ego", but the role does not — role must win.
        let id = "npc_ego_follower";
        assert!(id.contains("ego"));
        assert_eq!(classify_actor("npc"), ActorVisualRole::Npc);
    }

    /// The scenario of `examples/<name>`, solved.
    fn solved_example(name: &str) -> Scenario {
        let yaml = std::fs::read_to_string(format!("examples/{name}")).expect("the example file");
        crate::generate_single_scenario(&yaml).expect("the example solves")
    }

    /// True if `point` is inside `polygon` (even-odd rule).
    fn contains(polygon: &[(f64, f64)], point: (f64, f64)) -> bool {
        let mut inside = false;
        for (i, &(x1, y1)) in polygon.iter().enumerate() {
            let (x2, y2) = polygon[(i + 1) % polygon.len()];
            if (y1 > point.1) != (y2 > point.1)
                && point.0 < x1 + (point.1 - y1) / (y2 - y1) * (x2 - x1)
            {
                inside = !inside;
            }
        }
        inside
    }

    /// The conflict zones of a junction scenario are the two `Crossing` zones of the paths of
    /// its actors: each polygon holds the world point of the middle of its zone, and the
    /// polygon of a zone is not the polygon of the other. A straight road gives no zone,
    /// also with the `Opposing` paths of `road_fwd` and `road_bwd` in the scenario.
    #[test]
    fn test_conflict_zones_hold_the_middle_of_each_crossing_zone() {
        let scenario = solved_example("crossing_left_turn_after_straight.yaml");
        let polygons = conflict_zones(&scenario);
        assert_eq!(polygons.len(), 2, "one zone for each path of the pair");

        let RoadSpec::TJunction(junction) = &scenario.road else {
            panic!("crossing_left_turn_after_straight is on a t_junction");
        };
        let graph = compile(&RoadNetwork::t_junction(
            junction.lane_width,
            junction.corner,
            junction.arm_length,
        ))
        .expect("the preset compiles");
        let paths: Vec<&str> = scenario.actors.iter().flat_map(|a| paths_of(a)).collect();
        let Some(PairRelation::Crossing { zone_a, zone_b }) = graph.relation(paths[0], paths[1])
        else {
            panic!("the paths {paths:?} do not cross");
        };
        for (path_id, zone) in [(paths[0], zone_a), (paths[1], zone_b)] {
            let polygon = polygons
                .iter()
                .find(|polygon| polygon.id == path_id)
                .unwrap_or_else(|| panic!("no zone polygon for the path {path_id}"));
            let mid = graph
                .path(path_id)
                .expect("the path")
                .to_world(zone.s.mid(), 0.0);
            assert!(
                contains(&polygon.points, (mid.x, mid.y)),
                "the zone of {path_id} does not hold its middle ({}, {})",
                mid.x,
                mid.y
            );
        }

        let straight = solved_example("cut_in_left.yaml");
        assert!(conflict_zones(&straight).is_empty());
    }

    #[test]
    fn test_projection_round_trip() {
        let bounds = ViewportBounds {
            x_min: 0.0,
            x_max: 100.0,
            y_min: 0.0,
            y_max: 10.0,
        };
        let projection = Projection::new(&bounds, 1000.0, 100.0);
        assert!((projection.x_scale - 10.0).abs() < 1e-9);
        assert!((projection.y_scale - 10.0).abs() < 1e-9);

        // x increases rightward from the origin.
        let (x0, _) = projection.transform(0.0, 0.0, 5.0, 5.0);
        assert!((x0 - 5.0).abs() < 1e-9);
        let (x1, _) = projection.transform(10.0, 0.0, 5.0, 5.0);
        assert!((x1 - 105.0).abs() < 1e-9);

        // y is flipped: scenario y_max maps to the origin (canvas top).
        let (_, y_top) = projection.transform(0.0, 10.0, 5.0, 5.0);
        assert!((y_top - 5.0).abs() < 1e-9);
        let (_, y_bottom) = projection.transform(0.0, 0.0, 5.0, 5.0);
        assert!((y_bottom - 105.0).abs() < 1e-9);
    }

    /// The drawable area of the SVG canvas: 1200 x 600 less the margins (80 on the sides, 120
    /// above the road, 80 below).
    const SVG_DRAWABLE: (f64, f64) = (1040.0, 400.0);

    /// A junction view is large enough to read: the scale is at least 10 px/m, and each actor
    /// position of each step maps inside the drawable area.
    #[test]
    fn test_junction_view_is_large_and_holds_every_actor_position() {
        let scenario = solved_example("crossing_left_turn_after_straight_pet_violate.yaml");
        let bounds = ViewportBounds::from_scenario(&scenario);
        let (width, height) = SVG_DRAWABLE;
        let projection = Projection::for_road(&scenario.road, &bounds, width, height);
        assert!(
            projection.x_scale >= 10.0,
            "scale {} px/m is below 10",
            projection.x_scale
        );
        for actor in &scenario.actors {
            for state in &actor.states {
                let (x, y) = projection.transform(state.position().x, state.position().y, 0.0, 0.0);
                assert!(
                    (0.0..=width).contains(&x) && (0.0..=height).contains(&y),
                    "{} at t={} maps to ({x}, {y}), outside {width} x {height}",
                    actor.id,
                    state.time
                );
            }
        }
    }

    /// A turned view puts world north to the right of the canvas, and world east below.
    #[test]
    fn test_turned_view_maps_north_to_the_right() {
        // Taller than wide: 10 m in x, 40 m in y.
        let bounds = ViewportBounds {
            x_min: 0.0,
            x_max: 10.0,
            y_min: 0.0,
            y_max: 40.0,
        };
        let projection = Projection::new_turned(&bounds, 400.0, 100.0);
        let (x0, y0) = projection.transform(5.0, 10.0, 0.0, 0.0);
        let (x_north, y_north) = projection.transform(5.0, 20.0, 0.0, 0.0);
        let (x_east, y_east) = projection.transform(6.0, 10.0, 0.0, 0.0);
        assert!(
            x_north > x0 && (y_north - y0).abs() < 1e-9,
            "north is right"
        );
        assert!(y_east > y0 && (x_east - x0).abs() < 1e-9, "east is down");
        assert!((projection.x_scale - 10.0).abs() < 1e-9);
    }

    /// The long side of a vehicle lies along its heading. At heading 0 the rectangle is the old
    /// axis-aligned one. On the normal view north points up, on the turned view it points right.
    #[test]
    fn test_vehicle_corners_follow_the_heading() {
        let bounds = ViewportBounds {
            x_min: 0.0,
            x_max: 10.0,
            y_min: 0.0,
            y_max: 40.0,
        };
        let upright = Projection::new_uniform(&bounds, 400.0, 100.0);
        let turned = Projection::new_turned(&bounds, 400.0, 100.0);
        let (length, width) = (f64::from(VEHICLE_LENGTH), f64::from(VEHICLE_WIDTH));
        let center = (50.0, 20.0);
        let half_pi = std::f64::consts::FRAC_PI_2;
        // (view, heading, extent on the canvas x axis, extent on the canvas y axis)
        let rows = [
            (&upright, 0.0, length, width),
            (&upright, half_pi, width, length),
            (&turned, half_pi, length, width),
            (&turned, 0.0, width, length),
        ];
        for (projection, heading, extent_x, extent_y) in rows {
            let corners = vehicle_corners(projection, center, heading);
            let span = |axis: fn(&(f64, f64)) -> f64| {
                let values: Vec<f64> = corners.iter().map(axis).collect();
                values.iter().cloned().fold(f64::MIN, f64::max)
                    - values.iter().cloned().fold(f64::MAX, f64::min)
            };
            assert!(
                (span(|c| c.0) - extent_x).abs() < 1e-9 && (span(|c| c.1) - extent_y).abs() < 1e-9,
                "heading {heading}: extent ({}, {}), want ({extent_x}, {extent_y})",
                span(|c| c.0),
                span(|c| c.1)
            );
        }
        // A heading of 0 on the normal view: the front is on the right.
        let front = vehicle_corners(&upright, center, 0.0)[0];
        assert!((front.0 - (center.0 + length / 2.0)).abs() < 1e-9);
        // A turned rectangle keeps its side lengths: front left to rear left is the length.
        let c = vehicle_corners(&upright, center, 0.7);
        let side = ((c[0].0 - c[3].0).powi(2) + (c[0].1 - c[3].1).powi(2)).sqrt();
        assert!(
            (side - length).abs() < 1e-9,
            "a rotation keeps the side length"
        );
    }
}
