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
use crate::road::{RoadNetwork, Segment};
use crate::scenario::model::{Scenario, ValidationInfo};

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
pub const COLOR_BACKGROUND: ColorDef = ColorDef {
    hex: "#F5F5F5",
    rgb: [245, 245, 245],
};

/// Vehicle marker footprint, in canvas/pixel units, shared by both renderers.
pub const VEHICLE_LENGTH: u32 = 12;
pub const VEHICLE_WIDTH: u32 = 6;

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
    /// Includes road extent and 10% padding on all sides.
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

        // Include road extent in bounds to ensure all lanes are visible
        if let Some(outlines) = junction_lane_outlines(&scenario.road) {
            for (x, y) in outlines.iter().flat_map(|lane| &lane.points) {
                x_min = x_min.min(*x);
                x_max = x_max.max(*x);
                y_min = y_min.min(*y);
                y_max = y_max.max(*y);
            }
        } else {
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
/// and the GIF overlay show it on a road that is not straight.
pub(crate) fn smallest_pet(validation: &ValidationInfo) -> Option<f64> {
    validation
        .pet
        .iter()
        .filter_map(|pair| pair.seconds)
        .reduce(f64::min)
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
/// renderers. `x_scale`/`y_scale` map scenario metres to canvas units;
/// `x_min`/`y_max` are the scenario-space origin the projection is anchored
/// to (Y is flipped: increasing scenario `y` moves toward the canvas top).
#[derive(Debug, Clone, Copy)]
pub struct Projection {
    pub x_min: f64,
    pub y_max: f64,
    pub x_scale: f64,
    pub y_scale: f64,
}

impl Projection {
    /// Build a projection that maps `bounds` onto a `drawable_width` x
    /// `drawable_height` render-space rectangle anchored at the caller's own
    /// origin (margins differ between the SVG and GIF canvases, so the
    /// origin is supplied at transform time, not baked in here).
    pub fn new(bounds: &ViewportBounds, drawable_width: f64, drawable_height: f64) -> Self {
        Self {
            x_min: bounds.x_min,
            y_max: bounds.y_max,
            x_scale: drawable_width / bounds.width(),
            y_scale: drawable_height / bounds.height(),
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
        }
    }

    /// The projection of a road: the straight road fills the canvas, and a junction keeps one
    /// scale on both axes ([`Projection::new_uniform`]).
    pub(crate) fn for_road(
        road: &RoadSpec,
        bounds: &ViewportBounds,
        drawable_width: f64,
        drawable_height: f64,
    ) -> Self {
        if road.as_straight().is_some() {
            Self::new(bounds, drawable_width, drawable_height)
        } else {
            Self::new_uniform(bounds, drawable_width, drawable_height)
        }
    }

    /// Map a scenario-space `(x, y)` into render space, offset from
    /// `(origin_x, origin_y)`.
    pub fn transform(&self, x: f64, y: f64, origin_x: f64, origin_y: f64) -> (f64, f64) {
        let out_x = origin_x + (x - self.x_min) * self.x_scale;
        // Flip Y-axis: higher scenario Y should be at the top (lower render Y).
        let out_y = origin_y + (self.y_max - y) * self.y_scale;
        (out_x, out_y)
    }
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
}
