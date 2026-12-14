//! SVG visualization export functionality
//!
//! Converts internal Scenario data structures to SVG static images
//! showing vehicle trajectories, lane layout, and safety metrics.

use super::visualization_common::{
    self, conflict_zones, junction_lane_outlines, shows_pet, smallest_pet, ActorVisualRole,
    LaneOutline, Projection, ViewportBounds, ZONE_OPACITY,
};
use crate::error::Result;
use crate::scenario::model::{ActorTrajectory, Scenario, State};
use std::fmt::Write;
use svg::node::element::{
    Circle, ClipPath, Definitions, Group, Line, Path, Polygon, Rectangle, TSpan, Text,
};
use svg::Document;

// Canvas dimensions (matched with GIF animator for consistency)
const CANVAS_WIDTH: f64 = 1200.0;
const CANVAS_HEIGHT: f64 = 600.0;
const MARGIN: f64 = 80.0;
const ROAD_MARGIN_TOP: f64 = 120.0;

/// The width of the legend box, in pixels.
const LEGEND_WIDTH: f64 = 150.0;
/// The space between the road area and the legend box, in pixels.
const LEGEND_GAP: f64 = 20.0;
/// The width of the road area. The legend stands to the right of it, so the legend never covers
/// a drawn point.
const ROAD_WIDTH: f64 = CANVAS_WIDTH - 2.0 * MARGIN - LEGEND_WIDTH - LEGEND_GAP;

// Colors — the literal values live once in `visualization_common`; these are
// typed aliases for this renderer's `&str` (SVG hex) representation.
const COLOR_EGO: &str = visualization_common::COLOR_EGO.hex;
const COLOR_NPC: &str = visualization_common::COLOR_NPC.hex;
const COLOR_PEDESTRIAN: &str = visualization_common::COLOR_PEDESTRIAN.hex;
const COLOR_VIOLATION: &str = visualization_common::COLOR_VIOLATION.hex;
const COLOR_EGO_PATH: &str = visualization_common::COLOR_EGO_PATH.hex;
const COLOR_NPC_PATH: &str = visualization_common::COLOR_NPC_PATH.hex;
const COLOR_PEDESTRIAN_PATH: &str = visualization_common::COLOR_PEDESTRIAN_PATH.hex;
const COLOR_ROAD: &str = visualization_common::COLOR_ROAD.hex;
const COLOR_CONFLICT_ZONE: &str = visualization_common::COLOR_CONFLICT_ZONE.hex;
const COLOR_LANE_MARKING: &str = visualization_common::COLOR_LANE_MARKING.hex;
const COLOR_TEXT: &str = visualization_common::COLOR_TEXT.hex;
const COLOR_BACKGROUND: &str = visualization_common::COLOR_BACKGROUND.hex;

// Vehicle dimensions (in pixels) — shared with the GIF animator.
/// The time between two faded vehicle rectangles, in seconds. At 2 s a 10 s scenario has four
/// middle rectangles for each vehicle, enough to show a lane change and not so many that the
/// rectangles of a slow vehicle cover each other.
const TRAIL_INTERVAL: f64 = 2.0;
/// The opacity of a middle rectangle.
const TRAIL_OPACITY: f64 = 0.3;
const VEHICLE_WIDTH: f64 = visualization_common::VEHICLE_WIDTH as f64;

/// The font size of an actor label, in pixels.
const LABEL_FONT_SIZE: f64 = 13.0;

/// The box `(x0, y0, x1, y1)` of an actor label with the anchor `(x, y)`. The estimate uses about
/// 0.6 em for each character of a bold sans-serif font, and the anchor is the middle of the text.
fn label_box(text: &str, x: f64, y: f64) -> (f64, f64, f64, f64) {
    let width = text.chars().count() as f64 * 0.6 * LABEL_FONT_SIZE;
    (x - width / 2.0, y - LABEL_FONT_SIZE, x + width / 2.0, y)
}

/// Move each label down until its box does not overlap the box of a label placed before it.
/// A label that overlaps nothing keeps its place. The input is `(text, x, y)`.
fn separate_labels(labels: Vec<(String, f64, f64)>) -> Vec<(String, f64, f64)> {
    let mut placed: Vec<(String, f64, f64)> = Vec::new();
    for (text, x, mut y) in labels {
        loop {
            let (ax0, ay0, ax1, ay1) = label_box(&text, x, y);
            let lowest_overlap = placed
                .iter()
                .map(|(other, ox, oy)| label_box(other, *ox, *oy))
                .filter(|&(bx0, by0, bx1, by1)| ax0 < bx1 && bx0 < ax1 && ay0 < by1 && by0 < ay1)
                .map(|(_, _, _, by1)| by1)
                .reduce(f64::max);
            match lowest_overlap {
                Some(bottom) => y += bottom - ay0 + 1.0,
                None => break,
            }
        }
        placed.push((text, x, y));
    }
    placed
}

/// An actor label: light text with a dark outline, so that it is readable on the road and on the
/// background.
fn actor_label(text: String, x: f64, y: f64) -> Text {
    Text::new(text)
        .set("x", x)
        .set("y", y)
        .set("text-anchor", "middle")
        .set("font-family", "Arial, sans-serif")
        .set("font-size", LABEL_FONT_SIZE)
        .set("font-weight", "bold")
        .set("fill", COLOR_BACKGROUND)
        .set("stroke", COLOR_TEXT)
        .set("stroke-width", 3)
        .set("stroke-linejoin", "round")
        .set("paint-order", "stroke")
}

/// Export a scenario to SVG format for visualization
///
/// Generates an SVG file with:
/// - Header with scenario metadata
/// - Metrics bar with safety information
/// - Road surface with lane markings
/// - Vehicle trajectories as polylines
/// - Vehicle markers at initial and final positions
/// - Legend with color key
///
/// # Example
/// ```no_run
/// use scenario_weaver::{generate_single_scenario, export_scenario_to_svg};
///
/// let yaml = std::fs::read_to_string("scenario.yaml").unwrap();
/// let scenario = generate_single_scenario(&yaml).unwrap();
/// let svg = export_scenario_to_svg(&scenario).unwrap();
/// std::fs::write("scenario.svg", svg).unwrap();
/// ```
pub fn export_to_svg(scenario: &Scenario) -> Result<String> {
    let visualizer = SvgVisualizer::new(scenario);
    visualizer.generate()
}

/// Configuration for SVG visualization
#[derive(Debug)]
struct VisualizerConfig {
    canvas_width: f64,
    canvas_height: f64,
    margin: f64,
    road_margin_top: f64,
    projection: Projection,
}

impl VisualizerConfig {
    fn from_scenario(scenario: &Scenario) -> Self {
        // Find bounds of all trajectories
        let bounds = ViewportBounds::from_scenario(scenario);

        // Compute scales
        let drawable_width = ROAD_WIDTH;
        let drawable_height = CANVAS_HEIGHT - ROAD_MARGIN_TOP - MARGIN;
        let projection =
            Projection::for_road(&scenario.road, &bounds, drawable_width, drawable_height);

        Self {
            canvas_width: CANVAS_WIDTH,
            canvas_height: CANVAS_HEIGHT,
            margin: MARGIN,
            road_margin_top: ROAD_MARGIN_TOP,
            projection,
        }
    }
}

/// Main SVG visualizer
struct SvgVisualizer<'a> {
    scenario: &'a Scenario,
    config: VisualizerConfig,
}

impl<'a> SvgVisualizer<'a> {
    fn new(scenario: &'a Scenario) -> Self {
        let config = VisualizerConfig::from_scenario(scenario);
        Self { scenario, config }
    }

    /// Generate the complete SVG document
    fn generate(&self) -> Result<String> {
        let mut document = Document::new()
            .set("width", self.config.canvas_width)
            .set("height", self.config.canvas_height)
            .set(
                "viewBox",
                (0, 0, self.config.canvas_width, self.config.canvas_height),
            );

        document = self.add_background(document);
        document = self.add_header(document);
        document = self.add_metrics_bar(document);
        document = self.add_road_surface(document);
        document = self.add_conflict_zones(document);
        document = self.add_lane_markings(document);
        document = self.add_trajectories(document);
        document = self.add_vehicles(document);
        document = self.add_north_arrow(document);
        document = self.add_legend(document);

        Ok(document.to_string())
    }

    /// The vehicle rectangle of `state`, with its long side along the heading.
    fn vehicle_shape(&self, svg_x: f64, svg_y: f64, state: &State) -> Polygon {
        let corners = visualization_common::vehicle_corners(
            &self.config.projection,
            (svg_x, svg_y),
            visualization_common::vehicle_heading(state),
        );
        let points: Vec<String> = corners
            .iter()
            .map(|(x, y)| format!("{x:.2},{y:.2}"))
            .collect();
        Polygon::new().set("points", points.join(" "))
    }

    /// Transform scenario coordinates to SVG viewport coordinates
    fn transform_coords(&self, scenario_x: f64, scenario_y: f64) -> (f64, f64) {
        self.config.projection.transform(
            scenario_x,
            scenario_y,
            self.config.margin,
            self.config.road_margin_top,
        )
    }

    /// Get the SVG Y coordinate for a lane center
    fn get_lane_center_y(&self, lane_y: f64) -> f64 {
        let (_svg_x, svg_y) = self.transform_coords(0.0, lane_y);
        svg_y
    }

    /// Get color for an actor based on role
    fn get_actor_color(&self, role: &str) -> &'static str {
        match visualization_common::classify_actor(role) {
            ActorVisualRole::Ego => COLOR_EGO,
            ActorVisualRole::Pedestrian => COLOR_PEDESTRIAN,
            ActorVisualRole::Npc => COLOR_NPC,
        }
    }

    /// Get trajectory path color for an actor
    fn get_actor_path_color(&self, role: &str) -> &'static str {
        match visualization_common::classify_actor(role) {
            ActorVisualRole::Ego => COLOR_EGO_PATH,
            ActorVisualRole::Pedestrian => COLOR_PEDESTRIAN_PATH,
            ActorVisualRole::Npc => COLOR_NPC_PATH,
        }
    }

    /// Add background rectangle
    fn add_background(&self, document: Document) -> Document {
        let bg = Rectangle::new()
            .set("width", self.config.canvas_width)
            .set("height", self.config.canvas_height)
            .set("fill", COLOR_BACKGROUND);
        document.add(bg)
    }

    /// Add header with scenario information
    fn add_header(&self, document: Document) -> Document {
        let mut group = Group::new().set("id", "header");

        // Title
        let title = Text::new(format!("Scenario: {}", self.scenario.scenario_type))
            .set("x", self.config.canvas_width / 2.0)
            .set("y", 30)
            .set("text-anchor", "middle")
            .set("font-family", "Arial, sans-serif")
            .set("font-size", 24)
            .set("font-weight", "bold")
            .set("fill", COLOR_TEXT);
        group = group.add(title);

        // Subtitle with ID and duration
        let subtitle = Text::new(format!(
            "ID: {} | Duration: {:.1}s | Time Step: {:.2}s",
            self.scenario
                .scenario_id
                .chars()
                .take(8)
                .collect::<String>(), // First 8 chars of UUID
            self.scenario.duration,
            self.scenario.time_step
        ))
        .set("x", self.config.canvas_width / 2.0)
        .set("y", 55)
        .set("text-anchor", "middle")
        .set("font-family", "Arial, sans-serif")
        .set("font-size", 12)
        .set("fill", COLOR_TEXT);
        group = group.add(subtitle);

        document.add(group)
    }

    /// Add metrics bar with safety information
    fn add_metrics_bar(&self, document: Document) -> Document {
        let group = Group::new().set("id", "metrics");

        let val = &self.scenario.validation;
        let metrics_y = 80;

        // Determine color based on constraint satisfaction
        let status_color = if val.all_constraints_satisfied {
            COLOR_EGO
        } else {
            COLOR_VIOLATION
        };

        let status_text = if val.all_constraints_satisfied {
            "✓ SAFE"
        } else {
            "✗ VIOLATED"
        };

        // The status is a span of the same line, so the two cannot overlap.
        let status = TSpan::new(status_text)
            .set("font-weight", "bold")
            .set("fill", status_color);
        let line = if shows_pet(self.scenario) {
            // The pairs have crossing paths and no shared frame, so there is no TTC and no
            // distance along a lane.
            format!(
                "PET: {} | Max Accel: {:.2} m/s² | Max Decel: {:.2} m/s² | Constraints: ",
                crate::scenario::model::format_optional_metric(smallest_pet(val), "s"),
                val.max_acceleration,
                val.max_deceleration
            )
        } else {
            format!(
                "Min TTC: {} | Min Distance: {} | Max Accel: {:.2} m/s² | Max Decel: {:.2} m/s² | Constraints: ",
                crate::scenario::model::format_optional_metric(val.min_ttc, "s"),
                crate::scenario::model::format_optional_metric(val.min_distance, "m"),
                val.max_acceleration,
                val.max_deceleration
            )
        };
        let text = Text::new(line)
            .set("x", self.config.canvas_width / 2.0)
            .set("y", metrics_y)
            .set("text-anchor", "middle")
            .set("font-family", "Arial, sans-serif")
            .set("font-size", 14)
            .set("fill", COLOR_TEXT)
            .add(status);
        document.add(group.add(text))
    }

    /// Add road surface
    fn add_road_surface(&self, document: Document) -> Document {
        let road_start_y = self.config.road_margin_top;
        let road_height =
            self.config.canvas_height - self.config.road_margin_top - self.config.margin;

        let road = Rectangle::new()
            .set("x", self.config.margin)
            .set("y", road_start_y)
            .set("width", ROAD_WIDTH)
            .set("height", road_height)
            .set("fill", COLOR_ROAD);

        // On a junction, the lane outlines are clipped to the road area (`road_clip`).
        if self.scenario.road.as_straight().is_none() {
            let clip = ClipPath::new().set("id", "road_clip").add(road.clone());
            return document.add(Definitions::new().add(clip)).add(road);
        }
        document.add(road)
    }

    /// Add a north arrow in the top left corner of the road area, if the view is turned. The
    /// arrow points to the right, as north does in a turned view.
    fn add_north_arrow(&self, document: Document) -> Document {
        if !self.config.projection.turned {
            return document;
        }
        let x = self.config.margin + 20.0;
        let y = self.config.road_margin_top + 25.0;
        let length = 36.0;
        let head = Polygon::new()
            .set(
                "points",
                format!(
                    "{},{} {},{} {},{}",
                    x + length + 10.0,
                    y,
                    x + length - 2.0,
                    y - 6.0,
                    x + length - 2.0,
                    y + 6.0
                ),
            )
            .set("fill", COLOR_LANE_MARKING);
        let shaft = Line::new()
            .set("x1", x)
            .set("y1", y)
            .set("x2", x + length)
            .set("y2", y)
            .set("stroke", COLOR_LANE_MARKING)
            .set("stroke-width", 3);
        let letter = actor_label("N".to_string(), x + length + 24.0, y + 5.0);
        let group = Group::new()
            .set("id", "north_arrow")
            .add(shaft)
            .add(head)
            .add(letter);
        document.add(group)
    }

    /// Add the conflict zones of a junction under the lane markings and the trajectories. A
    /// scenario with no zone adds nothing.
    fn add_conflict_zones(&self, document: Document) -> Document {
        let zones = conflict_zones(self.scenario);
        if zones.is_empty() {
            return document;
        }
        let mut group = Group::new().set("id", "conflict_zones");
        for zone in zones {
            let mut data = String::new();
            for (i, (x, y)) in zone.points.iter().enumerate() {
                let (svg_x, svg_y) = self.transform_coords(*x, *y);
                let command = if i == 0 { 'M' } else { 'L' };
                let _ = write!(data, "{command} {svg_x} {svg_y} ");
            }
            data.push('Z');
            group = group.add(
                Path::new()
                    .set("id", format!("conflict_zone_{}", zone.id))
                    .set("d", data)
                    .set("fill", COLOR_CONFLICT_ZONE)
                    .set("fill-opacity", ZONE_OPACITY),
            );
        }
        document.add(group)
    }

    /// Add lane markings
    fn add_lane_markings(&self, document: Document) -> Document {
        let mut group = Group::new().set("id", "lane_markings");

        if let Some(outlines) = junction_lane_outlines(&self.scenario.road) {
            // The view holds the actors and the conflict zones only, so the outline of the
            // road is clipped to the road area.
            group = group.set("clip-path", "url(#road_clip)");
            for LaneOutline { id, points } in outlines {
                let mut data = String::new();
                for (i, (x, y)) in points.iter().enumerate() {
                    let (svg_x, svg_y) = self.transform_coords(*x, *y);
                    let command = if i == 0 { 'M' } else { 'L' };
                    let _ = write!(data, "{command} {svg_x} {svg_y} ");
                }
                data.push('Z');
                let outline = Path::new()
                    .set("id", format!("lane_{id}"))
                    .set("d", data)
                    .set("fill", "none")
                    .set("stroke", COLOR_LANE_MARKING)
                    .set("stroke-width", 2)
                    .set("opacity", 0.8);
                group = group.add(outline);
            }
            return document.add(group);
        }

        // Use static road geometry from road spec
        let road = self.scenario.road.expect_straight();
        let num_lanes = road.num_lanes;
        let lane_width = road.lane_width;
        let road_width = num_lanes as f64 * lane_width;

        // Draw lane dividers between lanes (dashed lines)
        // Lane dividers are at y = lane_width * i for i in 1..num_lanes
        for i in 1..num_lanes {
            let lane_y = lane_width * i as f64;
            let svg_y = self.get_lane_center_y(lane_y);

            let line = Line::new()
                .set("x1", self.config.margin)
                .set("y1", svg_y)
                .set("x2", self.config.margin + ROAD_WIDTH)
                .set("y2", svg_y)
                .set("stroke", COLOR_LANE_MARKING)
                .set("stroke-width", 2)
                .set("stroke-dasharray", "10,10")
                .set("opacity", 0.6);
            group = group.add(line);
        }

        // Draw road edges (solid lines)
        let top_edge = road_width; // y = road_width is the top edge
        let bottom_edge = 0.0; // y = 0 is the bottom edge

        let top_line = Line::new()
            .set("x1", self.config.margin)
            .set("y1", self.get_lane_center_y(top_edge))
            .set("x2", self.config.margin + ROAD_WIDTH)
            .set("y2", self.get_lane_center_y(top_edge))
            .set("stroke", COLOR_LANE_MARKING)
            .set("stroke-width", 3);
        group = group.add(top_line);

        let bottom_line = Line::new()
            .set("x1", self.config.margin)
            .set("y1", self.get_lane_center_y(bottom_edge))
            .set("x2", self.config.margin + ROAD_WIDTH)
            .set("y2", self.get_lane_center_y(bottom_edge))
            .set("stroke", COLOR_LANE_MARKING)
            .set("stroke-width", 3);
        group = group.add(bottom_line);

        document.add(group)
    }

    /// Add vehicle trajectories as polylines
    fn add_trajectories(&self, document: Document) -> Document {
        let mut group = Group::new().set("id", "trajectories");

        for actor in &self.scenario.actors {
            // Build path data
            let mut path_data = String::new();
            for (i, state) in actor.states.iter().enumerate() {
                let (svg_x, svg_y) = self.transform_coords(state.position().x, state.position().y);
                if i == 0 {
                    path_data.push_str(&format!("M {} {} ", svg_x, svg_y));
                } else {
                    path_data.push_str(&format!("L {} {} ", svg_x, svg_y));
                }
            }

            // Draw trajectory path
            let color = self.get_actor_path_color(&actor.role.to_string());
            let path = Path::new()
                .set("d", path_data)
                .set("stroke", color)
                .set("stroke-width", 3)
                .set("fill", "none")
                .set("opacity", 0.7);
            group = group.add(path);

            // Add small circles at each time step
            for state in &actor.states {
                let (svg_x, svg_y) = self.transform_coords(state.position().x, state.position().y);
                let circle = Circle::new()
                    .set("cx", svg_x)
                    .set("cy", svg_y)
                    .set("r", 2)
                    .set("fill", color)
                    .set("opacity", 0.5);
                group = group.add(circle);
            }
        }

        // Add violation highlighting if present: circle every actor at the
        // time of each violation. Use dynamic tolerance based on time_step
        // (matching GIF animator).
        let tolerance = self.scenario.time_step / 2.0;
        for violation in &self.scenario.validation.violations {
            for actor in &self.scenario.actors {
                if let Some(state) = actor
                    .states
                    .iter()
                    .find(|s| (s.time - violation.time).abs() < tolerance)
                {
                    let (svg_x, svg_y) =
                        self.transform_coords(state.position().x, state.position().y);
                    let marker = Circle::new()
                        .set("cx", svg_x)
                        .set("cy", svg_y)
                        .set("r", 8)
                        .set("fill", "none")
                        .set("stroke", COLOR_VIOLATION)
                        .set("stroke-width", 3);
                    group = group.add(marker);
                }
            }
        }

        document.add(group)
    }

    /// The faded rectangles of one vehicle at each multiple of `TRAIL_INTERVAL` between the
    /// first and the last step. The state used is the one nearest in time. A multiple that is
    /// less than half a step from the last time is not drawn: the last rectangle covers it.
    fn vehicle_trail(&self, actor: &ActorTrajectory, color: &str) -> Option<Group> {
        let first = actor.states.first()?;
        let last = actor.states.last()?;
        let mut trail = Group::new().set("id", format!("trail_{}", actor.id));
        let mut count = 0;
        let mut time = first.time + TRAIL_INTERVAL;
        while time < last.time {
            let state = actor
                .states
                .iter()
                .min_by(|a, b| (a.time - time).abs().total_cmp(&(b.time - time).abs()))?;
            if state.time > first.time && state.time < last.time {
                let (svg_x, svg_y) = self.transform_coords(state.position().x, state.position().y);
                trail = trail.add(
                    self.vehicle_shape(svg_x, svg_y, state)
                        .set("fill", color)
                        .set("stroke", COLOR_TEXT)
                        .set("stroke-width", 1)
                        .set("opacity", TRAIL_OPACITY),
                );
                count += 1;
            }
            time += TRAIL_INTERVAL;
        }
        (count > 0).then_some(trail)
    }

    /// Add vehicle markers at initial and final positions, and faded markers between them
    fn add_vehicles(&self, document: Document) -> Document {
        let mut group = Group::new().set("id", "vehicles");
        // The end labels of all actors, placed together so that no two overlap.
        let mut end_labels: Vec<(String, f64, f64)> = Vec::new();

        for actor in &self.scenario.actors {
            let color = self.get_actor_color(&actor.role.to_string());
            let is_pedestrian = visualization_common::classify_actor(&actor.role.to_string())
                == ActorVisualRole::Pedestrian;

            if !is_pedestrian {
                if let Some(trail) = self.vehicle_trail(actor, color) {
                    group = group.add(trail);
                }
            }

            // Initial position
            if let Some(first_state) = actor.states.first() {
                let (svg_x, svg_y) =
                    self.transform_coords(first_state.position().x, first_state.position().y);

                if is_pedestrian {
                    // Pedestrian rendered as circle
                    let circle = Circle::new()
                        .set("cx", svg_x)
                        .set("cy", svg_y)
                        .set("r", VEHICLE_WIDTH / 2.0)
                        .set("fill", color)
                        .set("stroke", COLOR_TEXT)
                        .set("stroke-width", 1);
                    group = group.add(circle);

                    // Label
                    let label = actor_label(
                        format!("{} (t=0)", actor.id),
                        svg_x,
                        svg_y - VEHICLE_WIDTH / 2.0 - 5.0,
                    );
                    group = group.add(label);
                } else {
                    // Vehicle rendered as rectangle
                    let rect = self
                        .vehicle_shape(svg_x, svg_y, first_state)
                        .set("fill", color)
                        .set("stroke", COLOR_TEXT)
                        .set("stroke-width", 1);
                    group = group.add(rect);

                    // Label
                    let label = actor_label(
                        format!("{} (t=0)", actor.id),
                        svg_x,
                        svg_y - VEHICLE_WIDTH / 2.0 - 5.0,
                    );
                    group = group.add(label);
                }
            }

            // Final position
            if let Some(last_state) = actor.states.last() {
                let (svg_x, svg_y) =
                    self.transform_coords(last_state.position().x, last_state.position().y);

                if is_pedestrian {
                    // Pedestrian rendered as circle
                    let circle = Circle::new()
                        .set("cx", svg_x)
                        .set("cy", svg_y)
                        .set("r", VEHICLE_WIDTH / 2.0)
                        .set("fill", color)
                        .set("stroke", COLOR_TEXT)
                        .set("stroke-width", 2)
                        .set("stroke-dasharray", "3,3")
                        .set("opacity", 0.8);
                    group = group.add(circle);

                    // Label
                    end_labels.push((
                        format!("{} (t={:.1})", actor.id, last_state.time),
                        svg_x,
                        svg_y + VEHICLE_WIDTH / 2.0 + 15.0,
                    ));
                } else {
                    // Vehicle rendered as rectangle
                    let rect = self
                        .vehicle_shape(svg_x, svg_y, last_state)
                        .set("fill", color)
                        .set("stroke", COLOR_TEXT)
                        .set("stroke-width", 2)
                        .set("stroke-dasharray", "3,3")
                        .set("opacity", 0.8);
                    group = group.add(rect);

                    // Label
                    end_labels.push((
                        format!("{} (t={:.1})", actor.id, last_state.time),
                        svg_x,
                        svg_y + VEHICLE_WIDTH / 2.0 + 15.0,
                    ));
                }
            }
        }

        for (text, x, y) in separate_labels(end_labels) {
            group = group.add(actor_label(text, x, y));
        }

        document.add(group)
    }

    /// Add legend with color key
    fn add_legend(&self, document: Document) -> Document {
        let mut group = Group::new().set("id", "legend");

        let legend_x = self.config.margin + ROAD_WIDTH + LEGEND_GAP;
        // A scenario with a conflict zone has one more row.
        let has_zone = !conflict_zones(self.scenario).is_empty();
        let legend_height = if has_zone { 118.0 } else { 100.0 };
        let legend_y = self.config.canvas_height - self.config.margin - legend_height;

        // Legend background
        let bg = Rectangle::new()
            .set("x", legend_x)
            .set("y", legend_y)
            .set("width", LEGEND_WIDTH)
            .set("height", legend_height)
            .set("fill", "white")
            .set("stroke", COLOR_TEXT)
            .set("stroke-width", 1)
            .set("rx", 3);
        group = group.add(bg);

        // Title
        let title = Text::new("Legend")
            .set("x", legend_x + LEGEND_WIDTH / 2.0)
            .set("y", legend_y + 15.0)
            .set("text-anchor", "middle")
            .set("font-family", "Arial, sans-serif")
            .set("font-size", 12)
            .set("font-weight", "bold")
            .set("fill", COLOR_TEXT);
        group = group.add(title);

        // Ego vehicle
        let ego_marker = Rectangle::new()
            .set("x", legend_x + 10.0)
            .set("y", legend_y + 25.0)
            .set("width", 12)
            .set("height", 8)
            .set("fill", COLOR_EGO);
        group = group.add(ego_marker);

        let ego_text = Text::new("Ego Vehicle")
            .set("x", legend_x + 30.0)
            .set("y", legend_y + 32.0)
            .set("text-anchor", "start")
            .set("font-family", "Arial, sans-serif")
            .set("font-size", 10)
            .set("fill", COLOR_TEXT);
        group = group.add(ego_text);

        // NPC vehicle
        let npc_marker = Rectangle::new()
            .set("x", legend_x + 10.0)
            .set("y", legend_y + 40.0)
            .set("width", 12)
            .set("height", 8)
            .set("fill", COLOR_NPC);
        group = group.add(npc_marker);

        let npc_text = Text::new("NPC Vehicle")
            .set("x", legend_x + 30.0)
            .set("y", legend_y + 47.0)
            .set("text-anchor", "start")
            .set("font-family", "Arial, sans-serif")
            .set("font-size", 10)
            .set("fill", COLOR_TEXT);
        group = group.add(npc_text);

        // Pedestrian
        let pedestrian_marker = Circle::new()
            .set("cx", legend_x + 16.0)
            .set("cy", legend_y + 59.0)
            .set("r", 4)
            .set("fill", COLOR_PEDESTRIAN);
        group = group.add(pedestrian_marker);

        let pedestrian_text = Text::new("Pedestrian")
            .set("x", legend_x + 30.0)
            .set("y", legend_y + 62.0)
            .set("text-anchor", "start")
            .set("font-family", "Arial, sans-serif")
            .set("font-size", 10)
            .set("fill", COLOR_TEXT);
        group = group.add(pedestrian_text);

        // Violation marker
        let violation_marker = Circle::new()
            .set("cx", legend_x + 16.0)
            .set("cy", legend_y + 78.0)
            .set("r", 6)
            .set("fill", "none")
            .set("stroke", COLOR_VIOLATION)
            .set("stroke-width", 2);
        group = group.add(violation_marker);

        let violation_text = Text::new("Safety Violation")
            .set("x", legend_x + 30.0)
            .set("y", legend_y + 81.0)
            .set("text-anchor", "start")
            .set("font-family", "Arial, sans-serif")
            .set("font-size", 10)
            .set("fill", COLOR_TEXT);
        group = group.add(violation_text);

        if has_zone {
            let zone_marker = Rectangle::new()
                .set("x", legend_x + 10.0)
                .set("y", legend_y + 93.0)
                .set("width", 12)
                .set("height", 8)
                .set("fill", COLOR_CONFLICT_ZONE)
                .set("fill-opacity", ZONE_OPACITY);
            group = group.add(zone_marker);

            let zone_text = Text::new("Conflict zone")
                .set("x", legend_x + 30.0)
                .set("y", legend_y + 100.0)
                .set("text-anchor", "start")
                .set("font-family", "Arial, sans-serif")
                .set("font-size", 10)
                .set("fill", COLOR_TEXT);
            group = group.add(zone_text);
        }

        document.add(group)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::types::ActorRole;
    use crate::scenario::model::{
        Acceleration, ActorTrajectory, Position, Scenario, State, ValidationInfo, Velocity,
    };

    fn create_test_scenario() -> Scenario {
        let ego_states = vec![
            State::new(
                0.0,
                Position { x: 0.0, y: 5.0 },
                Velocity { vx: 10.0, vy: 0.0 },
                Acceleration { ax: 0.0, ay: 0.0 },
                1,
            ),
            State::new(
                1.0,
                Position { x: 10.0, y: 5.0 },
                Velocity { vx: 10.0, vy: 0.0 },
                Acceleration { ax: 0.0, ay: 0.0 },
                1,
            ),
        ];

        let npc_states = vec![
            State::new(
                0.0,
                Position { x: 5.0, y: 1.5 },
                Velocity { vx: 10.0, vy: 0.0 },
                Acceleration { ax: 0.0, ay: 0.0 },
                0,
            ),
            State::new(
                1.0,
                Position { x: 15.0, y: 5.0 },
                Velocity { vx: 10.0, vy: 0.0 },
                Acceleration { ax: 0.0, ay: 0.0 },
                1,
            ),
        ];

        Scenario {
            scenario_id: "test-scenario-123".to_string(),
            scenario_type: "cut_in_left".to_string(),
            time_step: 1.0,
            duration: 1.0,
            road: crate::dsl::types::RoadSpec::Straight(crate::dsl::types::StraightRoadSpec {
                num_lanes: 2,
                lane_width: 3.5,
                lane_directions: vec![1, 1],
                road_length: None,
            }),
            actors: vec![
                ActorTrajectory {
                    id: "ego".to_string(),
                    role: ActorRole::Ego,
                    dimensions: Default::default(),
                    states: ego_states,
                },
                ActorTrajectory {
                    id: "npc".to_string(),
                    role: ActorRole::Npc,
                    dimensions: Default::default(),
                    states: npc_states,
                },
            ],
            validation: ValidationInfo {
                min_ttc: Some(3.5),
                min_distance: Some(10.0),
                all_constraints_satisfied: true,
                safety_violations: vec![],
                violations: vec![],
                max_acceleration: 2.0,
                max_deceleration: -3.0,
                acceleration_violations: vec![],
                pet: vec![],
            },
            optimization: None,
        }
    }

    #[test]
    fn test_export_to_svg_basic() {
        let scenario = create_test_scenario();
        let svg = export_to_svg(&scenario).unwrap();

        // Verify SVG structure
        assert!(svg.contains("<svg"));
        assert!(svg.contains("</svg>"));
        assert!(svg.contains("width=\"1200\""));
        assert!(svg.contains("height=\"600\""));
    }

    #[test]
    fn test_coordinate_transformation() {
        let scenario = create_test_scenario();
        let visualizer = SvgVisualizer::new(&scenario);

        // Test transformation exists and produces reasonable values
        let (svg_x, svg_y) = visualizer.transform_coords(5.0, 3.0);
        assert!(svg_x >= visualizer.config.margin);
        assert!(svg_x <= visualizer.config.canvas_width - visualizer.config.margin);
        assert!(svg_y >= visualizer.config.road_margin_top);
        assert!(svg_y <= visualizer.config.canvas_height - visualizer.config.margin);
    }

    #[test]
    fn test_vehicle_color_coding() {
        let scenario = create_test_scenario();
        let visualizer = SvgVisualizer::new(&scenario);

        // get_actor_color takes a *role*, not an id.
        assert_eq!(visualizer.get_actor_color("ego"), COLOR_EGO);
        assert_eq!(visualizer.get_actor_color("npc"), COLOR_NPC);
        assert_eq!(visualizer.get_actor_color("pedestrian"), COLOR_PEDESTRIAN);
    }

    /// Regression test for M15: an actor whose *id* contains "ego" but whose
    /// *role* is "npc" must be drawn as an NPC, not as ego. Before this fix,
    /// `classify_actor` matched the "ego" substring in the id and coloured
    /// the marker green while `openlabel_exporter.rs` tagged the same actor
    /// NPC from its role — the two artifacts disagreed.
    #[test]
    fn test_actor_id_ego_substring_does_not_override_npc_role() {
        let mut scenario = create_test_scenario();
        scenario.actors[1].id = "npc_ego_follower".to_string();
        scenario.actors[1].role = ActorRole::Npc;

        let visualizer = SvgVisualizer::new(&scenario);
        assert_eq!(
            visualizer.get_actor_color(&scenario.actors[1].role.to_string()),
            COLOR_NPC
        );

        let svg = export_to_svg(&scenario).unwrap();
        assert!(svg.contains("npc_ego_follower"));
        // The npc marker (blue) must appear; it must not be tagged with the
        // ego colour anywhere it wouldn't otherwise appear (ego itself still
        // legitimately uses COLOR_EGO for its own marker/legend entry).
        assert!(svg.contains(COLOR_NPC));
    }

    #[test]
    fn test_svg_contains_scenario_elements() {
        let scenario = create_test_scenario();
        let svg = export_to_svg(&scenario).unwrap();

        // Verify key elements are present
        assert!(svg.contains("ego"));
        assert!(svg.contains("npc"));
        assert!(svg.contains("cut_in_left"));
        assert!(svg.contains("Min TTC"));
        assert!(svg.contains("Legend"));
    }

    /// The status is a span of the metrics `<text>`, so a long metrics line cannot overlap it.
    #[test]
    fn test_straight_status_is_inside_the_metrics_text() {
        let svg = export_to_svg(&create_test_scenario()).unwrap();
        let metrics = svg
            .split("id=\"metrics\"")
            .nth(1)
            .and_then(|rest| rest.split("</g>").next())
            .expect("the metrics group");
        assert_eq!(metrics.matches("<text").count(), 1, "in {metrics}");
        let (_, after_tspan) = metrics.split_once("<tspan").expect("a tspan in the text");
        assert!(after_tspan.contains("✓ SAFE"), "in {metrics}");
    }

    /// The metrics line follows the relation of the pair, not the road form. A `Crossing` pair
    /// has a PET and no TTC. A merge pair has a shared frame, so it shows TTC and distance
    /// (the `min_ttc` of its JSON). The subtitle of the header shows no PET for a merge pair.
    #[test]
    fn test_metrics_line_follows_the_pair_relation() {
        let rows = [
            ("crossing_left_turn_after_straight.yaml", "PET", "Min TTC"),
            ("merge_left_turn_obj_from_right.yaml", "Min TTC", "PET"),
        ];
        for (example, shown, hidden) in rows {
            let yaml = std::fs::read_to_string(format!("examples/{example}")).unwrap();
            let scenario = crate::generate_single_scenario(&yaml).unwrap();
            let svg = export_to_svg(&scenario).unwrap();
            assert!(svg.contains(shown), "{example} shows {shown}");
            assert!(!svg.contains(hidden), "{example} does not show {hidden}");
        }
    }

    /// `Scenario` has public fields, so the id can be short or hold multi-byte characters.
    /// The header shows the first 8 characters and does not panic.
    #[test]
    fn test_header_takes_the_first_8_characters_of_any_id() {
        let rows = [
            ("abc", "ID: abc |"),
            ("", "ID:  |"),
            ("ééééééééé", "ID: éééééééé |"),
        ];
        for (id, expected) in rows {
            let mut scenario = create_test_scenario();
            scenario.scenario_id = id.to_string();
            let svg = export_to_svg(&scenario).unwrap();
            assert!(
                svg.contains(expected),
                "id {id:?}: {expected:?} not in the SVG"
            );
        }
    }
}
