//! GIF animation export functionality
//!
//! Converts internal Scenario data structures to animated GIF showing
//! vehicle trajectories evolving over time with real-time metrics overlay.

use super::visualization_common::{
    self, conflict_zones, shows_pet, smallest_pet, ActorVisualRole, Projection, ViewportBounds,
    ZONE_OPACITY,
};
use crate::error::{Result, ScenarioGenError};
use crate::scenario::model::{ActorTrajectory, Scenario, Velocity};
use ab_glyph::{FontArc, PxScale};
use gif::{Encoder, Frame, Repeat};
use image::{Rgb, RgbImage};
use imageproc::drawing::{
    draw_filled_circle_mut, draw_filled_rect_mut, draw_hollow_circle_mut, draw_line_segment_mut,
    draw_polygon_mut, draw_text_mut,
};
use imageproc::pixelops::interpolate;
use imageproc::point::Point;
use imageproc::rect::Rect;

// Canvas dimensions - configurable via Resolution preset
/// Output resolution preset for GIF animations.
#[derive(Debug, Clone, Copy)]
pub enum Resolution {
    /// 1200x600 pixels (best quality, larger file size).
    High,
    /// 900x450 pixels (default, good balance).
    Medium,
    /// 600x300 pixels (fast generation, small file size).
    Low,
}

impl Resolution {
    fn width(self) -> u32 {
        match self {
            Resolution::High => 1200,
            Resolution::Medium => 900,
            Resolution::Low => 600,
        }
    }

    fn height(self) -> u32 {
        match self {
            Resolution::High => 600,
            Resolution::Medium => 450,
            Resolution::Low => 300,
        }
    }

    fn margin(self) -> u32 {
        match self {
            Resolution::High => 80,
            Resolution::Medium => 60,
            Resolution::Low => 40,
        }
    }

    fn metrics_height(self) -> u32 {
        match self {
            Resolution::High => 120,
            Resolution::Medium => 90,
            Resolution::Low => 60,
        }
    }
}

// Animation settings
const MAX_TRAIL_LENGTH: usize = 30; // Limit trail to last 30 positions for performance
const LABEL_FONT_SIZE: f32 = 14.0; // The size of the actor id next to a vehicle
/// The top left corner of an actor id, from the centre of the vehicle, in pixels.
const LABEL_OFFSET: (i32, i32) = (9, -21);

// Colors — the literal values live once in `visualization_common`; these are
// typed aliases for this renderer's `image::Rgb<u8>` representation.
const COLOR_EGO: Rgb<u8> = Rgb(visualization_common::COLOR_EGO.rgb);
const COLOR_NPC: Rgb<u8> = Rgb(visualization_common::COLOR_NPC.rgb);
const COLOR_PEDESTRIAN: Rgb<u8> = Rgb(visualization_common::COLOR_PEDESTRIAN.rgb);
const COLOR_VIOLATION: Rgb<u8> = Rgb(visualization_common::COLOR_VIOLATION.rgb);
const COLOR_EGO_TRAIL: Rgb<u8> = Rgb(visualization_common::COLOR_EGO_PATH.rgb);
const COLOR_NPC_TRAIL: Rgb<u8> = Rgb(visualization_common::COLOR_NPC_PATH.rgb);
const COLOR_PEDESTRIAN_TRAIL: Rgb<u8> = Rgb(visualization_common::COLOR_PEDESTRIAN_PATH.rgb);
const COLOR_ROAD: Rgb<u8> = Rgb(visualization_common::COLOR_ROAD.rgb);
const COLOR_CONFLICT_ZONE: Rgb<u8> = Rgb(visualization_common::COLOR_CONFLICT_ZONE.rgb);
const COLOR_LANE_MARKING: Rgb<u8> = Rgb(visualization_common::COLOR_LANE_MARKING.rgb);
const COLOR_BACKGROUND: Rgb<u8> = Rgb(visualization_common::COLOR_BACKGROUND.rgb);
const COLOR_TEXT: Rgb<u8> = Rgb(visualization_common::COLOR_TEXT.rgb);

// Vehicle dimensions (in pixels) — shared with the SVG visualizer.
const VEHICLE_WIDTH: u32 = visualization_common::VEHICLE_WIDTH;

/// Export a scenario to animated GIF format
///
/// Generates a GIF animation showing vehicle trajectories evolving over time
/// at 10 FPS with real-time metrics displayed as text overlay.
///
/// # Example
/// ```no_run
/// use scenario_weaver::{generate_single_scenario, export_scenario_to_gif};
///
/// let yaml = std::fs::read_to_string("scenario.yaml").unwrap();
/// let scenario = generate_single_scenario(&yaml).unwrap();
/// let gif_bytes = export_scenario_to_gif(&scenario).unwrap();
/// std::fs::write("scenario.gif", gif_bytes).unwrap();
/// ```
pub fn export_to_gif(scenario: &Scenario) -> Result<Vec<u8>> {
    let animator = GifAnimator::new(scenario, Resolution::Medium)?;
    animator.generate()
}

/// Export a scenario to animated GIF format with custom resolution
///
/// # Example
/// ```no_run
/// use scenario_weaver::{generate_single_scenario, export_scenario_to_gif_with_resolution};
/// use scenario_weaver::Resolution;
///
/// let yaml = std::fs::read_to_string("scenario.yaml").unwrap();
/// let scenario = generate_single_scenario(&yaml).unwrap();
/// let gif_bytes = export_scenario_to_gif_with_resolution(&scenario, Resolution::High).unwrap();
/// std::fs::write("scenario.gif", gif_bytes).unwrap();
/// ```
pub fn export_to_gif_with_resolution(
    scenario: &Scenario,
    resolution: Resolution,
) -> Result<Vec<u8>> {
    let animator = GifAnimator::new(scenario, resolution)?;
    animator.generate()
}

/// Configuration for GIF animation
#[derive(Debug)]
struct AnimatorConfig {
    canvas_width: u32,
    canvas_height: u32,
    margin: u32,
    road_area_top: u32,
    projection: Projection,
    num_frames: usize,
    frame_skip: usize,
}

impl AnimatorConfig {
    fn from_scenario(scenario: &Scenario, resolution: Resolution) -> Self {
        // Determine frame skip based on scenario duration
        // For scenarios longer than 5 seconds, skip every 2nd frame
        let frame_skip = if scenario.duration > 5.0 { 2 } else { 1 };

        // Find bounds of all trajectories
        let bounds = ViewportBounds::from_scenario(scenario);

        // Get canvas dimensions from resolution
        let canvas_width = resolution.width();
        let canvas_height = resolution.height();
        let margin = resolution.margin();
        let road_area_top = resolution.metrics_height();

        // Compute scales
        let drawable_width = f64::from(canvas_width - 2 * margin);
        let drawable_height = f64::from(canvas_height - road_area_top - margin);
        let projection =
            Projection::for_road(&scenario.road, &bounds, drawable_width, drawable_height);

        // Number of frames = number of states
        let num_frames = if !scenario.actors.is_empty() {
            scenario.actors[0].states.len()
        } else {
            0
        };

        Self {
            canvas_width,
            canvas_height,
            margin,
            road_area_top,
            projection,
            num_frames,
            frame_skip,
        }
    }
}

/// Main GIF animator
struct GifAnimator<'a> {
    scenario: &'a Scenario,
    config: AnimatorConfig,
    font: FontArc,
    _resolution: Resolution, // Stored for potential future use
}

impl<'a> GifAnimator<'a> {
    fn new(scenario: &'a Scenario, resolution: Resolution) -> Result<Self> {
        let config = AnimatorConfig::from_scenario(scenario, resolution);

        // Load embedded font
        let font_data: &[u8] = include_bytes!("../../assets/DejaVuSans.ttf");
        let font = FontArc::try_from_slice(font_data).map_err(|e| {
            ScenarioGenError::FontLoading(format!("Failed to load embedded font: {}", e))
        })?;

        Ok(Self {
            scenario,
            config,
            font,
            _resolution: resolution,
        })
    }

    /// Generate the complete GIF animation
    fn generate(&self) -> Result<Vec<u8>> {
        let mut buffer = Vec::new();
        let mut encoder = Encoder::new(
            &mut buffer,
            self.config.canvas_width as u16,
            self.config.canvas_height as u16,
            &[],
        )
        .map_err(|e| ScenarioGenError::GifExport(format!("Failed to create GIF encoder: {}", e)))?;

        encoder
            .set_repeat(Repeat::Infinite)
            .map_err(|e| ScenarioGenError::GifExport(format!("Failed to set repeat: {}", e)))?;

        // Pre-render static background once (road, lanes) for performance
        let static_background = self.render_static_background();

        // Reuse a working image buffer across frames to avoid per-frame allocation
        let mut working_image = RgbImage::new(self.config.canvas_width, self.config.canvas_height);

        // Generate frame for each time step (with frame skipping for long scenarios)
        for frame_idx in (0..self.config.num_frames).step_by(self.config.frame_skip) {
            // Reset to static background
            working_image.copy_from_slice(static_background.as_raw());

            // Draw dynamic elements on top
            self.draw_trajectory_trails(&mut working_image, frame_idx);
            self.draw_vehicles(&mut working_image, frame_idx);
            self.draw_violations(&mut working_image, frame_idx);
            self.draw_metrics_overlay(&mut working_image, frame_idx);

            // Increase encoding speed from 10 to 20 for faster generation
            let mut frame = Frame::from_rgb_speed(
                self.config.canvas_width as u16,
                self.config.canvas_height as u16,
                working_image.as_raw(),
                20,
            );
            frame.delay = visualization_common::gif_frame_delay_cs(
                self.scenario.time_step,
                self.config.frame_skip,
            );
            encoder.write_frame(&frame).map_err(|e| {
                ScenarioGenError::GifExport(format!("Failed to write frame: {}", e))
            })?;
        }

        drop(encoder); // Finalize GIF
        Ok(buffer)
    }

    /// Render static background elements (background, road, lane markings)
    /// This is rendered once and reused for each frame for performance
    fn render_static_background(&self) -> RgbImage {
        let mut image = RgbImage::from_pixel(
            self.config.canvas_width,
            self.config.canvas_height,
            COLOR_BACKGROUND,
        );

        self.draw_road_surface(&mut image);
        self.draw_conflict_zones(&mut image);
        self.draw_lane_markings(&mut image);
        if self.scenario.road.as_straight().is_none() {
            self.clip_to_road_area(&mut image);
            self.draw_north_arrow(&mut image);
        }

        image
    }

    /// Paint the canvas outside the road area with the background colour. The outline of a
    /// junction road goes beyond the cropped view, and this clips it.
    fn clip_to_road_area(&self, image: &mut RgbImage) {
        let (left, top) = (self.config.margin, self.config.road_area_top);
        let right = self.config.canvas_width - self.config.margin;
        let bottom = self.config.canvas_height - self.config.margin;
        for (x, y, pixel) in image.enumerate_pixels_mut() {
            if x < left || x >= right || y < top || y >= bottom {
                *pixel = COLOR_BACKGROUND;
            }
        }
    }

    /// Draw a north arrow in the top left corner of the road area, if the view is turned. The
    /// arrow points to the right, as north does in a turned view.
    fn draw_north_arrow(&self, image: &mut RgbImage) {
        if !self.config.projection.turned {
            return;
        }
        let x = (self.config.margin + 15) as f32;
        let y = (self.config.road_area_top + 20) as f32;
        let length = 26.0;
        draw_line_segment_mut(image, (x, y), (x + length, y), COLOR_LANE_MARKING);
        draw_line_segment_mut(
            image,
            (x, y + 1.0),
            (x + length, y + 1.0),
            COLOR_LANE_MARKING,
        );
        let head = [
            Point::new((x + length + 8.0) as i32, y as i32),
            Point::new((x + length - 2.0) as i32, y as i32 - 5),
            Point::new((x + length - 2.0) as i32, y as i32 + 5),
        ];
        draw_polygon_mut(image, &head, COLOR_LANE_MARKING);
        self.draw_label(image, "N", (x + length + 14.0) as i32, y as i32 - 8);
    }

    /// Draw `text` with its top left corner at `(x, y)`: light text with a dark outline, so that
    /// it is readable on the road and on the background.
    fn draw_label(&self, image: &mut RgbImage, text: &str, x: i32, y: i32) {
        let scale = PxScale::from(LABEL_FONT_SIZE);
        for (dx, dy) in [
            (-1, -1),
            (-1, 1),
            (1, -1),
            (1, 1),
            (-1, 0),
            (1, 0),
            (0, -1),
            (0, 1),
        ] {
            draw_text_mut(image, COLOR_TEXT, x + dx, y + dy, scale, &self.font, text);
        }
        draw_text_mut(image, COLOR_BACKGROUND, x, y, scale, &self.font, text);
    }

    /// Transform scenario coordinates to image pixel coordinates
    fn transform_coords(&self, scenario_x: f64, scenario_y: f64) -> (i32, i32) {
        let (px, py) = self.config.projection.transform(
            scenario_x,
            scenario_y,
            f64::from(self.config.margin),
            f64::from(self.config.road_area_top),
        );
        (px as i32, py as i32)
    }

    /// Get color for an actor based on role
    fn get_actor_color(&self, role: &str) -> Rgb<u8> {
        match visualization_common::classify_actor(role) {
            ActorVisualRole::Ego => COLOR_EGO,
            ActorVisualRole::Pedestrian => COLOR_PEDESTRIAN,
            ActorVisualRole::Npc => COLOR_NPC,
        }
    }

    /// Get trail color for an actor
    fn get_trail_color(&self, role: &str) -> Rgb<u8> {
        match visualization_common::classify_actor(role) {
            ActorVisualRole::Ego => COLOR_EGO_TRAIL,
            ActorVisualRole::Pedestrian => COLOR_PEDESTRIAN_TRAIL,
            ActorVisualRole::Npc => COLOR_NPC_TRAIL,
        }
    }

    /// Add road surface
    fn draw_road_surface(&self, image: &mut RgbImage) {
        let road_rect = Rect::at(self.config.margin as i32, self.config.road_area_top as i32)
            .of_size(
                self.config.canvas_width - 2 * self.config.margin,
                self.config.canvas_height - self.config.road_area_top - self.config.margin,
            );
        draw_filled_rect_mut(image, road_rect, COLOR_ROAD);
    }

    /// Fill the conflict zones of a junction on the road surface, before the lane markings. The
    /// zone has the colour of the SVG zone at the same opacity, blended with the road colour.
    fn draw_conflict_zones(&self, image: &mut RgbImage) {
        let fill = interpolate(COLOR_CONFLICT_ZONE, COLOR_ROAD, ZONE_OPACITY);
        for zone in conflict_zones(self.scenario) {
            let mut points: Vec<Point<i32>> = Vec::new();
            for &(x, y) in &zone.points {
                let (px, py) = self.transform_coords(x, y);
                let point = Point::new(px, py);
                if points.last() != Some(&point) {
                    points.push(point);
                }
            }
            if points.len() > 1 && points.first() == points.last() {
                points.pop();
            }
            draw_polygon_mut(image, &points, fill);
        }
    }

    /// Add lane markings
    fn draw_lane_markings(&self, image: &mut RgbImage) {
        // A junction draws the outline of each lane, as the SVG does.
        if let Some(outlines) = visualization_common::junction_lane_outlines(&self.scenario.road) {
            for outline in outlines {
                let points: Vec<(f32, f32)> = outline
                    .points
                    .iter()
                    .map(|&(x, y)| {
                        let (px, py) = self.transform_coords(x, y);
                        (px as f32, py as f32)
                    })
                    .collect();
                for (i, &start) in points.iter().enumerate() {
                    let end = points[(i + 1) % points.len()];
                    draw_line_segment_mut(image, start, end, COLOR_LANE_MARKING);
                }
            }
            return;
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
            let (_, py) = self.transform_coords(0.0, lane_y);

            // Draw dashed line
            let x_start = self.config.margin as i32;
            let x_end = (self.config.canvas_width - self.config.margin) as i32;
            self.draw_dashed_line(image, x_start, py, x_end, py, COLOR_LANE_MARKING);
        }

        // Draw road edges (solid lines)
        let top_edge = road_width; // y = road_width is the top edge
        let bottom_edge = 0.0; // y = 0 is the bottom edge

        let (_, top_py) = self.transform_coords(0.0, top_edge);
        let (_, bottom_py) = self.transform_coords(0.0, bottom_edge);

        let x_start = self.config.margin as f32;
        let x_end = (self.config.canvas_width - self.config.margin) as f32;

        // Top edge
        draw_line_segment_mut(
            image,
            (x_start, top_py as f32),
            (x_end, top_py as f32),
            COLOR_LANE_MARKING,
        );

        // Bottom edge
        draw_line_segment_mut(
            image,
            (x_start, bottom_py as f32),
            (x_end, bottom_py as f32),
            COLOR_LANE_MARKING,
        );
    }

    /// Draw dashed line
    fn draw_dashed_line(
        &self,
        image: &mut RgbImage,
        x1: i32,
        y1: i32,
        x2: i32,
        y2: i32,
        color: Rgb<u8>,
    ) {
        let dash_length = 10;
        let gap_length = 10;
        let mut x = x1;

        while x < x2 {
            let end_x = (x + dash_length).min(x2);
            draw_line_segment_mut(
                image,
                (x as f32, y1 as f32),
                (end_x as f32, y2 as f32),
                color,
            );
            x = end_x + gap_length;
        }
    }

    /// Draw trajectory trails with fading effect
    /// Limited to MAX_TRAIL_LENGTH recent positions for performance
    fn draw_trajectory_trails(&self, image: &mut RgbImage, current_frame: usize) {
        for actor in &self.scenario.actors {
            let trail_color = self.get_trail_color(&actor.role.to_string());

            // Draw trail from start to current frame, limited to MAX_TRAIL_LENGTH most recent positions
            let trail_start = current_frame.saturating_sub(MAX_TRAIL_LENGTH);

            for t in trail_start..=current_frame {
                if t >= actor.states.len() {
                    break;
                }

                let state = &actor.states[t];
                let (px, py) = self.transform_coords(state.position().x, state.position().y);

                // Calculate alpha for fading effect (range 0.3 to 1.0 so oldest positions are visible)
                // Normalize based on visible trail length, not current_frame
                let visible_length = current_frame - trail_start;
                let alpha = if visible_length > 0 {
                    0.3 + 0.7 * (t - trail_start) as f64 / (visible_length as f64)
                } else {
                    1.0
                };

                // Blend trail color with background
                let faded_color = interpolate(trail_color, COLOR_BACKGROUND, alpha as f32);

                // Draw small circle at this position
                if px >= 0
                    && py >= 0
                    && px < self.config.canvas_width as i32
                    && py < self.config.canvas_height as i32
                {
                    draw_filled_circle_mut(image, (px, py), 2, faded_color);
                }
            }
        }
    }

    /// Draw vehicles at current frame position
    fn draw_vehicles(&self, image: &mut RgbImage, frame_idx: usize) {
        for actor in &self.scenario.actors {
            if frame_idx >= actor.states.len() {
                continue;
            }

            let state = &actor.states[frame_idx];
            let color = self.get_actor_color(&actor.role.to_string());
            let (px, py) = self.transform_coords(state.position().x, state.position().y);
            let is_pedestrian = visualization_common::classify_actor(&actor.role.to_string())
                == ActorVisualRole::Pedestrian;

            if is_pedestrian {
                // Draw pedestrian as circle
                draw_filled_circle_mut(image, (px, py), VEHICLE_WIDTH as i32 / 2, color);
            } else {
                // Draw vehicle rectangle
                let corners = visualization_common::vehicle_corners(
                    &self.config.projection,
                    (f64::from(px), f64::from(py)),
                    visualization_common::vehicle_heading(state),
                );
                let points = corners.map(|(x, y)| Point::new(x.round() as i32, y.round() as i32));
                draw_polygon_mut(image, &points, color);

                // Draw heading arrow
                self.draw_heading_arrow(image, px, py, state.velocity(), color);
            }

            self.draw_label(image, &actor.id, px + LABEL_OFFSET.0, py + LABEL_OFFSET.1);
        }
    }

    /// Draw heading arrow based on velocity
    fn draw_heading_arrow(
        &self,
        image: &mut RgbImage,
        px: i32,
        py: i32,
        velocity: &Velocity,
        _color: Rgb<u8>,
    ) {
        // Calculate heading from velocity
        let speed = velocity.speed();
        if speed < 0.1 {
            return; // Don't draw arrow if nearly stationary
        }

        // Normalize velocity, and turn it into a direction of the canvas
        let (dx, dy) = self
            .config
            .projection
            .direction(velocity.vx / speed, velocity.vy / speed);

        // Arrow length
        let arrow_len = 8.0;

        // Arrow tip position
        let tip_x = px as f32 + (dx * arrow_len) as f32;
        let tip_y = py as f32 + (dy * arrow_len) as f32;

        // Draw arrow line
        draw_line_segment_mut(image, (px as f32, py as f32), (tip_x, tip_y), COLOR_TEXT);
    }

    /// Draw violation markers
    fn draw_violations(&self, image: &mut RgbImage, frame_idx: usize) {
        for actor in self.violation_actors_at(frame_idx) {
            let state = &actor.states[frame_idx];
            let (px, py) = self.transform_coords(state.position().x, state.position().y);
            draw_hollow_circle_mut(image, (px, py), 15, COLOR_VIOLATION);
        }
    }

    /// The actors to circle at `frame_idx`: one entry for each actor of each
    /// violation that the frame shows. A frame shows the violations with a step
    /// after the previous drawn frame, up to and including its own step. The
    /// first frame shows the violations at its own step. The last drawn frame
    /// also shows the violations with a step after it, up to the last step of the
    /// scenario. An actor matches a violation only if its ID is equal to one of
    /// the actor IDs of the violation.
    fn violation_actors_at(&self, frame_idx: usize) -> Vec<&ActorTrajectory> {
        let time_step = self.scenario.time_step;
        let first_step = frame_idx
            .checked_sub(self.config.frame_skip)
            .map(|prev| prev + 1);
        let first_step = first_step.unwrap_or(frame_idx);
        let is_last_drawn = frame_idx + self.config.frame_skip >= self.config.num_frames;
        let last_step = if is_last_drawn {
            self.config.num_frames - 1
        } else {
            frame_idx
        };
        let mut marked = Vec::new();

        for violation in &self.scenario.validation.violations {
            let step = (violation.time / time_step).round();
            if step >= first_step as f64 && step <= last_step as f64 {
                for actor in &self.scenario.actors {
                    if violation.actors.contains(&actor.id) && frame_idx < actor.states.len() {
                        marked.push(actor);
                    }
                }
            }
        }
        marked
    }

    /// Draw metrics overlay
    fn draw_metrics_overlay(&self, image: &mut RgbImage, frame_idx: usize) {
        let current_time = frame_idx as f64 * self.scenario.time_step;
        let show_pet = shows_pet(self.scenario);

        let scale = PxScale::from(24.0);

        // Time display
        let time_text = format!(
            "Time: {:.1}s / {:.1}s",
            current_time, self.scenario.duration
        );
        draw_text_mut(image, COLOR_TEXT, 20, 20, scale, &self.font, &time_text);

        if show_pet {
            // The pairs have crossing paths and no shared frame, so there is no TTC and no
            // distance along a lane. Show the smallest PET of the scenario.
            let pet = smallest_pet(&self.scenario.validation);
            let pet_text = format!(
                "PET: {}",
                crate::scenario::model::format_optional_metric(pet, "s")
            );
            draw_text_mut(image, COLOR_TEXT, 20, 50, scale, &self.font, &pet_text);
        } else {
            let (current_ttc, current_distance) = self.compute_frame_metrics(frame_idx);

            // Current TTC
            let ttc_text = format!(
                "TTC: {}",
                crate::scenario::model::format_optional_metric(current_ttc, "s")
            );
            draw_text_mut(image, COLOR_TEXT, 20, 50, scale, &self.font, &ttc_text);

            // Current distance
            let dist_text = format!(
                "Distance: {}",
                crate::scenario::model::format_optional_metric(current_distance, "m")
            );
            draw_text_mut(image, COLOR_TEXT, 20, 80, scale, &self.font, &dist_text);
        }

        // Overall status (right side)
        let status_text = if self.scenario.validation.all_constraints_satisfied {
            "SAFE"
        } else {
            "VIOLATED"
        };
        let status_color = if self.scenario.validation.all_constraints_satisfied {
            COLOR_EGO
        } else {
            COLOR_VIOLATION
        };
        let status_scale = PxScale::from(32.0);
        draw_text_mut(
            image,
            status_color,
            (self.config.canvas_width - 150) as i32,
            40,
            status_scale,
            &self.font,
            status_text,
        );
    }

    /// Compute TTC and distance for vehicles at specific frame.
    ///
    /// Either component is `None` when it was never evaluated for this frame.
    fn compute_frame_metrics(&self, frame_idx: usize) -> (Option<f64>, Option<f64>) {
        let mut min_ttc: Option<f64> = None;
        let mut min_distance: Option<f64> = None;

        // Pairwise comparison
        for i in 0..self.scenario.actors.len() {
            for j in (i + 1)..self.scenario.actors.len() {
                if frame_idx >= self.scenario.actors[i].states.len()
                    || frame_idx >= self.scenario.actors[j].states.len()
                {
                    continue;
                }

                let state1 = &self.scenario.actors[i].states[frame_idx];
                let state2 = &self.scenario.actors[j].states[frame_idx];

                // The validator formula, so the overlay agrees with `scenario.validation`.
                let step = crate::scenario::metrics::pair_step_metrics(
                    state1,
                    state2,
                    self.scenario.road.lane_width(),
                );
                if let Some(d) = step.distance {
                    min_distance = Some(min_distance.map_or(d, |m: f64| m.min(d)));
                }
                if let Some(ttc) = step.ttc {
                    min_ttc = Some(min_ttc.map_or(ttc, |m: f64| m.min(ttc)));
                }
            }
        }

        (min_ttc, min_distance)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::types::ActorRole;
    use crate::scenario::model::{
        Acceleration, ActorTrajectory, Position, Scenario, State, ValidationInfo, Velocity,
        Violation, ViolationKind,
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
    fn test_animator_config_creation() {
        let scenario = create_test_scenario();
        let config = AnimatorConfig::from_scenario(&scenario, Resolution::Medium);

        assert_eq!(config.canvas_width, 900); // Medium resolution width
        assert_eq!(config.num_frames, 2); // 2 states
        assert!(config.projection.x_scale > 0.0);
        assert!(config.projection.y_scale > 0.0);
    }

    #[test]
    fn test_coordinate_transformation() {
        let scenario = create_test_scenario();
        let animator = GifAnimator::new(&scenario, Resolution::Medium).unwrap();

        let (px, py) = animator.transform_coords(5.0, 3.0);
        assert!(px >= animator.config.margin as i32);
        assert!(py >= animator.config.road_area_top as i32);
    }

    #[test]
    fn test_vehicle_color_coding() {
        let scenario = create_test_scenario();
        let animator = GifAnimator::new(&scenario, Resolution::Medium).unwrap();

        // get_actor_color takes a *role*, not an id.
        assert_eq!(animator.get_actor_color("ego"), COLOR_EGO);
        assert_eq!(animator.get_actor_color("npc"), COLOR_NPC);
        assert_eq!(animator.get_actor_color("pedestrian"), COLOR_PEDESTRIAN);
    }

    /// Regression test for M15 (see the matching SVG test): an actor id
    /// containing "ego" must not override its declared "npc" role.
    #[test]
    fn test_actor_id_ego_substring_does_not_override_npc_role() {
        let mut scenario = create_test_scenario();
        scenario.actors[1].id = "npc_ego_follower".to_string();
        scenario.actors[1].role = ActorRole::Npc;

        let animator = GifAnimator::new(&scenario, Resolution::Medium).unwrap();
        assert_eq!(
            animator.get_actor_color(&scenario.actors[1].role.to_string()),
            COLOR_NPC
        );
    }

    #[test]
    fn test_frame_metrics_computation() {
        let scenario = create_test_scenario();
        let animator = GifAnimator::new(&scenario, Resolution::Medium).unwrap();

        let (ttc, distance) = animator.compute_frame_metrics(0);
        // Different lanes at frame 0, so neither metric is evaluated.
        assert!(ttc.is_none());
        assert!(distance.is_none());
    }

    /// An actor ID with a `-` must not mark other actors. A violation of the
    /// pair `ego`/`npc-1` circles those two actors and not `npc-2`.
    #[test]
    fn test_violation_circles_only_the_actors_of_the_violation() {
        let mut scenario = create_test_scenario();
        scenario.actors[1].id = "npc-1".to_string();
        let mut npc2 = scenario.actors[1].clone();
        npc2.id = "npc-2".to_string();
        scenario.actors.push(npc2);
        let violation = Violation {
            time: 0.0,
            actors: vec!["ego".to_string(), "npc-1".to_string()],
            kind: ViolationKind::Distance,
            message: "Distance violation at t=0.0s: ego-npc-1: 2.00m < 5.00m".to_string(),
        };
        scenario.validation.safety_violations = vec![violation.to_string()];
        scenario.validation.violations = vec![violation];

        let animator = GifAnimator::new(&scenario, Resolution::Medium).unwrap();
        let marked: Vec<&str> = animator
            .violation_actors_at(0)
            .iter()
            .map(|a| a.id.as_str())
            .collect();
        assert_eq!(marked, ["ego", "npc-1"]);
        assert!(animator.violation_actors_at(1).is_empty());
    }

    /// A scenario longer than 5 s draws every second step (here the steps 0, 2
    /// and 4 of 6). A violation at a step that the GIF skips shows on the next
    /// drawn frame, and only there. A violation at the odd last step has no next
    /// frame, so the last drawn frame shows it.
    #[test]
    fn test_violation_at_a_skipped_step_shows_on_the_next_drawn_frame() {
        let both = ["ego", "npc"];
        // (violation time, frame index, actors circled)
        let rows: [(f64, usize, &[&str]); 5] = [
            (3.0, 2, &[]),
            (3.0, 4, &both),
            (5.0, 2, &[]),
            (5.0, 4, &both),
            (4.0, 4, &both),
        ];
        for (time, frame_idx, expected) in rows {
            let mut scenario = create_test_scenario();
            scenario.duration = 6.0;
            for actor in &mut scenario.actors {
                let first = actor.states[0].clone();
                actor.states = (0..6)
                    .map(|step| State {
                        time: step as f64,
                        ..first.clone()
                    })
                    .collect();
            }
            let violation = Violation {
                time,
                actors: vec!["ego".to_string(), "npc".to_string()],
                kind: ViolationKind::Distance,
                message: format!("Distance violation at t={time:.1}s: ego-npc: 2.00m < 5.00m"),
            };
            scenario.validation.safety_violations = vec![violation.to_string()];
            scenario.validation.violations = vec![violation];

            let animator = GifAnimator::new(&scenario, Resolution::Medium).unwrap();
            assert_eq!(animator.config.frame_skip, 2);
            let marked: Vec<&str> = animator
                .violation_actors_at(frame_idx)
                .iter()
                .map(|a| a.id.as_str())
                .collect();
            assert_eq!(marked, expected, "violation at t={time}, frame {frame_idx}");
        }
    }

    /// Decodes the GIF with the `gif` crate (docs.rs/gif/0.14, `DecodeOptions::read_info`).
    /// Frame count, canvas size per `Resolution` and frame delay are the observable
    /// contract of the animation; the magic bytes alone prove none of them.
    #[test]
    fn test_export_to_gif_decodes_with_frames_size_and_delay() {
        let scenario = create_test_scenario();
        // The two public wrappers in `lib.rs` must reach the same animator.
        let cases = [
            (
                "export_to_gif_with_resolution Low",
                export_to_gif_with_resolution(&scenario, Resolution::Low),
                600u16,
                300u16,
            ),
            (
                "export_to_gif_with_resolution Medium",
                export_to_gif_with_resolution(&scenario, Resolution::Medium),
                900,
                450,
            ),
            (
                "export_to_gif_with_resolution High",
                export_to_gif_with_resolution(&scenario, Resolution::High),
                1200,
                600,
            ),
            (
                "export_scenario_to_gif (default Medium)",
                crate::export_scenario_to_gif(&scenario),
                900,
                450,
            ),
            (
                "export_scenario_to_gif_with_resolution Low",
                crate::export_scenario_to_gif_with_resolution(&scenario, Resolution::Low),
                600,
                300,
            ),
        ];
        for (label, bytes, width, height) in cases {
            let bytes = bytes.unwrap();
            let mut decoder = gif::DecodeOptions::new()
                .read_info(bytes.as_slice())
                .unwrap();
            assert_eq!(
                (decoder.width(), decoder.height()),
                (width, height),
                "canvas size for {label}"
            );
            let mut frames = 0;
            while let Some(frame) = decoder.read_next_frame().unwrap() {
                assert!(frame.delay > 0, "frame {frames} has zero delay");
                frames += 1;
            }
            assert_eq!(
                frames,
                scenario.actors[0].states.len(),
                "one frame for each state for {label}"
            );
        }
    }

    /// The delay of a frame is `time_step * frame_skip` in whole centiseconds (the unit of the
    /// GIF format), so the GIF plays in real time. A duration of 5 s or less has `frame_skip` 1,
    /// a longer duration has 2. Rows: 0.5 s x 1 = 50; 0.5 s x 2 = 100; 0.1 s x 1 = 10;
    /// 0.1 s x 2 = 20; 0.04 s x 2 = 8.
    #[test]
    fn test_frame_delay_is_the_time_step_times_the_frame_skip_in_centiseconds() {
        let rows = [
            (0.5, 1.0, 50u16),
            (0.5, 10.0, 100),
            (0.1, 1.0, 10),
            (0.1, 10.0, 20),
            (0.04, 10.0, 8),
        ];
        for (time_step, duration, expected) in rows {
            let mut scenario = create_test_scenario();
            scenario.time_step = time_step;
            scenario.duration = duration;
            let bytes = export_to_gif_with_resolution(&scenario, Resolution::Low).unwrap();
            let mut decoder = gif::DecodeOptions::new()
                .read_info(bytes.as_slice())
                .unwrap();
            while let Some(frame) = decoder.read_next_frame().unwrap() {
                assert_eq!(
                    frame.delay, expected,
                    "time_step {time_step}, duration {duration}"
                );
            }
        }
    }
}
