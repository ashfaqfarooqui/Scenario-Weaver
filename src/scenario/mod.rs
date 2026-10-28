//! Scenario output, extraction, and export.
//!
//! Contains the output data model ([`Scenario`], [`ActorTrajectory`], [`State`]),
//! Z3 model extraction, and exporters for OpenSCENARIO, OpenDRIVE, SVG, GIF, and OpenLabel.

mod extractor;
mod gif_animator;
mod lane_ids;
mod metrics;
pub mod model;
mod openlabel_exporter;
mod svg_visualizer;
mod visualization_common;
mod xodr_exporter;
mod xosc_exporter;

pub use gif_animator::Resolution;
pub use metrics::{scenario_diversity, DiversityReport};
pub use model::{
    ActorTrajectory, FrenetState, PairPet, Position, Scenario, State, ValidationInfo, Velocity,
};

// Only a test in `tests/` uses this item (D7). It is not part of the API.
pub use lane_ids::lane_index_to_xodr_id;

pub(crate) use gif_animator::{export_to_gif, export_to_gif_with_resolution};
pub(crate) use openlabel_exporter::export_to_openlabel;
pub(crate) use svg_visualizer::export_to_svg;
pub(crate) use xodr_exporter::export_to_xodr;
pub(crate) use xosc_exporter::{export_to_xosc, export_to_xosc_with_road_file};
