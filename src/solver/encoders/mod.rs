//! Coordinate system-specific encoder implementations

pub mod bicycle;
pub mod cartesian;
pub mod pedestrian;

pub use bicycle::BicycleEncoder;
pub use cartesian::CartesianEncoder;

/// Lateral/longitudinal velocity ratio during a lane change: `|vy| <= k * |vx|`.
///
/// The Cartesian and bicycle encoders both use this one value. It corresponds to
/// a maximum heading of about 8.5°.
pub(crate) const LATERAL_VELOCITY_RATIO: f64 = 0.15;
