//! Z3 SMT solver integration and constraint encoding.
//!
//! Encodes scenario specifications as Z3 constraints via bounded model checking,
//! solves for satisfying assignments, and extracts concrete trajectories.
//! Supports both standard SAT solving ([`SolverBackend`](backend::SolverBackend)) and optimization ([`OptimizerBackend`](backend::OptimizerBackend)).

pub mod backend;
pub mod coordinate_encoder;
pub mod diversity;
pub mod encoder;
pub mod encoder_utils;
pub mod encoders;
pub(crate) mod measures;
pub mod multi_solve;
pub mod objectives;
#[cfg(feature = "test-support")]
pub(crate) mod pin;

pub use backend::Z3Backend;
pub use diversity::DEFAULT_DIVERSITY_SEED;
pub(crate) use encoder::EncoderAccessor;
pub use encoder::GenericEncoder;
pub use encoder::Z3Encoder;
