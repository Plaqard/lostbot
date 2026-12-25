//! Monte Carlo localization in a known floor plan, with no dependencies.
//!
//! * [`map`]: the floor plan, exact raycasts and a distance field.
//! * [`filter`]: the particle filter (motion, measurement, resampling, injection).
//! * [`autopilot`]: planning and driving, so the robot has something to do.
//! * [`sim`]: ties the true robot, its noisy sensors and the filter together.
//! * [`render`]: draws a simulation into an RGBA framebuffer.
//! * [`wasm`]: the C ABI used by the browser demo.

pub mod autopilot;
mod canvas;
pub mod filter;
pub mod geom;
pub mod map;
pub mod render;
pub mod rng;
pub mod sim;
pub mod view;
pub mod wasm;
