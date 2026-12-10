//! N-camera fisheye AVM stitching.
//!
//! The algorithm modules (`camera`, `bowl`, `depth`, `config`) carry no GPU
//! or OS dependency. The `render` feature adds the wgpu offscreen path; the
//! interactive window lives in the `avm_viewer` example on top of it.

#[cfg(test)]
mod test_support;

pub mod bowl;
pub mod camera;
pub mod config;
pub mod depth;

#[cfg(feature = "render")]
pub mod render;

pub use nalgebra::{Matrix3, Vector2, Vector3};
