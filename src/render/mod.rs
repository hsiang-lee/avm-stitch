//! wgpu render path shared by offscreen rendering and the interactive window.
//!
//! The render basis is y-up right-handed with the `(x, z, -y)` axis remap.

pub mod controller;
mod error;
mod gpu;
mod offscreen;
pub mod vertex;
#[cfg(feature = "viewer")]
pub mod window_app;

pub use controller::{OrbitCamera, OrbitController};
pub use error::RenderError;
#[cfg(feature = "viewer")]
pub use error::ViewerError;
pub use gpu::{FrameRequest, Gpu, SHADER_SOURCE};
pub use offscreen::{render_all_views, render_all_views_with};
pub use vertex::{
    PackedVertex, VertexAttributes, NUM_UV_SLOTS, NUM_WEIGHT_SLOTS, PACKED_VERTEX_SIZE,
};
#[cfg(feature = "viewer")]
pub use window_app::{WindowApp, WINDOW_HEIGHT, WINDOW_WIDTH};

/// VCS (z-up) -> render basis (y-up): `(x, y, z) -> (x, z, -y)`.
pub fn to_render_basis(p: [f64; 3]) -> [f64; 3] {
    [p[0], p[2], -p[1]]
}

/// Background behind the bowl, RGB(30, 36, 50) with an opaque alpha. The parity
/// fixtures were captured with exactly this value.
pub const BACKGROUND_CLEAR: [f64; 4] = [30.0 / 255.0, 36.0 / 255.0, 50.0 / 255.0, 1.0];
