//! wgpu render path shared by offscreen rendering and the interactive window.

pub mod controller;
mod error;
mod gpu;
pub mod image_source;
mod offscreen;
mod readback;
mod scene;
mod target;
pub mod vertex;
mod view;
#[cfg(feature = "viewer")]
pub mod windowed;

pub use controller::OrbitController;
pub use error::RenderError;
pub use gpu::{FrameRequest, Gpu, SHADER_SOURCE};
pub use image_source::{load_camera_image, ImageError};
pub use offscreen::{render_all_views, render_all_views_with};
pub use readback::{ReadbackError, TextureReadback};
pub use scene::SceneData;
pub use target::{RenderSize, RenderTarget};
pub use vertex::{
    PackedVertex, VertexAttributes, NUM_UV_SLOTS, NUM_WEIGHT_SLOTS, PACKED_VERTEX_SIZE,
};
pub use view::{to_render_basis, ViewSpec};
#[cfg(feature = "viewer")]
pub use windowed::{ViewerError, ViewerOptions, WindowApp, WINDOW_HEIGHT, WINDOW_WIDTH};

/// Background behind the bowl, RGB(30, 36, 50) with an opaque alpha. The parity
/// fixtures were captured with exactly this value.
pub const BACKGROUND_CLEAR: [f64; 4] = [30.0 / 255.0, 36.0 / 255.0, 50.0 / 255.0, 1.0];
