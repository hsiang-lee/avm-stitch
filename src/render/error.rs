use thiserror::Error;

use crate::render::offscreen::ReadbackError;

#[derive(Debug, Error)]
pub enum RenderError {
    #[error("no wgpu adapter available (no GPU / software rasterizer installed)")]
    NoAdapter,
    #[error("failed to create the wgpu device: {0}")]
    Device(String),
    #[error("scene has no geometry to draw")]
    EmptyScene,
    #[error("scene carries {num_cameras} camera images but the packed vertex layout holds at most {max}")]
    TooManyCameras { num_cameras: usize, max: usize },
    #[error("render target must be non-empty, got {width}x{height}")]
    InvalidSize { width: u32, height: u32 },
    #[error("camera image {index} is {width}x{height}, expected {expected_width}x{expected_height}")]
    ImageSizeMismatch {
        index: usize,
        width: u32,
        height: u32,
        expected_width: u32,
        expected_height: u32,
    },
    #[error("failed to read back the rendered frame: {0}")]
    Readback(String),
    #[error("the window surface is not supported by this adapter")]
    SurfaceUnsupported,
    #[error("failed to create the window surface: {0}")]
    Surface(String),
    #[error("the window surface reported a validation error")]
    SurfaceValidation,
    #[error("Gpu::render: no scene was attached; call Gpu::with_scene first")]
    SceneNotPrepared,
}

impl From<ReadbackError> for RenderError {
    fn from(error: ReadbackError) -> Self {
        Self::Readback(error.to_string())
    }
}

#[cfg(feature = "viewer")]
#[derive(Debug, Error)]
pub enum ViewerError {
    #[error("no display available for the interactive window: {0}")]
    NoDisplay(String),
    #[error("the window system event loop failed: {0}")]
    EventLoop(String),
    #[error("failed to create the window: {0}")]
    Window(String),
    #[error(transparent)]
    Render(#[from] RenderError),
}
