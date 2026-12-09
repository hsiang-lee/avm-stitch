use std::num::NonZeroU32;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use crate::render::gpu::{FrameRequest, Gpu};
use crate::render::{
    PackedVertex, ReadbackError, RenderError, RenderSize, RenderTarget, BACKGROUND_CLEAR,
};
use thiserror::Error;
use winit::application::ApplicationHandler;
use winit::dpi::{LogicalSize, PhysicalPosition, PhysicalSize};
use winit::event::{ElementState, MouseButton, MouseScrollDelta, WindowEvent};
use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoop};
use winit::window::{Window, WindowId};

use crate::render::controller::{DragButtons, OrbitController};

/// Logical size of the interactive window before the window manager resizes it.
pub const WINDOW_WIDTH: u32 = 1280;
pub const WINDOW_HEIGHT: u32 = 720;
/// A wheel line is treated as this many pixels of vertical drag.
const WHEEL_LINE_PIXELS: f64 = 50.0;
const CLEAR: wgpu::Color = wgpu::Color {
    r: BACKGROUND_CLEAR[0],
    g: BACKGROUND_CLEAR[1],
    b: BACKGROUND_CLEAR[2],
    a: BACKGROUND_CLEAR[3],
};

#[derive(Debug, Error)]
pub enum ViewerError {
    #[error("no display available for the interactive window: {0}")]
    NoDisplay(String),
    #[error("the window system event loop failed: {0}")]
    EventLoop(String),
    #[error("failed to create the window: {0}")]
    Window(String),
    #[error("failed to write the screenshot: {0}")]
    Screenshot(String),
    #[error(transparent)]
    Render(#[from] RenderError),
}

impl From<ReadbackError> for ViewerError {
    fn from(error: ReadbackError) -> Self {
        Self::Screenshot(error.to_string())
    }
}

/// How the viewer ends: an optional frame budget makes it scriptable, and an
/// optional screenshot captures the first presented frame.
pub struct ViewerOptions {
    pub frames: Option<NonZeroU32>,
    pub screenshot: Option<PathBuf>,
}

/// A requested screenshot that was never written is a failure, not a quiet
/// success: the caller asked for a file and the run did not produce one.
fn verify_capture(requested: Option<&Path>, captured: bool) -> Result<(), ViewerError> {
    match (requested, captured) {
        (Some(path), false) => Err(ViewerError::Screenshot(format!(
            "no frame was captured to {}",
            path.display()
        ))),
        _ => Ok(()),
    }
}

/// What one redraw actually did. A surface that is not acquired has neither
/// presented nor captured anything, so counting it as a frame would let
/// `--frames N` exit before the image exists.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct FrameOutcome {
    presented: bool,
    screenshot: bool,
}

impl FrameOutcome {
    /// A frame reached the surface: it spends budget and reports whether a
    /// screenshot was captured for it.
    const fn presented(captured: bool) -> Self {
        Self {
            presented: true,
            screenshot: captured,
        }
    }

    /// No frame reached the surface: it must neither spend budget nor claim a
    /// screenshot.
    const fn skipped() -> Self {
        Self {
            presented: false,
            screenshot: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum FrameStep {
    Exit,
    Redraw,
    Idle,
}

/// Folds one redraw into the frame budget: only a presented frame counts, and a
/// budgeted run keeps asking for redraws until the budget is met.
fn next_step(
    outcome: FrameOutcome,
    frames_drawn: u32,
    limit: Option<NonZeroU32>,
) -> (u32, FrameStep) {
    let drawn = frames_drawn + u32::from(outcome.presented);
    let step = match limit {
        Some(limit) if drawn >= limit.get() => FrameStep::Exit,
        Some(_) => FrameStep::Redraw,
        None => FrameStep::Idle,
    };
    (drawn, step)
}

fn set_button(buttons: &mut DragButtons, button: MouseButton, pressed: bool) {
    match button {
        MouseButton::Left => buttons.left = pressed,
        MouseButton::Right => buttons.right = pressed,
        MouseButton::Middle => buttons.middle = pressed,
        _ => {}
    }
}

struct RenderState {
    window: Arc<Window>,
    gpu: Gpu,
    depth: wgpu::TextureView,
}

impl RenderState {
    /// Applies a new surface size: one place that knows the configuration and
    /// the depth target must both follow it.
    fn resize(&mut self, size: PhysicalSize<u32>) {
        if size.width == 0 || size.height == 0 {
            return;
        }
        self.gpu
            .resize_surface(RenderSize::new(size.width, size.height));
        self.depth = self
            .gpu
            .depth_view(RenderSize::new(size.width, size.height));
        self.window.request_redraw();
    }
}

pub struct WindowApp {
    // `run_app` needs `&mut self` while holding the loop, so `run` moves the
    // loop out once instead of lending it out of a field.
    event_loop: Option<EventLoop<()>>,
    /// The CPU-side copy is only needed until the GPU upload; taking it drops the
    /// packed geometry and the camera images.
    scene: Option<(Vec<PackedVertex>, Vec<u32>, usize)>,
    images: Option<Vec<image::RgbaImage>>,
    controller: OrbitController,
    state: Option<RenderState>,
    last_cursor: Option<(f64, f64)>,
    buttons: DragButtons,
    error: Option<ViewerError>,
    frames: Option<NonZeroU32>,
    frames_drawn: u32,
    presented_size: Option<RenderSize>,
    screenshot: Option<PathBuf>,
    screenshot_taken: bool,
}

impl WindowApp {
    pub fn new(
        vertices: Vec<PackedVertex>,
        indices: Vec<u32>,
        num_cameras: usize,
        images: Vec<image::RgbaImage>,
        controller: OrbitController,
        options: ViewerOptions,
    ) -> Result<Self, ViewerError> {
        let event_loop =
            EventLoop::new().map_err(|error| ViewerError::NoDisplay(error.to_string()))?;
        event_loop.set_control_flow(ControlFlow::Wait);
        Ok(Self {
            event_loop: Some(event_loop),
            scene: Some((vertices, indices, num_cameras)),
            images: Some(images),
            controller,
            state: None,
            last_cursor: None,
            buttons: DragButtons::default(),
            error: None,
            frames: options.frames,
            frames_drawn: 0,
            presented_size: None,
            screenshot: options.screenshot,
            screenshot_taken: false,
        })
    }

    pub fn run(mut self) -> Result<(), ViewerError> {
        let event_loop = self
            .event_loop
            .take()
            .ok_or_else(|| ViewerError::EventLoop("the event loop is already running".into()))?;
        event_loop
            .run_app(&mut self)
            .map_err(|error| ViewerError::EventLoop(error.to_string()))?;
        self.report();
        if let Some(error) = self.error {
            return Err(error);
        }
        verify_capture(self.screenshot.as_deref(), self.screenshot_taken)
    }

    fn report(&self) {
        if self.frames.is_some() {
            match self.presented_size {
                Some(size) => println!(
                    "Presented {} frame(s) at {}x{}",
                    self.frames_drawn, size.width, size.height
                ),
                None => println!("Presented {} frame(s)", self.frames_drawn),
            }
        }
    }

    fn create_state(&mut self, event_loop: &ActiveEventLoop) -> Result<RenderState, ViewerError> {
        let (vertices, indices, num_cameras) = self.scene.take().ok_or_else(|| {
            ViewerError::EventLoop("the scene was already uploaded".into())
        })?;
        let images = self.images.take().ok_or_else(|| {
            ViewerError::EventLoop("the camera images were already uploaded".into())
        })?;
        let window = Arc::new(
            event_loop
                .create_window(
                    Window::default_attributes()
                        .with_title("avm_viewer")
                        .with_inner_size(LogicalSize::new(
                            f64::from(WINDOW_WIDTH),
                            f64::from(WINDOW_HEIGHT),
                        )),
                )
                .map_err(|error| ViewerError::Window(error.to_string()))?,
        );
        let size = window.inner_size();
        let size = RenderSize::new(size.width.max(1), size.height.max(1));
        let gpu = Gpu::for_window(window.clone(), size, self.screenshot.is_some())?
            .with_scene(&vertices, &indices, num_cameras, &images)?;
        let depth = gpu.depth_view(size);
        Ok(RenderState { window, gpu, depth })
    }

    fn render_frame(
        &self,
        state: &RenderState,
        screenshot: Option<&Path>,
    ) -> Result<FrameOutcome, ViewerError> {
        let frame = match state.gpu.acquire()? {
            FrameRequest::Ready(frame) => frame,
            FrameRequest::Retry => {
                state.window.request_redraw();
                return Ok(FrameOutcome::skipped());
            }
            FrameRequest::Idle => return Ok(FrameOutcome::skipped()),
        };
        let size = state.window.inner_size();
        let size = RenderSize::new(size.width.max(1), size.height.max(1));
        let view = frame
            .texture
            .create_view(&wgpu::TextureViewDescriptor::default());
        let mut encoder = state.gpu.encoder("avm-window-encoder");
        let aspect = size.width as f32 / size.height as f32;
        state.gpu.render(
            &mut encoder,
            RenderTarget {
                color: &view,
                depth: &state.depth,
            },
            &self.controller.view_spec(aspect),
            CLEAR,
        )?;
        state.gpu.submit(encoder);
        if let Some(path) = screenshot {
            self.capture_surface(state, &frame.texture, size, path)?;
        }
        state.gpu.present(frame);
        Ok(FrameOutcome::presented(screenshot.is_some()))
    }

    /// Fails loudly when the adapter cannot map the copy instead of writing
    /// nothing to the file the caller asked for.
    fn capture_surface(
        &self,
        state: &RenderState,
        texture: &wgpu::Texture,
        size: RenderSize,
        path: &Path,
    ) -> Result<(), ViewerError> {
        let readback = state.gpu.readback(size);
        let mut encoder = state.gpu.encoder("avm-screenshot-encoder");
        readback.copy_from_texture(&mut encoder, texture);
        state.gpu.submit(encoder);
        let rgba = readback.read_opaque(state.gpu.format())?;

        let image = image::RgbaImage::from_raw(size.width, size.height, rgba)
            .ok_or_else(|| ViewerError::Screenshot("frame buffer size does not match".into()))?;
        image
            .save_with_format(path, image::ImageFormat::Png)
            .map_err(|error| ViewerError::Screenshot(error.to_string()))?;
        Ok(())
    }

    fn handle_mouse_input(&mut self, button_state: ElementState, button: MouseButton) {
        set_button(
            &mut self.buttons,
            button,
            button_state == ElementState::Pressed,
        );
        if !self.buttons.any() {
            self.last_cursor = None;
        }
    }

    fn handle_cursor_moved(&mut self, state: &mut RenderState, position: PhysicalPosition<f64>) {
        let now = (position.x, position.y);
        let delta = self
            .last_cursor
            .map(|last| (now.0 - last.0, now.1 - last.1));
        self.last_cursor = Some(now);
        let Some((dx, dy)) = delta else {
            return;
        };
        let Some(mode) = self.buttons.mode() else {
            return;
        };
        self.controller
            .drag(mode, dx, dy, state.window.inner_size().height.max(1));
        state.window.request_redraw();
    }

    fn handle_mouse_wheel(&mut self, state: &mut RenderState, delta: MouseScrollDelta) {
        let dy = match delta {
            MouseScrollDelta::LineDelta(_, y) => f64::from(y) * WHEEL_LINE_PIXELS,
            MouseScrollDelta::PixelDelta(position) => position.y,
        };
        self.controller.zoom(dy);
        state.window.request_redraw();
    }

    fn handle_redraw(&mut self, event_loop: &ActiveEventLoop, state: &mut RenderState) {
        let screenshot = if self.screenshot_taken {
            None
        } else {
            self.screenshot.as_deref()
        };
        match self.render_frame(state, screenshot) {
            Ok(outcome) => {
                self.screenshot_taken |= outcome.screenshot;
                if outcome.presented {
                    let size = state.window.inner_size();
                    self.presented_size =
                        Some(RenderSize::new(size.width.max(1), size.height.max(1)));
                }
                let (drawn, step) = next_step(outcome, self.frames_drawn, self.frames);
                self.frames_drawn = drawn;
                match step {
                    FrameStep::Exit => event_loop.exit(),
                    FrameStep::Redraw => state.window.request_redraw(),
                    FrameStep::Idle => {}
                }
            }
            Err(error) => {
                self.error = Some(error);
                event_loop.exit();
            }
        }
    }
}

impl ApplicationHandler for WindowApp {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.state.is_some() {
            return;
        }
        match self.create_state(event_loop) {
            Ok(state) => {
                state.window.request_redraw();
                self.state = Some(state);
            }
            Err(error) => {
                self.error = Some(error);
                event_loop.exit();
            }
        }
    }

    fn window_event(
        &mut self,
        event_loop: &ActiveEventLoop,
        window_id: WindowId,
        event: WindowEvent,
    ) {
        let Some(mut state) = self.state.take() else {
            return;
        };
        if window_id != state.window.id() {
            self.state = Some(state);
            return;
        }
        match event {
            WindowEvent::CloseRequested => event_loop.exit(),
            WindowEvent::Resized(size) => state.resize(size),
            WindowEvent::MouseInput {
                state: button_state,
                button,
                ..
            } => self.handle_mouse_input(button_state, button),
            WindowEvent::CursorMoved { position, .. } => {
                self.handle_cursor_moved(&mut state, position)
            }
            WindowEvent::MouseWheel { delta, .. } => self.handle_mouse_wheel(&mut state, delta),
            WindowEvent::RedrawRequested => self.handle_redraw(event_loop, &mut state),
            _ => {}
        }
        self.state = Some(state);
    }
}

#[cfg(test)]
mod tests {
    use std::num::NonZeroU32;

    use super::{next_step, verify_capture, FrameOutcome, FrameStep};

    const PRESENTED: FrameOutcome = FrameOutcome::presented(true);
    const SKIPPED: FrameOutcome = FrameOutcome::skipped();

    #[test]
    fn a_presented_outcome_records_whether_it_captured() {
        assert_eq!(
            FrameOutcome::presented(false),
            FrameOutcome {
                presented: true,
                screenshot: false,
            }
        );
        assert_eq!(
            FrameOutcome::presented(true),
            FrameOutcome {
                presented: true,
                screenshot: true,
            }
        );
    }

    #[test]
    fn a_skipped_outcome_presents_and_captures_nothing() {
        let outcome = FrameOutcome::skipped();
        assert!(!outcome.presented);
        assert!(!outcome.screenshot);
    }

    /// `Lost`/`Outdated`/`Timeout`/`Occluded` return a skipped outcome: they
    /// must not spend frame budget or claim a screenshot.
    #[test]
    fn a_skipped_redraw_does_not_count_as_a_frame() {
        assert_eq!(
            (0, FrameStep::Redraw),
            next_step(SKIPPED, 0, NonZeroU32::new(2))
        );
        assert_eq!(
            (1, FrameStep::Redraw),
            next_step(SKIPPED, 1, NonZeroU32::new(2))
        );
    }

    #[test]
    fn a_presented_frame_spends_the_budget() {
        assert_eq!(
            (1, FrameStep::Redraw),
            next_step(PRESENTED, 0, NonZeroU32::new(2))
        );
        assert_eq!(
            (2, FrameStep::Exit),
            next_step(PRESENTED, 1, NonZeroU32::new(2))
        );
        assert_eq!(
            (1, FrameStep::Exit),
            next_step(PRESENTED, 0, NonZeroU32::new(1))
        );
    }

    #[test]
    fn an_interactive_run_never_self_exits() {
        assert_eq!((1, FrameStep::Idle), next_step(PRESENTED, 0, None));
        assert_eq!((0, FrameStep::Idle), next_step(SKIPPED, 0, None));
    }

    #[test]
    fn a_requested_but_missing_screenshot_fails_the_run() {
        let path = std::path::Path::new("/tmp/never-written.png");
        assert!(verify_capture(Some(path), false).is_err());
        assert!(verify_capture(Some(path), true).is_ok());
        assert!(verify_capture(None, false).is_ok());
    }
}
