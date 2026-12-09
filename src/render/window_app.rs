use std::num::NonZeroU32;
use std::sync::Arc;

use crate::render::gpu::{FrameDrawn, Gpu};
use crate::render::{PackedVertex, RenderError, BACKGROUND_CLEAR};
use thiserror::Error;
use winit::application::ApplicationHandler;
use winit::dpi::{LogicalSize, PhysicalPosition};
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
    #[error(transparent)]
    Render(#[from] RenderError),
}

/// How the viewer ends: an optional frame budget makes it scriptable.
pub struct ViewerOptions {
    pub frames: Option<NonZeroU32>,
}

/// What one redraw actually did. A surface that is not acquired has not
/// presented anything, so counting it as a frame would let `--frames N` exit
/// before a frame reaches the surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct FrameOutcome {
    presented: bool,
}

impl FrameOutcome {
    /// A frame reached the surface: it spends budget.
    const fn presented() -> Self {
        Self { presented: true }
    }

    /// No frame reached the surface: it must not spend budget.
    const fn skipped() -> Self {
        Self { presented: false }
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

pub struct WindowApp {
    // `run_app` needs `&mut self` while holding the loop, so `run` moves the
    // loop out once instead of lending it out of a field.
    event_loop: Option<EventLoop<()>>,
    /// The CPU-side copy is only needed until the GPU upload; taking it drops the
    /// packed geometry and the camera images.
    scene: Option<(Vec<PackedVertex>, Vec<u32>)>,
    images: Option<Vec<image::RgbaImage>>,
    controller: OrbitController,
    window: Option<Arc<Window>>,
    gpu: Option<Gpu>,
    last_cursor: Option<(f64, f64)>,
    buttons: DragButtons,
    error: Option<ViewerError>,
    frames: Option<NonZeroU32>,
    frames_drawn: u32,
    presented_size: Option<(u32, u32)>,
}

impl WindowApp {
    pub fn new(
        vertices: Vec<PackedVertex>,
        indices: Vec<u32>,
        images: Vec<image::RgbaImage>,
        controller: OrbitController,
        options: ViewerOptions,
    ) -> Result<Self, ViewerError> {
        let event_loop =
            EventLoop::new().map_err(|error| ViewerError::NoDisplay(error.to_string()))?;
        event_loop.set_control_flow(ControlFlow::Wait);
        Ok(Self {
            event_loop: Some(event_loop),
            scene: Some((vertices, indices)),
            images: Some(images),
            controller,
            window: None,
            gpu: None,
            last_cursor: None,
            buttons: DragButtons::default(),
            error: None,
            frames: options.frames,
            frames_drawn: 0,
            presented_size: None,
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
        match self.error {
            Some(error) => Err(error),
            None => Ok(()),
        }
    }

    fn report(&self) {
        if self.frames.is_some() {
            match self.presented_size {
                Some(size) => println!(
                    "Presented {} frame(s) at {}x{}",
                    self.frames_drawn, size.0, size.1
                ),
                None => println!("Presented {} frame(s)", self.frames_drawn),
            }
        }
    }

    fn open_window(
        &mut self,
        event_loop: &ActiveEventLoop,
    ) -> Result<(Arc<Window>, Gpu), ViewerError> {
        let (vertices, indices) = self.scene.take().ok_or_else(|| {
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
        let width = size.width.max(1);
        let height = size.height.max(1);
        let gpu = Gpu::for_window(window.clone(), width, height)?
            .with_scene(&vertices, &indices, &images)?;
        Ok((window, gpu))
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

    fn handle_cursor_moved(&mut self, position: PhysicalPosition<f64>) {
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
        let Some(window) = self.window.clone() else {
            return;
        };
        self.controller
            .drag(mode, dx, dy, window.inner_size().height.max(1));
        window.request_redraw();
    }

    fn handle_mouse_wheel(&mut self, delta: MouseScrollDelta) {
        let dy = match delta {
            MouseScrollDelta::LineDelta(_, y) => f64::from(y) * WHEEL_LINE_PIXELS,
            MouseScrollDelta::PixelDelta(position) => position.y,
        };
        self.controller.zoom(dy);
        if let Some(window) = self.window.as_ref() {
            window.request_redraw();
        }
    }

    fn handle_redraw(&mut self, event_loop: &ActiveEventLoop) {
        let (Some(window), Some(gpu)) = (self.window.as_ref(), self.gpu.as_ref()) else {
            return;
        };
        let size = window.inner_size();
        let (width, height) = (size.width.max(1), size.height.max(1));
        let spec = self.controller.view_spec(width as f32 / height as f32);

        let outcome = match gpu.draw_surface_frame(&spec, CLEAR) {
            Ok(FrameDrawn::Presented) => FrameOutcome::presented(),
            Ok(FrameDrawn::Retry) => {
                window.request_redraw();
                FrameOutcome::skipped()
            }
            Ok(FrameDrawn::Idle) => FrameOutcome::skipped(),
            Err(error) => {
                self.error = Some(error.into());
                event_loop.exit();
                return;
            }
        };

        if outcome.presented {
            self.presented_size = Some((width, height));
        }
        let (frames_drawn, step) = next_step(outcome, self.frames_drawn, self.frames);
        self.frames_drawn = frames_drawn;
        match step {
            FrameStep::Exit => event_loop.exit(),
            FrameStep::Redraw => window.request_redraw(),
            FrameStep::Idle => {}
        }
    }
}

impl ApplicationHandler for WindowApp {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.window.is_some() {
            return;
        }
        match self.open_window(event_loop) {
            Ok((window, gpu)) => {
                window.request_redraw();
                self.window = Some(window);
                self.gpu = Some(gpu);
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
        let Some(window) = self.window.clone() else {
            return;
        };
        if window_id != window.id() {
            return;
        }
        match event {
            WindowEvent::CloseRequested => event_loop.exit(),
            WindowEvent::Resized(size) if size.width > 0 && size.height > 0 => {
                if let Some(gpu) = self.gpu.as_mut() {
                    gpu.resize_surface(size.width, size.height);
                }
                window.request_redraw();
            }
            WindowEvent::MouseInput {
                state: button_state,
                button,
                ..
            } => self.handle_mouse_input(button_state, button),
            WindowEvent::CursorMoved { position, .. } => self.handle_cursor_moved(position),
            WindowEvent::MouseWheel { delta, .. } => self.handle_mouse_wheel(delta),
            WindowEvent::RedrawRequested => self.handle_redraw(event_loop),
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use std::num::NonZeroU32;

    use super::{next_step, FrameOutcome, FrameStep};

    const PRESENTED: FrameOutcome = FrameOutcome::presented();
    const SKIPPED: FrameOutcome = FrameOutcome::skipped();

    #[test]
    fn a_skipped_outcome_presents_nothing() {
        assert!(!FrameOutcome::skipped().presented);
    }

    /// `Lost`/`Outdated`/`Timeout`/`Occluded` return a skipped outcome: they
    /// must not spend frame budget.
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
}
