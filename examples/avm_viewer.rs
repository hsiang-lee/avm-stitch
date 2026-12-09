use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::Arc;

use avm_stitch::bowl::{BowlModel, PackedVertex};
use avm_stitch::config::Config;
use avm_stitch::render::controller::{DragButton, OrbitController};
use avm_stitch::render::{FrameDrawn, Gpu, RenderError, BACKGROUND_CLEAR};
use winit::application::ApplicationHandler;
use winit::dpi::{LogicalSize, PhysicalPosition};
use winit::event::{ElementState, MouseButton, MouseScrollDelta, WindowEvent};
use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoop};
use winit::window::{Window, WindowId};

const DEFAULT_DATA_DIR: &str = "examples/data_8";

#[derive(Debug, thiserror::Error)]
enum ViewerError {
    #[error("no display available for the interactive window: {0}")]
    NoDisplay(String),
    #[error("the window system event loop failed: {0}")]
    EventLoop(String),
    #[error("failed to create the window: {0}")]
    Window(String),
    #[error(transparent)]
    Render(#[from] RenderError),
}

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

/// CPU-side copies, dropped as soon as they are uploaded.
struct InitialScene {
    vertices: Vec<PackedVertex>,
    indices: Vec<u32>,
    images: Vec<image::RgbaImage>,
}

pub struct WindowApp {
    pending: Option<InitialScene>,
    controller: OrbitController,
    window: Option<Arc<Window>>,
    gpu: Option<Gpu>,
    error: Option<ViewerError>,
}

impl WindowApp {
    pub fn new(
        model: &BowlModel,
        images: Vec<image::RgbaImage>,
        controller: OrbitController,
    ) -> Self {
        let pending = Some(InitialScene {
            vertices: model.vertex_buffer(),
            indices: model.index_buffer(),
            images,
        });
        Self {
            pending,
            controller,
            window: None,
            gpu: None,
            error: None,
        }
    }

    fn run(mut self) -> Result<(), ViewerError> {
        let event_loop =
            EventLoop::new().map_err(|error| ViewerError::NoDisplay(error.to_string()))?;
        event_loop.set_control_flow(ControlFlow::Wait);
        event_loop
            .run_app(&mut self)
            .map_err(|error| ViewerError::EventLoop(error.to_string()))?;
        match self.error {
            Some(error) => Err(error),
            None => Ok(()),
        }
    }

    fn open_window(&mut self, event_loop: &ActiveEventLoop) -> Result<(), ViewerError> {
        let Some(scene) = self.pending.take() else {
            return Err(ViewerError::EventLoop("the scene was already uploaded".into()));
        };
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
        let gpu = Gpu::for_window(
            window.clone(),
            (width, height),
            &scene.vertices,
            &scene.indices,
            &scene.images,
        )?;
        window.request_redraw();
        self.window = Some(window);
        self.gpu = Some(gpu);
        Ok(())
    }

    fn handle_cursor_moved(&mut self, position: PhysicalPosition<f64>) {
        let Some(window) = self.window.as_ref() else {
            return;
        };
        let height = window.inner_size().height.max(1);
        self.controller.cursor_moved((position.x, position.y), height);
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
        let view = self.controller.view_projection(width as f32 / height as f32);

        match gpu.draw_surface_frame(&view, CLEAR) {
            Ok(FrameDrawn::Presented) => {}
            Ok(FrameDrawn::Retry) => window.request_redraw(),
            Ok(FrameDrawn::Idle) => {}
            Err(error) => {
                self.error = Some(error.into());
                event_loop.exit();
            }
        }
    }
}

impl ApplicationHandler for WindowApp {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.window.is_some() {
            return;
        }
        if let Err(error) = self.open_window(event_loop) {
            self.error = Some(error);
            event_loop.exit();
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
            } => {
                let pressed = button_state == ElementState::Pressed;
                match button {
                    MouseButton::Left => self.controller.press(DragButton::Left, pressed),
                    MouseButton::Right => self.controller.press(DragButton::Right, pressed),
                    MouseButton::Middle => self.controller.press(DragButton::Middle, pressed),
                    _ => {}
                }
            }
            WindowEvent::CursorMoved { position, .. } => self.handle_cursor_moved(position),
            WindowEvent::MouseWheel { delta, .. } => self.handle_mouse_wheel(delta),
            WindowEvent::RedrawRequested => self.handle_redraw(event_loop),
            _ => {}
        }
    }
}

fn main() -> ExitCode {
    let data_dir = match parse_args() {
        Ok(data_dir) => data_dir,
        Err(error) => {
            eprintln!("avm-viewer: {error}");
            return ExitCode::FAILURE;
        }
    };
    match run(data_dir) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("avm-viewer: {error}");
            ExitCode::FAILURE
        }
    }
}

fn parse_args() -> Result<PathBuf, String> {
    let mut data_dir = None;
    for argument in std::env::args().skip(1) {
        match argument.as_str() {
            option if option.starts_with("--") => {
                return Err(format!("unknown option {option}"));
            }
            directory if data_dir.is_none() => data_dir = Some(PathBuf::from(directory)),
            extra => return Err(format!("unexpected argument {extra}")),
        }
    }
    Ok(data_dir.unwrap_or_else(|| PathBuf::from(DEFAULT_DATA_DIR)))
}

fn run(data_dir: PathBuf) -> Result<(), Box<dyn std::error::Error>> {
    let json_path = data_dir.join("calibration.json");
    let config = Config::load_from_path(&json_path)?;
    let bowl = config.bowl_params();
    let model = BowlModel::new(&bowl, &config.cameras);
    let images = config
        .cameras
        .iter()
        .map(|camera| {
            let path = data_dir.join(camera.image_file());
            image::open(&path)
                .map_err(|source| {
                    format!("failed to load camera image {}: {source}", path.display())
                })
                .map(|image| image.to_rgba8())
        })
        .collect::<Result<Vec<_>, _>>()?;
    let controller = OrbitController::from_home(&bowl);
    println!("Controls:  LMB=rotate  RMB=zoom  MMB=pan");
    WindowApp::new(&model, images, controller).run()?;
    Ok(())
}

