//! GPU bring-up shared by the offscreen and window render paths.

mod pipeline;
mod scene;

use crate::bowl::PackedVertex;
use crate::render::error::RenderError;

use scene::Scene;

pub(crate) const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
/// Camera images are uploaded as RGBA8, so this texture stays RGBA even when the
/// window surface prefers BGRA.
pub(crate) const CAMERA_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;

pub use pipeline::SHADER_SOURCE;
pub(crate) use scene::validate_scene;

pub struct Gpu {
    device: wgpu::Device,
    queue: wgpu::Queue,
    surface: Option<SurfaceState>,
    format: wgpu::TextureFormat,
    scene: Scene,
}

struct SurfaceState {
    surface: wgpu::Surface<'static>,
    config: wgpu::SurfaceConfiguration,
    depth_attachment: wgpu::TextureView,
}

/// What one request for a frame produced.
enum Acquired {
    Frame(wgpu::SurfaceTexture),
    // surface lost/outdated: reconfigured, caller should ask again
    Retry,
    // timeout/occluded: no frame, caller should wait
    Idle,
}

/// One surface frame: what the draw attempt produced.
pub enum FrameDrawn {
    Presented,
    /// Surface lost or outdated; it was reconfigured, ask for another redraw.
    Retry,
    /// Timeout or occluded: no frame this time.
    Idle,
}

impl Gpu {
    /// `images.len()` must match the number of cameras baked into `vertices`: extra layers carry zero weights and are dropped, missing layers sample as 0, and either mismatch yields an incomplete frame without an error.
    pub fn headless(
        vertices: &[PackedVertex],
        indices: &[u32],
        images: &[image::RgbaImage],
    ) -> Result<Self, RenderError> {
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
        let (_adapter, device, queue) =
            Self::from_instance(&instance, None, "avm-offscreen-device")?;
        let format = wgpu::TextureFormat::Rgba8Unorm;
        let scene = Scene::upload(&device, &queue, format, vertices, indices, images)?;
        Ok(Self {
            device,
            queue,
            surface: None,
            format,
            scene,
        })
    }

    /// The adapter is picked against the surface it has to present to: on a
    /// hybrid-graphics machine the wrong adapter can leave the surface without
    /// a usable format.
    ///
    /// `images.len()` must match the number of cameras baked into `vertices`: extra layers carry zero weights and are dropped, missing layers sample as 0, and either mismatch yields an incomplete frame without an error.
    pub fn for_window(
        target: impl Into<wgpu::SurfaceTarget<'static>>,
        size: (u32, u32),
        vertices: &[PackedVertex],
        indices: &[u32],
        images: &[image::RgbaImage],
    ) -> Result<Self, RenderError> {
        let (width, height) = size;
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
        let surface = instance
            .create_surface(target)
            .map_err(|error| RenderError::Surface(error.to_string()))?;
        let (adapter, device, queue) =
            Self::from_instance(&instance, Some(&surface), "avm-window-device")?;
        let (config, format) = surface_config(&adapter, &device, &surface, width, height)?;
        let depth_attachment = create_depth_attachment(&device, config.width, config.height);
        let scene = Scene::upload(&device, &queue, format, vertices, indices, images)?;
        Ok(Self {
            device,
            queue,
            surface: Some(SurfaceState {
                surface,
                config,
                depth_attachment,
            }),
            format,
            scene,
        })
    }

    fn from_instance(
        instance: &wgpu::Instance,
        compatible_surface: Option<&wgpu::Surface<'_>>,
        label: &str,
    ) -> Result<(wgpu::Adapter, wgpu::Device, wgpu::Queue), RenderError> {
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::LowPower,
            force_fallback_adapter: false,
            compatible_surface,
            apply_limit_buckets: false,
        }))
        .map_err(|_| RenderError::NoAdapter)?;

        let (device, queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
            label: Some(label),
            required_features: wgpu::Features::empty(),
            required_limits: wgpu::Limits::downlevel_defaults(),
            experimental_features: wgpu::ExperimentalFeatures::disabled(),
            memory_hints: wgpu::MemoryHints::default(),
            trace: wgpu::Trace::Off,
        }))
        .map_err(|error| RenderError::Device(error.to_string()))?;
        Ok((adapter, device, queue))
    }

    pub fn format(&self) -> wgpu::TextureFormat {
        self.format
    }

    fn acquire(&self) -> Result<Acquired, RenderError> {
        let Some(state) = self.surface.as_ref() else {
            return Ok(Acquired::Idle);
        };
        match state.surface.get_current_texture() {
            wgpu::CurrentSurfaceTexture::Success(frame)
            | wgpu::CurrentSurfaceTexture::Suboptimal(frame) => Ok(Acquired::Frame(frame)),
            wgpu::CurrentSurfaceTexture::Lost | wgpu::CurrentSurfaceTexture::Outdated => {
                state.surface.configure(&self.device, &state.config);
                Ok(Acquired::Retry)
            }
            wgpu::CurrentSurfaceTexture::Validation => Err(RenderError::SurfaceValidation),
            wgpu::CurrentSurfaceTexture::Timeout | wgpu::CurrentSurfaceTexture::Occluded => {
                Ok(Acquired::Idle)
            }
        }
    }

    pub fn resize_surface(&mut self, width: u32, height: u32) {
        if self.surface.is_none() {
            return;
        }
        let depth_attachment = create_depth_attachment(&self.device, width, height);
        let Some(state) = self.surface.as_mut() else {
            return;
        };
        state.config.width = width;
        state.config.height = height;
        state.surface.configure(&self.device, &state.config);
        state.depth_attachment = depth_attachment;
    }

    pub fn color_target(&self, width: u32, height: u32) -> (wgpu::Texture, wgpu::TextureView) {
        let texture = self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("avm-offscreen-color"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: self.format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        let view = texture.create_view(&wgpu::TextureViewDescriptor::default());
        (texture, view)
    }

    /// The window path owns exactly one depth attachment for the surface, kept
    /// in step with the surface configuration by [`Self::resize_surface`].
    fn depth_attachment(&self) -> &wgpu::TextureView {
        &self
            .surface
            .as_ref()
            .expect("the window render path runs on a surface-backed Gpu")
            .depth_attachment
    }

    pub fn encoder(&self, label: &str) -> wgpu::CommandEncoder {
        self.device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some(label) })
    }

    pub fn submit(&self, encoder: wgpu::CommandEncoder) {
        self.queue.submit([encoder.finish()]);
    }

    /// Acquires the next surface frame, draws `view` into it, then presents.
    /// Nothing about the swapchain leaks out.
    pub fn draw_surface_frame(
        &self,
        view: &[[f32; 4]; 4],
        clear: wgpu::Color,
    ) -> Result<FrameDrawn, RenderError> {
        let frame = match self.acquire()? {
            Acquired::Frame(frame) => frame,
            Acquired::Retry => return Ok(FrameDrawn::Retry),
            Acquired::Idle => return Ok(FrameDrawn::Idle),
        };
        let color = frame
            .texture
            .create_view(&wgpu::TextureViewDescriptor::default());
        let mut encoder = self.encoder("avm-window-encoder");
        self.render(
            &mut encoder,
            &color,
            self.depth_attachment(),
            view,
            clear,
        )?;
        self.submit(encoder);
        self.queue.present(frame);
        Ok(FrameDrawn::Presented)
    }

    pub(crate) fn device(&self) -> &wgpu::Device {
        &self.device
    }
}

fn surface_config(
    adapter: &wgpu::Adapter,
    device: &wgpu::Device,
    surface: &wgpu::Surface<'_>,
    width: u32,
    height: u32,
) -> Result<(wgpu::SurfaceConfiguration, wgpu::TextureFormat), RenderError> {
    let capabilities = surface.get_capabilities(adapter);
    let format = capabilities
        .formats
        .iter()
        .copied()
        .find(|format| !format.is_srgb())
        .or_else(|| capabilities.formats.first().copied())
        .ok_or(RenderError::SurfaceUnsupported)?;
    let config = wgpu::SurfaceConfiguration {
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
        format,
        color_space: wgpu::SurfaceColorSpace::Auto,
        width: width.max(1),
        height: height.max(1),
        present_mode: wgpu::PresentMode::Fifo,
        desired_maximum_frame_latency: 2,
        alpha_mode: capabilities
            .alpha_modes
            .first()
            .copied()
            .unwrap_or(wgpu::CompositeAlphaMode::Auto),
        view_formats: Vec::new(),
    };
    surface.configure(device, &config);
    Ok((config, format))
}

pub(crate) fn create_depth_attachment(
    device: &wgpu::Device,
    width: u32,
    height: u32,
) -> wgpu::TextureView {
    device
        .create_texture(&wgpu::TextureDescriptor {
            label: Some("avm-depth"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: DEPTH_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        })
        .create_view(&wgpu::TextureViewDescriptor::default())
}
