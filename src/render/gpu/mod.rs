//! GPU bring-up shared by the offscreen and window render paths.

mod pipeline;
mod scene;

use crate::render::error::RenderError;
use crate::render::readback::TextureReadback;
use crate::render::target::RenderTarget;
use crate::render::view::ViewSpec;

use scene::Scene;

pub(crate) const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
/// Camera images are uploaded as RGBA8, so this texture stays RGBA even when the
/// window surface prefers BGRA.
pub(crate) const CAMERA_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;

pub use pipeline::SHADER_SOURCE;
pub(crate) use scene::validate_scene;

pub struct Gpu {
    adapter: wgpu::Adapter,
    device: wgpu::Device,
    queue: wgpu::Queue,
    surface: Option<SurfaceState>,
    format: wgpu::TextureFormat,
    scene: Option<Scene>,
}

struct SurfaceState {
    surface: wgpu::Surface<'static>,
    config: wgpu::SurfaceConfiguration,
    depth_attachment: wgpu::TextureView,
}

/// What one request for a frame produced.
pub enum FrameRequest {
    Ready(wgpu::SurfaceTexture),
    // surface lost/outdated: reconfigured, caller should ask again
    Retry,
    // timeout/occluded: no frame, caller should wait
    Idle,
}

/// One surface frame: what the draw attempt produced.
pub enum FrameDrawn {
    Presented { captured: Option<Vec<u8>> },
    /// Surface lost or outdated; it was reconfigured, ask for another redraw.
    Retry,
    /// Timeout or occluded: no frame this time.
    Idle,
}

impl Gpu {
    pub fn headless() -> Result<Self, RenderError> {
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
        let (adapter, device, queue) =
            Self::from_instance(&instance, None, "avm-offscreen-device")?;
        Ok(Self {
            adapter,
            device,
            queue,
            surface: None,
            format: wgpu::TextureFormat::Rgba8Unorm,
            scene: None,
        })
    }

    /// The adapter is picked against the surface it has to present to: on a
    /// hybrid-graphics machine the wrong adapter can leave the surface without
    /// a usable format.
    pub fn for_window(
        target: impl Into<wgpu::SurfaceTarget<'static>>,
        width: u32,
        height: u32,
        want_copy: bool,
    ) -> Result<Self, RenderError> {
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
        let surface = instance
            .create_surface(target)
            .map_err(|error| RenderError::Surface(error.to_string()))?;
        let (adapter, device, queue) =
            Self::from_instance(&instance, Some(&surface), "avm-window-device")?;
        let mut gpu = Self {
            adapter,
            device,
            queue,
            surface: None,
            format: wgpu::TextureFormat::Rgba8Unorm,
            scene: None,
        };
        let (config, format) = gpu.surface_config(&surface, width, height, want_copy)?;
        gpu.format = format;
        let depth_attachment = gpu.create_depth_attachment(config.width, config.height);
        gpu.surface = Some(SurfaceState {
            surface,
            config,
            depth_attachment,
        });
        Ok(gpu)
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

    fn surface_config(
        &self,
        surface: &wgpu::Surface<'_>,
        width: u32,
        height: u32,
        want_copy: bool,
    ) -> Result<(wgpu::SurfaceConfiguration, wgpu::TextureFormat), RenderError> {
        let capabilities = surface.get_capabilities(&self.adapter);
        let format = capabilities
            .formats
            .iter()
            .copied()
            .find(|format| !format.is_srgb())
            .or_else(|| capabilities.formats.first().copied())
            .ok_or(RenderError::SurfaceUnsupported)?;
        let mut usage = wgpu::TextureUsages::RENDER_ATTACHMENT;
        if want_copy {
            if !capabilities.usages.contains(wgpu::TextureUsages::COPY_SRC) {
                return Err(RenderError::ScreenshotUnsupported);
            }
            usage |= wgpu::TextureUsages::COPY_SRC;
        }
        let config = wgpu::SurfaceConfiguration {
            usage,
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
        surface.configure(&self.device, &config);
        Ok((config, format))
    }

    pub fn format(&self) -> wgpu::TextureFormat {
        self.format
    }

    fn acquire(&self) -> Result<FrameRequest, RenderError> {
        let Some(state) = self.surface.as_ref() else {
            return Ok(FrameRequest::Idle);
        };
        match state.surface.get_current_texture() {
            wgpu::CurrentSurfaceTexture::Success(frame)
            | wgpu::CurrentSurfaceTexture::Suboptimal(frame) => Ok(FrameRequest::Ready(frame)),
            wgpu::CurrentSurfaceTexture::Lost | wgpu::CurrentSurfaceTexture::Outdated => {
                state.surface.configure(&self.device, &state.config);
                Ok(FrameRequest::Retry)
            }
            wgpu::CurrentSurfaceTexture::Validation => Err(RenderError::SurfaceValidation),
            wgpu::CurrentSurfaceTexture::Timeout | wgpu::CurrentSurfaceTexture::Occluded => {
                Ok(FrameRequest::Idle)
            }
        }
    }

    pub fn resize_surface(&mut self, width: u32, height: u32) {
        if self.surface.is_none() {
            return;
        }
        let depth_attachment = self.create_depth_attachment(width, height);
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

    pub fn create_depth_attachment(&self, width: u32, height: u32) -> wgpu::TextureView {
        self.device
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

    /// The window path owns exactly one depth attachment for the surface, kept
    /// in step with the surface configuration by [`Self::resize_surface`].
    fn depth_attachment(&self) -> &wgpu::TextureView {
        &self.surface_state().depth_attachment
    }

    fn surface_state(&self) -> &SurfaceState {
        self.surface
            .as_ref()
            .expect("the window render path runs on a surface-backed Gpu")
    }

    pub fn encoder(&self, label: &str) -> wgpu::CommandEncoder {
        self.device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some(label) })
    }

    pub fn submit(&self, encoder: wgpu::CommandEncoder) {
        self.queue.submit([encoder.finish()]);
    }

    fn present(&self, frame: wgpu::SurfaceTexture) {
        self.queue.present(frame);
    }

    /// Acquires the next surface frame, draws `view` into it, optionally reads
    /// the pixels back, then presents. Nothing about the swapchain leaks out.
    pub fn draw_surface_frame(
        &self,
        view: &ViewSpec,
        clear: wgpu::Color,
        capture: bool,
    ) -> Result<FrameDrawn, RenderError> {
        let frame = match self.acquire()? {
            FrameRequest::Ready(frame) => frame,
            FrameRequest::Retry => return Ok(FrameDrawn::Retry),
            FrameRequest::Idle => return Ok(FrameDrawn::Idle),
        };
        let state = self.surface_state();
        let (width, height) = (state.config.width, state.config.height);
        let color = frame
            .texture
            .create_view(&wgpu::TextureViewDescriptor::default());
        let mut encoder = self.encoder("avm-window-encoder");
        self.render(
            &mut encoder,
            RenderTarget {
                color: &color,
                depth: self.depth_attachment(),
            },
            view,
            clear,
        )?;
        self.submit(encoder);

        // The copy has to read the very texture the frame presents, so it is
        // queued before the frame leaves this function.
        let captured = if capture {
            let readback = self.readback(width, height);
            let mut encoder = self.encoder("avm-screenshot-encoder");
            readback.copy_from_texture(&mut encoder, &frame.texture);
            self.submit(encoder);
            Some(readback.read_opaque(self.format())?)
        } else {
            None
        };

        self.present(frame);
        Ok(FrameDrawn::Presented { captured })
    }

    pub fn readback(&self, width: u32, height: u32) -> TextureReadback {
        TextureReadback::new(self.device.clone(), width, height)
    }
}
