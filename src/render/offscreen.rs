use crate::render::error::RenderError;
use crate::render::gpu::{create_depth_attachment, validate_scene, Gpu};
use crate::bowl::PackedVertex;

/// Render every view offscreen with an opaque black background.
///
/// Returns [`RenderError::NoAdapter`] (never panics) when no GPU adapter is
/// available.
///
/// `images.len()` must match the number of cameras baked into `vertices`: extra layers carry zero weights and are dropped, missing layers sample as 0, and either mismatch yields an incomplete frame without an error.
pub fn render_all_views(
    vertices: &[PackedVertex],
    indices: &[u32],
    images: &[image::RgbaImage],
    views: &[[[f32; 4]; 4]],
    width: u32,
    height: u32,
) -> Result<Vec<Vec<u8>>, RenderError> {
    render_all_views_with(
        vertices,
        indices,
        images,
        views,
        width,
        height,
        [0.0, 0.0, 0.0, 1.0],
    )
}

/// Render every view offscreen and return one RGBA8 frame per view, clearing to
/// `clear_color` (linear RGBA in `[0, 1]`, matching `wgpu::Color`).
///
/// `images.len()` must match the number of cameras baked into `vertices`: extra layers carry zero weights and are dropped, missing layers sample as 0, and either mismatch yields an incomplete frame without an error.
pub fn render_all_views_with(
    vertices: &[PackedVertex],
    indices: &[u32],
    images: &[image::RgbaImage],
    views: &[[[f32; 4]; 4]],
    width: u32,
    height: u32,
    clear_color: [f64; 4],
) -> Result<Vec<Vec<u8>>, RenderError> {
    validate_scene(vertices, indices)?;
    if width == 0 || height == 0 {
        return Err(RenderError::InvalidSize { width, height });
    }

    let gpu = Gpu::headless(vertices, indices, images)?;
    let (color_texture, color_view) = gpu.color_target(width, height);
    let frame = OffscreenFrame {
        gpu: &gpu,
        targets: OffscreenTargets {
            depth_attachment: create_depth_attachment(gpu.device(), width, height),
            color_texture,
            color_view,
            size: (width, height),
        },
        clear: wgpu::Color {
            r: clear_color[0],
            g: clear_color[1],
            b: clear_color[2],
            a: clear_color[3],
        },
    };

    views.iter().map(|view| frame.render_view(view)).collect()
}

/// Color + depth attachments shared by every view of one offscreen render.
struct OffscreenTargets {
    color_texture: wgpu::Texture,
    color_view: wgpu::TextureView,
    depth_attachment: wgpu::TextureView,
    size: (u32, u32),
}

/// One device + one set of targets + one clear colour: everything a single view
/// needs besides the view itself.
struct OffscreenFrame<'a> {
    gpu: &'a Gpu,
    targets: OffscreenTargets,
    clear: wgpu::Color,
}

impl OffscreenFrame<'_> {
    fn render_view(&self, view: &[[f32; 4]; 4]) -> Result<Vec<u8>, RenderError> {
        let (width, height) = self.targets.size;
        let readback = TextureReadback::new(self.gpu.device().clone(), width, height);
        let mut encoder = self.gpu.encoder("avm-offscreen-encoder");
        self.gpu.render(
            &mut encoder,
            &self.targets.color_view,
            &self.targets.depth_attachment,
            view,
            self.clear,
        )?;
        readback.copy_from_texture(&mut encoder, &self.targets.color_texture);
        self.gpu.submit(encoder);
        readback.read(self.gpu.format()).map_err(RenderError::from)
    }
}

/// Failure while copying a texture back to CPU memory.
#[derive(Debug, thiserror::Error)]
#[error("{0}")]
pub(crate) struct ReadbackError(String);

impl ReadbackError {
    fn new(error: impl std::fmt::Display) -> Self {
        Self(error.to_string())
    }
}

/// A staging buffer sized for one `size` texture, carrying the padded row
/// layout wgpu requires for `copy_texture_to_buffer` plus the unpad on read.
pub(crate) struct TextureReadback {
    device: wgpu::Device,
    buffer: wgpu::Buffer,
    padded_bytes_per_row: u32,
    size: (u32, u32),
}

impl TextureReadback {
    pub(crate) fn new(device: wgpu::Device, width: u32, height: u32) -> Self {
        let unpadded = width * 4;
        let padded_bytes_per_row =
            unpadded.div_ceil(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT)
                * wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
        let buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("avm-readback"),
            size: u64::from(padded_bytes_per_row) * u64::from(height),
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        Self {
            device,
            buffer,
            padded_bytes_per_row,
            size: (width, height),
        }
    }

    /// Appends the copy of `texture` into this readback buffer to `encoder`.
    pub(crate) fn copy_from_texture(
        &self,
        encoder: &mut wgpu::CommandEncoder,
        texture: &wgpu::Texture,
    ) {
        encoder.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &self.buffer,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(self.padded_bytes_per_row),
                    rows_per_image: Some(self.size.1),
                },
            },
            wgpu::Extent3d {
                width: self.size.0,
                height: self.size.1,
                depth_or_array_layers: 1,
            },
        );
    }

    /// Maps the copied texture and returns its pixels in RGBA channel order,
    /// keeping the source alpha channel.
    pub(crate) fn read(
        &self,
        format: wgpu::TextureFormat,
    ) -> Result<Vec<u8>, ReadbackError> {
        let (sender, receiver) = std::sync::mpsc::channel();
        self.buffer
            .slice(..)
            .map_async(wgpu::MapMode::Read, move |result| {
                let _ = sender.send(result);
            });
        self.device
            .poll(wgpu::PollType::wait_indefinitely())
            .map_err(ReadbackError::new)?;
        receiver
            .recv()
            .map_err(ReadbackError::new)?
            .map_err(ReadbackError::new)?;

        // The memory slots are the format's channel order, not channel names:
        // BGRA stores blue first, RGBA stores red first.
        let bgra = matches!(
            format,
            wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Bgra8UnormSrgb
        );
        let mut rgba = Vec::with_capacity((self.size.0 * self.size.1 * 4) as usize);
        {
            let mapped = self
                .buffer
                .slice(..)
                .get_mapped_range()
                .map_err(ReadbackError::new)?;
            let row_bytes = (self.size.0 * 4) as usize;
            for row in 0..self.size.1 as usize {
                let start = row * self.padded_bytes_per_row as usize;
                for pixel in mapped[start..start + row_bytes].chunks_exact(4) {
                    let [slot0, slot1, slot2, slot3] =
                        [pixel[0], pixel[1], pixel[2], pixel[3]];
                    let (r, g, b, a) = if bgra {
                        (slot2, slot1, slot0, slot3)
                    } else {
                        (slot0, slot1, slot2, slot3)
                    };
                    rgba.extend_from_slice(&[r, g, b, a]);
                }
            }
        }
        self.buffer.unmap();
        Ok(rgba)
    }
}
