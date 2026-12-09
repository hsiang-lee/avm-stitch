use crate::render::error::RenderError;
use crate::render::gpu::{validate_scene, Gpu};
use crate::render::target::RenderSize;
use crate::render::target::RenderTarget;
use crate::render::vertex::PackedVertex;
use crate::render::view::ViewSpec;

/// Render every view offscreen with an opaque black background.
///
/// Returns [`RenderError::NoAdapter`] (never panics) when no GPU adapter is
/// available.
pub fn render_all_views(
    vertices: &[PackedVertex],
    indices: &[u32],
    num_cameras: usize,
    images: &[image::RgbaImage],
    views: &[ViewSpec],
    size: RenderSize,
) -> Result<Vec<Vec<u8>>, RenderError> {
    render_all_views_with(
        vertices,
        indices,
        num_cameras,
        images,
        views,
        size,
        [0.0, 0.0, 0.0, 1.0],
    )
}

/// Render every view offscreen and return one RGBA8 frame per view, clearing to
/// `clear_color` (linear RGBA in `[0, 1]`, matching `wgpu::Color`).
pub fn render_all_views_with(
    vertices: &[PackedVertex],
    indices: &[u32],
    num_cameras: usize,
    images: &[image::RgbaImage],
    views: &[ViewSpec],
    size: RenderSize,
    clear_color: [f64; 4],
) -> Result<Vec<Vec<u8>>, RenderError> {
    validate_scene(vertices, indices, num_cameras)?;
    if size.width == 0 || size.height == 0 {
        return Err(RenderError::InvalidSize {
            width: size.width,
            height: size.height,
        });
    }

    let gpu = Gpu::headless()?.with_scene(vertices, indices, num_cameras, images)?;
    let frame = OffscreenFrame {
        gpu: &gpu,
        targets: OffscreenTargets::new(&gpu, size),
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
    depth_view: wgpu::TextureView,
    size: RenderSize,
}

impl OffscreenTargets {
    fn new(gpu: &Gpu, size: RenderSize) -> Self {
        let (color_texture, color_view) = gpu.color_target(size);
        let depth_view = gpu.depth_view(size);
        Self {
            color_texture,
            color_view,
            depth_view,
            size,
        }
    }
}

/// One device + one set of targets + one clear colour: everything a single view
/// needs besides the view itself.
struct OffscreenFrame<'a> {
    gpu: &'a Gpu,
    targets: OffscreenTargets,
    clear: wgpu::Color,
}

impl OffscreenFrame<'_> {
    fn render_view(&self, view: &ViewSpec) -> Result<Vec<u8>, RenderError> {
        let readback = self.gpu.readback(self.targets.size);
        let mut encoder = self.gpu.encoder("avm-offscreen-encoder");
        self.gpu.render(
            &mut encoder,
            RenderTarget {
                color: &self.targets.color_view,
                depth: &self.targets.depth_view,
            },
            view,
            self.clear,
        )?;
        readback.copy_from_texture(&mut encoder, &self.targets.color_texture);
        self.gpu.submit(encoder);
        readback.read(self.gpu.format()).map_err(RenderError::from)
    }
}
