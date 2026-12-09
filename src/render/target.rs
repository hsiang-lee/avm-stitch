/// The color and depth attachments of one frame, paired so a caller cannot
/// transpose them positionally.
#[derive(Clone, Copy)]
pub struct RenderTarget<'a> {
    pub color: &'a wgpu::TextureView,
    pub depth: &'a wgpu::TextureView,
}
