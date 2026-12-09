use crate::render::vertex::PackedVertex;

use super::Gpu;

// `num_cameras` is read from the uniform buffer in the fragment stage, so the
// camera array needs only `texture_2d_array` plus an explicit sampler.
pub const SHADER_SOURCE: &str = include_str!("../shader.wgsl");

impl Gpu {
    pub(super) fn stitch_pipeline(&self, pipeline_layout: &wgpu::PipelineLayout) -> wgpu::RenderPipeline {
        let shader = self
            .device
            .create_shader_module(wgpu::ShaderModuleDescriptor {
                label: Some("avm-scene-shader"),
                source: wgpu::ShaderSource::Wgsl(SHADER_SOURCE.into()),
            });
        self.device
            .create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("avm-scene-pipeline"),
                layout: Some(pipeline_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_main"),
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                    buffers: &[Some(PackedVertex::layout())],
                },
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    strip_index_format: None,
                    front_face: wgpu::FrontFace::Ccw,
                    cull_mode: None,
                    unclipped_depth: false,
                    polygon_mode: wgpu::PolygonMode::Fill,
                    conservative: false,
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: super::DEPTH_FORMAT,
                    depth_write_enabled: Some(true),
                    depth_compare: Some(wgpu::CompareFunction::Less),
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: wgpu::MultisampleState::default(),
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fs_main"),
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: self.format,
                        blend: None,
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                }),
                multiview_mask: None,
                cache: None,
            })
    }
}

#[cfg(test)]
mod tests {
    use super::SHADER_SOURCE;


fn parse() -> naga::Module {
    naga::front::wgsl::parse_str(SHADER_SOURCE).expect("WGSL must parse")
}

/// The value type behind a global variable, unwrapping its pointer if any.
fn pointee(module: &naga::Module, ty: naga::Handle<naga::Type>) -> &naga::TypeInner {
    match &module.types[ty].inner {
        naga::TypeInner::Pointer { base, .. } => &module.types[*base].inner,
        inner => inner,
    }
}

#[test]
fn shader_parses_and_validates_with_naga() {
    let module = parse();
    let mut validator = naga::valid::Validator::new(
        naga::valid::ValidationFlags::all(),
        naga::valid::Capabilities::all(),
    );
    validator.validate(&module).expect("WGSL must validate");
}

#[test]
fn shader_uses_a_texture_array_and_the_hard_weight_gate() {
    let module = parse();

    // The camera texture is bound as an array of 2D images.
    let has_arrayed_d2_image = module.global_variables.iter().any(|(_, global)| {
        matches!(
            pointee(&module, global.ty),
            naga::TypeInner::Image {
                dim: naga::ImageDimension::D2,
                arrayed: true,
                ..
            }
        )
    });
    assert!(
        has_arrayed_d2_image,
        "no global holds a texture_2d_array-like image type"
    );

    // One guarded sample per camera layer.
    let fragment = module
        .entry_points
        .iter()
        .find(|entry| entry.name == "fs_main")
        .expect("fs_main entry point");
    let samples = fragment
        .function
        .expressions
        .iter()
        .filter(|(_, expr)| matches!(expr, naga::Expression::ImageSample { .. }))
        .count();
    assert_eq!(8, samples, "all eight camera layers must be sampled");

    // The hard weight gate uses the constant 0.001.
    let has_weight_min = module.global_expressions.iter().any(|(_, expr)| {
        matches!(expr, naga::Expression::Literal(naga::Literal::F32(value)) if *value == 0.001)
    });
    assert!(
        has_weight_min,
        "the 0.001 hard-gate literal must be a constant expression"
    );
}

#[test]
fn shader_has_the_expected_entry_points() {
    let module = parse();
    let vertex = module
        .entry_points
        .iter()
        .find(|entry| entry.stage == naga::ShaderStage::Vertex)
        .expect("vertex entry point");
    let fragment = module
        .entry_points
        .iter()
        .find(|entry| entry.stage == naga::ShaderStage::Fragment)
        .expect("fragment entry point");
    assert_eq!("vs_main", vertex.name);
    assert_eq!("fs_main", fragment.name);
}
}
