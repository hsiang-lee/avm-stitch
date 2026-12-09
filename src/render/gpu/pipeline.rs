use super::Gpu;

// `num_cameras` is read from the uniform buffer in the fragment stage, so the
// camera array needs only `texture_2d_array` plus an explicit sampler.
pub const SHADER_SOURCE: &str = include_str!("../shader.wgsl");

fn vertex_layout() -> wgpu::VertexBufferLayout<'static> {
    wgpu::VertexBufferLayout {
        array_stride: crate::bowl::PACKED_VERTEX_SIZE as u64,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: VertexAttributes::SLICE,
    }
}

struct VertexAttributes;

impl VertexAttributes {
    const ATTRS: [wgpu::VertexAttribute; 8] = wgpu::vertex_attr_array![
        0 => Float32x3,
        1 => Float32x3,
        2 => Float32x4,
        3 => Float32x4,
        4 => Float32x4,
        5 => Float32x4,
        6 => Float32x4,
        7 => Float32x4,
    ];

    const SLICE: &'static [wgpu::VertexAttribute] = &Self::ATTRS;
}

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
                    buffers: &[Some(vertex_layout())],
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
    use super::{vertex_layout, VertexAttributes, SHADER_SOURCE};

    use crate::bowl::{
        BakedVertex, BowlModel, BowlParams, PackedVertex, NUM_UV_SLOTS, NUM_WEIGHT_SLOTS,
        PACKED_VERTEX_SIZE,
    };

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

    fn baked_with(num_cameras: usize, seed: f32) -> BakedVertex {
        let mut baked = BakedVertex::new(num_cameras);
        for c in 0..num_cameras {
            let base = seed + c as f32;
            baked.uv[c] = [base + 0.25, base + 0.5];
            baked.weight[c] = base;
        }
        baked
    }

    #[test]
    fn packed_vertex_size_matches_the_cpp_packing() {
        assert_eq!(120, PACKED_VERTEX_SIZE);
        assert_eq!(PACKED_VERTEX_SIZE, std::mem::size_of::<PackedVertex>());
        assert_eq!(4, std::mem::align_of::<PackedVertex>());
    }

    #[test]
    fn vertex_attributes_use_the_cpp_locations_and_offsets() {
        let attrs = &VertexAttributes::ATTRS;
        assert_eq!(8, attrs.len());
        let expected_locations = [0u32, 1, 2, 3, 4, 5, 6, 7];
        let expected_offsets = [0u64, 12, 24, 40, 56, 72, 88, 104];
        for (i, attr) in attrs.iter().enumerate() {
            assert_eq!(expected_locations[i], attr.shader_location, "location {i}");
            assert_eq!(expected_offsets[i], attr.offset, "offset {i}");
        }
        assert_eq!(
            wgpu::VertexFormat::Float32x3,
            attrs[0].format,
            "position is vec3"
        );
        assert_eq!(
            wgpu::VertexFormat::Float32x3,
            attrs[1].format,
            "normal is vec3"
        );
        for attr in &attrs[2..] {
            assert_eq!(wgpu::VertexFormat::Float32x4, attr.format);
        }
        assert_eq!(PACKED_VERTEX_SIZE as u64, vertex_layout().array_stride);
        assert_eq!(8, vertex_layout().attributes.len());
    }

    #[test]
    fn from_baked_packs_two_cameras_per_uv_slot_and_four_per_weight_slot() {
        let baked = baked_with(5, 10.0);
        let packed = PackedVertex::from_baked(&[0.0; 3], &[0.0; 3], &baked);

        assert_eq!([10.25, 10.5, 11.25, 11.5], packed.uv[0]);
        assert_eq!([12.25, 12.5, 13.25, 13.5], packed.uv[1]);
        assert_eq!([14.25, 14.5, 0.0, 0.0], packed.uv[2]);
        assert_eq!([0.0; 4], packed.uv[3]);

        assert_eq!([10.0, 11.0, 12.0, 13.0], packed.weights[0]);
        assert_eq!([14.0, 0.0, 0.0, 0.0], packed.weights[1]);
    }

    #[test]
    fn from_baked_zero_fills_cameras_beyond_eight() {
        let baked = baked_with(9, 1.0);
        let packed = PackedVertex::from_baked(&[0.0; 3], &[0.0; 3], &baked);

        // Camera 8 (value 9.0) cannot be represented; the slot stays zero at the
        // 8-way limit instead of leaking the value.
        assert!(!packed.uv.iter().flatten().any(|v| *v == 9.25));
        assert!(!packed.weights.iter().flatten().any(|v| *v == 9.0));
        assert_eq!(NUM_UV_SLOTS * 2, 8);
        assert_eq!(NUM_WEIGHT_SLOTS * 4, 8);
    }

    #[test]
    fn position_and_normal_use_the_osg_render_basis() {
        let packed =
            PackedVertex::from_baked(&[1.0, 2.0, 3.0], &[4.0, 5.0, 6.0], &baked_with(0, 0.0));
        assert_eq!([1.0, 3.0, -2.0], packed.position);
        assert_eq!([4.0, 6.0, -5.0], packed.normal);
    }

    #[test]
    fn bowl_model_packs_the_mesh_and_index_buffer() {
        let params = BowlParams::new(2.0, 1.0, 0.5, 0.4, 4.0, 0.1, 2.2, 4.0, [0.0, 0.0]);
        let intrinsics = crate::camera::KbParams {
            width: 640,
            height: 480,
            fx: 300.0,
            fy: 300.0,
            cx: 320.0,
            cy: 240.0,
            ..Default::default()
        };
        let extrinsics = crate::camera::CameraExtrinsics::identity();
        let cameras: Vec<_> = (0..2)
            .map(|_| {
                let model = crate::camera::make_camera_model(
                    "kb",
                    &crate::camera::CameraModelParams::Kb(intrinsics.clone()),
                )
                .expect("kb model");
                crate::camera::Camera::new(extrinsics, model)
            })
            .collect();
        let model = BowlModel::new(&params, &cameras);

        let vertices = model.vertex_buffer();
        let indices = model.index_buffer();
        let num_cameras = model.baked_num_cameras();
        assert_eq!(model.mesh().vertex_count(), vertices.len());
        assert_eq!(model.mesh().triangle_count() * 3, indices.len());
        assert_eq!(2, num_cameras);

        for (i, tri) in (0..model.mesh().triangle_count())
            .map(|t| model.mesh().triangle(t))
            .enumerate()
        {
            assert_eq!(tri[0] as u32, indices[i * 3]);
            assert_eq!(tri[1] as u32, indices[i * 3 + 1]);
            assert_eq!(tri[2] as u32, indices[i * 3 + 2]);
        }

        // Positions go through the basis conversion: `(x, y, z) -> (x, z, -y)`.
        let v = model.mesh().vertex(0);
        assert_eq!(v[0] as f32, vertices[0].position[0]);
        assert_eq!(v[2] as f32, vertices[0].position[1]);
        assert_eq!(-v[1] as f32, vertices[0].position[2]);
    }
}
