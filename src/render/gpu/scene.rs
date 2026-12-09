use bytemuck::{Pod, Zeroable};
use wgpu::util::DeviceExt;

use crate::render::error::RenderError;
use crate::render::target::RenderTarget;
use crate::render::vertex::{PackedVertex, MAX_CAMERAS};
use crate::render::view::ViewSpec;

use super::{Gpu, CAMERA_FORMAT};

/// Uniform block: view-projection matrix + active camera count. The 12-byte
/// pad after the `u32` rounds the 80-byte struct up to the 16-byte uniform
/// alignment required for bind group 0.
#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Uniforms {
    view_proj: [[f32; 4]; 4],
    num_cameras: u32,
    _pad: [u32; 3],
}

/// Validates the scene properties both render paths depend on; the offscreen
/// path additionally rejects a zero-sized target.
pub fn validate_scene(
    vertices: &[PackedVertex],
    indices: &[u32],
    num_cameras: usize,
) -> Result<(), RenderError> {
    if vertices.is_empty() || indices.is_empty() {
        return Err(RenderError::EmptyScene);
    }
    // The packed layout carries 8 cameras and every active camera needs a layer.
    if num_cameras > MAX_CAMERAS {
        return Err(RenderError::TooManyCameras {
            num_cameras,
            max: MAX_CAMERAS,
        });
    }
    Ok(())
}

pub(crate) struct Scene {
    pipeline: wgpu::RenderPipeline,
    uniforms: wgpu::Buffer,
    uniform_group: wgpu::BindGroup,
    camera_group: wgpu::BindGroup,
    vertices: wgpu::Buffer,
    indices: wgpu::Buffer,
    index_count: u32,
    num_cameras: u32,
}

impl Gpu {
    pub fn with_scene(
        mut self,
        vertices: &[PackedVertex],
        indices: &[u32],
        num_cameras: usize,
        images: &[image::RgbaImage],
    ) -> Result<Self, RenderError> {
        self.scene = Some(Scene::upload(
            &self,
            vertices,
            indices,
            num_cameras,
            images,
        )?);
        Ok(self)
    }

    pub fn render(
        &self,
        encoder: &mut wgpu::CommandEncoder,
        target: RenderTarget<'_>,
        view: &ViewSpec,
        clear: wgpu::Color,
    ) -> Result<(), RenderError> {
        let scene = self.scene.as_ref().ok_or(RenderError::SceneNotPrepared)?;
        scene.set_view(self, view);
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("avm-scene-pass"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: target.color,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(clear),
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: target.depth,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(1.0),
                    store: wgpu::StoreOp::Store,
                }),
                stencil_ops: None,
            }),
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        pass.set_pipeline(&scene.pipeline);
        scene.draw(&mut pass);
        Ok(())
    }
}

impl Scene {
    fn upload(
        gpu: &Gpu,
        vertices: &[PackedVertex],
        indices: &[u32],
        num_cameras: usize,
        images: &[image::RgbaImage],
    ) -> Result<Self, RenderError> {
        validate_scene(vertices, indices, num_cameras)?;
        if images.len() != num_cameras {
            return Err(RenderError::CameraImageCountMismatch {
                num_cameras,
                images: images.len(),
            });
        }
        let (uniform_layout, camera_layout) = bind_group_layouts(&gpu.device);
        let pipeline_layout = pipeline_layout_for(&gpu.device, &uniform_layout, &camera_layout);
        let pipeline = gpu.stitch_pipeline(&pipeline_layout);
        let camera_group = camera_bind_group(&gpu.device, &gpu.queue, images, &camera_layout)?;
        let (uniforms, uniform_group) = uniform_resources(&gpu.device, &uniform_layout);
        let (vertex_buffer, index_buffer) = scene_buffers(&gpu.device, vertices, indices);

        Ok(Self {
            pipeline,
            uniforms,
            uniform_group,
            camera_group,
            vertices: vertex_buffer,
            indices: index_buffer,
            index_count: indices.len() as u32,
            num_cameras: num_cameras as u32,
        })
    }

    fn set_view(&self, gpu: &Gpu, view: &ViewSpec) {
        let uniforms = Uniforms {
            view_proj: view.view_proj,
            num_cameras: self.num_cameras,
            _pad: [0; 3],
        };
        gpu.queue
            .write_buffer(&self.uniforms, 0, bytemuck::bytes_of(&uniforms));
    }

    fn draw(&self, pass: &mut wgpu::RenderPass<'_>) {
        pass.set_bind_group(0, &self.uniform_group, &[]);
        pass.set_bind_group(1, &self.camera_group, &[]);
        pass.set_vertex_buffer(0, self.vertices.slice(..));
        pass.set_index_buffer(self.indices.slice(..), wgpu::IndexFormat::Uint32);
        pass.draw_indexed(0..self.index_count, 0, 0..1);
    }
}

fn bind_group_layouts(
    device: &wgpu::Device,
) -> (wgpu::BindGroupLayout, wgpu::BindGroupLayout) {
    let uniform_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("avm-uniform-layout"),
        entries: &[wgpu::BindGroupLayoutEntry {
            binding: 0,
            visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Uniform,
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        }],
    });
    let camera_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("avm-camera-layout"),
        entries: &[
            wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::D2Array,
                    multisampled: false,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 1,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                count: None,
            },
        ],
    });
    (uniform_layout, camera_layout)
}

fn pipeline_layout_for(
    device: &wgpu::Device,
    uniform_layout: &wgpu::BindGroupLayout,
    camera_layout: &wgpu::BindGroupLayout,
) -> wgpu::PipelineLayout {
    device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("avm-pipeline-layout"),
        bind_group_layouts: &[Some(uniform_layout), Some(camera_layout)],
        immediate_size: 0,
    })
}

/// Texture array with one layer per camera plus a sampler, bound as group 1.
fn camera_bind_group(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    images: &[image::RgbaImage],
    layout: &wgpu::BindGroupLayout,
) -> Result<wgpu::BindGroup, RenderError> {
    let camera_view = upload_camera_array(device, queue, images)?;
    let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
        label: Some("avm-camera-sampler"),
        address_mode_u: wgpu::AddressMode::ClampToEdge,
        address_mode_v: wgpu::AddressMode::ClampToEdge,
        address_mode_w: wgpu::AddressMode::ClampToEdge,
        mag_filter: wgpu::FilterMode::Linear,
        min_filter: wgpu::FilterMode::Linear,
        mipmap_filter: wgpu::MipmapFilterMode::Nearest,
        ..Default::default()
    });
    Ok(device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("avm-camera-bind-group"),
        layout,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::TextureView(&camera_view),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: wgpu::BindingResource::Sampler(&sampler),
            },
        ],
    }))
}

/// Validates the camera image sizes, then uploads one layer per camera.
/// wgpu requires at least one layer, so an empty camera list still gets a
/// black layer (the shader activates no layer because num_cameras is 0).
fn upload_camera_array(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    images: &[image::RgbaImage],
) -> Result<wgpu::TextureView, RenderError> {
    let camera_size = images
        .first()
        .map(|image| (image.width(), image.height()))
        .unwrap_or((1, 1));
    for (index, image) in images.iter().enumerate() {
        if (image.width(), image.height()) != camera_size {
            return Err(RenderError::ImageSizeMismatch {
                index,
                width: image.width(),
                height: image.height(),
                expected_width: camera_size.0,
                expected_height: camera_size.1,
            });
        }
    }
    let camera_layers = images.len().max(1) as u32;
    let camera_texture = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("avm-camera-array"),
        size: wgpu::Extent3d {
            width: camera_size.0,
            height: camera_size.1,
            depth_or_array_layers: camera_layers,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: CAMERA_FORMAT,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    let black = vec![0u8; (camera_size.0 * camera_size.1 * 4) as usize];
    for layer in 0..camera_layers {
        let data = images
            .get(layer as usize)
            .map(|image| image.as_raw().as_slice())
            .unwrap_or(black.as_slice());
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &camera_texture,
                mip_level: 0,
                origin: wgpu::Origin3d {
                    x: 0,
                    y: 0,
                    z: layer,
                },
                aspect: wgpu::TextureAspect::All,
            },
            data,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(camera_size.0 * 4),
                rows_per_image: Some(camera_size.1),
            },
            wgpu::Extent3d {
                width: camera_size.0,
                height: camera_size.1,
                depth_or_array_layers: 1,
            },
        );
    }
    Ok(camera_texture.create_view(&wgpu::TextureViewDescriptor {
        label: Some("avm-camera-array-view"),
        format: None,
        dimension: Some(wgpu::TextureViewDimension::D2Array),
        usage: None,
        aspect: wgpu::TextureAspect::All,
        base_mip_level: 0,
        mip_level_count: None,
        base_array_layer: 0,
        array_layer_count: None,
    }))
}

/// Uniform buffer holding the per-view matrix, bound as group 0.
fn uniform_resources(
    device: &wgpu::Device,
    layout: &wgpu::BindGroupLayout,
) -> (wgpu::Buffer, wgpu::BindGroup) {
    let uniform_buffer = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("avm-uniforms"),
        size: std::mem::size_of::<Uniforms>() as u64,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let uniform_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("avm-uniform-bind-group"),
        layout,
        entries: &[wgpu::BindGroupEntry {
            binding: 0,
            resource: uniform_buffer.as_entire_binding(),
        }],
    });
    (uniform_buffer, uniform_bind_group)
}

fn scene_buffers(
    device: &wgpu::Device,
    vertices: &[PackedVertex],
    indices: &[u32],
) -> (wgpu::Buffer, wgpu::Buffer) {
    let vertex_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("avm-scene-vertices"),
        contents: bytemuck::cast_slice(vertices),
        usage: wgpu::BufferUsages::VERTEX,
    });
    let index_buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("avm-scene-indices"),
        contents: bytemuck::cast_slice(indices),
        usage: wgpu::BufferUsages::INDEX,
    });
    (vertex_buffer, index_buffer)
}
