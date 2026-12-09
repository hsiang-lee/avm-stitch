//! Vertex packing. Attribute locations must match `shader.wgsl`:
//! 0 position vec3, 1 normal vec3, 2..5 uv slots vec4 (2 cameras each),
//! 6..7 weight slots vec4 (4 cameras each). Eight cameras fit in total.

use crate::bowl::{BakedVertex, BowlModel};
use crate::render::to_render_basis;

pub const NUM_UV_SLOTS: usize = 4;
pub const NUM_WEIGHT_SLOTS: usize = 2;
/// Cameras representable by the packed layout (`4 uv slots x 2`).
pub const MAX_CAMERAS: usize = NUM_UV_SLOTS * 2;

/// Size of [`PackedVertex`] in bytes (dense `f32` fields, no padding).
pub const PACKED_VERTEX_SIZE: usize = 120;

/// Positions and normals are stored in the y-up render basis:
/// `(x, y, z) -> (x, z, -y)`.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct PackedVertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub uv: [[f32; 4]; NUM_UV_SLOTS],
    pub weights: [[f32; 4]; NUM_WEIGHT_SLOTS],
}

impl Default for PackedVertex {
    fn default() -> Self {
        Self {
            position: [0.0; 3],
            normal: [0.0; 3],
            uv: [[0.0; 4]; NUM_UV_SLOTS],
            weights: [[0.0; 4]; NUM_WEIGHT_SLOTS],
        }
    }
}

impl PackedVertex {
    /// Pack one baked vertex; missing cameras (and slots past 8) read as zero.
    pub fn from_baked(vertex: &[f64; 3], normal: &[f64; 3], baked: &BakedVertex) -> Self {
        let num_cameras = baked.weight.len();
        let mut packed = Self {
            position: to_render_basis(*vertex).map(|v| v as f32),
            normal: to_render_basis(*normal).map(|v| v as f32),
            ..Self::default()
        };

        for slot in 0..NUM_UV_SLOTS {
            let c0 = slot * 2;
            let c1 = c0 + 1;
            if c0 < num_cameras {
                packed.uv[slot][0] = baked.uv[c0][0];
                packed.uv[slot][1] = baked.uv[c0][1];
            }
            if c1 < num_cameras {
                packed.uv[slot][2] = baked.uv[c1][0];
                packed.uv[slot][3] = baked.uv[c1][1];
            }
        }

        for slot in 0..NUM_WEIGHT_SLOTS {
            for lane in 0..4 {
                let camera = slot * 4 + lane;
                if camera < num_cameras {
                    packed.weights[slot][lane] = baked.weight[camera];
                }
            }
        }

        packed
    }

    pub fn vertex_buffer(model: &BowlModel) -> Vec<PackedVertex> {
        (0..model.mesh().vertex_count())
            .map(|i| {
                PackedVertex::from_baked(
                    model.mesh().vertex(i),
                    model.mesh().normal(i),
                    model.baked_vertex(i),
                )
            })
            .collect()
    }

    pub fn index_buffer(model: &BowlModel) -> Vec<u32> {
        let mut indices = Vec::with_capacity(model.mesh().triangle_count() * 3);
        for t in 0..model.mesh().triangle_count() {
            let triangle = model.mesh().triangle(t);
            indices.push(triangle[0] as u32);
            indices.push(triangle[1] as u32);
            indices.push(triangle[2] as u32);
        }
        indices
    }

    pub fn layout() -> wgpu::VertexBufferLayout<'static> {
        wgpu::VertexBufferLayout {
            array_stride: PACKED_VERTEX_SIZE as u64,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: VertexAttributes::SLICE,
        }
    }
}

pub struct VertexAttributes;

impl VertexAttributes {
    pub const ATTRS: [wgpu::VertexAttribute; 8] = wgpu::vertex_attr_array![
        0 => Float32x3,
        1 => Float32x3,
        2 => Float32x4,
        3 => Float32x4,
        4 => Float32x4,
        5 => Float32x4,
        6 => Float32x4,
        7 => Float32x4,
    ];

    pub const SLICE: &'static [wgpu::VertexAttribute] = &Self::ATTRS;
}

#[cfg(test)]
mod tests {
    use super::*;

use crate::bowl::{BakedVertex, BowlModel, BowlParams};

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
    assert_eq!(
        PACKED_VERTEX_SIZE as u64,
        PackedVertex::layout().array_stride
    );
    assert_eq!(8, PackedVertex::layout().attributes.len());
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
    let packed = PackedVertex::from_baked(&[1.0, 2.0, 3.0], &[4.0, 5.0, 6.0], &baked_with(0, 0.0));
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

    let vertices = PackedVertex::vertex_buffer(&model);
    let indices = PackedVertex::index_buffer(&model);
    let num_cameras = model.baked_num_cameras();
    assert_eq!(model.mesh().vertex_count(), vertices.len());
    assert_eq!(model.mesh().triangle_count() * 3, indices.len());
    assert_eq!(2, num_cameras);

    for (i, tri) in (0..model.mesh().triangle_count()).map(|t| model.mesh().triangle(t)).enumerate() {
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
