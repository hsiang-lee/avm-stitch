pub mod blend;
pub mod mesh;
pub mod model;
pub mod params;
mod vertex;

pub use blend::BlendWeightsCalculator;
pub use mesh::Mesh;
pub use model::{BakedVertex, BowlModel};
pub use params::{
    BowlParams, ClipPlanes, ViewPose, CALIBRATED_ANCHOR_OUTER_RADIUS,
};
pub use vertex::{
    PackedVertex, MAX_CAMERAS, NUM_UV_SLOTS, NUM_WEIGHT_SLOTS, PACKED_VERTEX_SIZE,
};

/// VCS (z-up) -> render basis (y-up): `(x, y, z) -> (x, z, -y)`.
pub fn to_render_basis(p: [f64; 3]) -> [f64; 3] {
    [p[0], p[2], -p[1]]
}
