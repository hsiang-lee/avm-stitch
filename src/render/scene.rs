use crate::bowl::BowlModel;

use crate::render::vertex::PackedVertex;

pub struct SceneData {
    pub vertices: Vec<PackedVertex>,
    pub indices: Vec<u32>,
    pub num_cameras: usize,
}

impl SceneData {
    pub fn from_bowl_model(model: &BowlModel) -> Self {
        Self {
            vertices: PackedVertex::vertex_buffer(model),
            indices: PackedVertex::index_buffer(model),
            num_cameras: model.baked_num_cameras(),
        }
    }
}
