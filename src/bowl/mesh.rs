#[derive(Clone, Debug, PartialEq)]
pub struct Mesh {
    vertices: Vec<[f64; 3]>,
    normals: Vec<[f64; 3]>,
    triangles: Vec<[usize; 3]>,
}

impl Mesh {
    pub(crate) fn new(
        vertices: Vec<[f64; 3]>,
        normals: Vec<[f64; 3]>,
        triangles: Vec<[usize; 3]>,
    ) -> Self {
        Self {
            vertices,
            normals,
            triangles,
        }
    }

    pub fn vertex_count(&self) -> usize {
        self.vertices.len()
    }

    pub fn vertex(&self, i: usize) -> &[f64; 3] {
        &self.vertices[i]
    }

    #[cfg(test)]
    pub(crate) fn normal_count(&self) -> usize {
        self.normals.len()
    }

    pub fn normal(&self, i: usize) -> &[f64; 3] {
        &self.normals[i]
    }

    pub fn triangle_count(&self) -> usize {
        self.triangles.len()
    }

    pub fn triangle(&self, i: usize) -> [usize; 3] {
        self.triangles[i]
    }
}
