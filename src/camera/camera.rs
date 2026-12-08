use crate::camera::extrinsics::CameraExtrinsics;
use crate::camera::model::CameraModel;
use crate::camera::model::ModelError;

pub struct Camera {
    name: String,
    extrinsics: CameraExtrinsics,
    model: Box<dyn CameraModel>,
    /// Calibration image for this camera; empty when the camera has no image.
    image_file: String,
}

impl Camera {
    pub fn new(extrinsics: CameraExtrinsics, model: Box<dyn CameraModel>) -> Self {
        Self::named("", extrinsics, model)
    }

    pub fn named(
        name: impl Into<String>,
        extrinsics: CameraExtrinsics,
        model: Box<dyn CameraModel>,
    ) -> Self {
        Self {
            name: name.into(),
            extrinsics,
            model,
            image_file: String::new(),
        }
    }

    pub fn with_image_file(mut self, file: impl Into<String>) -> Self {
        self.image_file = file.into();
        self
    }

    pub fn image_file(&self) -> &str {
        &self.image_file
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn extrinsics(&self) -> &CameraExtrinsics {
        &self.extrinsics
    }

    pub fn model(&self) -> &dyn CameraModel {
        &*self.model
    }

    pub fn width(&self) -> i32 {
        self.model.base().width()
    }

    pub fn height(&self) -> i32 {
        self.model.base().height()
    }

    pub fn inside_fisheye_circle(&self, u: f64, v: f64) -> bool {
        self.model.base().inside_fisheye_circle(u, v)
    }

    pub fn edge_feather(&self, u: f64, v: f64, feather_px: f64) -> f64 {
        self.model.base().edge_feather(u, v, feather_px)
    }

    pub fn project_points(
        &self,
        cam_points: &[[f64; 3]],
        out_uv: &mut [[f64; 2]],
        out_valid: &mut [u8],
    ) -> Result<(), ModelError> {
        self.model.project_points(cam_points, out_uv, out_valid)
    }

    /// Single-point forward projection: uv plus the `[0,width) x [0,height)`
    /// inside-rect bit.
    pub fn project_point(&self, p_cam: [f64; 3]) -> ([f64; 2], u8) {
        let mut uv = [[0.0; 2]];
        let mut valid = [0u8];
        self.project_points(&[p_cam], &mut uv, &mut valid)
            .expect("single-point projection uses equal-length slices");
        (uv[0], valid[0])
    }
}
