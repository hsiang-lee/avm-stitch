use crate::camera::extrinsics::CameraExtrinsics;
use crate::camera::model::CameraModel;
use crate::camera::model::ModelError;

pub struct Camera {
    name: String,
    extrinsics: CameraExtrinsics,
    model: Box<dyn CameraModel>,
    /// Input image for this camera; empty when the camera has no image.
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

    #[cfg(test)]
    pub(crate) fn model(&self) -> &dyn CameraModel {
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

#[cfg(test)]
mod tests {
    use super::*;

    use crate::camera::{make_camera_model, CameraModelParams};
    use crate::test_support::{identity_extrinsics, kb_params};

    #[test]
    fn constructed_camera_delegates_dimensions() {
        let model = make_camera_model("kb", &CameraModelParams::Kb(kb_params())).expect("kb model");
        let cam = Camera::new(identity_extrinsics(), model);
        assert_eq!(640, cam.width());
        assert_eq!(480, cam.height());
    }

    #[test]
    fn model_projects_the_axis_point_to_the_principal_point() {
        let model = make_camera_model("kb", &CameraModelParams::Kb(kb_params())).expect("kb model");
        let cam = Camera::named("front", identity_extrinsics(), model);
        let (principal, _) = cam.project_point([0.0, 0.0, 1.0]);
        assert_eq!([320.0, 240.0], principal);
        assert_eq!(principal, cam.model().project_camera_point([0.0, 0.0, 1.0]));
    }

    #[test]
    fn moved_camera_preserves_name_and_dimensions() {
        let model = make_camera_model("kb", &CameraModelParams::Kb(kb_params())).expect("kb model");
        let src = Camera::named("front", identity_extrinsics(), model);
        let dst = src;
        assert_eq!("front", dst.name());
        assert_eq!(640, dst.width());
    }

    #[test]
    fn named_camera_keeps_its_name() {
        let model = make_camera_model("kb", &CameraModelParams::Kb(kb_params())).expect("kb model");
        let cam = Camera::named("front", identity_extrinsics(), model);
        assert_eq!("front", cam.name());
    }
}
