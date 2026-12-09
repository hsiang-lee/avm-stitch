//! `StitchEngine` orchestration: validate the calibration, bake the bowl once
//! and render the four default views.

use crate::bowl::{BowlModel, BowlParams};
use crate::camera::Camera;
use crate::render::{
    render_all_views_with, OrbitCamera, PackedVertex, RenderError, BACKGROUND_CLEAR,
};
use image::RgbaImage;
use thiserror::Error;

#[derive(Debug, Error)]
pub enum EngineError {
    #[error("StitchEngine::Configure: N must be in [1, 8], got {0}")]
    CameraCount(usize),
    #[error(
        "StitchEngine::Configure: all cameras must share the same image size; camera 0 is \
         {first_width}x{first_height}, camera {index} is {width}x{height}"
    )]
    ImageSizeMismatch {
        index: usize,
        first_width: i32,
        first_height: i32,
        width: i32,
        height: i32,
    },
    #[error("StitchEngine::Configure: bowl_params.GridStep must be > 0, got {0}")]
    GridStep(f64),
    #[error("StitchEngine::Configure: bowl_params.OuterRadius must be > 0, got {0}")]
    OuterRadius(f64),
    #[error("StitchEngine::Configure: bowl_params.SlopeCoefficient must be >= 0, got {0}")]
    SlopeCoefficient(f64),
    #[error("StitchEngine::Configure: bowl_params.HeightExponent must be >= 0, got {0}")]
    HeightExponent(f64),
    #[error("StitchEngine::RenderFrame called before Configure()")]
    NotConfigured,
    #[error("StitchEngine::RenderFrame: expected {expected} images, got {got}")]
    ImageCount { expected: usize, got: usize },
    #[error(transparent)]
    Render(#[from] RenderError),
}

/// A default view: its name and the matrix pair rendered for it travel
/// together so the label list can never drift from the view list.
struct NamedView {
    name: String,
    spec: [[f32; 4]; 4],
}

struct Configured {
    vertices: Vec<PackedVertex>,
    indices: Vec<u32>,
    camera_count: usize,
    views: Vec<NamedView>,
    output: (u32, u32),
}

/// Validates in order: the first failing check wins.
fn validate(cameras: &[Camera], bowl: &BowlParams) -> Result<(), EngineError> {
    let count = cameras.len();
    if count == 0 || count > 8 {
        return Err(EngineError::CameraCount(count));
    }
    let (first_width, first_height) = (cameras[0].width(), cameras[0].height());
    for (index, camera) in cameras.iter().enumerate().skip(1) {
        if camera.width() != first_width || camera.height() != first_height {
            return Err(EngineError::ImageSizeMismatch {
                index,
                first_width,
                first_height,
                width: camera.width(),
                height: camera.height(),
            });
        }
    }
    if bowl.grid_step() <= 0.0 {
        return Err(EngineError::GridStep(bowl.grid_step()));
    }
    if bowl.outer_radius() <= 0.0 {
        return Err(EngineError::OuterRadius(bowl.outer_radius()));
    }
    if bowl.slope_coefficient() < 0.0 {
        return Err(EngineError::SlopeCoefficient(bowl.slope_coefficient()));
    }
    if bowl.height_exponent() < 0.0 {
        return Err(EngineError::HeightExponent(bowl.height_exponent()));
    }
    Ok(())
}

fn build_views(bowl: &BowlParams, width: u32, height: u32) -> Vec<NamedView> {
    let poses = bowl.default_view_poses();
    let max_eye = poses.iter().fold(0.0f64, |max, pose| {
        let d = [
            pose.position[0] - pose.target[0],
            pose.position[1] - pose.target[1],
            pose.position[2] - pose.target[2],
        ];
        max.max((d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt())
    });
    let clip = bowl.clip_planes_for(max_eye);
    let aspect = width as f32 / height as f32;
    poses
        .iter()
        .map(|pose| NamedView {
            name: pose.name.clone(),
            spec: OrbitCamera::from_pose(pose, clip).view_projection(aspect),
        })
        .collect()
}

#[derive(Default)]
pub struct StitchEngine {
    configured: Option<Configured>,
}

impl StitchEngine {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn configure(
        &mut self,
        cameras: Vec<Camera>,
        bowl: &BowlParams,
        width: u32,
        height: u32,
    ) -> Result<(), EngineError> {
        validate(&cameras, bowl)?;

        let model = BowlModel::new(bowl, &cameras);
        let vertices = PackedVertex::vertex_buffer(&model);
        let indices = PackedVertex::index_buffer(&model);
        let camera_count = model.baked_num_cameras();
        let views = build_views(bowl, width, height);

        self.configured = Some(Configured {
            vertices,
            indices,
            camera_count,
            views,
            output: (width, height),
        });
        Ok(())
    }

    pub fn render_frame(
        &self,
        images: &[RgbaImage],
    ) -> Result<Vec<(String, RgbaImage)>, EngineError> {
        let configured = self.configured.as_ref().ok_or(EngineError::NotConfigured)?;
        if images.len() != configured.camera_count {
            return Err(EngineError::ImageCount {
                expected: configured.camera_count,
                got: images.len(),
            });
        }

        let (width, height) = configured.output;
        let specs: Vec<[[f32; 4]; 4]> = configured.views.iter().map(|view| view.spec).collect();
        let frames = render_all_views_with(
            &configured.vertices,
            &configured.indices,
            images,
            &specs,
            width,
            height,
            BACKGROUND_CLEAR,
        )?;

        Ok(configured
            .views
            .iter()
            .zip(frames)
            .map(|(view, frame)| {
                let image = RgbaImage::from_raw(width, height, frame)
                    .expect("the renderer returns width * height RGBA pixels");
                (view.name.clone(), image)
            })
            .collect())
    }

    pub fn is_configured(&self) -> bool {
        self.configured.is_some()
    }

}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::{make_camera_model, Camera, CameraExtrinsics, CameraModelParams, KbParams};

    const WIDTH: u32 = 960;
    const HEIGHT: u32 = 640;
    const CAR_LENGTH: f64 = 5.6;
    const CAR_WIDTH: f64 = 2.2;
    const CAR_AXIS_X: f64 = 2.9;

    fn kb_params() -> KbParams {
        KbParams {
            width: 640,
            height: 480,
            fx: 300.0,
            fy: 300.0,
            cx: 320.0,
            cy: 240.0,
            k1: 0.0,
            k2: 0.0,
            k3: 0.0,
            k4: 0.0,
            fisheye_radius: 0.0,
        }
    }

    fn make_car_bowl() -> BowlParams {
        BowlParams::for_car_size(CAR_LENGTH, CAR_WIDTH, CAR_AXIS_X)
    }

    fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    }

    fn wrap_kb_cameras(intrinsics: &[KbParams], extrinsics: &[CameraExtrinsics]) -> Vec<Camera> {
        intrinsics
            .iter()
            .zip(extrinsics)
            .map(|(intr, ext)| {
                let model = make_camera_model("kb", &CameraModelParams::Kb(intr.clone()))
                    .expect("kb fixture must build");
                Camera::new(*ext, model)
            })
            .collect()
    }

    fn wrap_kb_side_cameras(azimuths_deg: &[f64]) -> Vec<Camera> {
        let extrinsics: Vec<CameraExtrinsics> = azimuths_deg
            .iter()
            .map(|az| {
                let rad = az.to_radians();
                let position = [3.0 * rad.cos(), 3.0 * rad.sin(), 1.0];
                let forward = [rad.cos(), rad.sin(), 0.0];
                let down = [0.0, 0.0, -1.0];
                let right = cross(down, forward);
                CameraExtrinsics::from_rows(
                    [
                        [right[0], down[0], forward[0]],
                        [right[1], down[1], forward[1]],
                        [right[2], down[2], forward[2]],
                    ],
                    position,
                )
            })
            .collect();
        wrap_kb_cameras(&vec![kb_params(); azimuths_deg.len()], &extrinsics)
    }

    fn configured_engine(cameras: Vec<Camera>) -> StitchEngine {
        let mut engine = StitchEngine::new();
        engine
            .configure(cameras, &make_car_bowl(), WIDTH, HEIGHT)
            .expect("configure must accept a valid validation fixture");
        engine
    }

    #[test]
    fn is_configured_is_false_before_configure() {
        assert!(!StitchEngine::new().is_configured());
    }

    #[test]
    fn is_configured_is_true_after_configure() {
        let engine = configured_engine(wrap_kb_side_cameras(&[0.0, 90.0, 180.0, 270.0]));
        assert!(engine.is_configured());
    }

    #[test]
    fn num_cameras_reports_the_configured_count() {
        let engine = configured_engine(wrap_kb_side_cameras(&[0.0, 90.0, 180.0, 270.0]));
        assert_eq!(4, engine.configured.as_ref().expect("configured").camera_count);
    }
}
