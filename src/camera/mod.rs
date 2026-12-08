#[allow(clippy::module_inception)] // `camera::camera` mirrors the file layout.
pub mod camera;
pub mod extrinsics;
pub mod model;

pub use camera::Camera;
pub use extrinsics::CameraExtrinsics;
pub use model::{
    make_camera_model, CameraModel, CameraModelBase, CameraModelParams, KbCameraModel, KbParams,
    LutCameraModel, LutParams, ModelError, OcamCameraModel, OcamParams, DEFAULT_EDGE_FEATHER_PX,
    EPS,
};
