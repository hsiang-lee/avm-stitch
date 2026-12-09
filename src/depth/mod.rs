//! Spherical rectification and the analytic ground-depth map. Pure geometry over `CameraExtrinsics`; no image access and no OpenCV.

/// Degrees to radians, shared by the spherical helpers.
pub(crate) const DEG_TO_RAD: f64 = std::f64::consts::PI / 180.0;

mod disparity_depth;
mod ground_depth;
mod rectify;
mod rectification;

pub use disparity_depth::{depth_from_disparity, left_ray_world, DisparityDepthMap};
pub use ground_depth::{
    compute_ground_depth_map, triangulate_depth, GroundDepthMap, GroundDepthOptions,
};
pub use rectify::{
    direction_visible, plan_pair, rectified_grid_direction, warp, RectificationLut,
    RectificationPlan, RectifiedPair, RectifyOptions, RgbImage,
};
pub use rectification::{
    camera_direction, make_rectification_basis, phi_deg, rectified_direction,
    sky_up_needs_mirror, CameraSide, RectificationBasis, SphericalGrid,
};
