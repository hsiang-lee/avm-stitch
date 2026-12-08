//! Turn a rectified-pair disparity map into depth: the inverse of the analytic
//! ground map. Pure geometry over `Camera` + `RectificationPlan`, no image IO.

use super::ground_depth::triangulate_depth;
use super::rectification::{camera_direction, make_rectification_basis, CameraSide};
use super::rectify::{rectified_grid_direction, RectificationPlan};
use crate::camera::Camera;
use crate::Vector3;

/// Depth beyond this many metres along the A ray is treated as invalid.
const MAX_DEPTH: f64 = 200.0;

/// Row-major depth field recovered from a disparity map. Invalid cells hold
/// `0.0` in `depth` and `0` in `valid`.
pub struct DisparityDepthMap {
    depth: Vec<f32>,
    valid: Vec<u8>,
    width: usize,
    height: usize,
}

impl DisparityDepthMap {
    pub fn width(&self) -> usize {
        self.width
    }

    pub fn height(&self) -> usize {
        self.height
    }

    pub fn depth(&self, row: usize, col: usize) -> f32 {
        self.depth[row * self.width + col]
    }

    pub fn valid(&self, row: usize, col: usize) -> bool {
        self.valid[row * self.width + col] != 0
    }

    pub fn depth_data(&self) -> &[f32] {
        &self.depth
    }

    pub fn valid_data(&self) -> &[u8] {
        &self.valid
    }
}

/// Depth (metres along the left ray) for every valid pixel of a `width x height`
/// disparity map. The plan's `left_side` decides which camera owns `col`, so the
/// caller keeps passing cameras in its own order. A pixel is valid when `d != 0`
/// (positive for a left image with larger columns), the implied right column
/// `col - d` stays inside the planned grid, and the triangulated distance is
/// finite, positive and at most [`MAX_DEPTH`].
pub fn depth_from_disparity(
    plan: &RectificationPlan,
    a: &Camera,
    b: &Camera,
    disparity: &[f32],
    width: usize,
    height: usize,
) -> DisparityDepthMap {
    let count = width * height;
    let mut map = DisparityDepthMap {
        depth: vec![0.0; count],
        valid: vec![0; count],
        width,
        height,
    };
    if width == 0 || height == 0 || disparity.len() < count {
        return map;
    }

    let basis = make_rectification_basis(a.extrinsics(), b.extrinsics());
    let (left_cam, left_side, right_cam, right_side) = match plan.left_side {
        CameraSide::First => (a, CameraSide::First, b, CameraSide::Second),
        CameraSide::Second => (b, CameraSide::Second, a, CameraSide::First),
    };
    let origin_left = left_cam.extrinsics().position();
    let origin_right = right_cam.extrinsics().position();
    let max_col = (plan.cols - 1) as f64;

    for row in 0..height {
        let psi = plan.psi0 + row as f64 * plan.dpsi;
        for col in 0..width {
            let d = f64::from(disparity[row * width + col]);
            if !d.is_finite() || d == 0.0 {
                continue;
            }
            let col_right = col as f64 - d;
            if col_right < 0.0 || col_right > max_col {
                continue;
            }

            let rho_left = plan.rho0 + col as f64 * plan.drho;
            let rho_right = plan.rho0 + col_right * plan.drho;
            let dir_left_cam = camera_direction(
                &basis,
                rectified_grid_direction(psi, rho_left),
                left_side,
            )
            .normalize();
            let dir_right_cam = camera_direction(
                &basis,
                rectified_grid_direction(psi, rho_right),
                right_side,
            )
            .normalize();
            let dir_left_world = left_cam.extrinsics().rotate_camera_to_world(dir_left_cam);
            let dir_right_world = right_cam.extrinsics().rotate_camera_to_world(dir_right_cam);

            let lambda = triangulate_depth(
                dir_left_world,
                origin_left,
                dir_right_world,
                origin_right,
            );
            if !lambda.is_finite() || lambda <= 0.0 || lambda > MAX_DEPTH {
                continue;
            }
            let index = row * width + col;
            map.depth[index] = lambda as f32;
            map.valid[index] = 1;
        }
    }
    map
}

/// World (VCS) unit direction of the stereo `left` camera through grid cell
/// `(row, col)`. The caller passes the plan's left camera; the point cloud uses
/// `origin_left + depth * ray`.
pub fn left_ray_world(
    plan: &RectificationPlan,
    left: &Camera,
    row: usize,
    col: usize,
) -> Vector3<f64> {
    let psi = plan.psi0 + row as f64 * plan.dpsi;
    let rho = plan.rho0 + col as f64 * plan.drho;
    let dir_cam = (plan.left_matrix().transpose() * rectified_grid_direction(psi, rho)).normalize();
    left.extrinsics().rotate_camera_to_world(dir_cam)
}
