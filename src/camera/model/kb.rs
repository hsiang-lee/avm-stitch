//! Kannala-Brandt θ-polynomial projection model.

use super::sealed::Gated;
use super::{require_equal_lengths, sealed, CameraModel, CameraModelBase, ModelError, EPS};

/// Flat KB (Kannala-Brandt) parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct KbParams {
    pub width: i32,
    pub height: i32,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub k1: f64,
    pub k2: f64,
    pub k3: f64,
    pub k4: f64,
    pub fisheye_radius: f64,
}

impl Default for KbParams {
    fn default() -> Self {
        Self {
            width: 0,
            height: 0,
            fx: 0.0,
            fy: 0.0,
            cx: 0.0,
            cy: 0.0,
            k1: 0.0,
            k2: 0.0,
            k3: 0.0,
            k4: 0.0,
            fisheye_radius: 0.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct KbCameraModel {
    params: KbParams,
}

impl KbCameraModel {
    pub fn new(p: &KbParams) -> Self {
        Self { params: p.clone() }
    }
}

impl sealed::Gated for KbCameraModel {
    fn base(&self) -> CameraModelBase {
        CameraModelBase::new(
            self.params.width,
            self.params.height,
            self.params.cx,
            self.params.cy,
            self.params.fisheye_radius,
        )
    }
}

impl CameraModel for KbCameraModel {
    /// `r_xy < EPS` snaps to the principal point.
    fn project_camera_point(&self, p_cam: [f64; 3]) -> [f64; 2] {
        let (x, y, z) = (p_cam[0], p_cam[1], p_cam[2]);
        let r_xy = (x * x + y * y).sqrt();

        if r_xy < EPS {
            return [self.params.cx, self.params.cy];
        }

        let theta = r_xy.atan2(z);
        let theta2 = theta * theta;
        let theta_d = theta
            * (1.0
                + self.params.k1 * theta2
                + self.params.k2 * theta2 * theta2
                + self.params.k3 * theta2 * theta2 * theta2
                + self.params.k4 * theta2 * theta2 * theta2 * theta2);
        let factor = theta_d / r_xy;
        [
            self.params.cx + self.params.fx * factor * x,
            self.params.cy + self.params.fy * factor * y,
        ]
    }

    fn project_points(
        &self,
        cam_points: &[[f64; 3]],
        out_uv: &mut [[f64; 2]],
        out_valid: &mut [u8],
    ) -> Result<(), ModelError> {
        require_equal_lengths(cam_points.len(), out_uv.len(), out_valid.len())?;

        for (i, p) in cam_points.iter().enumerate() {
            let uv = self.project_camera_point(*p);
            out_uv[i] = uv;
            out_valid[i] = self.base().rect_contains(uv[0], uv[1]);
        }
        Ok(())
    }
}
