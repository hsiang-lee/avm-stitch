//! Table-LUT (θ_deg → height_mm) projection model.

use super::sealed::Gated;
use super::{require_equal_lengths, sealed, CameraModel, CameraModelBase, ModelError, EPS};

/// `(theta_deg, height_mm)` lookup table parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct LutParams {
    pub points: Vec<[f64; 2]>,
    pub pixel_size_mm: f64,
    pub width: i32,
    pub height: i32,
    pub cx: f64,
    pub cy: f64,
}

impl Default for LutParams {
    fn default() -> Self {
        Self {
            points: Vec::new(),
            pixel_size_mm: 0.003,
            width: 0,
            height: 0,
            cx: 0.0,
            cy: 0.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct LutCameraModel {
    params: LutParams,
}

impl LutCameraModel {
    pub fn new(p: &LutParams) -> Self {
        Self { params: p.clone() }
    }

    /// Piecewise-linear `theta_deg -> radius_px`, clamped outside the table.
    ///
    /// Precondition (enforced by the factory): at least two rows, strictly
    /// ascending angle column, positive pixel size.
    pub fn radius_px_for_angle(&self, theta_deg: f64) -> f64 {
        let xs = &self.params.points;
        let height_at = |i: usize| xs[i][1];

        if theta_deg <= xs[0][0] {
            return height_at(0) / self.params.pixel_size_mm;
        }
        if theta_deg >= xs[xs.len() - 1][0] {
            return height_at(xs.len() - 1) / self.params.pixel_size_mm;
        }
        let hi = xs.partition_point(|p| p[0] <= theta_deg);
        let lo = hi - 1;
        let t = (theta_deg - xs[lo][0]) / (xs[hi][0] - xs[lo][0]);
        (height_at(lo) + t * (height_at(hi) - height_at(lo))) / self.params.pixel_size_mm
    }
}

impl sealed::Gated for LutCameraModel {
    fn base(&self) -> CameraModelBase {
        CameraModelBase::new(
            self.params.width,
            self.params.height,
            self.params.cx,
            self.params.cy,
            0.0,
        )
    }
}

impl CameraModel for LutCameraModel {
    fn project_points(
        &self,
        cam_points: &[[f64; 3]],
        out_uv: &mut [[f64; 2]],
        out_valid: &mut [u8],
    ) -> Result<(), ModelError> {
        require_equal_lengths(cam_points.len(), out_uv.len(), out_valid.len())?;

        for (i, p) in cam_points.iter().enumerate() {
            let (x, y, z) = (p[0], p[1], p[2]);
            let r_xy = (x * x + y * y).sqrt();

            if r_xy < EPS {
                let (cx, cy) = (self.params.cx, self.params.cy);
                out_uv[i] = [cx, cy];
                out_valid[i] = self.base().rect_contains(cx, cy);
                continue;
            }

            let theta_deg = r_xy.atan2(z) * 180.0 / std::f64::consts::PI;
            let r_px = self.radius_px_for_angle(theta_deg);
            let scale = r_px / r_xy;
            let u = self.params.cx + scale * x;
            let v = self.params.cy + scale * y;

            out_uv[i] = [u, v];
            out_valid[i] = self.base().rect_contains(u, v);
        }
        Ok(())
    }
}
