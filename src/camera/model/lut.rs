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

#[cfg(test)]
mod tests {
    use super::*;

    use crate::camera::{make_camera_model, CameraModelParams, LutParams};
    use crate::test_support::{assert_batch_matches_single, project_vec};

    const THETA_30_HEIGHT_MM: f64 = 0.499038711;
    const THETA_30_POINT1_HEIGHT_MM: f64 = 0.500792632;
    const THETA_100_HEIGHT_MM: f64 = 1.949773294;
    const PIXEL_MM: f64 = 0.003;

    const WIDTH: i32 = 1280;
    const HEIGHT: i32 = 960;
    const CX: f64 = 640.0;
    const CY: f64 = 480.0;

    const CONE_X: f64 = 0.5;
    const CONE_Z: f64 = 0.8660254037844386;

    fn lut_params() -> LutParams {
        LutParams {
            points: vec![
                [30.0, THETA_30_HEIGHT_MM],
                [30.1, THETA_30_POINT1_HEIGHT_MM],
                [100.0, THETA_100_HEIGHT_MM],
            ],
            pixel_size_mm: PIXEL_MM,
            width: WIDTH,
            height: HEIGHT,
            cx: CX,
            cy: CY,
        }
    }

    fn lut_model(params: LutParams) -> Box<dyn CameraModel> {
        make_camera_model("table", &CameraModelParams::Lut(params)).expect("table model")
    }

    #[test]
    fn axis_point_projects_to_principal_point() {
        let model = lut_model(lut_params());
        let (uv, valid) = project_vec(model.as_ref(), &[[0.0, 0.0, 1.0]]);
        assert_eq!(CX, uv[0][0]);
        assert_eq!(CY, uv[0][1]);
        assert_eq!(1, valid[0]);
    }

    #[test]
    fn theta_30_lookup_returns_the_table_height_in_pixels() {
        let model = lut_model(lut_params());
        let (uv, valid) = project_vec(model.as_ref(), &[[CONE_X, 0.0, CONE_Z]]);
        assert!(
            (CX + THETA_30_HEIGHT_MM / PIXEL_MM - uv[0][0]).abs() < 1e-6,
            "direction pin: forward lookup must be theta -> r_px, got {}",
            uv[0][0]
        );
        assert!((CY - uv[0][1]).abs() < 1e-6);
        assert_eq!(1, valid[0]);
    }

    #[test]
    fn table_end_clamps_like_the_renderer() {
        let model = lut_model(lut_params());
        let at_end = THETA_100_HEIGHT_MM / PIXEL_MM;
        let pts = [
            [
                (100.0f64 * std::f64::consts::PI / 180.0).sin(),
                0.0,
                (100.0f64 * std::f64::consts::PI / 180.0).cos(),
            ],
            [
                (110.0f64 * std::f64::consts::PI / 180.0).sin(),
                0.0,
                (110.0f64 * std::f64::consts::PI / 180.0).cos(),
            ],
        ];
        let (uv, valid) = project_vec(model.as_ref(), &pts);
        assert!((CX + at_end - uv[0][0]).abs() < 1e-6);
        assert!(
            (CX + at_end - uv[1][0]).abs() < 1e-6,
            "past-table angle clamps"
        );
        assert_eq!(0, valid[0]);
        assert_eq!(0, valid[1]);
    }

    #[test]
    fn angles_between_rows_interpolate_linearly() {
        let model = lut_model(lut_params());
        let theta = 30.05f64 * std::f64::consts::PI / 180.0;
        let (uv, valid) = project_vec(model.as_ref(), &[[theta.sin(), 0.0, theta.cos()]]);
        let r_mm = 0.5 * (THETA_30_HEIGHT_MM + THETA_30_POINT1_HEIGHT_MM);
        assert!((CX + r_mm / PIXEL_MM - uv[0][0]).abs() < 1e-6);
        assert_eq!(1, valid[0]);
    }

    #[test]
    fn non_ascending_table_is_rejected_and_mentions_ascending() {
        let mut p = lut_params();
        p.points = vec![[30.0, 0.5], [20.0, 0.4]];
        let err = make_camera_model("table", &CameraModelParams::Lut(p))
            .err()
            .expect("non-ascending table must fail");
        assert!(
            err.to_string().contains("ascending"),
            "error must mention ascending, got: {err}"
        );
        assert_eq!(ModelError::LutNotAscending(1), err);
    }

    #[test]
    fn single_point_table_is_rejected() {
        let mut p = lut_params();
        p.points = vec![[30.0, 0.5]];
        let err = make_camera_model("table", &CameraModelParams::Lut(p))
            .err()
            .expect("single point table must fail");
        assert_eq!(ModelError::LutTooFewPoints(1), err);
    }

    #[test]
    fn non_positive_pixel_size_is_rejected() {
        let mut p = lut_params();
        p.pixel_size_mm = 0.0;
        let err = make_camera_model("table", &CameraModelParams::Lut(p))
            .err()
            .expect("zero pixel size must fail");
        assert_eq!(ModelError::NonPositivePixelSize(0.0), err);
    }

    #[test]
    fn non_positive_size_is_rejected_and_mentions_width() {
        let mut p = lut_params();
        p.width = 0;
        let err = make_camera_model("table", &CameraModelParams::Lut(p))
            .err()
            .expect("width 0 must fail");
        assert!(
            err.to_string().contains("width"),
            "error must mention width, got: {err}"
        );
    }

    #[test]
    fn batch_projection_matches_single_point_calls() {
        let model = lut_model(lut_params());
        let pts: Vec<[f64; 3]> = (0..50)
            .map(|i| {
                let t = i as f64 * 0.63;
                [
                    t.sin(),
                    (t * 0.7).cos(),
                    t.cos() * if i % 2 == 0 { 1.0 } else { -1.0 },
                ]
            })
            .collect();
        assert_batch_matches_single(model.as_ref(), &pts);
    }

    #[test]
    fn point_outside_image_rectangle_is_invalid() {
        let model = lut_model(lut_params());
        let theta = 100.0f64 * std::f64::consts::PI / 180.0;
        let (uv, valid) = project_vec(model.as_ref(), &[[theta.sin(), 0.0, theta.cos()]]);
        assert_eq!(0, valid[0]);
        assert!(uv[0][0] > WIDTH as f64);
    }
}
