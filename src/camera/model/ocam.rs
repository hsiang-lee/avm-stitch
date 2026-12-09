//! OCam (unified spherical) projection model.

use super::sealed::Gated;
use super::{require_equal_lengths, sealed, CameraModel, CameraModelBase, ModelError};

/// OCam (unified spherical) parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct OcamParams {
    pub pol: Vec<f64>,
    pub invpol: Vec<f64>,
    pub cx: f64,
    pub cy: f64,
    pub c: f64,
    pub d: f64,
    pub e: f64,
    pub width: i32,
    pub height: i32,
}

impl Default for OcamParams {
    fn default() -> Self {
        Self {
            pol: Vec::new(),
            invpol: Vec::new(),
            cx: 0.0,
            cy: 0.0,
            c: 1.0,
            d: 0.0,
            e: 0.0,
            width: 0,
            height: 0,
        }
    }
}

/// OCam uses its own degenerate epsilon (`1e-12`), not the shared `kEps`.
const OCAM_EPS: f64 = 1e-12;

#[derive(Clone, Debug)]
pub struct OcamCameraModel {
    params: OcamParams,
}

impl OcamCameraModel {
    pub fn new(p: &OcamParams) -> Self {
        Self { params: p.clone() }
    }
}

impl sealed::Gated for OcamCameraModel {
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

impl CameraModel for OcamCameraModel {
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

            if r_xy < OCAM_EPS {
                let (cx, cy) = (self.params.cx, self.params.cy);
                out_uv[i] = [cx, cy];
                out_valid[i] = if z > 0.0 {
                    self.base().rect_contains(cx, cy)
                } else {
                    0
                };
                continue;
            }
            if z <= 0.0 {
                out_uv[i] = [self.params.cx, self.params.cy];
                out_valid[i] = 0;
                continue;
            }

            let theta = (-z / r_xy).atan();
            let mut rho = self.params.invpol.first().copied().unwrap_or(0.0);
            let mut t_i = 1.0;
            for k in 1..self.params.invpol.len() {
                t_i *= theta;
                rho += t_i * self.params.invpol[k];
            }
            let scale = rho / r_xy;
            let px = x * scale;
            let py = y * scale;
            let u = px * self.params.c + py * self.params.d + self.params.cx;
            let v = px * self.params.e + py + self.params.cy;

            out_uv[i] = [u, v];
            out_valid[i] = self.base().rect_contains(u, v);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::camera::{make_camera_model, CameraModelParams, OcamParams};
    use crate::test_support::{assert_batch_matches_single, project_vec};

    fn fish_back_params() -> OcamParams {
        OcamParams {
            pol: vec![-319.5284, 0.0, 8.991405e-04, -7.701385e-07, 1.365101e-09,],
            invpol: vec![
                589.4893, 428.471, -6.866877, 8.354607, 75.49948, -5.837637, -54.56404, 24.77632,
                70.42449, 37.77541, 6.678202,
            ],
            cx: 643.0012,
            cy: 480.3732,
            c: 0.9999853,
            d: 1.297014e-05,
            e: 1.772778e-05,
            width: 1280,
            height: 960,
        }
    }

    fn fish_back_model() -> Box<dyn CameraModel> {
        make_camera_model("ocam", &CameraModelParams::Ocam(fish_back_params())).expect("ocam model")
    }

    #[test]
    fn axis_point_projects_to_principal_point() {
        let model = fish_back_model();
        let (uv, valid) = project_vec(model.as_ref(), &[[0.0, 0.0, 1.0]]);
        assert_eq!(643.0012, uv[0][0]);
        assert_eq!(480.3732, uv[0][1]);
        assert_eq!(1, valid[0]);
    }

    #[test]
    fn reference_point_matches_the_renderer_kernel() {
        let model = fish_back_model();
        let n = (0.3f64 * 0.3 + 0.2 * 0.2 + 0.9327 * 0.9327).sqrt();
        let (uv, valid) = project_vec(model.as_ref(), &[[0.3 / n, 0.2 / n, 0.9327 / n]]);
        assert!((742.007732999113 - uv[0][0]).abs() < 1e-6);
        assert!((546.3797100520245 - uv[0][1]).abs() < 1e-6);
        assert_eq!(1, valid[0]);
    }

    #[test]
    fn ocam_round_trip_closes_under_0_01_px() {
        let model = fish_back_model();
        let params = fish_back_params();
        let pixels = [
            [643.0, 480.4],
            [700.0, 500.0],
            [580.0, 430.0],
            [900.0, 700.0],
            [400.0, 200.0],
            [1100.0, 850.0],
            [300.0, 600.0],
            [750.0, 300.0],
            [650.0, 900.0],
            [1000.0, 100.0],
        ];
        for px in pixels {
            let invdet = 1.0 / (params.c - params.d * params.e);
            let mx = px[0] - params.cx;
            let my = px[1] - params.cy;
            let xp = invdet * (mx - params.d * my);
            let yp = invdet * (-params.e * mx + params.c * my);
            let mut zp = params.pol[0];
            let mut r_i = 1.0;
            for i in 1..params.pol.len() {
                r_i *= (xp * xp + yp * yp).sqrt();
                zp += r_i * params.pol[i];
            }
            let (uv, _valid) = project_vec(model.as_ref(), &[[xp, yp, -zp]]);
            assert!((uv[0][0] - px[0]).abs() < 0.01, "pixel {px:?} u");
            assert!((uv[0][1] - px[1]).abs() < 0.01, "pixel {px:?} v");
        }
    }

    #[test]
    fn behind_camera_is_invalid() {
        let model = fish_back_model();
        let (_, valid) = project_vec(model.as_ref(), &[[0.5, 0.0, -0.866]]);
        assert_eq!(0, valid[0]);
    }

    #[test]
    fn empty_invpol_is_rejected() {
        let mut p = fish_back_params();
        p.invpol.clear();
        let err = make_camera_model("ocam", &CameraModelParams::Ocam(p))
            .err()
            .expect("empty invpol must fail");
        assert_eq!(ModelError::OcamEmptyPolynomials, err);
    }

    #[test]
    fn non_positive_size_is_rejected_and_mentions_width() {
        let mut p = fish_back_params();
        p.width = 0;
        let err = make_camera_model("ocam", &CameraModelParams::Ocam(p))
            .err()
            .expect("width 0 must fail");
        assert!(
            err.to_string().contains("width"),
            "error must mention width, got: {err}"
        );
    }

    #[test]
    fn batch_projection_matches_single_calls_and_rejects_length_mismatch() {
        let model = fish_back_model();
        let pts: Vec<[f64; 3]> = (0..30)
            .map(|i| {
                let t = i as f64 * 0.63;
                [t.sin(), (t * 0.7).cos(), t.cos().abs() + 1e-6]
            })
            .collect();
        assert_batch_matches_single(model.as_ref(), &pts);

        let mut short_uv = vec![[0.0f64; 2]; pts.len() - 1];
        let mut valid = vec![0u8; pts.len()];
        let err = model
            .project_points(&pts, &mut short_uv, &mut valid)
            .expect_err("short uv slice must be rejected");
        assert_eq!(ModelError::LengthMismatch, err);
    }
}
