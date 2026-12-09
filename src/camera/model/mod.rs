//! Projection model abstraction, gating surface and factory.

use thiserror::Error;

pub mod kb;
pub mod lut;
pub mod ocam;

mod base;

pub use kb::{KbCameraModel, KbParams};
pub use lut::{LutCameraModel, LutParams};
pub use ocam::{OcamCameraModel, OcamParams};

pub const EPS: f64 = 1e-9;

pub const DEFAULT_EDGE_FEATHER_PX: f64 = 40.0;

#[derive(Debug, Error, PartialEq)]
pub enum ModelError {
    #[error("ProjectPoints: cam_points/out_uv/out_valid must have equal lengths")]
    LengthMismatch,
    #[error("MakeCameraModel: unknown model '{0}'")]
    UnknownModel(String),
    #[error("MakeCameraModel: params for model '{model}' must be {expected}")]
    ParamMismatch {
        model: &'static str,
        expected: &'static str,
    },
    #[error("MakeCameraModel: {model} camera width/height must be > 0, got {width}x{height}")]
    NonPositiveSize {
        model: &'static str,
        width: i32,
        height: i32,
    },
    #[error("MakeCameraModel: table LUT needs >= 2 points, got {0}")]
    LutTooFewPoints(usize),
    #[error("MakeCameraModel: table LUT angle_deg column must be strictly ascending (row {0})")]
    LutNotAscending(usize),
    #[error("MakeCameraModel: table pixel_size_mm must be > 0, got {0}")]
    NonPositivePixelSize(f64),
    #[error("MakeCameraModel: ocam pol/invpol must be non-empty")]
    OcamEmptyPolynomials,
}

mod sealed {
    use super::CameraModelBase;

    /// Models come from a closed factory set; external crates never implement `CameraModel`.
    pub(crate) trait Gated {
        fn base(&self) -> CameraModelBase;
    }
}

pub(crate) use base::CameraModelBase;

/// A camera projection model consuming camera-frame points.
// rustc's private_bounds flags the sealed supertrait; the model set is closed by design
#[allow(private_bounds)]
pub trait CameraModel: sealed::Gated + Send + Sync {
    fn project_points(
        &self,
        cam_points: &[[f64; 3]],
        out_uv: &mut [[f64; 2]],
        out_valid: &mut [u8],
    ) -> Result<(), ModelError>;

    fn project_camera_point(&self, p_cam: [f64; 3]) -> [f64; 2] {
        let mut uv = [[0.0, 0.0]];
        let mut valid = [0u8];
        let _ = self.project_points(&[p_cam], &mut uv, &mut valid);
        uv[0]
    }
}

pub fn require_equal_lengths(
    cam_points: usize,
    out_uv: usize,
    out_valid: usize,
) -> Result<(), ModelError> {
    if cam_points != out_uv || cam_points != out_valid {
        return Err(ModelError::LengthMismatch);
    }
    Ok(())
}

fn require_positive_size(
    model: &'static str,
    width: i32,
    height: i32,
) -> Result<(), ModelError> {
    if width <= 0 || height <= 0 {
        return Err(ModelError::NonPositiveSize {
            model,
            width,
            height,
        });
    }
    Ok(())
}

#[derive(Clone, Debug, PartialEq)]
pub enum CameraModelParams {
    Kb(KbParams),
    Lut(LutParams),
    Ocam(OcamParams),
}

/// Factory. The validation order is part of the contract: first failure wins.
pub fn make_camera_model(
    model: &str,
    params: &CameraModelParams,
) -> Result<Box<dyn CameraModel>, ModelError> {
    match model {
        "kb" => {
            let CameraModelParams::Kb(kb) = params else {
                return Err(ModelError::ParamMismatch {
                    model: "kb",
                    expected: "KbParams",
                });
            };
            require_positive_size("kb", kb.width, kb.height)?;
            Ok(Box::new(crate::camera::KbCameraModel::new(kb)))
        }
        "table" => {
            let CameraModelParams::Lut(lut) = params else {
                return Err(ModelError::ParamMismatch {
                    model: "table",
                    expected: "LutParams",
                });
            };
            if lut.points.len() < 2 {
                return Err(ModelError::LutTooFewPoints(lut.points.len()));
            }
            // `!(a < b)` / `!(a > b)` are deliberate: the negated form also
            // rejects NaN. Rewriting them as `a >= b` / `a <= b` would let NaN
            // through.
            #[allow(clippy::neg_cmp_op_on_partial_ord)]
            for i in 1..lut.points.len() {
                if !(lut.points[i - 1][0] < lut.points[i][0]) {
                    return Err(ModelError::LutNotAscending(i));
                }
            }
            #[allow(clippy::neg_cmp_op_on_partial_ord)]
            if !(lut.pixel_size_mm > 0.0) {
                return Err(ModelError::NonPositivePixelSize(lut.pixel_size_mm));
            }
            require_positive_size("table", lut.width, lut.height)?;
            Ok(Box::new(crate::camera::LutCameraModel::new(lut)))
        }
        "ocam" => {
            let CameraModelParams::Ocam(ocam) = params else {
                return Err(ModelError::ParamMismatch {
                    model: "ocam",
                    expected: "OcamParams",
                });
            };
            if ocam.pol.is_empty() || ocam.invpol.is_empty() {
                return Err(ModelError::OcamEmptyPolynomials);
            }
            require_positive_size("ocam", ocam.width, ocam.height)?;
            Ok(Box::new(crate::camera::OcamCameraModel::new(ocam)))
        }
        other => Err(ModelError::UnknownModel(other.to_string())),
    }
}

#[cfg(test)]
mod tests {
    use super::CameraModel;

    fn assert_send_sync<T: Send + Sync + ?Sized>() {}

    #[test]
    fn camera_model_is_send_and_sync() {
        assert_send_sync::<dyn CameraModel>();
    }

    use crate::camera::{make_camera_model, Camera, CameraModelParams, KbParams, LutParams, ModelError,};

    fn kb_params(width: i32, height: i32) -> KbParams {
        KbParams {
            width,
            height,
            fx: 300.0,
            fy: 300.0,
            cx: 320.0,
            cy: 240.0,
            ..KbParams::default()
        }
    }

    #[test]
    fn kb_returns_model_with_image_dimensions() {
        let params = CameraModelParams::Kb(kb_params(640, 480));
        let model = make_camera_model("kb", &params).expect("kb model");
        let cam = Camera::new(crate::test_support::identity_extrinsics(), model);
        assert_eq!(640, cam.width());
        assert_eq!(480, cam.height());
    }

    #[test]
    fn unknown_model_is_rejected_and_named() {
        let params = CameraModelParams::Kb(kb_params(640, 480));
        let err = make_camera_model("fov", &params)
            .err()
            .expect("unknown model must fail");
        assert!(
            err.to_string().contains("fov"),
            "error must name the unknown model, got: {err}"
        );
        assert_eq!(err, ModelError::UnknownModel("fov".to_string()));
    }

    #[test]
    fn variant_mismatch_is_rejected_and_names_requested_model() {
        let params = CameraModelParams::Lut(LutParams::default());
        let err = make_camera_model("kb", &params)
            .err()
            .expect("variant mismatch must fail");
        assert!(
            err.to_string().contains("kb"),
            "error must name the requested model, got: {err}"
        );
    }

    #[test]
    fn non_positive_size_is_rejected_and_mentions_width() {
        let params = CameraModelParams::Kb(kb_params(0, 480));
        let err = make_camera_model("kb", &params)
            .err()
            .expect("width 0 must fail");
        assert!(
            err.to_string().contains("width"),
            "error must mention width, got: {err}"
        );
    }
}
