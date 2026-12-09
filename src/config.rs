use std::path::PathBuf;

use serde::Deserialize;
use thiserror::Error;

use crate::bowl::BowlParams;
use crate::camera::{make_camera_model, Camera, CameraModelParams, KbParams, ModelError};

#[derive(Debug, Clone, Deserialize)]
pub struct CarSpec {
    pub length: f64,
    pub width: f64,
    #[serde(default)]
    pub axis_x: f64,
    #[serde(default)]
    pub axis_y: f64,
    #[serde(default)]
    pub origin_convention: String,
}

#[derive(Debug, Clone, Default, Deserialize)]
pub struct IntrinsicsSpec {
    #[serde(default)]
    pub fx: f64,
    #[serde(default)]
    pub fy: f64,
    #[serde(default)]
    pub cx: f64,
    #[serde(default)]
    pub cy: f64,
    #[serde(default)]
    pub k1: f64,
    #[serde(default)]
    pub k2: f64,
    #[serde(default)]
    pub k3: f64,
    #[serde(default)]
    pub k4: f64,
}

#[derive(Debug, Clone, Deserialize)]
pub struct ExtrinsicsSpec {
    pub r: [[f64; 3]; 3],
    pub t: [f64; 3],
}

#[derive(Debug, Clone, Deserialize)]
pub struct CameraSpec {
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub image: String,
    #[serde(default)]
    pub width: i32,
    #[serde(default)]
    pub height: i32,
    #[serde(default)]
    pub intrinsics: IntrinsicsSpec,
    pub extrinsics: ExtrinsicsSpec,
}

#[derive(Debug, Clone, Deserialize)]
pub struct ConfigFile {
    pub car: CarSpec,
    pub cameras: Vec<CameraSpec>,
}

#[derive(Debug, Error)]
pub enum ConfigError {
    #[error("failed to read {path}: {source}")]
    Io {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("failed to parse calibration JSON: {0}")]
    Json(#[from] serde_json::Error),
    #[error(
        "calibration.json must contain a 'car' block with positive length/width \
         — required to derive bowl params (got length={length}, width={width})"
    )]
    NonPositiveCarSize { length: f64, width: f64 },
    #[error("calibration contains no cameras")]
    NoCameras,
    #[error("camera '{name}': {source}")]
    CameraModel {
        name: String,
        #[source]
        source: ModelError,
    },
}

pub struct Config {
    pub car: CarSpec,
    pub cameras: Vec<Camera>,
}

impl Config {
    pub fn load_from_str(content: &str) -> Result<Self, ConfigError> {
        let file: ConfigFile = serde_json::from_str(content)?;

        if file.car.length <= 0.0 || file.car.width <= 0.0 {
            return Err(ConfigError::NonPositiveCarSize {
                length: file.car.length,
                width: file.car.width,
            });
        }
        if file.cameras.is_empty() {
            return Err(ConfigError::NoCameras);
        }

        let mut cameras = Vec::with_capacity(file.cameras.len());
        for spec in &file.cameras {
            let params = KbParams {
                width: spec.width,
                height: spec.height,
                fx: spec.intrinsics.fx,
                fy: spec.intrinsics.fy,
                cx: spec.intrinsics.cx,
                cy: spec.intrinsics.cy,
                k1: spec.intrinsics.k1,
                k2: spec.intrinsics.k2,
                k3: spec.intrinsics.k3,
                k4: spec.intrinsics.k4,
                fisheye_radius: 0.0,
            };
            let model = make_camera_model("kb", &CameraModelParams::Kb(params)).map_err(|source| {
                ConfigError::CameraModel {
                    name: spec.name.clone(),
                    source,
                }
            })?;
            let extrinsics = crate::camera::CameraExtrinsics::from_rows(
                spec.extrinsics.r,
                spec.extrinsics.t,
            );
            cameras.push(
                Camera::named(spec.name.clone(), extrinsics, model)
                    .with_image_file(spec.image.clone()),
            );
        }

        Ok(Self {
            car: file.car,
            cameras,
        })
    }

    pub fn load_from_path(path: impl Into<PathBuf>) -> Result<Self, ConfigError> {
        let path = path.into();
        let content = std::fs::read_to_string(&path).map_err(|source| ConfigError::Io {
            path: path.display().to_string(),
            source,
        })?;
        Self::load_from_str(&content)
    }

    /// Bowl derived from the car block (positive length/width guaranteed at load).
    pub fn bowl_params(&self) -> BowlParams {
        BowlParams::for_car_size(self.car.length, self.car.width, self.car.axis_x)
    }
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;

    use super::*;

    use crate::bowl::BowlModel;

fn examples_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples")
}

fn load(data_set: &str) -> Config {
    let path = examples_dir().join(data_set).join("calibration.json");
    Config::load_from_path(path).expect("example config must load")
}

#[test]
fn data_4_loads_four_named_kb_cameras() {
    let cal = load("data_4");
    assert_eq!(4, cal.cameras.len());
    let names: Vec<&str> = cal.cameras.iter().map(|c| c.name()).collect();
    assert_eq!(vec!["front", "rear", "left", "right"], names);
    let files: Vec<&str> = cal.cameras.iter().map(|c| c.image_file()).collect();
    assert_eq!(
        vec!["front.png", "rear.png", "left.png", "right.png"],
        files
    );
    for cam in &cal.cameras {
        assert_eq!(640, cam.width());
        assert_eq!(480, cam.height());
    }
}

#[test]
fn data_4_keeps_intrinsics_and_extrinsics() {
    let cal = load("data_4");
    let front = &cal.cameras[0];
    let (principal, _) = front.project_point([0.0, 0.0, 1.0]);
    assert_eq!(320.0, principal[0]);
    assert_eq!(240.0, principal[1]);

    // Independent oracle: recompute the θ-polynomial by hand from the JSON
    // values instead of trusting the projection output.
    let theta = 0.1f64.atan();
    let theta2 = theta * theta;
    let (fx, k1, k2, k3, k4) = (
        129.1823390515476,
        -0.1,
        0.05,
        0.01,
        0.02,
    );
    let theta_d = theta
        * (1.0
            + k1 * theta2
            + k2 * theta2 * theta2
            + k3 * theta2 * theta2 * theta2
            + k4 * theta2 * theta2 * theta2 * theta2);
    let (uv, _) = front.project_point([0.1, 0.0, 1.0]);
    assert!((320.0 + fx * theta_d - uv[0]).abs() < 1e-9, "u={}", uv[0]);
    assert!((240.0 - uv[1]).abs() < 1e-9);

    let pos = front.extrinsics().position();
    assert!((4.116668167719906 - pos[0]).abs() < 1e-9);
    assert!((-0.053393489601802596 - pos[1]).abs() < 1e-9);
    assert!((0.6873827164324007 - pos[2]).abs() < 1e-9);
}

#[test]
fn data_4_derives_bowl_params_from_the_car_block() {
    let cal = load("data_4");
    let bowl = cal.bowl_params();
    assert_eq!(5.27, cal.car.length);
    assert_eq!(2.17, cal.car.width);
    assert_eq!("rear_axle", cal.car.origin_convention);
    let scale = 5.27 / 5.6;
    assert!((12.6 * scale - bowl.outer_radius).abs() < 1e-12);
    assert!((0.2 * scale - bowl.grid_step).abs() < 1e-12);
    assert!((2.9 / 2.0 - bowl.car_center()[0]).abs() < 1e-12);
    assert_eq!(0.0, bowl.car_center()[1]);
}

#[test]
fn data_4_bakes_a_non_empty_bowl_with_visible_vertices() {
    let cal = load("data_4");
    let model = BowlModel::new(&cal.bowl_params(), &cal.cameras);
    let vertices = model.vertex_buffer();
    assert!(!vertices.is_empty());
    assert!(!model.index_buffer().is_empty());
    // Four cameras fill only the first weight slot (cameras 0-3).
    assert_eq!(4, cal.cameras.len());
    assert!(vertices.iter().all(|v| v.weights[1].iter().all(|w| *w == 0.0)));
    assert!(model.vertex_buffer().iter().any(|v| v.weights.iter().flatten().any(|w| *w > 1e-9)));
}

#[test]
fn data_8_loads_eight_large_format_cameras() {
    let cal = load("data_8");
    assert_eq!(8, cal.cameras.len());
    for (i, cam) in cal.cameras.iter().enumerate() {
        assert_eq!(format!("cam_{i}"), cam.name());
        assert_eq!(1920, cam.width());
        assert_eq!(1080, cam.height());
    }
    assert_eq!(48.107573890686034, cal.car.axis_y);
}

#[test]
fn malformed_json_is_rejected() {
    let err = Config::load_from_str("{ not json").err().expect("must fail to parse");
    assert!(matches!(
        err,
        crate::config::ConfigError::Json(_)
    ));
}

#[test]
fn empty_camera_list_is_rejected() {
    let content = r#"{"car":{"length":5.6,"width":2.2},"cameras":[]}"#;
    let err = Config::load_from_str(content).err().expect("no cameras must fail");
    assert!(matches!(
        err,
        crate::config::ConfigError::NoCameras
    ));
}

#[test]
fn non_positive_car_size_is_rejected() {
    let content = r#"{"car":{"length":0.0,"width":2.2},"cameras":[
        {"width":640,"height":480,"intrinsics":{},"extrinsics":{"r":[[1,0,0],[0,1,0],[0,0,1]],"t":[0,0,0]}}
    ]}"#;
    let err = Config::load_from_str(content).err().expect("zero car length must fail");
    match err {
        crate::config::ConfigError::NonPositiveCarSize { length, width } => {
            assert_eq!(0.0, length);
            assert_eq!(2.2, width);
        }
        other => panic!("unexpected error: {other}"),
    }
}

#[test]
fn camera_model_error_names_the_offending_camera() {
    let content = r#"{"car":{"length":5.6,"width":2.2},"cameras":[
        {"name":"broken","width":0,"height":480,"intrinsics":{},"extrinsics":{"r":[[1,0,0],[0,1,0],[0,0,1]],"t":[0,0,0]}}
    ]}"#;
    let err = Config::load_from_str(content).err().expect("width 0 must fail");
    let message = err.to_string();
    assert!(message.contains("broken"), "got: {message}");
    assert!(message.contains("width"), "got: {message}");
}

#[test]
fn missing_file_reports_the_path() {
    let missing = examples_dir().join("data_4").join("does_not_exist.json");
    let err = Config::load_from_path(&missing).err().expect("missing file must fail");
    let message = err.to_string();
    assert!(message.contains("does_not_exist.json"), "got: {message}");
}
}
