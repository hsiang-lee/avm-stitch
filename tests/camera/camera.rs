use crate::common;

use avm_stitch::camera::{make_camera_model, Camera, CameraModelParams};
use common::{identity_extrinsics, kb_params};

#[test]
fn constructed_camera_delegates_dimensions() {
    let model = make_camera_model("kb", &CameraModelParams::Kb(kb_params())).expect("kb model");
    let cam = Camera::new(identity_extrinsics(), model);
    assert_eq!(640, cam.width());
    assert_eq!(480, cam.height());
}

#[test]
fn model_projects_the_axis_point_to_the_principal_point() {
    let model = make_camera_model("kb", &CameraModelParams::Kb(kb_params())).expect("kb model");
    let cam = Camera::named("front", identity_extrinsics(), model);
    let (principal, _) = cam.project_point([0.0, 0.0, 1.0]);
    assert_eq!([320.0, 240.0], principal);
    assert_eq!(principal, cam.model().project_camera_point([0.0, 0.0, 1.0]));
}

#[test]
fn moved_camera_preserves_name_and_dimensions() {
    let model = make_camera_model("kb", &CameraModelParams::Kb(kb_params())).expect("kb model");
    let src = Camera::named("front", identity_extrinsics(), model);
    let dst = src;
    assert_eq!("front", dst.name());
    assert_eq!(640, dst.width());
}

#[test]
fn named_camera_keeps_its_name() {
    let model = make_camera_model("kb", &CameraModelParams::Kb(kb_params())).expect("kb model");
    let cam = Camera::named("front", identity_extrinsics(), model);
    assert_eq!("front", cam.name());
}
