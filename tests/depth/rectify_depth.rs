//! Analytic self-check: a ground plane's theoretical disparity, run through the
//! depth inversion, must return the ground distance along the A ray.

use std::io::Write;
use std::path::PathBuf;

use avm_stitch::calibration::Calibration;
use avm_stitch::camera::Camera;
use avm_stitch::depth::{
    depth_from_disparity, plan_pair, rectified_grid_direction, CameraSide, RectificationPlan,
    RectifyOptions,
};
use avm_stitch::Vector3;

fn data_4() -> Calibration {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples/data_4/calibration.json");
    Calibration::load_from_path(path).expect("data_4 calibration must load")
}

fn camera<'a>(cal: &'a Calibration, name: &str) -> &'a Camera {
    cal.cameras
        .iter()
        .find(|c| c.name() == name)
        .unwrap_or_else(|| panic!("camera '{name}' missing"))
}

fn left_ray(plan: &RectificationPlan, left: &Camera, row: usize, col: usize) -> Vector3<f64> {
    let psi = plan.psi0 + row as f64 * plan.dpsi;
    let rho = plan.rho0 + col as f64 * plan.drho;
    let dir_r = rectified_grid_direction(psi, rho);
    left.extrinsics()
        .rotate_camera_to_world((plan.left_matrix().transpose() * dir_r).normalize())
}

fn ground_distance(ray: Vector3<f64>, origin_z: f64) -> Option<f64> {
    if ray.z.abs() < 1e-6 {
        return None;
    }
    let lambda = (0.0 - origin_z) / ray.z;
    (lambda > 0.0).then_some(lambda)
}

fn percentile(sorted: &[f64], pct: usize) -> f64 {
    sorted[sorted.len() * pct / 100]
}

#[test]
fn ground_disparity_reconstructs_ground_depth() {
    let cal = data_4();
    let a = camera(&cal, "front");
    let b = camera(&cal, "left");
    let plan = plan_pair(a, b, &RectifyOptions::default()).expect("front/left plan");
    let width = plan.cols;
    let height = plan.rows;
    let count = width * height;

    let (left_cam, right_cam) = match plan.left_side {
        CameraSide::First => (a, b),
        CameraSide::Second => (b, a),
    };
    let origin_left = left_cam.extrinsics().position();
    let origin_right = right_cam.extrinsics().position();
    let right_matrix = plan.right_matrix();

    let mut disparity = vec![0.0f32; count];
    for row in 0..height {
        for col in 0..width {
            let ray_left = left_ray(&plan, left_cam, row, col);
            let Some(lambda) = ground_distance(ray_left, origin_left.z) else {
                continue;
            };
            let point = origin_left + lambda * ray_left;

            let dir_right_world = (point - origin_right).normalize();
            let dir_right_cam = right_cam.extrinsics().rotate_world_to_camera(dir_right_world);
            let rect_right = right_matrix * dir_right_cam;
            let (_row_right, col_right) = plan.grid_position(rect_right);
            if !(0.0..=(width - 1) as f64).contains(&col_right) {
                continue;
            }
            disparity[row * width + col] = (col as f64 - col_right) as f32;
        }
    }

    let path = std::env::temp_dir().join(format!(
        "avm_disparity_depth_{}.f32",
        std::process::id()
    ));
    {
        let mut file = std::fs::File::create(&path).expect("create temp disparity");
        let mut bytes = Vec::with_capacity(count * 4);
        for d in &disparity {
            bytes.extend_from_slice(&d.to_le_bytes());
        }
        file.write_all(&bytes).expect("write temp disparity");
    }
    let raw = std::fs::read(&path).expect("read temp disparity");
    std::fs::remove_file(&path).ok();
    let disparity: Vec<f32> = raw
        .chunks_exact(4)
        .map(|c| f32::from_le_bytes(c.try_into().unwrap()))
        .collect();

    let map = depth_from_disparity(&plan, a, b, &disparity, width, height);

    let mut errors = Vec::new();
    let mut below_ground = 0usize;
    let mut valid = 0usize;
    for row in 0..height {
        for col in 0..width {
            if !map.valid(row, col) {
                continue;
            }
            let ray_left = left_ray(&plan, left_cam, row, col);
            let Some(lambda) = ground_distance(ray_left, origin_left.z) else {
                continue;
            };
            let truth = (origin_left + lambda * ray_left - origin_left).norm();
            let depth = f64::from(map.depth(row, col));
            errors.push((depth - truth).abs() / truth);

            let point = origin_left + depth * ray_left;
            if point.z < -0.05 {
                below_ground += 1;
            }
            valid += 1;
        }
    }

    assert!(valid > 1000, "only {valid} valid depth pixels");
    errors.sort_by(|lhs, rhs| lhs.partial_cmp(rhs).expect("finite errors"));
    let median = percentile(&errors, 50);
    let p95 = percentile(&errors, 95);
    let below_fraction = below_ground as f64 / valid as f64;
    println!(
        "valid={valid} median_rel_err={median:.3e} p95_rel_err={p95:.3e} below_ground={below_fraction:.3e}"
    );

    assert!(median < 1e-3, "median relative error {median:.3e}");
    assert!(p95 < 1e-2, "p95 relative error {p95:.3e}");
    assert!(
        below_fraction < 1e-3,
        "below-ground fraction {below_fraction:.3e}"
    );
}
