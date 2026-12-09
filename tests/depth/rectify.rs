use std::f64::consts::PI;
use std::path::PathBuf;

use avm_stitch::calibration::Calibration;
use avm_stitch::camera::{
    make_camera_model, Camera, CameraExtrinsics, CameraModelParams, KbParams,
};
use avm_stitch::depth::{
    direction_visible, plan_pair, rectified_grid_direction, warp, CameraSide, RectificationLut,
    RectifyOptions, RgbImage,
};
use avm_stitch::{Matrix3, Vector3};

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

fn front_left_plan() -> avm_stitch::depth::RectificationPlan {
    let cal = data_4();
    plan_pair(
        camera(&cal, "front"),
        camera(&cal, "left"),
        &RectifyOptions::default(),
    )
    .expect("front/left must share a visible wedge")
}

fn wrap_rad(a: f64) -> f64 {
    let mut a = a % (2.0 * PI);
    if a <= -PI {
        a += 2.0 * PI;
    }
    a
}

/// Test 1: a real pair plans into a 32-aligned grid whose baseline matches the
/// distance between the two calibrated camera positions.
#[test]
fn front_left_plan_has_expected_baseline_and_grid() {
    let plan = front_left_plan();

    assert!((plan.baseline - 2.09).abs() < 0.05, "baseline {}", plan.baseline);
    assert_eq!(0, plan.cols % 32, "cols {} not divisible by 32", plan.cols);
    assert_eq!(0, plan.rows % 32, "rows {} not divisible by 32", plan.rows);
    assert!(plan.cols > 0 && plan.cols <= 1024);
    assert!(plan.rows > 0 && plan.rows <= 512);

    let psi_span = (plan.rows - 1) as f64 * plan.dpsi;
    let rho_span = (plan.cols - 1) as f64 * plan.drho;
    assert!(
        psi_span > 0.0 && psi_span < std::f64::consts::TAU,
        "psi span {psi_span}"
    );
    assert!(rho_span > 0.0 && rho_span < PI, "rho span {rho_span}");
}

/// Test 2: a camera paired with itself has a zero baseline and no wedge.
#[test]
fn self_pair_has_no_plan() {
    let cal = data_4();
    let front = camera(&cal, "front");
    assert!(plan_pair(front, front, &RectifyOptions::default()).is_none());
}

/// Test 3: two rays to the same 3D point share the rectified azimuth psi, so
/// they land on the same row; rho differs by the triangulation angle.
#[test]
fn row_alignment_is_constructional() {
    let cal = data_4();
    let a = camera(&cal, "front");
    let b = camera(&cal, "left");
    let plan = front_left_plan();

    let points = [
        Vector3::new(8.0, 8.0, 0.0),
        Vector3::new(6.0, 3.0, 0.0),
        Vector3::new(10.0, -2.0, 0.0),
        Vector3::new(7.0, 7.0, 1.5),
    ];

    for p in points {
        let dir_a_world = (p - a.extrinsics().position()).normalize();
        let dir_b_world = (p - b.extrinsics().position()).normalize();

        let dir_a_cam = a.extrinsics().rotate_world_to_camera(dir_a_world);
        let dir_b_cam = b.extrinsics().rotate_world_to_camera(dir_b_world);

        let rect_a = plan.m1 * dir_a_cam;
        let rect_b = plan.m2 * dir_b_cam;

        let psi_a = rect_a.z.atan2(rect_a.y);
        let psi_b = rect_b.z.atan2(rect_b.y);
        assert!(
            wrap_rad(psi_a - psi_b).abs() < 1e-9,
            "point {p:?}: psi {psi_a} vs {psi_b}"
        );

        let rho_a = rect_a.x.acos();
        let rho_b = rect_b.x.acos();
        assert!(
            (rho_a - rho_b).abs() > 1e-6,
            "point {p:?}: rho {rho_a} vs {rho_b} (no triangulation angle)"
        );
    }
}

/// Test 3b: the same 3D point lands on the same float row after going through
/// the plan/LUT grid; its columns differ by the triangulation angle.
#[test]
fn row_alignment_holds_through_the_lut() {
    let cal = data_4();
    let a = camera(&cal, "front");
    let b = camera(&cal, "left");
    let plan = front_left_plan();
    let lut = RectificationLut::build(&plan, a, b);

    let mut worst_row_error = 0.0f64;
    let mut overlap_points = 0usize;

    println!("world_point | row | col_a | col_b | delta_col | delta_col / (B/range)");
    for xi in 5..=12 {
        for yi in 3..=9 {
            let p = Vector3::new(f64::from(xi), f64::from(yi), 0.0);

            let dir_a_world = (p - a.extrinsics().position()).normalize();
            let dir_b_world = (p - b.extrinsics().position()).normalize();
            let r_a = plan.m1 * a.extrinsics().rotate_world_to_camera(dir_a_world);
            let r_b = plan.m2 * b.extrinsics().rotate_world_to_camera(dir_b_world);

            let psi_a = r_a.z.atan2(r_a.y);
            let psi_b = r_b.z.atan2(r_b.y);
            assert!(
                wrap_rad(psi_a - psi_b).abs() < 1e-9,
                "point ({xi},{yi},0): psi {psi_a} vs {psi_b}"
            );

            let (row_a, col_a) = plan.grid_position(r_a);
            let (row_b, col_b) = plan.grid_position(r_b);
            let row_error = (row_a - row_b).abs();
            worst_row_error = worst_row_error.max(row_error);
            assert!(
                row_error < 1e-6,
                "point ({xi},{yi},0): row {row_a} vs {row_b} (error {row_error})"
            );

            let row_index = row_a.round();
            let left_col = col_a.round();
            let right_col = col_b.round();
            let inside = row_index >= 0.0
                && row_index < plan.rows as f64
                && left_col >= 0.0
                && left_col < plan.cols as f64
                && right_col >= 0.0
                && right_col < plan.cols as f64;
            if !inside {
                continue;
            }
            let row_index = row_index as usize;
            if !lut.valid_left(row_index, left_col as usize)
                || !lut.valid_right(row_index, right_col as usize)
            {
                continue;
            }

            let delta_col = (col_a - col_b).abs();
            assert!(
                delta_col > 1e-9,
                "point ({xi},{yi},0): no triangulation angle, delta_col {delta_col}"
            );

            let range = (p - a.extrinsics().position()).norm();
            let ratio = delta_col / (plan.baseline / range);
            println!(
                "({xi},{yi},0) | {row_a:.3} | {col_a:.3} | {col_b:.3} | {delta_col:.3} | {ratio:.3}"
            );
            overlap_points += 1;
        }
    }

    println!("overlap points: {overlap_points}");
    println!("max |row_a - row_b| = {worst_row_error:.3e}");
    assert!(overlap_points >= 6, "only {overlap_points} overlap points");
}

fn solid(width: usize, height: usize, rgb: [u8; 3]) -> RgbImage {
    let mut img = RgbImage::new(width, height);
    for y in 0..height {
        for x in 0..width {
            let i = (y * width + x) * 3;
            img.data[i..i + 3].copy_from_slice(&rgb);
        }
    }
    img
}

fn horizontal_gradient(width: usize, height: usize) -> RgbImage {
    let mut img = RgbImage::new(width, height);
    for y in 0..height {
        for x in 0..width {
            let v = (x * 255 / (width - 1)) as u8;
            let i = (y * width + x) * 3;
            img.data[i..i + 3].copy_from_slice(&[v, v, v]);
        }
    }
    img
}

fn front_left_lut() -> RectificationLut {
    let cal = data_4();
    let a = camera(&cal, "front");
    let b = camera(&cal, "left");
    let plan = front_left_plan();
    RectificationLut::build(&plan, a, b)
}

/// Test 4a: a constant input survives bilinear warp; invalid pixels stay black.
#[test]
fn warp_preserves_constant_images() {
    let cal = data_4();
    let a = camera(&cal, "front");
    let b = camera(&cal, "left");
    let lut = front_left_lut();

    const LEFT: [u8; 3] = [10, 200, 30];
    const RIGHT: [u8; 3] = [250, 40, 90];
    let a_img = solid(a.width() as usize, a.height() as usize, LEFT);
    let b_img = solid(b.width() as usize, b.height() as usize, RIGHT);

    let out = warp(&lut, &a_img, &b_img);
    assert_eq!(lut.width(), out.left.width);
    assert_eq!(lut.height(), out.left.height);
    assert_eq!(lut.width(), out.right.width);
    assert_eq!(lut.height(), out.right.height);

    let left_is_second = matches!(lut.plan().left_side, CameraSide::Second);
    for r in 0..lut.height() {
        for c in 0..lut.width() {
            let (left_valid, left_rgb, right_valid, right_rgb) = if left_is_second {
                (lut.valid_right(r, c), RIGHT, lut.valid_left(r, c), LEFT)
            } else {
                (lut.valid_left(r, c), LEFT, lut.valid_right(r, c), RIGHT)
            };
            let expected_left = if left_valid { left_rgb } else { [0, 0, 0] };
            let expected_right = if right_valid { right_rgb } else { [0, 0, 0] };
            assert_eq!(expected_left, out.left.get(c, r), "left at ({r},{c})");
            assert_eq!(expected_right, out.right.get(c, r), "right at ({r},{c})");
            let both = lut.valid_left(r, c) && lut.valid_right(r, c);
            assert_eq!(u8::from(both), out.overlap[r * lut.width() + c]);
        }
    }
}

/// Test 4b: warping a horizontal gradient gives a value that never decreases
/// across the valid columns of a row.
#[test]
fn warp_of_horizontal_gradient_is_monotonic_along_columns() {
    let cal = data_4();
    let a = camera(&cal, "front");
    let b = camera(&cal, "left");
    let lut = front_left_lut();

    let gradient = horizontal_gradient(a.width() as usize, a.height() as usize);
    let black = solid(b.width() as usize, b.height() as usize, [0, 0, 0]);
    let (a_img, b_img) = if matches!(lut.plan().left_side, CameraSide::Second) {
        (black, gradient)
    } else {
        (gradient, black)
    };

    let out = warp(&lut, &a_img, &b_img);
    let left_is_second = matches!(lut.plan().left_side, CameraSide::Second);
    for r in 0..lut.height() {
        let mut previous: Option<u8> = None;
        for c in 0..lut.width() {
            let left_valid = if left_is_second {
                lut.valid_right(r, c)
            } else {
                lut.valid_left(r, c)
            };
            if !left_valid {
                continue;
            }
            let value = out.left.get(c, r)[0];
            if let Some(previous) = previous {
                assert!(
                    value >= previous,
                    "row {r}: gradient dropped from {previous} to {value} at column {c}"
                );
            }
            previous = Some(value);
        }
    }
}

fn synthetic_camera(
    name: &str,
    rotation: Matrix3<f64>,
    position: Vector3<f64>,
    fx: f64,
) -> Camera {
    let params = KbParams {
        width: 640,
        height: 480,
        fx,
        fy: fx,
        cx: 320.0,
        cy: 240.0,
        k1: 0.0,
        k2: 0.0,
        k3: 0.0,
        k4: 0.0,
        fisheye_radius: 0.0,
    };
    let model = make_camera_model("kb", &CameraModelParams::Kb(params)).expect("kb model");
    Camera::named(
        name,
        CameraExtrinsics::new(rotation, position),
        model,
    )
}

fn load_calibration(name: &str) -> Calibration {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("examples")
        .join(name)
        .join("calibration.json");
    Calibration::load_from_path(path).expect("calibration must load")
}

/// Cameras ordered by azimuth, paired with the next one (cyclic); the same order
/// the demo's `resolve_pairs` uses.
fn adjacent_pairs(cal: &Calibration) -> Vec<(usize, usize)> {
    let mut order: Vec<usize> = (0..cal.cameras.len()).collect();
    order.sort_by(|&i, &j| {
        cal.cameras[i]
            .extrinsics()
            .azimuth_deg()
            .partial_cmp(&cal.cameras[j].extrinsics().azimuth_deg())
            .expect("finite azimuths")
    });
    (0..order.len())
        .map(|k| (order[k], order[(k + 1) % order.len()]))
        .collect()
}

fn median(values: &mut [f64]) -> f64 {
    values.sort_by(|lhs, rhs| lhs.partial_cmp(rhs).expect("finite values"));
    values[values.len() / 2]
}

/// Signed `col_left - col_right` for theoretical ground (`z = 0`) correspondences
/// of one pair, using the plan's own left/right assignment.
fn signed_ground_disparities(
    cal: &Calibration,
    ia: usize,
    ib: usize,
) -> (String, Vec<f64>) {
    let a = &cal.cameras[ia];
    let b = &cal.cameras[ib];
    let plan = plan_pair(a, b, &RectifyOptions::default()).expect("pair must plan");
    let origin_a = a.extrinsics().position();
    let origin_b = b.extrinsics().position();

    let row_step = (plan.rows / 64).max(1);
    let col_step = (plan.cols / 128).max(1);
    let mut disparities = Vec::new();
    for row in (0..plan.rows).step_by(row_step) {
        let psi = plan.psi0 + row as f64 * plan.dpsi;
        for col in (0..plan.cols).step_by(col_step) {
            let rho = plan.rho0 + col as f64 * plan.drho;
            let dir = rectified_grid_direction(psi, rho);
            let dir_a_cam = plan.m1.transpose() * dir;
            let dir_a_world = a.extrinsics().rotate_camera_to_world(dir_a_cam);
            if dir_a_world.z >= -1e-9 {
                continue;
            }
            let lambda = (0.0 - origin_a.z) / dir_a_world.z;
            if !lambda.is_finite() || lambda <= 0.0 {
                continue;
            }
            let point = origin_a + lambda * dir_a_world;
            let dir_b_world = (point - origin_b).normalize();
            if !direction_visible(b, b.extrinsics().rotate_world_to_camera(dir_b_world)) {
                continue;
            }
            let rect_b = plan.m2 * b.extrinsics().rotate_world_to_camera(dir_b_world);
            let (row_b, col_b) = plan.grid_position(rect_b);
            if !(0.0..(plan.rows as f64)).contains(&row_b)
                || !(0.0..(plan.cols as f64)).contains(&col_b)
            {
                continue;
            }
            let signed = match plan.left_side {
                CameraSide::First => col as f64 - col_b,
                CameraSide::Second => col_b - col as f64,
            };
            disparities.push(signed);
        }
    }
    (format!("{}-{}", a.name(), b.name()), disparities)
}

fn summarize(label: &str, disparities: &mut [f64]) -> ((f64, f64), String) {
    let total = disparities.len();
    let positive = disparities.iter().filter(|d| **d > 0.0).count();
    let median = median(disparities);
    let positive_fraction = positive as f64 / total as f64;
    let p25 = disparities[total / 4];
    let p75 = disparities[total * 3 / 4];
    (
        (median, positive_fraction),
        format!(
            "{label}: n={total} median={median:.4} p25={p25:.4} p75={p75:.4} positive={positive_fraction:.4}"
        ),
    )
}

/// Every adjacent pair must rectify with the column-larger camera as `left`, so
/// the ground disparity the stereo matcher sees is positive.
#[test]
fn disparity_sign_is_positive_for_every_pair() {
    let cal = load_calibration("data_4");
    let pairs = adjacent_pairs(&cal);
    assert_eq!(4, pairs.len(), "data_4 must give four adjacent pairs");

    let mut all_ok = true;
    let mut report = String::new();
    for (ia, ib) in pairs {
        let (label, mut disparities) = signed_ground_disparities(&cal, ia, ib);
        let ((median, positive_fraction), line) = summarize(&label, &mut disparities);
        report.push_str(&line);
        report.push('\n');
        if !(median > 0.0 && positive_fraction > 0.95) {
            all_ok = false;
        }
    }
    println!("{report}");
    assert!(
        all_ok,
        "every adjacent data_4 pair must have positive signed disparity\n{report}"
    );

    let cal8 = load_calibration("data_8");
    let mut report8 = String::from("data_8 (informational, polar pairs may degenerate):\n");
    for (ia, ib) in adjacent_pairs(&cal8) {
        let (label, mut disparities) = signed_ground_disparities(&cal8, ia, ib);
        if disparities.is_empty() {
            report8.push_str(&format!("{label}: n=0\n"));
            continue;
        }
        let (_, line) = summarize(&label, &mut disparities);
        report8.push_str(&line);
        report8.push('\n');
    }
    println!("{report8}");
}

/// Test 5: two narrow-FOV cameras facing opposite directions share nothing.
#[test]
fn back_to_back_cameras_have_no_overlap() {
    let a = synthetic_camera("a", Matrix3::identity(), Vector3::new(0.0, 0.0, 0.0), 300.0);
    let back = Matrix3::from_diagonal(&Vector3::new(1.0, -1.0, -1.0));
    let b = synthetic_camera("b", back, Vector3::new(0.5, 0.0, 0.0), 300.0);

    assert!(plan_pair(&a, &b, &RectifyOptions::default()).is_none());
}
