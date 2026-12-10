//! Offline rectification of a fisheye stereo pair into a baseline-centred
//! spherical grid. Pure geometry (nalgebra + this crate), no image IO.

use nalgebra::{Matrix3, Vector3};

use std::f64::consts::{PI, TAU};

use super::DEG_TO_RAD;
use crate::camera::Camera;

use super::rectification::{camera_direction, make_rectification_basis, CameraSide};

/// Plain RGB8 buffer; the render feature is not needed to build one.
pub struct RgbImage {
    pub width: usize,
    pub height: usize,
    pub data: Vec<u8>,
}

impl RgbImage {
    pub fn new(width: usize, height: usize) -> Self {
        Self {
            width,
            height,
            data: vec![0; width * height * 3],
        }
    }

    pub fn get(&self, x: usize, y: usize) -> [u8; 3] {
        let i = (y * self.width + x) * 3;
        [self.data[i], self.data[i + 1], self.data[i + 2]]
    }
}

#[derive(Clone, Copy, Debug)]
pub struct RectifyOptions {
    pub dpsi_deg: f64,
    pub drho_deg: f64,
    pub max_cols: usize,
    pub max_rows: usize,
    pub min_fill: f64,
}

impl Default for RectifyOptions {
    fn default() -> Self {
        Self {
            dpsi_deg: 0.15,
            drho_deg: 0.15,
            max_cols: 1024,
            max_rows: 512,
            min_fill: 0.01,
        }
    }
}

#[derive(Clone, Debug)]
pub struct RectificationPlan {
    pub psi0: f64,
    pub dpsi: f64,
    pub rows: usize,
    pub rho0: f64,
    pub drho: f64,
    pub cols: usize,
    pub baseline: f64,
    pub m1: Matrix3<f64>,
    pub m2: Matrix3<f64>,
    /// Which input camera becomes the stereo `left` image: the side whose grid
    /// column is larger, so the matcher always sees a positive `col_left -
    /// col_right`.
    pub left_side: CameraSide,
}

impl RectificationPlan {
    fn side_matrix(&self, side: CameraSide) -> &Matrix3<f64> {
        match side {
            CameraSide::First => &self.m1,
            CameraSide::Second => &self.m2,
        }
    }

    pub fn left_matrix(&self) -> &Matrix3<f64> {
        self.side_matrix(self.left_side)
    }

    /// Fractional `(row, col)` of a direction given in the rectified frame. The
    /// azimuth delta is unwrapped by 2π so directions past 0 land on the grid
    /// row they were sampled from; a full-circle plan wraps the row into range.
    pub fn grid_position(&self, dir: Vector3<f64>) -> (f64, f64) {
        let psi = dir.z.atan2(dir.y);
        let rho = dir.x.clamp(-1.0, 1.0).acos();

        let mut delta_psi = psi - self.psi0;
        while delta_psi <= -PI {
            delta_psi += TAU;
        }
        while delta_psi > PI {
            delta_psi -= TAU;
        }
        let mut row = delta_psi / self.dpsi;

        if (self.rows - 1) as f64 * self.dpsi >= TAU - 1e-12 {
            let period = (self.rows - 1) as f64;
            while row < 0.0 {
                row += period;
            }
            while row > period {
                row -= period;
            }
        }

        (row, (rho - self.rho0) / self.drho)
    }
}

const COARSE_STEP_DEG: f64 = 2.0;
const GRID_ALIGN: usize = 32;
const MIN_BASELINE: f64 = 1e-9;

fn project_in_bounds(cam: &Camera, dir_cam: Vector3<f64>) -> Option<[f64; 2]> {
    let (uv, inside) = cam.project_point([dir_cam.x, dir_cam.y, dir_cam.z]);
    if inside == 0 {
        return None;
    }
    let max_u = f64::from(cam.width()) - 1.0;
    let max_v = f64::from(cam.height()) - 1.0;
    if !(0.0..=max_u).contains(&uv[0]) || !(0.0..=max_v).contains(&uv[1]) {
        return None;
    }
    Some(uv)
}

fn grid_direction(psi: f64, rho: f64) -> Vector3<f64> {
    let sin_rho = rho.sin();
    Vector3::new(rho.cos(), sin_rho * psi.cos(), sin_rho * psi.sin())
}

/// Unit rectified-frame direction of one `(psi, rho)` sample.
pub fn rectified_grid_direction(psi: f64, rho: f64) -> Vector3<f64> {
    grid_direction(psi, rho)
}

/// Whether a camera-frame direction projects inside the image with the same
/// bilinear headroom the rectification LUT requires.
pub fn direction_visible(camera: &Camera, dir_camera: Vector3<f64>) -> bool {
    project_in_bounds(camera, dir_camera).is_some()
}

/// Returns the arc `(first_valid_index, valid_len)` of a circular boolean
/// sequence, cutting it at the widest run of invalid cells.
fn circular_valid_arc(flags: &[bool]) -> Option<(usize, usize)> {
    let n = flags.len();
    let valid_count = flags.iter().filter(|v| **v).count();
    if valid_count == 0 {
        return None;
    }
    if valid_count == n {
        return Some((0, n));
    }

    let mut best_start = 0;
    let mut best_len = 0;
    let mut run_start = 0;
    let mut run_len = 0;
    for (k, flag) in flags.iter().cycle().take(2 * n).enumerate() {
        if *flag {
            run_len = 0;
        } else {
            if run_len == 0 {
                run_start = k;
            }
            run_len += 1;
            if run_len > best_len {
                best_len = run_len;
                best_start = run_start;
            }
        }
    }

    Some(((best_start + best_len) % n, n - best_len))
}

fn aligned_dim(raw: usize, max: usize) -> usize {
    let max_aligned = (max / GRID_ALIGN) * GRID_ALIGN;
    if max_aligned < GRID_ALIGN {
        return GRID_ALIGN;
    }
    let needed = raw.max(2).div_ceil(GRID_ALIGN) * GRID_ALIGN;
    needed.min(max_aligned).max(GRID_ALIGN)
}

fn median(values: &mut [f64]) -> Option<f64> {
    if values.is_empty() {
        return None;
    }
    values.sort_by(|lhs, rhs| lhs.partial_cmp(rhs).expect("finite disparities"));
    Some(values[values.len() / 2])
}

/// Median of `col_a - col_b` over ground correspondences, sampled coarsely. A
/// non-positive median means camera `b` owns the larger column, so `b` must be
/// the stereo left image for the matcher to see positive disparity.
fn median_col_a_minus_col_b(a: &Camera, b: &Camera, plan: &RectificationPlan) -> Option<f64> {
    let origin_a = a.extrinsics().position();
    let origin_b = b.extrinsics().position();
    let row_step = (plan.rows / 64).max(1);
    let col_step = (plan.cols / 128).max(1);
    let mut samples = Vec::new();
    for row in (0..plan.rows).step_by(row_step) {
        let psi = plan.psi0 + row as f64 * plan.dpsi;
        for col in (0..plan.cols).step_by(col_step) {
            let rho = plan.rho0 + col as f64 * plan.drho;
            let dir = grid_direction(psi, rho);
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
            let dir_b_cam = b.extrinsics().rotate_world_to_camera(dir_b_world);
            if project_in_bounds(b, dir_b_cam).is_none() {
                continue;
            }
            let (_row_b, col_b) = plan.grid_position(plan.m2 * dir_b_cam);
            if !(0.0..(plan.cols as f64)).contains(&col_b) {
                continue;
            }
            samples.push(col as f64 - col_b);
        }
    }
    median(&mut samples)
}

/// Scans the (psi, rho) sphere for the wedge both cameras see and turns it into
/// a 32-aligned grid centred on that wedge.
pub fn plan_pair(a: &Camera, b: &Camera, options: &RectifyOptions) -> Option<RectificationPlan> {
    if !options.dpsi_deg.is_finite()
        || options.dpsi_deg <= 0.0
        || !options.drho_deg.is_finite()
        || options.drho_deg <= 0.0
    {
        return None;
    }

    let basis = make_rectification_basis(a.extrinsics(), b.extrinsics());
    let baseline = basis.baseline();
    if baseline < MIN_BASELINE {
        return None;
    }

    let psi_n = (360.0 / COARSE_STEP_DEG) as usize;
    let rho_n = (180.0 / COARSE_STEP_DEG) as usize + 1;

    let mut psi_any = vec![false; psi_n];
    let mut rho_any = vec![false; rho_n];

    for (index, psi_flag) in psi_any.iter_mut().enumerate() {
        let psi = index as f64 * COARSE_STEP_DEG * DEG_TO_RAD;
        for (rho_index, rho_flag) in rho_any.iter_mut().enumerate() {
            let rho = rho_index as f64 * COARSE_STEP_DEG * DEG_TO_RAD;
            let dir = grid_direction(psi, rho);
            let dir_a = camera_direction(&basis, dir, CameraSide::First);
            let dir_b = camera_direction(&basis, dir, CameraSide::Second);
            if project_in_bounds(a, dir_a).is_some() && project_in_bounds(b, dir_b).is_some() {
                *psi_flag = true;
                *rho_flag = true;
            }
        }
    }

    let (psi_start, psi_valid) = circular_valid_arc(&psi_any)?;
    let rho_first = rho_any.iter().position(|v| *v)?;
    let rho_last = rho_any.iter().rposition(|v| *v)?;

    let psi_min_deg = psi_start as f64 * COARSE_STEP_DEG;
    let psi_max_deg = (psi_start + psi_valid) as f64 * COARSE_STEP_DEG;
    let rho_min_deg = rho_first as f64 * COARSE_STEP_DEG;
    let rho_max_deg = ((rho_last + 1) as f64 * COARSE_STEP_DEG).min(180.0);

    let psi_span_deg = psi_max_deg - psi_min_deg;
    let rho_span_deg = rho_max_deg - rho_min_deg;

    // Rows sweep psi (the epipolar azimuth), columns sweep rho: two rays to one
    // 3D point share psi, so they share a row.
    let rows = aligned_dim(
        (psi_span_deg / options.dpsi_deg).ceil() as usize + 1,
        options.max_rows,
    );
    let cols = aligned_dim(
        (rho_span_deg / options.drho_deg).ceil() as usize + 1,
        options.max_cols,
    );

    let psi_center_deg = 0.5 * (psi_min_deg + psi_max_deg);
    let rho_center_deg = 0.5 * (rho_min_deg + rho_max_deg);
    let dpsi = psi_span_deg * DEG_TO_RAD / (rows - 1) as f64;
    let drho = rho_span_deg * DEG_TO_RAD / (cols - 1) as f64;
    let psi0 = (psi_center_deg * DEG_TO_RAD) - 0.5 * (rows - 1) as f64 * dpsi;
    let rho0 = (rho_center_deg * DEG_TO_RAD) - 0.5 * (cols - 1) as f64 * drho;

    let mut both_valid = 0usize;
    for r in 0..rows {
        let psi = psi0 + r as f64 * dpsi;
        for c in 0..cols {
            let rho = rho0 + c as f64 * drho;
            let dir = grid_direction(psi, rho);
            let dir_a = camera_direction(&basis, dir, CameraSide::First);
            let dir_b = camera_direction(&basis, dir, CameraSide::Second);
            if project_in_bounds(a, dir_a).is_some() && project_in_bounds(b, dir_b).is_some() {
                both_valid += 1;
            }
        }
    }
    let fill = both_valid as f64 / (rows * cols) as f64;
    if fill < options.min_fill {
        return None;
    }

    let mut plan = RectificationPlan {
        psi0,
        dpsi,
        rows,
        rho0,
        drho,
        cols,
        baseline,
        m1: *basis.m1(),
        m2: *basis.m2(),
        left_side: CameraSide::First,
    };
    if median_col_a_minus_col_b(a, b, &plan).is_some_and(|median| median < 0.0) {
        plan.left_side = CameraSide::Second;
    }
    Some(plan)
}

pub struct RectificationLut {
    pub(crate) plan: RectificationPlan,
    left_uv: Vec<[f32; 2]>,
    right_uv: Vec<[f32; 2]>,
    valid: Vec<u8>,
}

impl RectificationLut {
    pub fn build(plan: &RectificationPlan, a: &Camera, b: &Camera) -> Self {
        let basis = make_rectification_basis(a.extrinsics(), b.extrinsics());
        let count = plan.rows * plan.cols;
        let mut left_uv = vec![[0.0f32; 2]; count];
        let mut right_uv = vec![[0.0f32; 2]; count];
        let mut valid = vec![0u8; count];

        for r in 0..plan.rows {
            let psi = plan.psi0 + r as f64 * plan.dpsi;
            for c in 0..plan.cols {
                let index = r * plan.cols + c;
                let rho = plan.rho0 + c as f64 * plan.drho;
                let dir = grid_direction(psi, rho);

                let dir_a = camera_direction(&basis, dir, CameraSide::First);
                if let Some(uv) = project_in_bounds(a, dir_a) {
                    left_uv[index] = [uv[0] as f32, uv[1] as f32];
                    valid[index] |= 1;
                }
                let dir_b = camera_direction(&basis, dir, CameraSide::Second);
                if let Some(uv) = project_in_bounds(b, dir_b) {
                    right_uv[index] = [uv[0] as f32, uv[1] as f32];
                    valid[index] |= 2;
                }
            }
        }

        Self {
            plan: plan.clone(),
            left_uv,
            right_uv,
            valid,
        }
    }

    pub fn width(&self) -> usize {
        self.plan.cols
    }

    pub fn height(&self) -> usize {
        self.plan.rows
    }

    pub fn valid_left(&self, r: usize, c: usize) -> bool {
        self.valid[r * self.plan.cols + c] & 1 != 0
    }

    pub fn valid_right(&self, r: usize, c: usize) -> bool {
        self.valid[r * self.plan.cols + c] & 2 != 0
    }

    pub fn left_uv(&self, r: usize, c: usize) -> Option<[f32; 2]> {
        let index = r * self.plan.cols + c;
        (self.valid[index] & 1 != 0).then_some(self.left_uv[index])
    }

    pub fn right_uv(&self, r: usize, c: usize) -> Option<[f32; 2]> {
        let index = r * self.plan.cols + c;
        (self.valid[index] & 2 != 0).then_some(self.right_uv[index])
    }

    pub fn overlap_count(&self) -> usize {
        self.valid.iter().filter(|v| **v == 3).count()
    }
}

pub struct RectifiedPair {
    pub left: RgbImage,
    pub right: RgbImage,
    pub overlap: Vec<u8>,
}

fn sample_bilinear(img: &RgbImage, uv: [f32; 2]) -> [u8; 3] {
    let u = f64::from(uv[0]);
    let v = f64::from(uv[1]);
    if !u.is_finite() || !v.is_finite() || u < 0.0 || v < 0.0 {
        return [0, 0, 0];
    }
    if img.width < 2 || img.height < 2 {
        return [0, 0, 0];
    }

    let x0 = u.floor();
    let y0 = v.floor();
    // Both neighbours must exist: no edge clamping.
    if x0 + 1.0 > (img.width - 1) as f64 || y0 + 1.0 > (img.height - 1) as f64 {
        return [0, 0, 0];
    }
    let x0 = x0 as usize;
    let y0 = y0 as usize;
    let fx = u - x0 as f64;
    let fy = v - y0 as f64;

    let p00 = img.get(x0, y0);
    let p10 = img.get(x0 + 1, y0);
    let p01 = img.get(x0, y0 + 1);
    let p11 = img.get(x0 + 1, y0 + 1);

    let w00 = (1.0 - fx) * (1.0 - fy);
    let w10 = fx * (1.0 - fy);
    let w01 = (1.0 - fx) * fy;
    let w11 = fx * fy;
    let channel = |a: u8, b: u8, c: u8, d: u8| {
        let value = f64::from(a) * w00
            + f64::from(b) * w10
            + f64::from(c) * w01
            + f64::from(d) * w11;
        value.round().clamp(0.0, 255.0) as u8
    };

    [
        channel(p00[0], p10[0], p01[0], p11[0]),
        channel(p00[1], p10[1], p01[1], p11[1]),
        channel(p00[2], p10[2], p01[2], p11[2]),
    ]
}

pub fn warp(lut: &RectificationLut, a_img: &RgbImage, b_img: &RgbImage) -> RectifiedPair {
    let width = lut.width();
    let height = lut.height();
    let count = width * height;
    let mut left = RgbImage::new(width, height);
    let mut right = RgbImage::new(width, height);
    let mut overlap = vec![0u8; count];
    let left_is_second = matches!(lut.plan.left_side, CameraSide::Second);

    for (index, overlap_slot) in overlap.iter_mut().enumerate() {
        let bits = lut.valid[index];
        let (left_img, left_uv, left_ok, right_img, right_uv, right_ok) = if left_is_second {
            (
                b_img,
                lut.right_uv[index],
                bits & 2 != 0,
                a_img,
                lut.left_uv[index],
                bits & 1 != 0,
            )
        } else {
            (
                a_img,
                lut.left_uv[index],
                bits & 1 != 0,
                b_img,
                lut.right_uv[index],
                bits & 2 != 0,
            )
        };
        if left_ok {
            let rgb = sample_bilinear(left_img, left_uv);
            left.data[index * 3..index * 3 + 3].copy_from_slice(&rgb);
        }
        if right_ok {
            let rgb = sample_bilinear(right_img, right_uv);
            right.data[index * 3..index * 3 + 3].copy_from_slice(&rgb);
        }
        *overlap_slot = u8::from(bits == 3);
    }

    RectifiedPair {
        left,
        right,
        overlap,
    }
}

#[cfg(test)]
mod tests {
//! Analytic self-check: a ground plane's theoretical disparity, run through the
//! depth inversion, must return the ground distance along the A ray.
    use std::io::Write;
    use std::path::PathBuf;

    use super::*;

    fn right_matrix(plan: &RectificationPlan) -> &Matrix3<f64> {
        plan.side_matrix(match plan.left_side {
            CameraSide::First => CameraSide::Second,
            CameraSide::Second => CameraSide::First,
        })
    }

    use crate::camera::{make_camera_model, CameraExtrinsics, CameraModelParams, KbParams};
    use crate::config::Config;
    use crate::depth::depth_from_disparity;

fn data_4() -> Config {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples/data_4/calibration.json");
    Config::load_from_path(path).expect("data_4 config must load")
}

fn camera<'a>(cal: &'a Config, name: &str) -> &'a Camera {
    cal.cameras
        .iter()
        .find(|c| c.name() == name)
        .unwrap_or_else(|| panic!("camera '{name}' missing"))
}

fn front_left_plan() -> crate::depth::RectificationPlan {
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

    let left_is_second = matches!(lut.plan.left_side, CameraSide::Second);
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
    let (a_img, b_img) = if matches!(lut.plan.left_side, CameraSide::Second) {
        (black, gradient)
    } else {
        (gradient, black)
    };

    let out = warp(&lut, &a_img, &b_img);
    let left_is_second = matches!(lut.plan.left_side, CameraSide::Second);
    let mut comparisons = 0usize;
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
                comparisons += 1;
                assert!(
                    value >= previous,
                    "row {r}: gradient dropped from {previous} to {value} at column {c}"
                );
            }
            previous = Some(value);
        }
    }
    // data_4's front/left pair at 640x512 yields this many within-row pairs;
    // guard that the monotonic check actually ran instead of every row keeping a
    // single valid column.
    const MIN_COMPARISONS: usize = 271_380;
    assert!(
        comparisons >= MIN_COMPARISONS,
        "only {comparisons} column pairs compared, expected at least {MIN_COMPARISONS}"
    );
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

fn load_config(name: &str) -> Config {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("examples")
        .join(name)
        .join("calibration.json");
    Config::load_from_path(path).expect("config must load")
}

/// Cameras ordered by azimuth, paired with the next one (cyclic); the same order
/// the demo's `resolve_pairs` uses.
fn adjacent_pairs(cal: &Config) -> Vec<(usize, usize)> {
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
    cal: &Config,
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
    let cal = load_config("data_4");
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

    let cal8 = load_config("data_8");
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
    let right_matrix = right_matrix(&plan);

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
}
