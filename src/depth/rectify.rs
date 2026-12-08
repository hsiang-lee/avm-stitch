//! Offline rectification of a fisheye stereo pair into a baseline-centred
//! spherical grid. Pure geometry (nalgebra + this crate), no image IO.

use nalgebra::{Matrix3, Vector3};

use std::f64::consts::{PI, TAU};

use crate::angle_utils::DEG_TO_RAD;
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

    pub fn right_matrix(&self) -> &Matrix3<f64> {
        self.side_matrix(match self.left_side {
            CameraSide::First => CameraSide::Second,
            CameraSide::Second => CameraSide::First,
        })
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
    plan: RectificationPlan,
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

    pub fn plan(&self) -> &RectificationPlan {
        &self.plan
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
