use nalgebra::{Matrix3, Vector3};

use super::DEG_TO_RAD;
use crate::camera::CameraExtrinsics;

/// Rotation from the two camera frames into the rectified frame, where the
/// baseline is the x axis. Fields are fixed at construction: `m1` and `m2` stay
/// right-handed and orthonormal because they are built from a normalised basis.
#[derive(Clone, Copy, Debug)]
pub struct RectificationBasis {
    e1: Vector3<f64>,
    e2: Vector3<f64>,
    e3: Vector3<f64>,
    m1: Matrix3<f64>,
    m2: Matrix3<f64>,
    baseline: f64,
}

impl RectificationBasis {
    pub fn e1(&self) -> Vector3<f64> {
        self.e1
    }

    pub fn e2(&self) -> Vector3<f64> {
        self.e2
    }

    pub fn e3(&self) -> Vector3<f64> {
        self.e3
    }

    pub fn m1(&self) -> &Matrix3<f64> {
        &self.m1
    }

    pub fn m2(&self) -> &Matrix3<f64> {
        &self.m2
    }

    pub fn baseline(&self) -> f64 {
        self.baseline
    }
}

fn normalize_or(v: Vector3<f64>, fallback: Vector3<f64>) -> Vector3<f64> {
    let norm = v.norm();
    if norm > 0.0 {
        v / norm
    } else {
        fallback
    }
}

pub fn make_rectification_basis(
    a: &CameraExtrinsics,
    b: &CameraExtrinsics,
) -> RectificationBasis {
    let rotation = b.relative_rotation_from(a);
    let t_ab = b.to_camera(a.position());
    let t_ba_a = -(rotation.transpose() * t_ab);

    let baseline = t_ba_a.norm();
    let e1 = normalize_or(t_ba_a, Vector3::new(1.0, 0.0, 0.0));

    let z_b = rotation.transpose() * Vector3::new(0.0, 0.0, 1.0);
    let z_m = normalize_or(
        Vector3::new(0.0, 0.0, 1.0) + z_b,
        Vector3::new(0.0, 0.0, 1.0),
    );
    let e2_raw = z_m - z_m.dot(&e1) * e1;
    let e2 = if e2_raw.norm() < 1e-9 {
        let mut reference = Vector3::new(0.0, 0.0, 1.0);
        if e1.dot(&reference).abs() > 0.9 {
            reference = Vector3::new(1.0, 0.0, 0.0);
        }
        normalize_or(
            reference - reference.dot(&e1) * e1,
            Vector3::new(0.0, 1.0, 0.0),
        )
    } else {
        e2_raw / e2_raw.norm()
    };
    let e3 = e1.cross(&e2);

    let m1 = Matrix3::from_row_slice(&[
        e1.x, e1.y, e1.z, //
        e2.x, e2.y, e2.z, //
        e3.x, e3.y, e3.z,
    ]);
    let m2 = m1 * rotation.transpose();

    RectificationBasis {
        e1,
        e2,
        e3,
        m1,
        m2,
        baseline,
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SphericalGrid {
    pub width: usize,
    pub height: usize,
    pub psi_min_deg: f64,
    pub psi_max_deg: f64,
    pub mirror_rows: bool,
}

impl Default for SphericalGrid {
    fn default() -> Self {
        Self {
            width: 1440,
            height: 720,
            psi_min_deg: 0.0,
            psi_max_deg: 180.0,
            mirror_rows: false,
        }
    }
}

impl SphericalGrid {
    pub fn psi_deg(&self, col: usize) -> f64 {
        let t = if self.width > 1 {
            col as f64 / (self.width - 1) as f64
        } else {
            0.0
        };
        self.psi_min_deg + t * (self.psi_max_deg - self.psi_min_deg)
    }

    pub fn phi_deg(&self, row: usize) -> f64 {
        let step = if self.height > 1 {
            360.0 / (self.height - 1) as f64
        } else {
            0.0
        };
        let phi = -180.0 + row as f64 * step;
        if self.mirror_rows {
            -phi
        } else {
            phi
        }
    }

    pub fn direction_c(&self, row: usize, col: usize) -> Vector3<f64> {
        let psi = self.psi_deg(col) * DEG_TO_RAD;
        let phi = self.phi_deg(row) * DEG_TO_RAD;
        Vector3::new(
            psi.cos(),
            psi.sin() * phi.cos(),
            psi.sin() * phi.sin(),
        )
    }
}

pub fn sky_up_needs_mirror(
    basis: &RectificationBasis,
    a: &CameraExtrinsics,
    height: usize,
) -> bool {
    let sky = Vector3::new(0.0, 0.0, 1.0);
    let phi = phi_deg(rectified_direction(basis, sky, a, CameraSide::First));
    let half = if height > 0 { 0.5 * height as f64 } else { 360.0 };
    let row = if height > 1 {
        (phi + 180.0) * (height - 1) as f64 / 360.0
    } else {
        0.0
    };
    row >= half
}

/// Names the camera of the rectified stereo pair a direction belongs to, so a
/// swapped side cannot be written as a bare boolean.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CameraSide {
    First,
    Second,
}

impl CameraSide {
    fn matrix(self, basis: &RectificationBasis) -> &Matrix3<f64> {
        match self {
            CameraSide::First => &basis.m1,
            CameraSide::Second => &basis.m2,
        }
    }
}

pub fn camera_direction(
    basis: &RectificationBasis,
    dir_c: Vector3<f64>,
    side: CameraSide,
) -> Vector3<f64> {
    side.matrix(basis).transpose() * dir_c
}

pub fn rectified_direction(
    basis: &RectificationBasis,
    dir_world: Vector3<f64>,
    extrinsics: &CameraExtrinsics,
    side: CameraSide,
) -> Vector3<f64> {
    let dir_cam = extrinsics.rotate_world_to_camera(dir_world);
    side.matrix(basis) * dir_cam
}

pub fn phi_deg(dir_c: Vector3<f64>) -> f64 {
    let mut phi = dir_c[2].atan2(dir_c[1]) * (180.0 / std::f64::consts::PI);
    if phi <= -180.0 {
        phi += 360.0;
    }
    phi
}

#[cfg(test)]
mod tests {
    use super::*;

fn vec3(x: f64, y: f64, z: f64) -> Vector3<f64> {
    Vector3::new(x, y, z)
}

fn make_look_at_rotation(position: Vector3<f64>, target: Vector3<f64>) -> Matrix3<f64> {
    let forward = (target - position).normalize();
    let world_up = vec3(0.0, 0.0, 1.0);
    let mut right = world_up.cross(&forward);
    if right.norm() < 1e-9 {
        right = vec3(1.0, 0.0, 0.0);
    }
    right = right.normalize();
    let up = forward.cross(&right);
    Matrix3::from_row_slice(&[
        right.x, up.x, forward.x, //
        right.y, up.y, forward.y, //
        right.z, up.z, forward.z,
    ])
}

fn make_stereo_pair(elevation: f64) -> (CameraExtrinsics, CameraExtrinsics) {
    let (s_pitch, c_pitch) = 35.0f64.to_radians().sin_cos();
    let (s_yaw, c_yaw) = 15.0f64.to_radians().sin_cos();

    let ta = vec3(0.0, 0.0, elevation);
    let fa = vec3(c_pitch, 0.0, -s_pitch);
    let a = CameraExtrinsics::new(make_look_at_rotation(ta, ta + fa), ta);

    let tb = vec3(1.1, 0.0, elevation);
    let fb = vec3(c_pitch * c_yaw, c_pitch * s_yaw, -s_pitch);
    let b = CameraExtrinsics::new(make_look_at_rotation(tb, tb + fb), tb);
    (a, b)
}

fn make_look_up_pair() -> (CameraExtrinsics, CameraExtrinsics) {
    let look_up = |position: Vector3<f64>| {
        let forward = vec3(0.0, 0.0, 1.0);
        let right = vec3(1.0, 0.0, 0.0);
        let up = forward.cross(&right);
        CameraExtrinsics::new(
            Matrix3::from_rows(&[right.transpose(), up.transpose(), forward.transpose()]),
            position,
        )
    };
    (
        look_up(vec3(0.0, 0.0, 1.0)),
        look_up(vec3(1.0, 0.0, 1.0)),
    )
}

fn wrap_phi(phi: f64) -> f64 {
    if phi <= -180.0 {
        phi + 360.0
    } else {
        phi
    }
}

fn angular_distance(p: f64, q: f64) -> f64 {
    let d = (wrap_phi(p) - wrap_phi(q)).abs();
    d.min(360.0 - d)
}

/// Deterministic SplitMix64; only the distribution matters here.
struct Rng(u64);

impl Rng {
    fn uniform(&mut self, low: f64, high: f64) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        let unit = (z >> 11) as f64 / (1u64 << 53) as f64;
        low + (high - low) * unit
    }
}

#[test]
fn det_is_right_handed() {
    let (a, b) = make_stereo_pair(0.0);
    let basis = make_rectification_basis(&a, &b);
    assert!((basis.m1().determinant() - 1.0).abs() < 1e-9);
    assert!((basis.m2().determinant() - 1.0).abs() < 1e-9);
}

#[test]
fn basis_is_orthonormal() {
    let (a, b) = make_stereo_pair(0.0);
    let basis = make_rectification_basis(&a, &b);
    let eye = Matrix3::<f64>::identity();
    let id1 = basis.m1() * basis.m1().transpose();
    let id2 = basis.m2() * basis.m2().transpose();
    for i in 0..3usize {
        for j in 0..3usize {
            assert!((eye[(i, j)] - id1[(i, j)]).abs() < 1e-9);
            assert!((eye[(i, j)] - id2[(i, j)]).abs() < 1e-9);
        }
    }
}

#[test]
fn baseline_points_from_a_to_b() {
    let (a, b) = make_stereo_pair(0.0);
    let basis = make_rectification_basis(&a, &b);
    let v = a
        .rotate_world_to_camera(b.position() - a.position())
        .normalize();
    assert!(basis.e1().dot(&v) > 0.999);
}

#[test]
fn row_alignment_holds_for_random_points() {
    let (a, b) = make_stereo_pair(0.0);
    let basis = make_rectification_basis(&a, &b);
    let mut rng = Rng(12345);

    for _ in 0..50 {
        let mut d_a = vec3(
            rng.uniform(-0.9, 0.9),
            rng.uniform(-0.9, 0.9),
            rng.uniform(0.1, 1.0),
        );
        d_a.normalize_mut();
        let p = a.position() + rng.uniform(1.0, 30.0) * a.rotate_camera_to_world(d_a);

        let d_a_w = (p - a.position()).normalize();
        let d_b_w = (p - b.position()).normalize();
        let phi_a = phi_deg(rectified_direction(&basis, d_a_w, &a, CameraSide::First));
        let phi_b = phi_deg(rectified_direction(&basis, d_b_w, &b, CameraSide::Second));
        assert!(angular_distance(phi_a, phi_b) < 1e-9);
    }
}

#[test]
fn grid_direction_is_unit() {
    let grid = SphericalGrid::default();
    assert!((grid.psi_deg(0) - 0.0).abs() < 1e-12);
    assert!((grid.psi_deg(grid.width - 1) - 180.0).abs() < 1e-12);
    assert!((grid.phi_deg(0) + 180.0).abs() < 1e-12);
    assert!((grid.phi_deg(grid.height - 1) - 180.0).abs() < 1e-12);

    for row in [0, grid.height / 2, grid.height - 1] {
        for col in [0, grid.width / 2, grid.width - 1] {
            assert!((grid.direction_c(row, col).norm() - 1.0).abs() < 1e-12);
        }
    }
}

#[test]
fn mirror_keeps_basis_right_handed() {
    let (a, b) = make_stereo_pair(0.0);
    let basis = make_rectification_basis(&a, &b);
    assert!((basis.m1().determinant() - 1.0).abs() < 1e-9);

    let grid = SphericalGrid::default();
    let mirrored = SphericalGrid {
        mirror_rows: true,
        ..grid
    };
    assert!((mirrored.phi_deg(0) - 180.0).abs() < 1e-12);
    for row in 0..grid.height {
        assert!((-grid.phi_deg(row) - mirrored.phi_deg(row)).abs() < 1e-9);
    }
    for row in [0, grid.height / 2, grid.height - 1] {
        for col in [0, grid.width / 2, grid.width - 1] {
            assert!((mirrored.direction_c(row, col).norm() - 1.0).abs() < 1e-12);
        }
    }
}

#[test]
fn sky_up_needs_mirror_detects_flipped_row_order() {
    let (a, b) = make_stereo_pair(0.0);
    let basis = make_rectification_basis(&a, &b);
    const HEIGHT: usize = 720;
    const STEP: f64 = 360.0 / (HEIGHT - 1) as f64;

    // Pinned: this fixture puts the sky in the half that needs mirroring.
    assert!(sky_up_needs_mirror(&basis, &a, HEIGHT));

    let sky = vec3(0.0, 0.0, 1.0);
    let phi_sky = phi_deg(rectified_direction(&basis, sky, &a, CameraSide::First));
    let row_unmirrored = (phi_sky + 180.0) / STEP;
    assert!((row_unmirrored - 698.0870430056614).abs() < 1e-6);
    assert!(row_unmirrored >= HEIGHT as f64 * 0.5);

    let row_mirrored = (-phi_sky + 180.0) / STEP;
    assert!((row_mirrored - 20.912956994338685).abs() < 1e-6);
    assert!(row_mirrored >= 0.0);
    assert!(row_mirrored < HEIGHT as f64 * 0.5);
}

/// The unmirrored half: an upward-looking pair maps the sky to row 359.5, just
/// below the half-row boundary, so `sky_up_needs_mirror` must say no.
#[test]
fn sky_up_needs_mirror_is_false_for_an_upward_camera() {
    let (a, b) = make_look_up_pair();
    let basis = make_rectification_basis(&a, &b);
    const HEIGHT: usize = 720;
    const STEP: f64 = 360.0 / (HEIGHT - 1) as f64;

    assert!(!sky_up_needs_mirror(&basis, &a, HEIGHT));

    let sky = vec3(0.0, 0.0, 1.0);
    let phi_sky = phi_deg(rectified_direction(&basis, sky, &a, CameraSide::First));
    let row_unmirrored = (phi_sky + 180.0) / STEP;
    assert!((row_unmirrored - 359.5).abs() < 1e-6);
    assert!(row_unmirrored >= 0.0);
    assert!(row_unmirrored < HEIGHT as f64 * 0.5);
}
}
