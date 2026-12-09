use super::DEG_TO_RAD;
use crate::camera::CameraExtrinsics;
use crate::Vector3;

use super::rectification::{
    camera_direction, rectified_direction, CameraSide, RectificationBasis, SphericalGrid,
};

#[derive(Clone, Copy, Debug)]
pub struct GroundDepthOptions {
    pub ground_z: f64,
    pub min_depth: f64,
    pub max_depth: f64,
}

impl Default for GroundDepthOptions {
    fn default() -> Self {
        Self {
            ground_z: 0.0,
            min_depth: 0.5,
            max_depth: 100.0,
        }
    }
}

/// Dense row-major maps over the spherical grid; invalid cells stay zero.
pub struct GroundDepthMap {
    depth: Vec<f32>,
    disparity: Vec<f32>,
    valid: Vec<u8>,
    width: usize,
    height: usize,
}

impl GroundDepthMap {
    pub fn width(&self) -> usize {
        self.width
    }

    pub fn height(&self) -> usize {
        self.height
    }

    pub fn depth(&self, row: usize, col: usize) -> f32 {
        self.depth[row * self.width + col]
    }

    pub fn disparity(&self, row: usize, col: usize) -> f32 {
        self.disparity[row * self.width + col]
    }

    pub fn valid(&self, row: usize, col: usize) -> bool {
        self.valid[row * self.width + col] != 0
    }
}

struct GroundSample {
    depth: f32,
    disparity: f32,
}

struct GroundSampler<'a> {
    basis: &'a RectificationBasis,
    a: &'a CameraExtrinsics,
    b: &'a CameraExtrinsics,
    grid: &'a SphericalGrid,
    options: &'a GroundDepthOptions,
    psi_min: f64,
    psi_max: f64,
}

impl GroundSampler<'_> {
    fn sample(&self, row: usize, col: usize) -> Option<GroundSample> {
        let dir_r = self.grid.direction_c(row, col);
        let dir_a = camera_direction(self.basis, dir_r, CameraSide::First);
        let dir_world = self.a.rotate_camera_to_world(dir_a);

        let denom = dir_world[2];
        if denom.abs() < 1e-12 {
            return None;
        }
        let lambda = (self.options.ground_z - self.a.position()[2]) / denom;
        if !lambda.is_finite()
            || lambda < self.options.min_depth
            || lambda > self.options.max_depth
        {
            return None;
        }
        let point = self.a.position() + lambda * dir_world;

        let dir_b_world = (point - self.b.position()).normalize();
        let dir_rb = rectified_direction(self.basis, dir_b_world, self.b, CameraSide::Second);

        let psi_b = dir_rb[1].hypot(dir_rb[2]).atan2(dir_rb[0]);
        if psi_b < self.psi_min || psi_b > self.psi_max {
            return None;
        }
        let col_b = (psi_b - self.psi_min) / (self.psi_max - self.psi_min)
            * (self.grid.width - 1) as f64;

        Some(GroundSample {
            depth: lambda as f32,
            disparity: (col_b - col as f64) as f32,
        })
    }
}

pub fn compute_ground_depth_map(
    basis: &RectificationBasis,
    a: &CameraExtrinsics,
    b: &CameraExtrinsics,
    grid: &SphericalGrid,
    options: GroundDepthOptions,
) -> GroundDepthMap {
    let cells = grid.width * grid.height;
    let mut map = GroundDepthMap {
        depth: vec![0.0; cells],
        disparity: vec![0.0; cells],
        valid: vec![0; cells],
        width: grid.width,
        height: grid.height,
    };

    let psi_min = grid.psi_min_deg * DEG_TO_RAD;
    let psi_max = grid.psi_max_deg * DEG_TO_RAD;
    if grid.width < 2 || grid.height < 1 || psi_max <= psi_min {
        return map;
    }

    let sampler = GroundSampler {
        basis,
        a,
        b,
        grid,
        options: &options,
        psi_min,
        psi_max,
    };
    for row in 0..grid.height {
        for col in 0..grid.width {
            let Some(sample) = sampler.sample(row, col) else {
                continue;
            };
            let index = row * grid.width + col;
            map.depth[index] = sample.depth;
            map.disparity[index] = sample.disparity;
            map.valid[index] = 1;
        }
    }
    map
}

pub fn triangulate_depth(
    dir_a_world: Vector3<f64>,
    origin_a: Vector3<f64>,
    dir_b_world: Vector3<f64>,
    origin_b: Vector3<f64>,
) -> f64 {
    let aa = dir_a_world.dot(&dir_a_world);
    let bb = dir_b_world.dot(&dir_b_world);
    let ab = dir_a_world.dot(&dir_b_world);
    let det = aa * bb - ab * ab;
    if det.abs() < 1e-12 {
        return 0.0;
    }
    let c = origin_b - origin_a;
    let r0 = dir_a_world.dot(&c);
    let r1 = -dir_b_world.dot(&c);
    (bb * r0 + ab * r1) / det
}

#[cfg(test)]
mod tests {
    use super::*;

    use nalgebra::{Matrix3, Vector3};

    use crate::depth::rectification::{make_rectification_basis, SphericalGrid};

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

fn make_look_down_pair() -> (CameraExtrinsics, CameraExtrinsics) {
    let look_down = |position: Vector3<f64>| {
        let forward = vec3(0.0, 0.0, -1.0);
        let right = vec3(1.0, 0.0, 0.0);
        let up = forward.cross(&right);
        CameraExtrinsics::new(
            Matrix3::from_rows(&[
                right.transpose(),
                up.transpose(),
                forward.transpose(),
            ]),
            position,
        )
    };
    (
        look_down(vec3(0.0, 0.0, 1.0)),
        look_down(vec3(1.0, 0.0, 1.0)),
    )
}

fn make_grid(width: usize, height: usize) -> SphericalGrid {
    SphericalGrid {
        width,
        height,
        psi_min_deg: 0.0,
        psi_max_deg: 180.0,
        mirror_rows: false,
    }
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
fn ground_depth_known_case() {
    let (a, b) = make_look_down_pair();
    let basis = make_rectification_basis(&a, &b);
    let grid = make_grid(33, 33);

    let map = compute_ground_depth_map(&basis, &a, &b, &grid, GroundDepthOptions::default());
    assert!(map.valid(16, 16));
    assert!((map.depth(16, 16) - 1.0).abs() < 1e-9);
}

#[test]
fn disparity_monotonic_with_depth() {
    let (a, b) = make_stereo_pair(1.5);
    let basis = make_rectification_basis(&a, &b);
    let grid = make_grid(33, 33);

    let map = compute_ground_depth_map(&basis, &a, &b, &grid, GroundDepthOptions::default());
    let col = 16;
    let mut samples: Vec<(f32, f32)> = (0..grid.height)
        .filter(|row| map.valid(*row, col))
        .map(|row| (map.depth(row, col), map.disparity(row, col)))
        .collect();
    assert!(samples.len() >= 5);
    samples.sort_by(|x, y| x.0.partial_cmp(&y.0).expect("finite samples"));
    for pair in samples.windows(2) {
        assert!(pair[1].1 < pair[0].1 + 1e-6);
    }
}

#[test]
fn triangulate_depth_round_trip() {
    let origin_a = vec3(0.0, 0.0, 1.5);
    let origin_b = vec3(1.1, 0.0, 1.5);
    let mut rng = Rng(7);

    for _ in 0..20 {
        let p = vec3(
            rng.uniform(-5.0, 5.0),
            rng.uniform(-5.0, 5.0),
            rng.uniform(0.5, 5.0),
        );
        let dir_a = (p - origin_a).normalize();
        let dir_b = (p - origin_b).normalize();

        let lambda = triangulate_depth(dir_a, origin_a, dir_b, origin_b);
        let reconstructed = origin_a + lambda * dir_a;
        assert!((p.x - reconstructed.x).abs() < 1e-9);
        assert!((p.y - reconstructed.y).abs() < 1e-9);
        assert!((p.z - reconstructed.z).abs() < 1e-9);
    }
}

#[test]
fn invalid_outside_range() {
    let (a, b) = make_look_down_pair();
    let basis = make_rectification_basis(&a, &b);
    let grid = make_grid(33, 33);

    let map = compute_ground_depth_map(&basis, &a, &b, &grid, GroundDepthOptions::default());
    assert!(!map.valid(32, 16));
    assert_eq!(0.0f32, map.depth(32, 16));
}

#[test]
fn map_shapes() {
    let (a, b) = make_look_down_pair();
    let basis = make_rectification_basis(&a, &b);
    let grid = make_grid(64, 32);

    let map = compute_ground_depth_map(&basis, &a, &b, &grid, GroundDepthOptions::default());
    assert_eq!(64, map.width());
    assert_eq!(32, map.height());
    assert!(!map.valid(31, 63));
    assert_eq!(0.0f32, map.depth(31, 63));
    assert_eq!(0.0f32, map.disparity(31, 63));
}

#[test]
fn disparity_analytic_value() {
    let (a, b) = make_look_down_pair();
    let basis = make_rectification_basis(&a, &b);
    let grid = make_grid(33, 33);

    let map = compute_ground_depth_map(&basis, &a, &b, &grid, GroundDepthOptions::default());
    const ROWS: [(usize, f32); 15] = [
        (9, 1.962523),
        (10, 3.722848),
        (11, 5.165377),
        (12, 6.269225),
        (13, 7.065332),
        (14, 7.597193),
        (15, 7.901194),
        (16, 8.000000),
        (17, 7.901194),
        (18, 7.597193),
        (19, 7.065332),
        (20, 6.269225),
        (21, 5.165377),
        (22, 3.722848),
        (23, 1.962523),
    ];
    for (row, expected) in ROWS {
        assert!(map.valid(row, 16), "row {row}");
        let actual = map.disparity(row, 16);
        assert!(
            (expected - actual).abs() < 1e-3,
            "row {row}: expected {expected}, got {actual}"
        );
    }
}

#[test]
fn depth_range_bounds_invalid() {
    let (a, b) = make_look_down_pair();
    let basis = make_rectification_basis(&a, &b);
    let grid = make_grid(33, 33);
    let opts = GroundDepthOptions {
        min_depth: 2.0,
        max_depth: 3.0,
        ..GroundDepthOptions::default()
    };

    let map = compute_ground_depth_map(&basis, &a, &b, &grid, opts);
    let col = 16;

    assert!(map.valid(10, col));
    assert!((map.depth(10, col) - 2.6131).abs() < 1e-3);
    assert!(map.valid(22, col));
    assert!((map.depth(22, col) - 2.6131).abs() < 1e-3);

    assert!(!map.valid(16, col));
    assert_eq!(0.0f32, map.depth(16, col));

    assert!(!map.valid(9, col));
    assert_eq!(0.0f32, map.depth(9, col));
    assert!(!map.valid(23, col));
    assert_eq!(0.0f32, map.depth(23, col));
}
}
