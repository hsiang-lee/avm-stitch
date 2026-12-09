//! Sector-based blend weights around the car centre, not distance-based.

use crate::camera::Camera;

const PI: f64 = std::f64::consts::PI;
const RAD_TO_DEG: f64 = 180.0 / PI;

/// Normalize an angle in degrees to `[0, 360)`.
fn normalize_angle_deg(deg: f64) -> f64 {
    let mut deg = deg % 360.0;
    if deg < 0.0 {
        deg += 360.0;
    }
    deg
}

fn shortest_arc_deg(angle_a_deg: f64, angle_b_deg: f64) -> f64 {
    let distance_deg = normalize_angle_deg(angle_a_deg - angle_b_deg).abs();
    if distance_deg > 180.0 {
        360.0 - distance_deg
    } else {
        distance_deg
    }
}

fn sector_boundary_deg(azimuth_a_deg: f64, azimuth_b_deg: f64) -> f64 {
    let mut b = azimuth_b_deg;
    if b < azimuth_a_deg {
        b += 360.0;
    }
    normalize_angle_deg((azimuth_a_deg + b) / 2.0)
}

#[derive(Clone, Debug, PartialEq)]
pub struct BlendWeightsCalculator {
    cameras_by_azimuth: Vec<(f64, usize)>,
    pole: [f64; 2],
    num_cameras: usize,
}

impl BlendWeightsCalculator {
    /// Cameras are ordered by azimuth around `pole`.
    pub fn new(cameras: &[Camera], pole: [f64; 2]) -> Self {
        let mut cameras_by_azimuth: Vec<(f64, usize)> = cameras
            .iter()
            .enumerate()
            .map(|(i, cam)| (cam.extrinsics().azimuth_deg(), i))
            .collect();
        cameras_by_azimuth.sort_by(|a, b| {
            a.0.partial_cmp(&b.0)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| a.1.cmp(&b.1))
        });
        Self {
            cameras_by_azimuth,
            pole,
            num_cameras: cameras.len(),
        }
    }

    #[cfg(test)]
    pub(crate) fn with_default_pole(cameras: &[Camera]) -> Self {
        Self::new(cameras, [0.0, 0.0])
    }

    /// Per-original-index blend weights for a world position.
    pub fn weights_for(&self, world_position: [f64; 3]) -> Vec<f64> {
        if self.num_cameras == 0 {
            return Vec::new();
        }
        let mut weights = vec![0.0; self.num_cameras];

        let azimuth_deg = normalize_angle_deg(
            (world_position[1] - self.pole[1]).atan2(world_position[0] - self.pole[0]) * RAD_TO_DEG,
        );
        if self.num_cameras == 1 {
            weights[self.cameras_by_azimuth[0].1] = 1.0;
            return weights;
        }

        let blend_half_deg = Self::compute_blend_half_angle(self.num_cameras as i32);
        let nearest_index = self.nearest_camera_index(azimuth_deg);

        if self.try_blend(
            (nearest_index + self.num_cameras - 1) % self.num_cameras,
            azimuth_deg,
            blend_half_deg,
            nearest_index,
            &mut weights,
        ) {
            return weights;
        }
        if self.try_blend(
            nearest_index,
            azimuth_deg,
            blend_half_deg,
            nearest_index,
            &mut weights,
        ) {
            return weights;
        }

        weights[self.cameras_by_azimuth[nearest_index].1] = 1.0;
        weights
    }

    /// Edge-factor weighted normalization; entries are written for cameras that
    /// contributed, others stay untouched.
    pub fn normalize_weights(&self, blend_weights: &[f64], edge_factors: &[f64], out: &mut [f32]) {
        assert_eq!(blend_weights.len(), self.num_cameras);
        assert_eq!(edge_factors.len(), self.num_cameras);
        assert_eq!(out.len(), self.num_cameras);

        let mut visible_contrib_sum = 0.0;
        let mut edge_only_sum = 0.0;
        for index in 0..self.num_cameras {
            if edge_factors[index] > 0.0 {
                if blend_weights[index] > 1e-9 {
                    visible_contrib_sum += blend_weights[index] * edge_factors[index];
                }
                edge_only_sum += edge_factors[index];
            }
        }

        if visible_contrib_sum > 1e-9 {
            for index in 0..self.num_cameras {
                if edge_factors[index] > 0.0 && blend_weights[index] > 1e-9 {
                    out[index] = (blend_weights[index] * edge_factors[index]
                        / visible_contrib_sum) as f32;
                }
            }
        } else if edge_only_sum > 1e-9 {
            for index in 0..self.num_cameras {
                if edge_factors[index] > 0.0 {
                    out[index] = (edge_factors[index] / edge_only_sum) as f32;
                }
            }
        }
    }

    /// Half width of the blending band in degrees (`52 / N`).
    pub fn compute_blend_half_angle(num_cameras: i32) -> f64 {
        if num_cameras <= 0 {
            return 0.0;
        }
        52.0 / f64::from(num_cameras)
    }

    fn nearest_camera_index(&self, theta_deg: f64) -> usize {
        let mut nearest_index = 0;
        let mut best_dist = 360.0;
        for (camera_index, (azimuth, _)) in self.cameras_by_azimuth.iter().enumerate() {
            let distance_deg = shortest_arc_deg(theta_deg, *azimuth);
            if distance_deg < best_dist {
                best_dist = distance_deg;
                nearest_index = camera_index;
            }
        }
        nearest_index
    }

    fn try_blend(
        &self,
        sector_start_index: usize,
        theta_deg: f64,
        blend_half_deg: f64,
        nearest_index: usize,
        weights: &mut [f64],
    ) -> bool {
        let next_index = (sector_start_index + 1) % self.num_cameras;
        let boundary = sector_boundary_deg(
            self.cameras_by_azimuth[sector_start_index].0,
            self.cameras_by_azimuth[next_index].0,
        );
        let dist = shortest_arc_deg(theta_deg, boundary);
        if dist > blend_half_deg {
            return false;
        }
        let blend_ratio = 0.5 + dist / (2.0 * blend_half_deg);
        let weight_near = 0.5 * (1.0 - (blend_ratio * PI).cos());
        let weight_far = 1.0 - weight_near;
        if nearest_index == sector_start_index {
            weights[self.cameras_by_azimuth[sector_start_index].1] = weight_near;
            weights[self.cameras_by_azimuth[next_index].1] = weight_far;
        } else {
            weights[self.cameras_by_azimuth[next_index].1] = weight_near;
            weights[self.cameras_by_azimuth[sector_start_index].1] = weight_far;
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normalize_keeps_in_range_values_unchanged() {
        assert_eq!(0.0, normalize_angle_deg(0.0));
        assert_eq!(180.0, normalize_angle_deg(180.0));
        assert_eq!(357.0, normalize_angle_deg(357.0));
    }

    #[test]
    fn normalize_wraps_exact_multiple_of_360_to_zero() {
        assert_eq!(0.0, normalize_angle_deg(360.0));
        assert_eq!(0.0, normalize_angle_deg(720.0));
    }

    #[test]
    fn normalize_adds_360_to_negative_angles() {
        assert_eq!(315.0, normalize_angle_deg(-45.0));
        assert_eq!(180.0, normalize_angle_deg(-180.0));
    }

    #[test]
    fn normalize_maps_negative_multiple_of_360_to_zero() {
        assert_eq!(0.0, normalize_angle_deg(-360.0));
        assert_eq!(0.0, normalize_angle_deg(-720.0));
    }

    #[test]
    fn normalize_wraps_multiple_turns_into_range() {
        assert_eq!(30.0, normalize_angle_deg(750.0));
        assert_eq!(305.0, normalize_angle_deg(-415.0));
        assert_eq!(0.0, normalize_angle_deg(1080.0));
    }

    #[test]
    fn normalize_preserves_non_integer_degrees() {
        assert_eq!(123.456, normalize_angle_deg(123.456));
        assert_eq!(10.5, normalize_angle_deg(370.5));
    }

    use crate::bowl::BlendWeightsCalculator;
    use crate::test_support::{make_default_kb_cameras, wrap_kb_side_cameras};

    fn calculator_default() -> BlendWeightsCalculator {
        BlendWeightsCalculator::with_default_pole(&make_default_kb_cameras())
    }

    #[test]
    fn default_pole_matches_explicit_zero_pole() {
        let cams = make_default_kb_cameras();
        let calc_default = BlendWeightsCalculator::with_default_pole(&cams);
        let calc_explicit = BlendWeightsCalculator::new(&cams, [0.0, 0.0]);
        let a = calc_default.weights_for([5.0, 0.0, 0.0]);
        let b = calc_explicit.weights_for([5.0, 0.0, 0.0]);
        assert_eq!(a.len(), b.len());
        for i in 0..a.len() {
            assert!((a[i] - b[i]).abs() < 1e-9, "index {i}");
        }
    }

    #[test]
    fn non_default_pole_shifts_the_origin() {
        let cams = make_default_kb_cameras();
        let calc = BlendWeightsCalculator::new(&cams, [2.0, 0.0]);
        let weights = calc.weights_for([2.0, 1.0, 0.0]);
        assert_eq!(4, weights.len());
        assert!(weights[2] > 0.9);
        assert!(weights[0] < 0.1);
    }

    #[test]
    fn four_standard_cameras_select_the_front_camera() {
        let calc = calculator_default();
        let weights = calc.weights_for([5.0, 0.0, 0.0]);
        assert_eq!(4, weights.len());
        assert!(weights[0] > 0.9);
        assert!(weights[1] < 0.1);
    }

    #[test]
    fn four_standard_cameras_select_the_rear_camera() {
        let calc = calculator_default();
        let weights = calc.weights_for([-5.0, 0.0, 0.0]);
        assert!(weights[1] > 0.9);
        assert!(weights[0] < 0.1);
    }

    #[test]
    fn four_camera_blend_half_angle_is_13_degrees() {
        assert!((13.0 - BlendWeightsCalculator::compute_blend_half_angle(4)).abs() < 1e-9);
    }

    #[test]
    fn four_camera_diagonal_blends_two_cameras_to_one() {
        let calc = calculator_default();
        let weights = calc.weights_for([5.0, 5.0, 0.0]);
        let positive = weights.iter().filter(|w| **w > 0.0).count();
        let sum: f64 = weights.iter().sum();
        assert_eq!(2, positive);
        assert!((1.0 - sum).abs() < 1e-6);
    }

    #[test]
    fn four_camera_cosine_smoothstep_is_half_half_on_the_boundary() {
        let calc = calculator_default();
        let weights = calc.weights_for([5.0, 5.0, 0.0]);
        assert!((0.5 - weights[0]).abs() < 1e-6);
        assert!((0.5 - weights[2]).abs() < 1e-6);
        assert!((0.0 - weights[1]).abs() < 1e-6);
        assert!((0.0 - weights[3]).abs() < 1e-6);
    }

    #[test]
    fn four_camera_point_outside_the_blend_band_has_a_single_owner() {
        let calc = calculator_default();
        let angle = 65.0f64 * std::f64::consts::PI / 180.0;
        let weights = calc.weights_for([angle.cos(), angle.sin(), 0.0]);
        let ones = weights.iter().filter(|w| **w > 0.999).count();
        assert_eq!(1, ones);
    }

    #[test]
    fn eight_camera_blend_half_angle_is_6_5_degrees() {
        assert!((6.5 - BlendWeightsCalculator::compute_blend_half_angle(8)).abs() < 1e-9);
    }

    #[test]
    fn eight_camera_weights_sum_to_one_everywhere() {
        let cams = wrap_kb_side_cameras(&[0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0]);
        let calc = BlendWeightsCalculator::with_default_pole(&cams);
        let points = [
            [5.0, 0.0, 0.0],
            [0.0, 5.0, 0.0],
            [-5.0, 0.0, 0.0],
            [0.0, -5.0, 0.0],
            [5.0, 5.0, 0.0],
            [-5.0, 5.0, 0.0],
            [-5.0, -5.0, 0.0],
            [5.0, -5.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
            [-1.0, 1.0, 0.0],
        ];
        for p in points {
            let sum: f64 = calc.weights_for(p).iter().sum();
            assert!((1.0 - sum).abs() < 1e-6, "point {p:?}");
        }
    }

    #[test]
    fn three_camera_arbitrary_spacing_weights_sum_to_one() {
        let cams = wrap_kb_side_cameras(&[0.0, 120.0, 240.0]);
        let calc = BlendWeightsCalculator::with_default_pole(&cams);
        let points = [
            [5.0, 0.0, 0.0],
            [0.0, 5.0, 0.0],
            [-5.0, 0.0, 0.0],
            [0.0, -5.0, 0.0],
            [5.0, 5.0, 0.0],
        ];
        for p in points {
            let sum: f64 = calc.weights_for(p).iter().sum();
            assert!((1.0 - sum).abs() < 1e-6, "point {p:?}");
        }
    }

    #[test]
    fn all_weights_are_non_negative() {
        let calc = calculator_default();
        let points = [
            [5.0, 0.0, 0.0],
            [0.0, 5.0, 0.0],
            [-5.0, 0.0, 0.0],
            [0.0, -5.0, 0.0],
            [5.0, 5.0, 0.0],
            [-5.0, 5.0, 0.0],
            [-5.0, -5.0, 0.0],
            [5.0, -5.0, 0.0],
        ];
        for p in points {
            for w in calc.weights_for(p) {
                assert!(w >= 0.0, "point {p:?}");
            }
        }
    }

    #[test]
    fn single_camera_always_has_full_weight() {
        let cams = wrap_kb_side_cameras(&[0.0]);
        let calc = BlendWeightsCalculator::with_default_pole(&cams);
        let weights = calc.weights_for([5.0, 0.0, 0.0]);
        assert_eq!(1, weights.len());
        assert!((1.0 - weights[0]).abs() < 1e-9);
    }

    #[test]
    fn empty_camera_list_returns_empty_weights() {
        let calc = BlendWeightsCalculator::with_default_pole(&[]);
        assert!(calc.weights_for([0.0, 0.0, 0.0]).is_empty());
    }

    #[test]
    fn normalize_weights_scales_blend_weights_by_edge_factor() {
        let cams = wrap_kb_side_cameras(&[0.0, 180.0]);
        let calc = BlendWeightsCalculator::with_default_pole(&cams);
        let mut normalized = [0.0f32; 2];
        calc.normalize_weights(&[0.6, 0.4], &[1.0, 0.5], &mut normalized);
        assert!((0.75f32 - normalized[0]).abs() < 1e-6);
        assert!((0.25f32 - normalized[1]).abs() < 1e-6);
    }

    #[test]
    fn normalize_weights_falls_back_to_edge_factors_when_blend_is_zero() {
        let cams = wrap_kb_side_cameras(&[0.0, 180.0]);
        let calc = BlendWeightsCalculator::with_default_pole(&cams);
        let mut normalized = [0.0f32; 2];
        calc.normalize_weights(&[0.0, 0.0], &[0.25, 0.75], &mut normalized);
        assert!((0.25f32 - normalized[0]).abs() < 1e-6);
        assert!((0.75f32 - normalized[1]).abs() < 1e-6);
    }

    #[test]
    fn normalize_weights_drops_a_gated_camera_share() {
        let cams = wrap_kb_side_cameras(&[0.0, 180.0]);
        let calc = BlendWeightsCalculator::with_default_pole(&cams);
        let mut normalized = [0.0f32; 2];
        calc.normalize_weights(&[0.5, 0.5], &[0.0, 1.0], &mut normalized);
        assert_eq!(0.0f32, normalized[0]);
        assert_eq!(1.0f32, normalized[1]);
    }

    #[test]
    fn normalize_weights_leaves_output_untouched_without_visible_camera() {
        let cams = wrap_kb_side_cameras(&[0.0, 180.0]);
        let calc = BlendWeightsCalculator::with_default_pole(&cams);
        let mut normalized = [0.0f32; 2];
        calc.normalize_weights(&[0.0, 0.0], &[0.0, 0.0], &mut normalized);
        assert_eq!(0.0f32, normalized[0]);
        assert_eq!(0.0f32, normalized[1]);
    }
}
