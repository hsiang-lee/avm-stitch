//! OpenCV convention: the camera y-axis points down; `rotation` maps camera to
//! world and `translation` is the camera position in world coordinates.

use nalgebra::{Matrix3, Vector3};


#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraExtrinsics {
    rotation: Matrix3<f64>,
    translation: Vector3<f64>,
}

impl Default for CameraExtrinsics {
    fn default() -> Self {
        Self::identity()
    }
}

impl CameraExtrinsics {
    pub fn new(rotation: Matrix3<f64>, translation: Vector3<f64>) -> Self {
        Self {
            rotation,
            translation,
        }
    }

    /// Row-major rotation.
    pub fn from_rows(rows: [[f64; 3]; 3], translation: [f64; 3]) -> Self {
        let r = [
            rows[0][0], rows[0][1], rows[0][2], //
            rows[1][0], rows[1][1], rows[1][2], //
            rows[2][0], rows[2][1], rows[2][2],
        ];
        Self::new(
            Matrix3::from_row_slice(&r),
            Vector3::new(translation[0], translation[1], translation[2]),
        )
    }

    pub fn identity() -> Self {
        Self::new(Matrix3::identity(), Vector3::zeros())
    }

    /// World (VCS) point to camera frame: `R^T (P - t)`.
    pub fn to_camera(&self, p_world: Vector3<f64>) -> Vector3<f64> {
        self.rotation.transpose() * (p_world - self.translation)
    }

    /// Camera frame point to world (VCS): `R P + t`.
    #[cfg(test)]
    pub(crate) fn to_world(self, p_cam: Vector3<f64>) -> Vector3<f64> {
        self.rotation * p_cam + self.translation
    }

    pub fn rotate_world_to_camera(&self, v: Vector3<f64>) -> Vector3<f64> {
        self.rotation.transpose() * v
    }

    pub fn rotate_camera_to_world(&self, v: Vector3<f64>) -> Vector3<f64> {
        self.rotation * v
    }

    pub fn position(&self) -> Vector3<f64> {
        self.translation
    }

    /// Azimuth of the camera forward axis in the world XY plane, `[0, 360)`.
    pub fn azimuth_deg(&self) -> f64 {
        let axis = self.rotate_camera_to_world(Vector3::new(0.0, 0.0, 1.0));
        let deg = axis[1].atan2(axis[0]) * (180.0 / std::f64::consts::PI);
        if deg < 0.0 {
            deg + 360.0
        } else {
            deg
        }
    }

    /// Rotation from `other` camera frame into this camera frame: `R_this^T R_other`.
    pub fn relative_rotation_from(&self, other: &CameraExtrinsics) -> Matrix3<f64> {
        self.rotation.transpose() * other.rotation
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::test_support::{from_rows, vec3};

    fn half_angle_rotation() -> [[f64; 3]; 3] {
        let s = 0.5;
        let c = 3.0f64.sqrt() / 2.0;
        [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
    }

    /// Expectations use these literals, never the object under test, so a wrong
    /// `rotation()`/`position()` cannot make its own test pass.
    fn matrix(rows: [[f64; 3]; 3]) -> Matrix3<f64> {
        Matrix3::from_row_slice(&rows.concat())
    }

    #[test]
    fn to_camera_matches_hand_computed_rt_p_minus_t() {
        let rotation = half_angle_rotation();
        let t = [1.0, 2.0, -3.0];
        let extr = from_rows(rotation, t);

        let p = vec3(4.0, -5.0, 6.0);
        let expected = matrix(rotation).transpose() * (p - vec3(t[0], t[1], t[2]));
        let got = extr.to_camera(p);
        assert_eq!(expected[0], got[0]);
        assert_eq!(expected[1], got[1]);
        assert_eq!(expected[2], got[2]);
    }

    #[test]
    fn to_world_round_trips_to_camera() {
        let extr = from_rows(half_angle_rotation(), [1.0, -2.0, 3.0]);
        let p = vec3(-2.0, 0.5, 4.0);
        let back = extr.to_world(extr.to_camera(p));
        assert!((p[0] - back[0]).abs() < 1e-12);
        assert!((p[1] - back[1]).abs() < 1e-12);
        assert!((p[2] - back[2]).abs() < 1e-12);
    }

    #[test]
    fn to_world_matches_hand_computed_r_p_plus_t() {
        let extr = from_rows(half_angle_rotation(), [1.0, -2.0, 3.0]);
        let p_cam = vec3(0.3, -0.7, 1.4);
        let expected = matrix(half_angle_rotation()) * p_cam + vec3(1.0, -2.0, 3.0);
        let got = extr.to_world(p_cam);
        assert_eq!(expected[0], got[0]);
        assert_eq!(expected[1], got[1]);
        assert_eq!(expected[2], got[2]);
    }

    #[test]
    fn rotate_world_to_camera_matches_hand_computed_rt_v() {
        let extr = from_rows(half_angle_rotation(), [0.0, 0.0, 0.0]);
        let v = vec3(0.5, -0.25, 0.75);
        let expected = matrix(half_angle_rotation()).transpose() * v;
        let got = extr.rotate_world_to_camera(v);
        assert_eq!(expected[0], got[0]);
        assert_eq!(expected[1], got[1]);
        assert_eq!(expected[2], got[2]);
    }

    #[test]
    fn rotate_camera_to_world_matches_hand_computed_r_v() {
        let extr = from_rows(half_angle_rotation(), [0.0, 0.0, 0.0]);
        let v = vec3(0.5, -0.25, 0.75);
        let expected = matrix(half_angle_rotation()) * v;
        let got = extr.rotate_camera_to_world(v);
        assert_eq!(expected[0], got[0]);
        assert_eq!(expected[1], got[1]);
        assert_eq!(expected[2], got[2]);
    }

    #[test]
    fn position_matches_translation_vector() {
        let extr = from_rows(half_angle_rotation(), [1.0, 2.0, -3.0]);
        assert_eq!(1.0, extr.position()[0]);
        assert_eq!(2.0, extr.position()[1]);
        assert_eq!(-3.0, extr.position()[2]);
    }

    #[test]
    fn default_constructor_is_identity() {
        let extr = CameraExtrinsics::default();
        let p = vec3(1.0, 2.0, 3.0);
        let out = extr.to_camera(p);
        assert_eq!(p[0], out[0]);
        assert_eq!(p[1], out[1]);
        assert_eq!(p[2], out[2]);
        assert_eq!(0.0, extr.position()[0]);
        assert_eq!(0.0, extr.position()[1]);
        assert_eq!(0.0, extr.position()[2]);
    }

    #[test]
    fn relative_rotation_from_matches_hand_computed_rb_t_ra() {
        let (sa, ca) = (0.5, 3.0f64.sqrt() / 2.0);
        let (sb, cb) = (-0.3, 0.91f64.sqrt());
        let ra = [[ca, 0.0, sa], [0.0, 1.0, 0.0], [-sa, 0.0, ca]];
        let rb = [[cb, sb, 0.0], [-sb, cb, 0.0], [0.0, 0.0, 1.0]];
        let a = from_rows(ra, [1.0, 0.0, 0.0]);
        let b = from_rows(rb, [2.0, 1.0, 0.5]);

        let expected = matrix(rb).transpose() * matrix(ra);
        let got = b.relative_rotation_from(&a);
        for r in 0..3 {
            for c in 0..3 {
                assert_eq!(expected[(r, c)], got[(r, c)], "element ({r},{c})");
            }
        }
    }

    #[test]
    fn azimuth_deg_of_identity_axis_is_zero() {
        assert_eq!(0.0, CameraExtrinsics::default().azimuth_deg());
    }

    #[test]
    fn azimuth_deg_forward_along_world_y_is_90() {
        // Columns are world axes of the camera basis:
        //   right = (1,0,0), down = (0,0,-1), forward = (0,1,0).
        let extr = from_rows(
            [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]],
            [0.0; 3]
        );
        assert!((90.0 - extr.azimuth_deg()).abs() < 1e-12);
    }

    #[test]
    fn azimuth_deg_forward_along_world_45_deg() {
        let s = 2.0f64.sqrt() / 2.0;
        // right = down x forward = (s,-s,0), down = (0,0,-1), forward = (s,s,0).
        let extr = from_rows([[s, 0.0, s], [-s, 0.0, s], [0.0, -1.0, 0.0]], [0.0; 3]);
        assert!((45.0 - extr.azimuth_deg()).abs() < 1e-12);
    }

    #[test]
    fn to_camera_of_other_position_matches_hand_computed_ta_minus_tb() {
        let (sa, ca) = (0.5, 3.0f64.sqrt() / 2.0);
        let (sb, cb) = (-0.3, 0.91f64.sqrt());
        let ra = [[ca, 0.0, sa], [0.0, 1.0, 0.0], [-sa, 0.0, ca]];
        let rb = [[cb, sb, 0.0], [-sb, cb, 0.0], [0.0, 0.0, 1.0]];
        let a = from_rows(ra, [1.0, 0.0, 0.0]);
        let b = from_rows(rb, [2.0, 1.0, 0.5]);

        let expected = matrix(rb).transpose() * (vec3(1.0, 0.0, 0.0) - vec3(2.0, 1.0, 0.5));
        let got = b.to_camera(a.position());
        assert_eq!(expected[0], got[0]);
        assert_eq!(expected[1], got[1]);
        assert_eq!(expected[2], got[2]);
    }
}
