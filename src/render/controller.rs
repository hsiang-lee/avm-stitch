//! Trackball-style camera state. Pure math: no winit, no wgpu, no display.

use nalgebra::{Matrix4, Point3, Vector3};

use crate::bowl::{BowlParams, ClipPlanes, ViewPose};
use crate::render::to_render_basis;

const ROTATE_DEG_PER_PIXEL: f64 = 0.005 * (180.0 / std::f64::consts::PI);
const ZOOM_PER_PIXEL: f64 = 0.01;
/// Keep the view direction off the poles so the up vector stays usable.
const MAX_PITCH_DEG: f64 = 89.0;

/// Eye minus target in the render basis; the orbit distance is its length.
fn offset_from_pose(pose: &ViewPose) -> Vector3<f64> {
    Vector3::from(to_render_basis(pose.position)) - Vector3::from(to_render_basis(pose.target))
}

/// Which trackball operation a drag performs. The controller maps the held
/// buttons to this; the priority is left, then right, then middle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum DragMode {
    Rotate,
    Zoom,
    Pan,
}

/// The mouse-button state that selects a drag mode. Keeping the three flags and
/// the priority rule together means `press` sets them by name, so left and right
/// cannot be transposed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct DragButtons {
    left: bool,
    right: bool,
    middle: bool,
}

impl DragButtons {
    fn mode(&self) -> Option<DragMode> {
        if self.left {
            Some(DragMode::Rotate)
        } else if self.right {
            Some(DragMode::Zoom)
        } else if self.middle {
            Some(DragMode::Pan)
        } else {
            None
        }
    }
}

/// Which mouse button a press/release refers to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum DragButton {
    Left,
    Right,
    Middle,
}

#[derive(Clone, Debug)]
pub struct OrbitCamera {
    target: Vector3<f64>,
    distance: f64,
    yaw_deg: f64,
    pitch_deg: f64,
    up: Vector3<f64>,
    clip: ClipPlanes,
    fovy_deg: f64,
}

impl OrbitCamera {
    pub fn from_pose(pose: &ViewPose, clip: ClipPlanes) -> Self {
        let target = Vector3::from(to_render_basis(pose.target));
        let offset = offset_from_pose(pose);
        let distance = offset.norm();
        let (yaw_deg, pitch_deg) = if distance > 0.0 {
            (
                offset.x.atan2(offset.z).to_degrees(),
                (offset.y / distance).clamp(-1.0, 1.0).asin().to_degrees(),
            )
        } else {
            (0.0, 0.0)
        };
        let up = Vector3::from(to_render_basis(pose.up));
        Self {
            target,
            distance,
            yaw_deg,
            pitch_deg,
            up: up.try_normalize(0.0).unwrap_or(up),
            clip,
            fovy_deg: pose.fovy_deg,
        }
    }

    fn direction(&self) -> Vector3<f64> {
        let (sin_pitch, cos_pitch) = self.pitch_deg.to_radians().sin_cos();
        let yaw = self.yaw_deg.to_radians();
        Vector3::new(cos_pitch * yaw.sin(), sin_pitch, cos_pitch * yaw.cos())
    }

    fn eye(&self) -> Vector3<f64> {
        self.target + self.direction() * self.distance
    }

    fn rotate(&mut self, dx: f64, dy: f64) {
        self.yaw_deg -= dx * ROTATE_DEG_PER_PIXEL;
        self.pitch_deg = (self.pitch_deg + dy * ROTATE_DEG_PER_PIXEL)
            .clamp(-MAX_PITCH_DEG, MAX_PITCH_DEG);
    }

    /// Positive `dy` (drag up) dollies in. The result stays inside the fixed
    /// projection clip planes, since the window uses one projection matrix.
    fn zoom(&mut self, dy: f64) {
        let next = self.distance * (-dy * ZOOM_PER_PIXEL).exp();
        self.distance = if self.clip.far > self.clip.near && self.clip.near > 0.0 {
            next.clamp(self.clip.near, self.clip.far)
        } else {
            next
        };
    }

    /// Moves `target` in the camera plane; `eye` follows because it is derived
    /// from `target + distance * direction`.
    fn pan(&mut self, dx: f64, dy: f64, viewport_height: u32) {
        if viewport_height == 0 {
            return;
        }
        let forward = self.direction() * -1.0;
        let cross = forward.cross(&self.up);
        let right = cross.try_normalize(0.0).unwrap_or(cross);
        let camera_up = right.cross(&forward);
        let world_per_pixel = 2.0
            * self.distance
            * (0.5 * self.fovy_deg.to_radians()).tan()
            / f64::from(viewport_height);
        let shift =
            right * (-dx * world_per_pixel) + camera_up * (dy * world_per_pixel);
        self.target += shift;
    }

    /// Column-major view-projection matrix for the WGSL uniform.
    pub fn view_projection(&self, aspect: f32) -> [[f32; 4]; 4] {
        let eye = self.eye();
        let target = self.target;
        let up = self.up;
        let view = Matrix4::look_at_rh(
            &Point3::new(eye.x as f32, eye.y as f32, eye.z as f32),
            &Point3::new(target.x as f32, target.y as f32, target.z as f32),
            &Vector3::new(up.x as f32, up.y as f32, up.z as f32),
        );
        let view_proj = wgpu_perspective(
            self.fovy_deg as f32,
            aspect,
            self.clip.near as f32,
            self.clip.far as f32,
        ) * view;

        let mut columns = [[0.0f32; 4]; 4];
        for col in 0..4 {
            for row in 0..4 {
                columns[col][row] = view_proj[(row, col)];
            }
        }
        columns
    }
}

#[derive(Clone, Debug, Default)]
struct PointerState {
    buttons: DragButtons,
    last_cursor: Option<(f64, f64)>,
}

impl PointerState {
    /// Records one button transition; releasing the last held button ends the
    /// drag, so the next press starts without a stale delta.
    fn press(&mut self, button: DragButton, pressed: bool) {
        match button {
            DragButton::Left => self.buttons.left = pressed,
            DragButton::Right => self.buttons.right = pressed,
            DragButton::Middle => self.buttons.middle = pressed,
        }
        if !self.buttons.left && !self.buttons.right && !self.buttons.middle {
            self.last_cursor = None;
        }
    }

    /// Records a cursor position; the first call has no previous point, so it
    /// returns no delta.
    fn cursor_moved(&mut self, position: (f64, f64)) -> Option<(f64, f64)> {
        let previous = self.last_cursor.replace(position)?;
        Some((position.0 - previous.0, position.1 - previous.1))
    }
}

#[derive(Clone, Debug)]
pub struct OrbitController {
    camera: OrbitCamera,
    pointer: PointerState,
}

impl OrbitController {
    pub fn from_home(bowl: &BowlParams) -> Self {
        let pose = bowl.home_view_pose();
        let clip = bowl.clip_planes_for(offset_from_pose(&pose).norm());
        Self::from_pose(&pose, clip)
    }

    pub(crate) fn from_pose(pose: &ViewPose, clip: ClipPlanes) -> Self {
        Self {
            camera: OrbitCamera::from_pose(pose, clip),
            pointer: PointerState::default(),
        }
    }

    pub(crate) fn press(&mut self, button: DragButton, pressed: bool) {
        self.pointer.press(button, pressed);
    }

    pub(crate) fn cursor_moved(&mut self, position: (f64, f64), viewport_height: u32) {
        let Some(delta) = self.pointer.cursor_moved(position) else {
            return;
        };
        let Some(mode) = self.pointer.buttons.mode() else {
            return;
        };
        match mode {
            DragMode::Rotate => self.camera.rotate(delta.0, delta.1),
            DragMode::Zoom => self.camera.zoom(-delta.1),
            DragMode::Pan => self.camera.pan(delta.0, delta.1, viewport_height),
        }
    }

    pub(crate) fn zoom(&mut self, dy: f64) {
        self.camera.zoom(dy);
    }

    pub(crate) fn view_projection(&self, aspect: f32) -> [[f32; 4]; 4] {
        self.camera.view_projection(aspect)
    }
}

/// Right-handed perspective for wgpu clip space (`0 <= z_ndc <= 1`).
///
/// `nalgebra::Perspective3` uses the OpenGL convention `-1 <= z_ndc <= 1`, so
/// its near plane would be clipped away and the depth test would reject most of
/// the scene. With `w_clip = -z_view`, the wgpu mapping is
/// `z_clip = far * (z_view + near) / (near - far)` and therefore
/// `z_ndc = far * (z_view + near) / (z_view * (far - near))`, i.e.
/// `m22 = far/(near-far)`, `m23 = far*near/(near-far)`, `m32 = -1`.
fn wgpu_perspective(fov_y_deg: f32, aspect: f32, near: f32, far: f32) -> Matrix4<f32> {
    let f = 1.0 / (0.5 * fov_y_deg.to_radians()).tan();
    let mut projection = Matrix4::zeros();
    projection[(0, 0)] = f / aspect;
    projection[(1, 1)] = f;
    projection[(2, 2)] = far / (near - far);
    projection[(2, 3)] = far * near / (near - far);
    projection[(3, 2)] = -1.0;
    projection
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bowl::{BowlParams, ClipPlanes, ViewPose};
    use crate::render::to_render_basis;

    /// Local copies of the per-pixel sensitivities: a change in the production
    /// constants must fail these tests instead of moving the expectation with it.
    const ROTATE_DEG_PER_PIXEL: f64 = 0.005 * (180.0 / std::f64::consts::PI);
    const ZOOM_PER_PIXEL: f64 = 0.01;

    const HOME_FOVY_DEG: f64 = 60.0;
    const HOME_NEAR: f64 = 2.0;
    const HOME_FAR: f64 = 50.0;
    const VIEWPORT_HEIGHT: u32 = 720;

    fn close(a: Vector3<f64>, b: Vector3<f64>, eps: f64) -> bool {
        (a.x - b.x).abs() < eps && (a.y - b.y).abs() < eps && (a.z - b.z).abs() < eps
    }

    fn clip(near: f64, far: f64) -> ClipPlanes {
        ClipPlanes { near, far }
    }

    /// One fixture for the calibrated car used by every camera test.
    fn bowl() -> BowlParams {
        BowlParams::for_car_size(5.6, 2.2, 2.9)
    }

    fn home_pose() -> ViewPose {
        bowl().home_view_pose()
    }

    fn home_controller() -> OrbitController {
        OrbitController::from_pose(&home_pose(), clip(HOME_NEAR, HOME_FAR))
    }

    /// The camera state an assertion needs before an action: eye, target, distance.
    fn snapshot(controller: &OrbitController) -> (Vector3<f64>, Vector3<f64>, f64) {
        (controller.camera.eye(), controller.camera.target, controller.camera.distance)
    }

    /// Column-major mat4 * vec4 (the layout uploaded to WGSL), returning NDC.
    fn ndc(m: &[[f32; 4]; 4], p: Vector3<f64>) -> (f64, f64, f64) {
        let p = [p.x as f32, p.y as f32, p.z as f32, 1.0];
        let mut out = [0.0f32; 4];
        for row in 0..4 {
            out[row] = (0..4).map(|col| m[col][row] * p[col]).sum();
        }
        (
            f64::from(out[0] / out[3]),
            f64::from(out[1] / out[3]),
            f64::from(out[2] / out[3]),
        )
    }

    #[test]
    fn home_camera_matches_the_home_view_pose() {
        let bowl = bowl();
        let pose = bowl.home_view_pose();
        let controller = OrbitController::from_home(&bowl);

        let eye = Vector3::from(to_render_basis(pose.position));
        let target = Vector3::from(to_render_basis(pose.target));
        assert!(close(controller.camera.eye(), eye, 1e-12));
        assert!(close(controller.camera.target, target, 1e-12));
        assert!(close(controller.camera.up, Vector3::new(0.0, 1.0, 0.0), 1e-12));

        let distance = (eye - target).norm();
        assert!((controller.camera.distance - distance).abs() < 1e-12);
        let expected = bowl.clip_planes_for(distance);
        assert!((controller.camera.clip.near - expected.near).abs() < 1e-12);
        assert!((controller.camera.clip.far - expected.far).abs() < 1e-12);
    }

    #[test]
    fn rotate_keeps_the_target_and_the_distance() {
        let mut controller = home_controller();
        let (eye, target, distance) = snapshot(&controller);

        controller.camera.rotate(240.0, -120.0);

        assert!(close(controller.camera.target, target, 1e-12));
        assert!((controller.camera.distance - distance).abs() < 1e-12);
        assert!(!close(controller.camera.eye(), eye, 1e-6), "rotation must move the eye");
    }

    #[test]
    fn rotate_clamps_pitch_and_never_flips_the_camera() {
        let mut controller = home_controller();

        controller.camera.rotate(0.0, 1.0e6);
        assert!((controller.camera.pitch_deg - 89.0).abs() < 1e-9);
        controller.camera.rotate(0.0, -1.0e6);
        assert!((controller.camera.pitch_deg + 89.0).abs() < 1e-9);
    }

    #[test]
    fn zoom_in_stops_at_the_near_plane() {
        let mut controller = home_controller();

        controller.camera.zoom(1.0e6);

        assert!((controller.camera.distance - HOME_NEAR).abs() < 1e-9);
    }

    #[test]
    fn zoom_out_stops_at_the_far_plane() {
        let mut controller = home_controller();

        controller.camera.zoom(-1.0e6);

        assert!((controller.camera.distance - HOME_FAR).abs() < 1e-9);
    }

    #[test]
    fn zoom_changes_the_distance_but_not_the_target() {
        let mut controller = home_controller();
        let (_, target, before) = snapshot(&controller);

        controller.camera.zoom(100.0);

        assert!(close(controller.camera.target, target, 1e-12));
        assert!(controller.camera.distance < before);
    }

    #[test]
    fn pan_moves_eye_and_target_by_the_same_vector() {
        let mut controller = home_controller();
        let (eye_before, target_before, distance) = snapshot(&controller);

        controller.camera.pan(120.0, -45.0, VIEWPORT_HEIGHT);

        let eye_delta = controller.camera.eye() - eye_before;
        let target_delta = controller.camera.target - target_before;
        assert!(close(eye_delta, target_delta, 1e-9));
        assert!(target_delta.norm() > 1e-6, "pan must move the camera");
        assert!((controller.camera.distance - distance).abs() < 1e-9);
    }

    /// `eye() - target` is structural, so the direction of the shift needs its own
    /// assertion: `+dx` must move the target against the camera's right axis and
    /// `dy` along its up axis.
    #[test]
    fn pan_follows_the_camera_right_and_up_axes() {
        let mut controller = home_controller();
        let (eye_before, target_before, distance) = snapshot(&controller);
        let backward = target_before - eye_before;
        let forward = backward.try_normalize(0.0).unwrap_or(backward);
        let cross = forward.cross(&controller.camera.up);
        let right = cross.try_normalize(0.0).unwrap_or(cross);
        let camera_up = right.cross(&forward);
        let world_per_pixel = 2.0
            * distance
            * (0.5 * HOME_FOVY_DEG.to_radians()).tan()
            / f64::from(VIEWPORT_HEIGHT);

        controller.camera.pan(120.0, -45.0, VIEWPORT_HEIGHT);

        let expected =
            right * (-120.0 * world_per_pixel) + camera_up * (-45.0 * world_per_pixel);
        let delta = controller.camera.target - target_before;
        assert!(
            close(delta, expected, 1e-9),
            "pan moved {delta:?}, expected {expected:?}"
        );
    }

    #[test]
    fn drag_mode_maps_left_right_and_middle() {
        let mode = |left, right, middle| DragButtons { left, right, middle }.mode();
        assert_eq!(Some(DragMode::Rotate), mode(true, false, false));
        assert_eq!(Some(DragMode::Zoom), mode(false, true, false));
        assert_eq!(Some(DragMode::Pan), mode(false, false, true));
        assert_eq!(None, mode(false, false, false));
        assert_eq!(Some(DragMode::Rotate), mode(true, true, true));
        // Middle loses to right, the documented left > right > middle priority.
        assert_eq!(Some(DragMode::Zoom), mode(false, true, true));
    }

    #[test]
    fn left_drag_rotates_and_keeps_the_distance() {
        let mut controller = home_controller();
        let (eye, target, distance) = snapshot(&controller);

        controller.press(DragButton::Left, true);
        controller.cursor_moved((0.0, 0.0), VIEWPORT_HEIGHT);
        controller.cursor_moved((90.0, 0.0), VIEWPORT_HEIGHT);

        assert!(close(controller.camera.target, target, 1e-12));
        assert!((controller.camera.distance - distance).abs() < 1e-12);
        assert!(!close(controller.camera.eye(), eye, 1e-6));
    }

    /// A drag to the right must orbit the camera towards decreasing yaw; a flipped
    /// sign keeps the eye moving, so only the angle itself can pin the direction.
    #[test]
    fn horizontal_drag_decreases_yaw() {
        let mut controller = home_controller();
        let yaw = controller.camera.yaw_deg;

        controller.camera.rotate(100.0, 0.0);

        assert!(
            controller.camera.yaw_deg < yaw,
            "dragging right must decrease yaw"
        );
        assert!(
            (controller.camera.yaw_deg - (yaw - 100.0 * ROTATE_DEG_PER_PIXEL)).abs() < 1e-9,
            "yaw = {}",
            controller.camera.yaw_deg
        );
    }

    /// `rotate(dx, dy)` must feed the horizontal axis to yaw and the vertical axis
    /// to pitch; a single-axis drag cannot tell the two apart.
    #[test]
    fn rotate_moves_yaw_and_pitch_independently() {
        let mut yaw_reference = home_controller();
        yaw_reference.camera.rotate(90.0, 0.0);
        let mut pitch_reference = home_controller();
        pitch_reference.camera.rotate(0.0, 40.0);

        let mut controller = home_controller();
        controller.press(DragButton::Left, true);
        controller.cursor_moved((0.0, 0.0), VIEWPORT_HEIGHT);
        controller.cursor_moved((90.0, 40.0), VIEWPORT_HEIGHT);

        assert!((controller.camera.yaw_deg - yaw_reference.camera.yaw_deg).abs() < 1e-9);
        assert!((controller.camera.pitch_deg - pitch_reference.camera.pitch_deg).abs() < 1e-9);
    }

    #[test]
    fn right_drag_zooms_without_moving_the_target() {
        let mut controller = home_controller();
        let (_, target, distance) = snapshot(&controller);

        controller.press(DragButton::Right, true);
        controller.cursor_moved((0.0, 0.0), VIEWPORT_HEIGHT);
        controller.cursor_moved((0.0, -100.0), VIEWPORT_HEIGHT);

        assert!(close(controller.camera.target, target, 1e-12));
        assert!(controller.camera.distance < distance);
    }

    #[test]
    fn middle_drag_pans_and_keeps_the_distance() {
        let mut controller = home_controller();
        let (eye, target, distance) = snapshot(&controller);

        controller.press(DragButton::Middle, true);
        controller.cursor_moved((0.0, 0.0), VIEWPORT_HEIGHT);
        controller.cursor_moved((80.0, -30.0), VIEWPORT_HEIGHT);

        assert!((controller.camera.target - target).norm() > 1e-6);
        assert!(close(
            controller.camera.eye() - eye,
            controller.camera.target - target,
            1e-9
        ));
        assert!((controller.camera.distance - distance).abs() < 1e-9);
    }

    /// Only saturation and `<` comparisons used to cover the sensitivities, so a
    /// tenfold change stayed green. Pin the per-pixel amounts numerically.
    #[test]
    fn rotate_sensitivity_is_five_milliradians_per_pixel() {
        let mut controller = home_controller();
        let yaw = controller.camera.yaw_deg;
        let pitch = controller.camera.pitch_deg;

        controller.camera.rotate(60.0, 30.0);

        assert!((controller.camera.yaw_deg - (yaw - 60.0 * ROTATE_DEG_PER_PIXEL)).abs() < 1e-9);
        assert!((controller.camera.pitch_deg - (pitch + 30.0 * ROTATE_DEG_PER_PIXEL)).abs() < 1e-9);
    }

    #[test]
    fn zoom_sensitivity_is_one_percent_per_pixel() {
        let mut controller = home_controller();
        let distance = controller.camera.distance;

        controller.camera.zoom(10.0);

        assert!(
            (controller.camera.distance - distance * (-10.0 * ZOOM_PER_PIXEL).exp()).abs() < 1e-12,
            "distance = {}",
            controller.camera.distance
        );
    }

    /// `view_projection` connects the camera to the projection matrix; without
    /// this test its fovy, aspect and clip planes could be transposed or swapped.
    #[test]
    fn view_projection_pins_fovy_aspect_and_clip_planes() {
        let controller = home_controller();
        let aspect: f64 = 4.0 / 3.0;
        let view = controller.view_projection(aspect as f32);

        let eye = controller.camera.eye();
        let target = controller.camera.target;
        let backward = target - eye;
        let forward = backward.try_normalize(0.0).unwrap_or(backward);
        let cross = forward.cross(&controller.camera.up);
        let right = cross.try_normalize(0.0).unwrap_or(cross);
        let camera_up = right.cross(&forward);

        let center = ndc(&view, target);
        assert!(
            center.0.abs() < 1e-5 && center.1.abs() < 1e-5,
            "target must project to the centre, got {center:?}"
        );

        let distance = controller.camera.distance;
        let f = 1.0 / (0.5 * HOME_FOVY_DEG.to_radians()).tan();
        let up_ndc = ndc(&view, target + camera_up);
        assert!(
            (up_ndc.1 - f / distance).abs() < 1e-5,
            "fovy is not {HOME_FOVY_DEG} deg: ndc y = {}",
            up_ndc.1
        );
        let right_ndc = ndc(&view, target + right);
        assert!(
            (right_ndc.0 - (f / aspect) / distance).abs() < 1e-5,
            "aspect is not {aspect}: ndc x = {}",
            right_ndc.0
        );

        let at_near = ndc(&view, eye + forward * HOME_NEAR);
        let at_far = ndc(&view, eye + forward * HOME_FAR);
        assert!(at_near.2.abs() < 1e-4, "near plane ndc z = {}", at_near.2);
        assert!(
            (at_far.2 - 1.0).abs() < 1e-4,
            "far plane ndc z = {}",
            at_far.2
        );
    }


/// Column-major mat4 * vec4 (the layout uploaded to WGSL).
fn transform(m: &[[f32; 4]; 4], p: [f32; 4]) -> [f32; 4] {
    let mut out = [0.0f32; 4];
    for row in 0..4 {
        out[row] = (0..4).map(|col| m[col][row] * p[col]).sum();
    }
    out
}

/// A pose in the config basis (z-up), like every `ViewPose`.
fn view_projection(
    position: [f64; 3],
    target: [f64; 3],
    up: [f64; 3],
    fovy_deg: f64,
    aspect: f32,
    near: f64,
    far: f64,
) -> [[f32; 4]; 4] {
    let pose = ViewPose {
        name: String::new(),
        position,
        target,
        up,
        fovy_deg,
    };
    OrbitCamera::from_pose(&pose, ClipPlanes { near, far }).view_projection(aspect)
}

#[test]
fn look_at_projects_the_target_to_the_ndc_center() {
    let view = view_projection(
        [0.0, 0.0, 18.0],
        [0.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
        60.0,
        4.0 / 3.0,
        0.1,
        100.0,
    );
    let clip = transform(&view, [0.0, 0.0, 0.0, 1.0]);
    assert!(clip[3] > 0.0, "target must be in front of the camera");
    let ndc_x = clip[0] / clip[3];
    let ndc_y = clip[1] / clip[3];
    assert!(ndc_x.abs() < 1e-5, "ndc x = {ndc_x}");
    assert!(ndc_y.abs() < 1e-5, "ndc y = {ndc_y}");
    assert!((0.0..=1.0).contains(&(clip[2] / clip[3])), "target must be visible in z");
}

#[test]
fn look_at_places_a_point_behind_the_eye_behind_the_camera() {
    let view = view_projection(
        [0.0, 0.0, 10.0],
        [0.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
        60.0,
        1.0,
        0.1,
        100.0,
    );
    let behind = transform(&view, [0.0, 20.0, 0.0, 1.0]);
    assert!(behind[3] < 0.0, "w = {}", behind[3]);
}

#[test]
fn fov_and_aspect_are_consumed_by_the_projection() {
    // f = 1/tan(fov_y/2) = 1/tan(30 deg); ndc_x = (f/aspect) * x / depth.
    let view = view_projection(
        [0.0, 0.0, 10.0],
        [0.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
        60.0,
        4.0 / 3.0,
        0.1,
        100.0,
    );
    let f = 1.0f32 / 30.0f32.to_radians().tan();
    let aspect = 4.0f32 / 3.0;

    // World +x is on the camera's left (eye looks down -y with up +z).
    let clip = transform(&view, [1.0, 0.0, 0.0, 1.0]);
    let ndc_x = clip[0] / clip[3];
    let expected_x = -(f / aspect) / 10.0;
    assert!((ndc_x - expected_x).abs() < 1e-5, "ndc_x = {ndc_x}, expected {expected_x}");

    let clip = transform(&view, [0.0, 0.0, 1.0, 1.0]);
    let ndc_y = clip[1] / clip[3];
    let expected_y = f / 10.0;
    assert!((ndc_y - expected_y).abs() < 1e-5, "ndc_y = {ndc_y}, expected {expected_y}");
}

/// wgpu clip space is `0 <= z <= w` (not the OpenGL `-w <= z <= w`).
#[test]
fn depth_maps_near_to_zero_and_far_to_one() {
    let (near, far) = (0.1f32, 100.0f32);
    let view = view_projection(
        [0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        60.0,
        1.0,
        f64::from(near),
        f64::from(far),
    );

    for distance in [near, near * 1.0001, 0.5, 1.0, 10.0, 99.9, far] {
        let clip = transform(&view, [0.0, 0.0, -distance, 1.0]);
        assert!(
            clip[2] >= 0.0,
            "distance {distance}: clip.z = {} is below 0 (GL convention?)",
            clip[2]
        );
        assert!(
            clip[2] <= clip[3],
            "distance {distance}: clip.z = {} exceeds clip.w = {}",
            clip[2],
            clip[3]
        );
        let ndc_z = clip[2] / clip[3];
        assert!(
            (0.0..=1.0).contains(&ndc_z),
            "distance {distance}: ndc z = {ndc_z}"
        );
    }

    let at_near = transform(&view, [0.0, 0.0, -near, 1.0]);
    assert!(
        (at_near[2] / at_near[3]).abs() < 1e-4,
        "near plane must map to ndc 0, got {}",
        at_near[2] / at_near[3]
    );
    let at_far = transform(&view, [0.0, 0.0, -far, 1.0]);
    assert!(
        (at_far[2] / at_far[3] - 1.0).abs() < 1e-4,
        "far plane must map to ndc 1, got {}",
        at_far[2] / at_far[3]
    );
}
}
