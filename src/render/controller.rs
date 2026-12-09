//! Trackball-style camera state. Pure math: no winit, no wgpu, no display.

use crate::bowl::{BowlParams, ClipPlanes, ViewPose};
use crate::render::{to_render_basis, ViewSpec};

const ROTATE_DEG_PER_PIXEL: f64 = 0.005 * (180.0 / std::f64::consts::PI);
const ZOOM_PER_PIXEL: f64 = 0.01;
/// Keep the view direction off the poles so the up vector stays usable.
const MAX_PITCH_DEG: f64 = 89.0;

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(v: [f64; 3], s: f64) -> [f64; 3] {
    [v[0] * s, v[1] * s, v[2] * s]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn norm(v: [f64; 3]) -> f64 {
    dot(v, v).sqrt()
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalize(v: [f64; 3]) -> [f64; 3] {
    let n = norm(v);
    if n > 0.0 {
        scale(v, 1.0 / n)
    } else {
        v
    }
}

/// Eye minus target in the render basis; the orbit distance is its length.
fn offset_from_pose(pose: &ViewPose) -> [f64; 3] {
    sub(to_render_basis(pose.position), to_render_basis(pose.target))
}

/// Which trackball operation a drag performs. The window maps mouse buttons to
/// this; the priority is left, then right, then middle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DragMode {
    Rotate,
    Zoom,
    Pan,
}

/// The mouse-button state that selects a drag mode. Keeping the three flags and
/// the priority rule together means a drag call site never passes them
/// positionally, so left and right cannot be transposed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DragButtons {
    pub left: bool,
    pub right: bool,
    pub middle: bool,
}

impl DragButtons {
    pub fn any(&self) -> bool {
        self.left || self.right || self.middle
    }

    pub fn mode(&self) -> Option<DragMode> {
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
pub enum DragButton {
    Left,
    Right,
    Middle,
}

#[derive(Clone, Debug)]
pub struct OrbitController {
    target: [f64; 3],
    distance: f64,
    yaw_deg: f64,
    pitch_deg: f64,
    up: [f64; 3],
    clip: ClipPlanes,
    fovy_deg: f64,
    buttons: DragButtons,
    last_cursor: Option<(f64, f64)>,
}

impl OrbitController {
    pub fn from_home(bowl: &BowlParams) -> Self {
        let pose = bowl.home_view_pose();
        let clip = bowl.clip_planes_for(norm(offset_from_pose(&pose)));
        Self::from_pose(&pose, clip)
    }

    pub fn from_pose(pose: &ViewPose, clip: ClipPlanes) -> Self {
        let target = to_render_basis(pose.target);
        let offset = offset_from_pose(pose);
        let distance = norm(offset);
        let (yaw_deg, pitch_deg) = if distance > 0.0 {
            (
                offset[0].atan2(offset[2]).to_degrees(),
                (offset[1] / distance).clamp(-1.0, 1.0).asin().to_degrees(),
            )
        } else {
            (0.0, 0.0)
        };
        Self {
            target,
            distance,
            yaw_deg,
            pitch_deg,
            up: normalize(to_render_basis(pose.up)),
            clip,
            fovy_deg: pose.fovy_deg,
            buttons: DragButtons::default(),
            last_cursor: None,
        }
    }

    fn direction(&self) -> [f64; 3] {
        let (sin_pitch, cos_pitch) = self.pitch_deg.to_radians().sin_cos();
        let yaw = self.yaw_deg.to_radians();
        [cos_pitch * yaw.sin(), sin_pitch, cos_pitch * yaw.cos()]
    }

    pub fn eye(&self) -> [f64; 3] {
        add(self.target, scale(self.direction(), self.distance))
    }

    pub fn target(&self) -> [f64; 3] {
        self.target
    }

    pub fn up(&self) -> [f64; 3] {
        self.up
    }

    pub fn distance(&self) -> f64 {
        self.distance
    }

    pub fn clip(&self) -> ClipPlanes {
        self.clip
    }

    pub fn yaw_deg(&self) -> f64 {
        self.yaw_deg
    }

    pub fn pitch_deg(&self) -> f64 {
        self.pitch_deg
    }

    pub fn rotate(&mut self, dx: f64, dy: f64) {
        self.yaw_deg -= dx * ROTATE_DEG_PER_PIXEL;
        self.pitch_deg = (self.pitch_deg + dy * ROTATE_DEG_PER_PIXEL)
            .clamp(-MAX_PITCH_DEG, MAX_PITCH_DEG);
    }

    /// Positive `dy` (drag up) dollies in. The result stays inside the fixed
    /// projection clip planes, since the window uses one projection matrix.
    pub fn zoom(&mut self, dy: f64) {
        let next = self.distance * (-dy * ZOOM_PER_PIXEL).exp();
        self.distance = if self.clip.far > self.clip.near && self.clip.near > 0.0 {
            next.clamp(self.clip.near, self.clip.far)
        } else {
            next
        };
    }

    /// Moves `target` in the camera plane; `eye` follows because it is derived
    /// from `target + distance * direction`.
    pub fn pan(&mut self, dx: f64, dy: f64, viewport_height: u32) {
        if viewport_height == 0 {
            return;
        }
        let forward = scale(self.direction(), -1.0);
        let right = normalize(cross(forward, self.up));
        let camera_up = cross(right, forward);
        let world_per_pixel = 2.0
            * self.distance
            * (0.5 * self.fovy_deg.to_radians()).tan()
            / f64::from(viewport_height);
        let shift = add(
            scale(right, -dx * world_per_pixel),
            scale(camera_up, dy * world_per_pixel),
        );
        self.target = add(self.target, shift);
    }

    /// Records one button transition; releasing the last held button ends the
    /// drag, so the next press starts without a stale delta.
    pub fn press(&mut self, button: DragButton, pressed: bool) {
        match button {
            DragButton::Left => self.buttons.left = pressed,
            DragButton::Right => self.buttons.right = pressed,
            DragButton::Middle => self.buttons.middle = pressed,
        }
        if !self.buttons.any() {
            self.last_cursor = None;
        }
    }

    /// Feeds a cursor position: the first call only records it, later calls
    /// apply the delta under whatever button is held.
    pub fn cursor_moved(&mut self, position: (f64, f64), viewport_height: u32) {
        let Some(previous) = self.last_cursor.replace(position) else {
            return;
        };
        self.drag(
            (position.0 - previous.0, position.1 - previous.1),
            viewport_height,
        );
    }

    /// LMB rotates, RMB dollies, MMB pans; the mode follows the held buttons.
    pub fn drag(&mut self, delta: (f64, f64), viewport_height: u32) {
        match self.buttons.mode() {
            Some(DragMode::Rotate) => self.rotate(delta.0, delta.1),
            Some(DragMode::Zoom) => self.zoom(-delta.1),
            Some(DragMode::Pan) => self.pan(delta.0, delta.1, viewport_height),
            None => {}
        }
    }

    pub fn view_spec(&self, aspect: f32) -> ViewSpec {
        let eye = self.eye();
        let target = self.target;
        let up = self.up;
        ViewSpec::look_at(
            [eye[0] as f32, eye[1] as f32, eye[2] as f32],
            [target[0] as f32, target[1] as f32, target[2] as f32],
            [up[0] as f32, up[1] as f32, up[2] as f32],
            self.fovy_deg as f32,
            aspect,
            self.clip.near as f32,
            self.clip.far as f32,
        )
    }
}
