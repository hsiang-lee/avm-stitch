/// Image geometry plus the effective-circle gate configuration. Every model
/// shares this single gating implementation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct CameraModelBase {
    width: i32,
    height: i32,
    cx: f64,
    cy: f64,
    gate_radius_raw: f64,
}

impl CameraModelBase {
    pub(crate) fn new(width: i32, height: i32, cx: f64, cy: f64, fisheye_radius: f64) -> Self {
        Self {
            width,
            height,
            cx,
            cy,
            gate_radius_raw: fisheye_radius,
        }
    }

    pub(crate) fn width(&self) -> i32 {
        self.width
    }

    pub(crate) fn height(&self) -> i32 {
        self.height
    }

    /// `1` when the pixel lies inside `[0,width) x [0,height)`.
    pub(crate) fn rect_contains(&self, u: f64, v: f64) -> u8 {
        u8::from(
            u >= 0.0 && u < f64::from(self.width) && v >= 0.0 && v < f64::from(self.height),
        )
    }

    /// Effective-circle radius; `0` in the raw config means the inscribed circle.
    pub(crate) fn fisheye_circle_radius(&self) -> f64 {
        if self.gate_radius_raw > 0.0 {
            return self.gate_radius_raw;
        }
        let r = self
            .cx
            .min(self.cy)
            .min(f64::from(self.width) - self.cx)
            .min(f64::from(self.height) - self.cy);
        r.max(0.0)
    }

    pub(crate) fn inside_fisheye_circle(&self, u: f64, v: f64) -> bool {
        (u - self.cx).hypot(v - self.cy) <= self.fisheye_circle_radius()
    }

    /// Hard gate for pixels near the fisheye effective-circle edge: `1.0` well
    /// inside, `0.0` within the feather band. `feather_px <= 0` disables it.
    pub(crate) fn edge_feather(&self, u: f64, v: f64, feather_px: f64) -> f64 {
        if feather_px <= 0.0 {
            return 1.0;
        }
        let r_px = (u - self.cx).hypot(v - self.cy);
        let margin = self.fisheye_circle_radius() - r_px;
        if margin >= feather_px {
            1.0
        } else {
            0.0
        }
    }
}
