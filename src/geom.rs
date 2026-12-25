//! Planar poses and angles.

use std::f32::consts::{PI, TAU};

/// Wrap an angle into `[-pi, pi)`.
pub fn wrap_angle(a: f32) -> f32 {
    let w = (a + PI).rem_euclid(TAU) - PI;
    // rem_euclid can round up to exactly TAU for tiny negative inputs.
    if w >= PI {
        w - TAU
    } else {
        w
    }
}

/// Position in metres (x right, y down, like the map text) and heading in
/// radians, measured from +x towards +y.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose {
    pub x: f32,
    pub y: f32,
    pub theta: f32,
}

impl Pose {
    pub fn new(x: f32, y: f32, theta: f32) -> Self {
        Pose { x, y, theta }
    }

    /// Apply a motion given in this pose's own frame.
    pub fn compose(self, d: Pose) -> Pose {
        let (s, c) = self.theta.sin_cos();
        Pose {
            x: self.x + c * d.x - s * d.y,
            y: self.y + s * d.x + c * d.y,
            theta: wrap_angle(self.theta + d.theta),
        }
    }

    pub fn distance(self, other: Pose) -> f32 {
        (self.x - other.x).hypot(self.y - other.y)
    }

    /// Absolute heading difference, in `[0, pi]`.
    pub fn heading_error(self, other: Pose) -> f32 {
        wrap_angle(self.theta - other.theta).abs()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wraps_into_half_open_range() {
        for (input, want) in [
            (0.0, 0.0),
            (PI, -PI),
            (-PI, -PI),
            (3.0 * PI / 2.0, -PI / 2.0),
            (-3.0 * PI / 2.0, PI / 2.0),
            (10.0 * TAU + 0.5, 0.5),
        ] {
            assert!((wrap_angle(input) - want).abs() < 1e-4, "{input}");
        }
        for i in -2000..2000 {
            let w = wrap_angle(i as f32 * 0.037);
            assert!((-PI..PI).contains(&w));
        }
        assert!((-PI..PI).contains(&wrap_angle(-PI - 1e-7)));
    }

    #[test]
    fn heading_error_goes_the_short_way() {
        let a = Pose::new(0.0, 0.0, PI - 0.1);
        let b = Pose::new(0.0, 0.0, -PI + 0.1);
        assert!((a.heading_error(b) - 0.2).abs() < 1e-5);
    }

    #[test]
    fn compose_uses_body_frame() {
        let p = Pose::new(1.0, 2.0, PI / 2.0).compose(Pose::new(1.0, 0.5, 0.1));
        assert!((p.x - 0.5).abs() < 1e-6 && (p.y - 3.0).abs() < 1e-6);
    }
}
