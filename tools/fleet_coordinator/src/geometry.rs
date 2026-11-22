use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize, PartialEq)]
pub struct Pose {
    pub x_m: f64,
    pub y_m: f64,
    pub yaw_rad: f64,
}

pub fn angle(a: f64) -> f64 {
    let pi = std::f64::consts::PI;
    (a + pi).rem_euclid(2.0 * pi) - pi
}

impl Pose {
    pub fn valid(self) -> bool {
        self.x_m.is_finite()
            && self.x_m.abs() <= 1e7
            && self.y_m.is_finite()
            && self.y_m.abs() <= 1e7
            && self.yaw_rad.is_finite()
    }
    pub fn apply(self, x: f64, y: f64) -> (f64, f64) {
        let (s, c) = self.yaw_rad.sin_cos();
        (self.x_m + c * x - s * y, self.y_m + s * x + c * y)
    }
    pub fn compose(self, local: Self) -> Self {
        let (x_m, y_m) = self.apply(local.x_m, local.y_m);
        Self {
            x_m,
            y_m,
            yaw_rad: angle(self.yaw_rad + local.yaw_rad),
        }
    }
    pub fn inverse(self) -> Self {
        let (s, c) = self.yaw_rad.sin_cos();
        Self {
            x_m: -c * self.x_m - s * self.y_m,
            y_m: s * self.x_m - c * self.y_m,
            yaw_rad: angle(-self.yaw_rad),
        }
    }
}
