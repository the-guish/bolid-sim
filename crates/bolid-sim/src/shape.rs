//! Collision shapes, their poses, and ray casts against them.

use crate::math::{Mat3, Quat, Vec3};

/// A collision shape in its own frame (centred on the origin).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    Sphere {
        radius: f64,
    },
    /// A box with the given half extents along its x, y and z axes.
    Box {
        half: Vec3,
    },
    /// A solid cylinder along its z axis: with no rotation it stands on its
    /// end, like a can or a flat disc.
    Cylinder {
        radius: f64,
        half_height: f64,
    },
    /// The half-space `normal . p <= offset` (static colliders only; the
    /// pose is ignored).
    Plane {
        normal: Vec3,
        offset: f64,
    },
}

impl Shape {
    /// Radius of a sphere around the shape's origin that contains it.
    pub fn bounding_radius(&self) -> f64 {
        match *self {
            Shape::Sphere { radius } => radius,
            Shape::Box { half } => half.length(),
            Shape::Cylinder {
                radius,
                half_height,
            } => (radius * radius + half_height * half_height).sqrt(),
            Shape::Plane { .. } => f64::INFINITY,
        }
    }

    /// Inertia tensor about the centre for a solid of the given mass.
    pub fn inertia(&self, mass: f64) -> Mat3 {
        match *self {
            Shape::Sphere { radius } => {
                Mat3::diagonal(Vec3::new(1.0, 1.0, 1.0) * (0.4 * mass * radius * radius))
            }
            Shape::Box { half } => {
                let (x, y, z) = (2.0 * half.x, 2.0 * half.y, 2.0 * half.z);
                let k = mass / 12.0;
                Mat3::diagonal(Vec3::new(
                    k * (y * y + z * z),
                    k * (x * x + z * z),
                    k * (x * x + y * y),
                ))
            }
            Shape::Cylinder {
                radius,
                half_height,
            } => {
                let r2 = radius * radius;
                let over = mass * (0.25 * r2 + half_height * half_height / 3.0);
                Mat3::diagonal(Vec3::new(over, over, 0.5 * mass * r2))
            }
            Shape::Plane { .. } => Mat3::ZERO,
        }
    }
}

/// Where a shape is in the world.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose {
    pub pos: Vec3,
    pub rot: Quat,
}

impl Pose {
    pub fn new(pos: Vec3, rot: Quat) -> Pose {
        Pose { pos, rot }
    }

    pub fn to_world(&self, p: Vec3) -> Vec3 {
        self.pos + self.rot.rotate(p)
    }

    pub fn to_local(&self, p: Vec3) -> Vec3 {
        self.rot.rotate_inv(p - self.pos)
    }
}

/// A ray hit: distance along the ray, point and surface normal (unit, facing the ray).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RayHit {
    pub t: f64,
    pub point: Vec3,
    pub normal: Vec3,
}

/// Cast a ray (unit direction) against a posed shape. A ray starting inside
/// a solid does not hit it.
pub fn raycast(shape: &Shape, pose: &Pose, origin: Vec3, dir: Vec3, max_t: f64) -> Option<RayHit> {
    match *shape {
        Shape::Plane { normal, offset } => {
            let denom = normal.dot(dir);
            let dist = normal.dot(origin) - offset;
            if denom >= -1e-12 || dist < 0.0 {
                return None;
            }
            let t = -dist / denom;
            (t <= max_t).then(|| RayHit {
                t,
                point: origin + dir * t,
                normal,
            })
        }
        Shape::Sphere { radius } => {
            let m = origin - pose.pos;
            let b = m.dot(dir);
            let c = m.length_squared() - radius * radius;
            if c < 0.0 || b > 0.0 {
                return None;
            }
            let disc = b * b - c;
            if disc < 0.0 {
                return None;
            }
            let t = -b - disc.sqrt();
            if t > max_t {
                return None;
            }
            let point = origin + dir * t;
            Some(RayHit {
                t,
                point,
                normal: (point - pose.pos).normalized(),
            })
        }
        Shape::Box { half } => {
            let o = pose.to_local(origin);
            let d = pose.rot.rotate_inv(dir);
            let mut t_enter = f64::NEG_INFINITY;
            let mut t_exit = f64::INFINITY;
            let mut axis = 0;
            let mut sign = 0.0;
            for i in 0..3 {
                let (oi, di, hi) = (o.component(i), d.component(i), half.component(i));
                if di.abs() < 1e-12 {
                    if oi.abs() > hi {
                        return None;
                    }
                    continue;
                }
                let mut t0 = (-hi - oi) / di;
                let mut t1 = (hi - oi) / di;
                let mut s = -1.0;
                if t0 > t1 {
                    core::mem::swap(&mut t0, &mut t1);
                    s = 1.0;
                }
                if t0 > t_enter {
                    t_enter = t0;
                    axis = i;
                    sign = s;
                }
                t_exit = t_exit.min(t1);
            }
            if t_enter > t_exit || t_enter < 0.0 || t_enter > max_t {
                return None;
            }
            let mut n = Vec3::ZERO;
            match axis {
                0 => n.x = sign,
                1 => n.y = sign,
                _ => n.z = sign,
            }
            Some(RayHit {
                t: t_enter,
                point: origin + dir * t_enter,
                normal: pose.rot.rotate(n),
            })
        }
        Shape::Cylinder {
            radius,
            half_height,
        } => {
            let o = pose.to_local(origin);
            let d = pose.rot.rotate_inv(dir);
            // When the ray is between the planes of the ends, and when it is
            // within the side's radius.
            let (mut t_enter, mut t_exit) = (f64::NEG_INFINITY, f64::INFINITY);
            let mut n = Vec3::ZERO;
            if d.z.abs() > 1e-12 {
                let s = -d.z.signum();
                t_enter = (s * half_height - o.z) / d.z;
                t_exit = (-s * half_height - o.z) / d.z;
                n.z = s;
            } else if o.z.abs() > half_height {
                return None;
            }
            let a = d.x * d.x + d.y * d.y;
            let b = o.x * d.x + o.y * d.y;
            let c = o.x * o.x + o.y * o.y - radius * radius;
            if a > 1e-24 {
                let disc = b * b - a * c;
                if disc < 0.0 {
                    return None;
                }
                let t = (-b - disc.sqrt()) / a;
                if t > t_enter {
                    t_enter = t;
                    n = Vec3::new(o.x + d.x * t, o.y + d.y * t, 0.0) / radius;
                }
                t_exit = t_exit.min((-b + disc.sqrt()) / a);
            } else if c > 0.0 {
                return None;
            }
            if t_enter > t_exit || t_enter < 0.0 || t_enter > max_t {
                return None;
            }
            Some(RayHit {
                t: t_enter,
                point: origin + dir * t_enter,
                normal: pose.rot.rotate(n),
            })
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rays_hit_planes_boxes_and_spheres_from_outside() {
        let down = Vec3::new(0.0, 0.0, -1.0);
        let plane = Shape::Plane {
            normal: Vec3::Z,
            offset: 0.0,
        };
        let h = raycast(
            &plane,
            &Pose::default(),
            Vec3::new(1.0, 2.0, 3.0),
            down,
            10.0,
        )
        .unwrap();
        assert!((h.t - 3.0).abs() < 1e-12 && h.normal == Vec3::Z);
        assert!(raycast(
            &plane,
            &Pose::default(),
            Vec3::new(0.0, 0.0, -1.0),
            down,
            10.0
        )
        .is_none());
        let bx = Shape::Box {
            half: Vec3::new(1.0, 1.0, 0.5),
        };
        let pose = Pose::new(
            Vec3::new(0.0, 0.0, 1.0),
            Quat::from_roll_pitch_yaw(0.0, 0.0, 0.7),
        );
        let h = raycast(&bx, &pose, Vec3::new(0.2, 0.1, 5.0), down, 10.0).unwrap();
        assert!((h.t - 3.5).abs() < 1e-9 && (h.normal - Vec3::Z).length() < 1e-9);
        assert!(raycast(&bx, &pose, Vec3::new(3.0, 0.0, 5.0), down, 10.0).is_none());
        let sp = Shape::Sphere { radius: 1.0 };
        let h = raycast(&sp, &Pose::default(), Vec3::new(0.0, 0.0, 3.0), down, 10.0).unwrap();
        assert!((h.t - 2.0).abs() < 1e-12);
    }
}
