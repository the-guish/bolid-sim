//! Rigid bodies.

use crate::math::{Mat3, Quat, Vec3};
use crate::shape::{Pose, Shape};

/// A dynamic rigid body. Its position is that of its centre of mass and its
/// inertia is about the centre of mass, in the body frame.
#[derive(Clone, Debug)]
pub struct Body {
    pub mass: f64,
    pub inv_mass: f64,
    pub inertia: Mat3,
    pub inv_inertia: Mat3,
    pub pos: Vec3,
    pub rot: Quat,
    pub vel: Vec3,
    pub ang_vel: Vec3,
    /// Forces and torques gathered for the next step (world frame).
    pub force: Vec3,
    pub torque: Vec3,
    /// Collision shape, placed at `shape_offset` / `shape_rot` in the body frame.
    pub shape: Option<Shape>,
    pub shape_offset: Vec3,
    pub shape_rot: Quat,
    pub friction: f64,
    pub restitution: f64,
    /// Bodies in the same non-zero group do not collide with each other.
    pub group: u32,
    /// A disabled body takes no part in the world: no forces, contacts or motion.
    pub enabled: bool,
    pub(crate) inv_inertia_world: Mat3,
}

impl Body {
    pub fn new(mass: f64, inertia: Mat3) -> Body {
        let mut b = Body {
            mass,
            inv_mass: 0.0,
            inertia,
            inv_inertia: Mat3::ZERO,
            pos: Vec3::ZERO,
            rot: Quat::IDENTITY,
            vel: Vec3::ZERO,
            ang_vel: Vec3::ZERO,
            force: Vec3::ZERO,
            torque: Vec3::ZERO,
            shape: None,
            shape_offset: Vec3::ZERO,
            shape_rot: Quat::IDENTITY,
            friction: 0.6,
            restitution: 0.1,
            group: 0,
            enabled: true,
            inv_inertia_world: Mat3::ZERO,
        };
        b.set_mass(mass, inertia);
        b
    }

    /// A solid body filling `shape`, of the given mass.
    pub fn solid(shape: Shape, mass: f64) -> Body {
        let mut b = Body::new(mass, shape.inertia(mass));
        b.shape = Some(shape);
        b
    }

    pub fn set_mass(&mut self, mass: f64, inertia: Mat3) {
        self.mass = mass;
        self.inertia = inertia;
        self.inv_mass = if mass > 0.0 { 1.0 / mass } else { 0.0 };
        self.inv_inertia = inertia.inverse();
        self.update_inertia();
    }

    pub(crate) fn update_inertia(&mut self) {
        self.inv_inertia_world = self.inv_inertia.rotated(&self.rot.to_mat3());
    }

    pub fn inv_inertia_world(&self) -> &Mat3 {
        &self.inv_inertia_world
    }

    pub fn pose(&self) -> Pose {
        Pose::new(self.pos, self.rot)
    }

    pub fn shape_pose(&self) -> Pose {
        Pose::new(
            self.pos + self.rot.rotate(self.shape_offset),
            self.rot * self.shape_rot,
        )
    }

    /// Velocity of a world point moving with the body.
    pub fn point_velocity(&self, p: Vec3) -> Vec3 {
        self.vel + self.ang_vel.cross(p - self.pos)
    }

    pub fn add_force_at(&mut self, f: Vec3, p: Vec3) {
        self.force += f;
        self.torque += (p - self.pos).cross(f);
    }

    pub fn apply_impulse_at(&mut self, j: Vec3, p: Vec3) {
        self.vel += j * self.inv_mass;
        self.ang_vel += self.inv_inertia_world.mul_vec((p - self.pos).cross(j));
    }

    /// Velocities from forces and gravity over `dt`. The turning of a body
    /// whose inertia differs by axis (the gyroscopic part) comes with the
    /// rotation, in `integrate_position`.
    pub(crate) fn integrate_velocity(&mut self, gravity: Vec3, dt: f64) {
        if self.inv_mass == 0.0 || !self.enabled {
            self.force = Vec3::ZERO;
            self.torque = Vec3::ZERO;
            return;
        }
        self.vel += (gravity + self.force * self.inv_mass) * dt;
        self.ang_vel += self.inv_inertia_world.mul_vec(self.torque) * dt;
        self.force = Vec3::ZERO;
        self.torque = Vec3::ZERO;
    }

    /// Moves and turns the body over `dt`, keeping its angular momentum: it
    /// turns at the angular velocity that momentum gives halfway through the
    /// step, so a body tumbling freely neither gains nor loses spin.
    pub(crate) fn integrate_position(&mut self, dt: f64) {
        if self.inv_mass == 0.0 || !self.enabled {
            return;
        }
        self.pos += self.vel * dt;
        let momentum = self
            .inertia
            .rotated(&self.rot.to_mat3())
            .mul_vec(self.ang_vel);
        let start = self.rot;
        self.rot = start.integrate(self.ang_vel, 0.5 * dt);
        self.update_inertia();
        let halfway = self.inv_inertia_world.mul_vec(momentum);
        self.rot = start.integrate(halfway, dt);
        self.update_inertia();
        self.ang_vel = self.inv_inertia_world.mul_vec(momentum);
    }

    pub fn is_finite(&self) -> bool {
        self.pos.is_finite()
            && self.rot.is_finite()
            && self.vel.is_finite()
            && self.ang_vel.is_finite()
    }
}
