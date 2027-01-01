//! The world: static colliders and triangle meshes, rigid bodies, cars,
//! and the fixed step.
//!
//! Each step: cars compute their suspension, tyre and drive forces, and
//! what floats takes the water's (in a world with water); bodies take forces
//! and gravity; contacts are found and solved; bodies move.
//! Everything is in a fixed order with buffers kept between steps, so a
//! step allocates nothing once the world has warmed up and the same inputs
//! give the same results.

use crate::boat::{Boat, BoatConfig};
use crate::body::Body;
use crate::car::{Car, CarConfig};
use crate::collide::{collide, ContactPoint};
use crate::math::{Quat, Vec3};
use crate::mesh::TriMesh;
use crate::shape::{raycast, Pose, RayHit, Shape};
use crate::solver::{solve, Contact, Fixed, SolverSettings};
use crate::water::{Floater, Water};

/// A fixed collider: ground, walls, ramps.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StaticCollider {
    pub shape: Shape,
    pub pose: Pose,
    /// Friction and restitution for rigid contacts (bodies sliding on it).
    pub friction: f64,
    pub restitution: f64,
    /// Tyre grip multiplier on this surface (1: the tyres' own grip).
    pub grip: f64,
}

impl StaticCollider {
    pub fn new(shape: Shape, pose: Pose) -> StaticCollider {
        StaticCollider {
            shape,
            pose,
            friction: 0.6,
            restitution: 0.1,
            grip: 1.0,
        }
    }

    /// The infinite ground plane z = 0.
    pub fn ground() -> StaticCollider {
        StaticCollider::new(
            Shape::Plane {
                normal: Vec3::Z,
                offset: 0.0,
            },
            Pose::default(),
        )
    }
}

/// A ray hit in the world: on a static collider (`body` None) or a body.
#[derive(Clone, Copy, Debug)]
pub struct WorldHit {
    pub hit: RayHit,
    pub body: Option<usize>,
    pub grip: f64,
}

/// What doesn't move: simple static colliders and triangle meshes.
#[derive(Clone, Copy, Debug)]
pub struct Ground<'a> {
    pub statics: &'a [StaticCollider],
    pub meshes: &'a [TriMesh],
}

/// The nearest hit along a ray against the ground and bodies (except `skip`).
pub fn raycast_world(
    bodies: &[Body],
    ground: Ground,
    origin: Vec3,
    dir: Vec3,
    max_t: f64,
    skip: Option<usize>,
) -> Option<WorldHit> {
    let mut best: Option<WorldHit> = None;
    let mut reach = max_t;
    for m in ground.meshes {
        if let Some(hit) = m.raycast(origin, dir, reach) {
            reach = hit.t;
            best = Some(WorldHit {
                hit,
                body: None,
                grip: m.grip,
            });
        }
    }
    for s in ground.statics {
        if let Some(hit) = raycast(&s.shape, &s.pose, origin, dir, reach) {
            reach = hit.t;
            best = Some(WorldHit {
                hit,
                body: None,
                grip: s.grip,
            });
        }
    }
    for (j, b) in bodies.iter().enumerate() {
        if Some(j) == skip || !b.enabled {
            continue;
        }
        if let Some(shape) = &b.shape {
            if let Some(hit) = raycast(shape, &b.shape_pose(), origin, dir, reach) {
                reach = hit.t;
                best = Some(WorldHit {
                    hit,
                    body: Some(j),
                    grip: b.friction / 0.6,
                });
            }
        }
    }
    best
}

#[derive(Clone, Debug)]
pub struct World {
    pub gravity: Vec3,
    pub bodies: Vec<Body>,
    pub statics: Vec<StaticCollider>,
    pub meshes: Vec<TriMesh>,
    pub cars: Vec<Car>,
    pub water: Water,
    pub boats: Vec<Boat>,
    pub floaters: Vec<Floater>,
    pub solver: SolverSettings,
    /// Distance at which contacts are reported before the shapes touch.
    pub margin: f64,
    points: Vec<ContactPoint>,
    contacts: Vec<Contact>,
    near: Vec<u32>,
}

impl Default for World {
    fn default() -> World {
        World::new()
    }
}

impl World {
    pub fn new() -> World {
        World {
            gravity: Vec3::new(0.0, 0.0, -9.81),
            bodies: Vec::new(),
            statics: Vec::new(),
            meshes: Vec::new(),
            cars: Vec::new(),
            water: Water::default(),
            boats: Vec::new(),
            floaters: Vec::new(),
            solver: SolverSettings::default(),
            margin: 0.02,
            points: Vec::with_capacity(64),
            contacts: Vec::with_capacity(256),
            near: Vec::with_capacity(256),
        }
    }

    pub fn add_static(&mut self, s: StaticCollider) -> usize {
        self.statics.push(s);
        self.statics.len() - 1
    }

    pub fn add_mesh(&mut self, m: TriMesh) -> usize {
        self.meshes.push(m);
        self.meshes.len() - 1
    }

    pub fn add_body(&mut self, body: Body) -> usize {
        self.bodies.push(body);
        self.bodies.len() - 1
    }

    /// Add a car (and its body) at rest at a position; returns the car index.
    pub fn add_car(&mut self, config: CarConfig, pos: Vec3, rot: Quat) -> usize {
        let mut body = Car::make_body(&config);
        body.pos = pos;
        body.rot = rot;
        body.update_inertia();
        let b = self.add_body(body);
        self.cars.push(Car::new(config, b));
        self.cars.len() - 1
    }

    /// Add a boat (and its body), its engine stopped; returns the boat index.
    pub fn add_boat(&mut self, config: BoatConfig, pos: Vec3, rot: Quat) -> usize {
        let mut body = Boat::make_body(&config);
        body.pos = pos;
        body.rot = rot;
        body.update_inertia();
        let b = self.add_body(body);
        self.boats.push(Boat::new(config, b));
        self.boats.len() - 1
    }

    /// Make a loose body float: its shape is its hull, and `drag` its faces'
    /// drag coefficient (about 1). Asked again, it only changes the drag.
    /// False for a body without a shape of its own volume, and a boat's.
    pub fn float(&mut self, body: usize, drag: f64) -> bool {
        if let Some(f) = self.floaters.iter_mut().find(|f| f.body == body) {
            f.drag = drag;
            return true;
        }
        if self.boats.iter().any(|b| b.body == body) {
            return false;
        }
        let Some(f) = Floater::new(body, &self.bodies[body], drag) else {
            return false;
        };
        self.floaters.push(f);
        true
    }

    /// Advance the world by `dt` seconds.
    pub fn step(&mut self, dt: f64) {
        let ground = Ground {
            statics: &self.statics,
            meshes: &self.meshes,
        };
        for car in &mut self.cars {
            if self.bodies[car.body].enabled {
                car.update(&mut self.bodies, ground, dt);
            }
        }
        if self.water.density > 0.0 {
            let g = -self.gravity.z;
            for boat in &mut self.boats {
                let b = &mut self.bodies[boat.body];
                if b.enabled {
                    boat.update(b, &self.water, g, dt);
                }
            }
            for f in &self.floaters {
                let b = &mut self.bodies[f.body];
                if b.enabled {
                    f.update(b, &self.water, g, dt);
                }
            }
            self.water.time += dt;
        }
        for b in &mut self.bodies {
            b.integrate_velocity(self.gravity, dt);
        }
        self.find_contacts();
        solve(&mut self.bodies, &mut self.contacts, &self.solver, dt);
        for b in &mut self.bodies {
            b.integrate_position(dt);
        }
    }

    fn find_contacts(&mut self) {
        self.contacts.clear();
        let margin = self.margin;
        for i in 0..self.bodies.len() {
            let b = &self.bodies[i];
            let Some(shape) = b.shape else { continue };
            if b.inv_mass == 0.0 || !b.enabled {
                continue;
            }
            let pose = b.shape_pose();
            let radius = shape.bounding_radius() + margin;
            for (k, s) in self.statics.iter().enumerate() {
                if let Shape::Plane { normal, offset } = s.shape {
                    if normal.dot(pose.pos) - offset > radius {
                        continue;
                    }
                } else if (s.pose.pos - pose.pos).length() > radius + s.shape.bounding_radius() {
                    continue;
                }
                self.points.clear();
                collide(&s.shape, &s.pose, &shape, &pose, margin, &mut self.points);
                let friction = (s.friction * b.friction).sqrt();
                let restitution = s.restitution.max(b.restitution);
                for p in &self.points {
                    let mut c = Contact::new(None, i, *p, friction, restitution);
                    c.fixed = Fixed::Static(k);
                    self.contacts.push(c);
                }
            }
            if let Shape::Box { half } = shape {
                for (k, m) in self.meshes.iter().enumerate() {
                    self.points.clear();
                    m.collide_box(half, &pose, margin, &mut self.near, &mut self.points);
                    let friction = (m.friction * b.friction).sqrt();
                    let restitution = m.restitution.max(b.restitution);
                    for p in &self.points {
                        let mut c = Contact::new(None, i, *p, friction, restitution);
                        c.fixed = Fixed::Mesh(k);
                        self.contacts.push(c);
                    }
                }
            }
            for j in (i + 1)..self.bodies.len() {
                let o = &self.bodies[j];
                let Some(other) = o.shape else { continue };
                if !o.enabled {
                    continue;
                }
                if b.group != 0 && b.group == o.group {
                    continue;
                }
                let opose = o.shape_pose();
                if (opose.pos - pose.pos).length() > radius + other.bounding_radius() {
                    continue;
                }
                self.points.clear();
                collide(&shape, &pose, &other, &opose, margin, &mut self.points);
                let friction = (o.friction * b.friction).sqrt();
                let restitution = o.restitution.max(b.restitution);
                for p in &self.points {
                    self.contacts
                        .push(Contact::new(Some(i), j, *p, friction, restitution));
                }
            }
        }
    }

    /// The contacts of the last step, in the order they were found. Their
    /// points and depths are where things were before that step moved them.
    pub fn contacts(&self) -> &[Contact] {
        &self.contacts
    }

    /// Number of contacts found in the last step.
    pub fn contact_count(&self) -> usize {
        self.contacts.len()
    }
}
