//! Open water: one surface with waves and a current, and what floats in it.
//!
//! The water lies everywhere under its surface, so dry land is whatever
//! stands above it. Only bodies given a hull feel it: loose ones here
//! (`Floater`: buoys, logs, barrels) and boats in `boat`. Cars do not.

use crate::body::Body;
use crate::math::{clamp, Vec3};
use crate::shape::Shape;

const TAU: f64 = 2.0 * core::f64::consts::PI;

/// A train of waves, all of one length, on deep water.
#[derive(Clone, Copy, Debug)]
pub struct Wave {
    /// From the still surface to a crest, m.
    pub amplitude: f64,
    /// What the phase grows by per metre along x and y.
    kx: f64,
    ky: f64,
    /// Which way it runs (unit vector).
    dir: (f64, f64),
    /// What the phase falls by per second, over water at rest.
    omega: f64,
    phase: f64,
}

/// The surface at one place: how high it is and how its water moves.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Surface {
    pub height: f64,
    pub velocity: Vec3,
}

#[derive(Clone, Debug)]
pub struct Water {
    /// Height of the still surface, m.
    pub level: f64,
    /// kg/m3; 0: there is no water.
    pub density: f64,
    /// Speed of the water along x and y, m/s. It carries the waves too.
    pub current: (f64, f64),
    /// Seconds the waves have run for. The surface depends on nothing else,
    /// so setting it puts the waves back where they were.
    pub time: f64,
    pub waves: Vec<Wave>,
}

impl Default for Water {
    fn default() -> Water {
        Water {
            level: 0.0,
            density: 0.0,
            current: (0.0, 0.0),
            time: 0.0,
            waves: Vec::new(),
        }
    }
}

impl Water {
    /// Adds waves running towards `heading` (rad, anticlockwise from x).
    /// Their speed follows from their length and gravity, as on deep water.
    pub fn add_wave(
        &mut self,
        amplitude: f64,
        length: f64,
        heading: f64,
        phase: f64,
        gravity: f64,
    ) {
        let k = TAU / length.max(0.01);
        let (s, c) = heading.sin_cos();
        self.waves.push(Wave {
            amplitude,
            kx: k * c,
            ky: k * s,
            dir: (c, s),
            omega: (gravity * k).sqrt(),
            phase,
        });
    }

    /// The surface over a point of the plane.
    pub fn surface(&self, x: f64, y: f64) -> Surface {
        let mut height = self.level;
        let mut velocity = Vec3::new(self.current.0, self.current.1, 0.0);
        let x = x - self.current.0 * self.time;
        let y = y - self.current.1 * self.time;
        for w in &self.waves {
            let (s, c) = (w.kx * x + w.ky * y - w.omega * self.time + w.phase).sin_cos();
            let speed = w.amplitude * w.omega;
            height += w.amplitude * c;
            velocity += Vec3::new(w.dir.0 * speed * c, w.dir.1 * speed * c, speed * s);
        }
        Surface { height, velocity }
    }
}

/// An upright block of a hull, in the body frame: what each floats and is
/// pushed by is worked out on its own.
#[derive(Clone, Copy, Debug)]
pub struct Cell {
    pub centre: Vec3,
    /// Full extents.
    pub size: Vec3,
}

/// How deep a cell is in the water.
#[derive(Clone, Copy, Debug)]
pub struct Dip {
    /// The share of it under water, 0 to 1.
    pub share: f64,
    /// From the body's centre of mass to the middle of that share (world).
    pub arm: Vec3,
    pub surface: Surface,
}

/// A body's axes in the world.
#[derive(Clone, Copy, Debug)]
pub struct Axes {
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
}

impl Axes {
    pub fn of(b: &Body) -> Axes {
        Axes {
            x: b.rot.rotate(Vec3::X),
            y: b.rot.rotate(Vec3::Y),
            z: b.rot.rotate(Vec3::Z),
        }
    }

    pub fn to_world(&self, v: Vec3) -> Vec3 {
        self.x * v.x + self.y * v.y + self.z * v.z
    }

    pub fn to_body(&self, v: Vec3) -> Vec3 {
        Vec3::new(self.x.dot(v), self.y.dot(v), self.z.dot(v))
    }
}

impl Cell {
    /// Exact for a cell lying square to a flat surface; between, the share
    /// grows evenly from its lowest corner to its highest.
    pub fn dip(&self, water: &Water, b: &Body, axes: &Axes) -> Dip {
        let arm = axes.to_world(self.centre);
        let p = b.pos + arm;
        let surface = water.surface(p.x, p.y);
        let (ex, ey, ez) = (
            self.size.x * axes.x.z,
            self.size.y * axes.y.z,
            self.size.z * axes.z.z,
        );
        let tall = ex.abs() + ey.abs() + ez.abs();
        let share = clamp((surface.height - p.z) / tall + 0.5, 0.0, 1.0);
        let down = (axes.x * ex + axes.y * ey + axes.z * ez) * (0.5 * (1.0 - share));
        Dip {
            share,
            arm: arm - down,
            surface,
        }
    }
}

/// The most a drag may take of a cell's speed in a step, as a coefficient in
/// N per m/s: light things in fast water stop against it, never bounce off.
pub fn most_drag(mass: f64, cells: usize, dt: f64) -> f64 {
    0.5 * mass / (cells as f64 * dt)
}

/// What a loose body bobbing slowly feels: a speed, over the root of gravity
/// times its size, added to its own in its drag.
const BOB: f64 = 0.5;

/// A loose body that floats.
#[derive(Clone, Debug)]
pub struct Floater {
    pub body: usize,
    /// Drag coefficient of its faces.
    pub drag: f64,
    /// A ball: how it is turned makes no difference to the water.
    round: bool,
    cells: Vec<Cell>,
}

impl Floater {
    /// A floater filling a body's shape: 2 x 2 x 2 blocks of the shape's own
    /// volume. None for a shape without one.
    pub fn new(body: usize, b: &Body, drag: f64) -> Option<Floater> {
        let pi = core::f64::consts::PI;
        let shape = b.shape?;
        let half = match shape {
            Shape::Box { half } => half,
            Shape::Sphere { radius } => {
                let h = radius * (pi / 6.0).cbrt();
                Vec3::new(h, h, h)
            }
            Shape::Cylinder {
                radius,
                half_height,
            } => {
                let h = radius * 0.5 * pi.sqrt();
                Vec3::new(h, h, half_height)
            }
            _ => return None,
        };
        let mut cells = Vec::with_capacity(8);
        for i in 0..8 {
            let side = |bit: usize| if i >> bit & 1 == 0 { -0.5 } else { 0.5 };
            let at = Vec3::new(half.x * side(0), half.y * side(1), half.z * side(2));
            cells.push(Cell {
                centre: b.shape_offset + b.shape_rot.rotate(at),
                size: half,
            });
        }
        Some(Floater {
            body,
            drag,
            round: matches!(shape, Shape::Sphere { .. }),
            cells,
        })
    }

    /// Adds what the water does to the body for the next step.
    pub fn update(&self, b: &mut Body, water: &Water, gravity: f64, dt: f64) {
        let axes = if self.round {
            Axes {
                x: Vec3::X,
                y: Vec3::Y,
                z: Vec3::Z,
            }
        } else {
            Axes::of(b)
        };
        let most = most_drag(b.mass, self.cells.len(), dt);
        let (mut force, mut torque, mut under) = (Vec3::ZERO, Vec3::ZERO, 0.0);
        for cell in &self.cells {
            let dip = cell.dip(water, b, &axes);
            if dip.share <= 0.0 {
                continue;
            }
            let s = cell.size;
            let displaced = water.density * s.x * s.y * s.z * dip.share;
            let v = axes.to_body(b.point_velocity(b.pos + dip.arm) - dip.surface.velocity);
            // Each face of the body is shared by the two cells behind it.
            let bob = BOB * (gravity * s.z).max(0.0).sqrt();
            let c = 0.25 * water.density * self.drag * dip.share * (v.length() + bob);
            let drag = Vec3::new(
                -v.x * (c * s.y * s.z).min(most),
                -v.y * (c * s.x * s.z).min(most),
                -v.z * (c * s.x * s.y).min(most),
            );
            let f = Vec3::Z * (displaced * gravity) + axes.to_world(drag);
            force += f;
            torque += dip.arm.cross(f);
            under += displaced;
        }
        // It moves half as much water again as it displaces along with it, so
        // what pushes it, its weight too, moves it by that much less.
        let share = b.mass / (b.mass + 0.5 * under);
        b.force += force * share + Vec3::Z * (b.mass * gravity * (1.0 - share));
        b.torque += torque * share;
    }
}
