//! Motorboats: a planing hull and a steerable drive at its stern.
//!
//! The bottom is cut into strips along the hull and cells along each strip.
//! Every cell floats by how deep it is, and is pushed along its own normal
//! by the water it runs into, most at the front of the wetted length, as on
//! a planing plate. Trim, the hump on the way to planing, leaning into turns
//! and slamming come out of that. The lift and the resistance are held to
//! Savitsky's planing equations in `tests/boat.rs`.
//!
//! The drive is an engine geared to a propeller, below and behind the
//! transom. Steering and trim turn the whole of it, so there is little
//! steering without throttle, and the propeller loses its grip out of the
//! water.

use crate::body::Body;
use crate::config::SetError;
use crate::math::{clamp, interp, Mat3, Vec3};
use crate::shape::Shape;
use crate::water::{most_drag, Axes, Cell, Water};

const STATIONS: usize = 10;
const STRIPS: usize = 4;
const AIR: f64 = 1.2; // kg/m3
const TAU: f64 = 2.0 * core::f64::consts::PI;

/// Dynamic lift of a flat plate of one beam's width: per radian of trim and
/// root of the wetted length in beams.
const PLATE_LIFT: f64 = 0.6;
/// How much of it is lost per radian of deadrise.
const DEADRISE_LOSS: f64 = 0.8;
/// How much more a bottom moving up or down is held back than its speed into
/// the water says: it stands for the water the hull carries with it. Without
/// it a planing hull pitches up and down by itself.
const PLUNGE: f64 = 1.5;
/// How much more than an even share of the steadying a cell may do: at speed
/// only a few of them carry the boat.
const LEADING: f64 = 8.0;
/// Drag of the bottom pushed square through the water.
const SQUARE_DRAG: f64 = 1.0;
/// Damping of a hull bobbing at rest, by the waves it sends out, over the
/// density, the area and the root of gravity times the beam.
const RADIATION: f64 = 0.15;
/// The share of its buoyancy a hull keeps once the water leaves its transom.
const PLANING_BUOYANCY: f64 = 0.3;
/// Drag of the hull's sides pushed square through the water.
const SIDE_SQUARE: f64 = 0.8;
/// Drag of the transom: dragged along before planing, and going astern.
const TRANSOM_AHEAD: f64 = 0.15;
const TRANSOM_ASTERN: f64 = 1.0;
/// Side force of the drive's leg per radian, and the angle (rad) past which it
/// grows no more: air gets to it.
const LEG_LIFT: f64 = 2.0;
const LEG_STALL: f64 = 0.15;
/// The lean (rad) up to which the righting aid does nothing.
const UPRIGHT: f64 = 0.5;
/// Engine torque over that of its rated power and speed, by speed over the
/// rated one: the limiter cuts it just above.
const TORQUE: [(f64, f64); 6] = [
    (0.0, 0.7),
    (0.4, 1.0),
    (0.75, 1.12),
    (1.0, 1.0),
    (1.04, 0.95),
    (1.08, 0.0),
];
/// Torque a closed throttle brakes with, over the rated torque.
const ENGINE_BRAKE: f64 = 0.1;

#[derive(Clone, Debug, PartialEq)]
pub struct BoatConfig {
    pub mass: f64,
    /// Roll, pitch and yaw inertia, kg m2; 0: from the mass and the size.
    pub inertia: Vec3,
    /// Length and beam of the bottom, m.
    pub length: f64,
    pub beam: f64,
    /// Keel to deck, m.
    pub depth: f64,
    /// Angle of the V of the bottom, rad.
    pub deadrise: f64,
    /// Where the bow begins to rise and narrow, as a share of the length.
    pub bow_start: f64,
    /// How high the keel is at the tip of the bow, as a share of the depth.
    pub bow_rise: f64,
    /// The centre of mass: ahead of the transom and above the keel, m.
    pub com_x: f64,
    pub com_z: f64,
    /// Friction coefficient of the wetted bottom.
    pub skin_friction: f64,
    /// Side force of the hull per radian of drift: chines and strakes.
    pub side_grip: f64,
    /// Drag area in air, m2.
    pub air_drag: f64,
    pub body_friction: f64,
    pub body_restitution: f64,
    /// Engine: W, and the speed it gives it at.
    pub power: f64,
    pub power_rpm: f64,
    pub idle_rpm: f64,
    /// Engine turns per turn of the propeller.
    pub gear_ratio: f64,
    /// Engine, gears and propeller, as the propeller feels them, kg m2.
    pub drive_inertia: f64,
    /// Propeller, m; `reverse` is the share of its thrust it has astern.
    pub prop_diameter: f64,
    pub prop_pitch: f64,
    pub reverse: f64,
    /// Propeller shaft: behind the transom and below the keel, m.
    pub drive_back: f64,
    pub drive_below: f64,
    /// Side area of the leg in the water and its drag area, m2.
    pub leg_area: f64,
    pub leg_drag: f64,
    /// The drive's turn at full steering and full trim, rad.
    pub max_steer: f64,
    pub max_trim: f64,
    /// A game's aid and not physics: how hard a boat that leans more than
    /// `UPRIGHT` is turned back, upside down too, over its weight times its
    /// beam. 0: none, and full steering at speed in waves can roll it over.
    pub righting: f64,
}

impl Default for BoatConfig {
    /// A 6.5 m sports boat of 1100 kg and 150 kW.
    fn default() -> BoatConfig {
        BoatConfig {
            mass: 1100.0,
            inertia: Vec3::ZERO,
            length: 6.5,
            beam: 2.0,
            depth: 0.9,
            deadrise: 0.35,
            bow_start: 0.5,
            bow_rise: 0.8,
            com_x: 2.4,
            com_z: 0.4,
            skin_friction: 0.0025,
            side_grip: 1.0,
            air_drag: 0.9,
            body_friction: 0.3,
            body_restitution: 0.3,
            power: 150e3,
            power_rpm: 5800.0,
            idle_rpm: 700.0,
            gear_ratio: 1.75,
            drive_inertia: 0.5,
            prop_diameter: 0.37,
            prop_pitch: 0.52,
            reverse: 0.6,
            drive_back: 0.3,
            drive_below: 0.15,
            leg_area: 0.06,
            leg_drag: 0.0008,
            max_steer: 0.52,
            max_trim: 0.17,
            righting: 1.0,
        }
    }
}

impl BoatConfig {
    /// Set one value by its field's name; `index` is the axis of `inertia`.
    pub fn set(&mut self, key: &str, index: usize, value: f64) -> Result<(), SetError> {
        let field = match key {
            "inertia" => match index {
                0 => &mut self.inertia.x,
                1 => &mut self.inertia.y,
                2 => &mut self.inertia.z,
                _ => return Err(SetError::BadIndex),
            },
            "mass" => &mut self.mass,
            "length" => &mut self.length,
            "beam" => &mut self.beam,
            "depth" => &mut self.depth,
            "deadrise" => &mut self.deadrise,
            "bow_start" => &mut self.bow_start,
            "bow_rise" => &mut self.bow_rise,
            "com_x" => &mut self.com_x,
            "com_z" => &mut self.com_z,
            "skin_friction" => &mut self.skin_friction,
            "side_grip" => &mut self.side_grip,
            "air_drag" => &mut self.air_drag,
            "body_friction" => &mut self.body_friction,
            "body_restitution" => &mut self.body_restitution,
            "power" => &mut self.power,
            "power_rpm" => &mut self.power_rpm,
            "idle_rpm" => &mut self.idle_rpm,
            "gear_ratio" => &mut self.gear_ratio,
            "drive_inertia" => &mut self.drive_inertia,
            "prop_diameter" => &mut self.prop_diameter,
            "prop_pitch" => &mut self.prop_pitch,
            "reverse" => &mut self.reverse,
            "drive_back" => &mut self.drive_back,
            "drive_below" => &mut self.drive_below,
            "leg_area" => &mut self.leg_area,
            "leg_drag" => &mut self.leg_drag,
            "max_steer" => &mut self.max_steer,
            "max_trim" => &mut self.max_trim,
            "righting" => &mut self.righting,
            _ => return Err(SetError::UnknownKey),
        };
        *field = value;
        Ok(())
    }
}

/// What the driver does.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BoatInputs {
    /// -1 to 1, positive turning left.
    pub steering: f64,
    /// -1 (full astern) to 1 (full ahead); 0 is neutral.
    pub throttle: f64,
    /// -1 (drive in, bow down) to 1 (drive out, bow up).
    pub trim: f64,
}

/// One cell of the bottom: its block, and which way its bottom looks.
#[derive(Clone, Copy, Debug)]
struct Panel {
    cell: Cell,
    normal: Vec3,
}

#[derive(Clone, Debug)]
pub struct Boat {
    pub config: BoatConfig,
    pub body: usize,
    pub inputs: BoatInputs,
    /// Turns of the propeller per second, negative astern.
    pub spin: f64,
    /// From the last step: the propeller's thrust (N, negative astern) and
    /// the share of it under water.
    pub thrust: f64,
    pub immersion: f64,
    /// From the last step: the share of the bottom that is wet (0: in the
    /// air), and the wetted length along the keel, m.
    pub wet: f64,
    pub wet_length: f64,
    /// Strip by strip, each from the bow to the stern.
    panels: Vec<Panel>,
}

impl Boat {
    pub fn make_body(c: &BoatConfig) -> Body {
        let or = |given: f64, a: f64, b: f64| {
            if given > 0.0 {
                given
            } else {
                c.mass * (a * a + b * b)
            }
        };
        // Radii of gyration: a quarter of the length, a third of the beam.
        let (long, wide, high) = (0.25 * c.length, 0.33 * c.beam, 0.25 * c.depth);
        let inertia = Mat3::diagonal(Vec3::new(
            or(c.inertia.x, wide, high),
            or(c.inertia.y, long, high),
            or(c.inertia.z, long, wide),
        ));
        let mut b = Body::new(c.mass, inertia);
        b.shape = Some(Shape::Box {
            half: Vec3::new(c.length, c.beam, c.depth) * 0.5,
        });
        b.shape_offset = Vec3::new(0.5 * c.length - c.com_x, 0.0, 0.5 * c.depth - c.com_z);
        b.friction = c.body_friction;
        b.restitution = c.body_restitution;
        b
    }

    pub fn new(config: BoatConfig, body: usize) -> Boat {
        let c = &config;
        let long = c.length / STATIONS as f64;
        let rise = c.bow_rise * c.depth;
        let bow = (c.length * (1.0 - c.bow_start)).max(1e-6);
        let mut panels = Vec::with_capacity(STATIONS * STRIPS);
        for j in 0..STRIPS {
            let across = (j as f64 + 0.5) / STRIPS as f64 - 0.5;
            for i in (0..STATIONS).rev() {
                let x = (i as f64 + 0.5) * long;
                let s = clamp((x - c.bow_start * c.length) / bow, 0.0, 1.0);
                let beam = c.beam * (1.0 - s * s).sqrt();
                let y = across * beam;
                let vee = c.deadrise.tan();
                let bottom = (rise * s * s + y.abs() * vee).min(0.95 * c.depth);
                panels.push(Panel {
                    cell: Cell {
                        centre: Vec3::new(x - c.com_x, y, 0.5 * (bottom + c.depth) - c.com_z),
                        size: Vec3::new(long, beam / STRIPS as f64, c.depth - bottom),
                    },
                    normal: Vec3::new(2.0 * rise * s / bow, across.signum() * vee, -1.0)
                        .normalized(),
                });
            }
        }
        Boat {
            config,
            body,
            inputs: BoatInputs::default(),
            spin: 0.0,
            thrust: 0.0,
            immersion: 0.0,
            wet: 0.0,
            wet_length: 0.0,
            panels,
        }
    }

    pub fn rpm(&self) -> f64 {
        (self.spin.abs() * self.config.gear_ratio * 60.0).max(self.config.idle_rpm)
    }

    /// Adds what the water, the air and the drive do to the boat's body for
    /// the next step.
    pub fn update(&mut self, b: &mut Body, water: &Water, gravity: f64, dt: f64) {
        b.force += b.vel * (-0.5 * AIR * self.config.air_drag * b.vel.length());
        let axes = Axes::of(b);
        self.push_hull(b, water, &axes, gravity, dt);
        self.push_drive(b, water, &axes, dt);
        let lean = axes.y.z.atan2(axes.z.z);
        let over = (lean.abs() - UPRIGHT).min(1.0);
        if over > 0.0 {
            let c = &self.config;
            let most = c.righting * c.mass * gravity * c.beam * over;
            let rate = b.ang_vel.dot(axes.x);
            b.torque += axes.x * (-most * (lean.signum() + 0.3 * rate));
        }
    }

    fn push_hull(&mut self, b: &mut Body, water: &Water, axes: &Axes, gravity: f64, dt: f64) {
        let c = &self.config;
        let half_rho = 0.5 * water.density;
        let most = most_drag(b.mass, self.panels.len(), dt);
        let long = c.length / STATIONS as f64;
        let flow = b.vel - water.surface(b.pos.x, b.pos.y).velocity;
        // How far the water has left the transom: none at walking pace, all
        // of it when planing.
        let ahead = flow.dot(axes.x);
        let froude = ahead / (gravity * c.beam).max(1e-6).sqrt();
        let t = clamp(froude - 0.5, 0.0, 1.0);
        let dry = t * t * (3.0 - 2.0 * t);
        let plate = half_rho * PLATE_LIFT * (1.0 - DEADRISE_LOSS * c.deadrise) * c.beam.sqrt();
        let radiate = water.density * RADIATION * (gravity * c.beam).max(0.0).sqrt();
        let mut deepest = [0.0_f64; STATIONS];
        let mut level = [Vec3::ZERO; STATIONS];
        let (mut wet_area, mut area) = (0.0, 0.0);
        self.wet_length = 0.0;
        for strip in self.panels.chunks(STATIONS) {
            let mut run = 0.0; // wetted length ahead of the cell
            let mut longest: f64 = 0.0;
            for (i, panel) in strip.iter().enumerate() {
                let size = panel.cell.size;
                let plan = size.x * size.y;
                area += plan;
                let dip = panel.cell.dip(water, b, axes);
                if dip.share <= 0.0 {
                    run = 0.0;
                    continue;
                }
                let n = axes.to_world(panel.normal);
                let weight = water.density * gravity * plan * size.z * dip.share;
                let dry = if n.z < 0.0 { dry } else { 0.0 };
                let lift = Vec3::Z * (weight * (1.0 - dry)) - n * (weight * dry * PLANING_BUOYANCY);
                b.add_force_at(lift, b.pos + dip.arm);
                if dip.share * size.z > deepest[i] {
                    deepest[i] = dip.share * size.z;
                    level[i] = dip.surface.velocity;
                }

                // The bottom of the cell, and how much of it is wet.
                let centre = panel.cell.centre;
                let p =
                    b.pos + axes.to_world(Vec3::new(centre.x, centre.y, centre.z - 0.5 * size.z));
                let band = size.x * axes.x.z.abs() + size.y * (axes.y.z.abs() + c.deadrise) + 0.01;
                let wet = clamp((dip.surface.height - p.z) / band + 0.5, 0.0, 1.0);
                // (its after part, where the bow comes out of the water)
                let p = if wet < 1.0 && axes.x.z > 0.0 {
                    p - axes.x * (0.5 * size.x * (1.0 - wet))
                } else {
                    p
                };
                let v = b.point_velocity(p) - dip.surface.velocity;
                let into = v.dot(n);
                let along = v.dot(axes.x);
                let front: f64 = run;
                run = if wet > 0.0 { run + size.x * wet } else { 0.0 };
                longest = longest.max(run);
                wet_area += plan * wet;
                // Pushed by the water it runs into; the water lets go of a
                // bottom that leaves it, all but at walking pace.
                let mut push =
                    plan * wet * (half_rho * SQUARE_DRAG * into.abs() + radiate * (1.0 - dry));
                let plunge = into + PLUNGE * v.z * n.z;
                let mut plane = 0.0;
                if plunge > 0.0 {
                    plane = plate * along.max(0.0) * size.y * (run.sqrt() - front.sqrt()).max(0.0);
                } else {
                    push *= 1.0 - dry;
                }
                let skin = half_rho * c.skin_friction * plan * wet * v.length();
                let slide = v - n * into;
                b.add_force_at(
                    n * (-into * push.min(most) - plunge * plane.min(LEADING * most))
                        - slide * skin.min(most),
                    p,
                );
                if i == STATIONS - 1 {
                    let drag = if along > 0.0 {
                        TRANSOM_AHEAD * (1.0 - dry)
                    } else {
                        TRANSOM_ASTERN
                    };
                    let face = half_rho * drag * size.y * size.z * dip.share * along.abs();
                    b.add_force_at(axes.x * (-along * face.min(most)), b.pos + dip.arm);
                }
            }
            self.wet_length = self.wet_length.max(longest);
        }
        self.wet = wet_area / area;
        // The sides, station by station, against drifting and turning.
        for (i, &deep) in deepest.iter().enumerate() {
            if deep <= 0.0 {
                continue;
            }
            let x = c.length - (i as f64 + 0.5) * long - c.com_x;
            let centre = self.panels[i + STATIONS].cell;
            let z = centre.centre.z - 0.5 * centre.size.z + 0.5 * deep;
            let p = b.pos + axes.to_world(Vec3::new(x, 0.0, z));
            let v = b.point_velocity(p) - level[i];
            let side = v.dot(axes.y);
            let grip = c.side_grip * v.dot(axes.x).abs() + SIDE_SQUARE * side.abs();
            let push = (half_rho * long * deep * grip).min(most * STRIPS as f64);
            b.add_force_at(axes.y * (-side * push), p);
        }
    }

    fn push_drive(&mut self, b: &mut Body, water: &Water, axes: &Axes, dt: f64) {
        let c = &self.config;
        let (ss, cs) = (clamp(self.inputs.steering, -1.0, 1.0) * c.max_steer).sin_cos();
        let (st, ct) = (clamp(self.inputs.trim, -1.0, 1.0) * c.max_trim).sin_cos();
        // The way the propeller pushes, and across the leg.
        let shaft = axes.to_world(Vec3::new(cs * ct, -ss, -cs * st));
        let across = axes.to_world(Vec3::new(ss, cs, 0.0));
        let p = b.pos
            + axes.to_world(Vec3::new(
                -c.com_x - c.drive_back,
                0.0,
                -c.com_z - c.drive_below,
            ));
        let surface = water.surface(p.x, p.y);
        let d = c.prop_diameter;
        self.immersion = clamp((surface.height - p.z) / d + 0.5, 0.0, 1.0);
        let rho = water.density * self.immersion;
        let v = b.point_velocity(p) - surface.velocity;
        let along = v.dot(shaft);

        // The leg steers the boat a little by itself, and holds it straight.
        let speed = v.length();
        let side = v.dot(across);
        let drift = clamp(side, -LEG_STALL * speed, LEG_STALL * speed);
        let leg = (0.5 * rho * LEG_LIFT * c.leg_area * speed).min(0.25 * b.mass / dt);
        let drag = (0.5 * rho * c.leg_drag * speed).min(0.25 * b.mass / dt);
        b.add_force_at(across * (-drift * leg) - v * drag, p);

        // The propeller: thrust and torque fall in a straight line with the
        // speed it advances at, as on an open water chart.
        let ratio = c.prop_pitch / d;
        let n = self.spin;
        let grip = |n: f64, zero: f64| rho * d * d * d * n.abs() * (d * n - along / (zero * ratio));
        let thrust = 0.42 * ratio * grip(n, 1.08);
        self.thrust = if n < 0.0 { c.reverse * thrust } else { thrust };
        b.add_force_at(shaft * self.thrust, p);

        // How fast the engine and the water change the propeller's speed.
        let throttle = clamp(self.inputs.throttle, -1.0, 1.0);
        let rated = c.power * 60.0 / (TAU * c.power_rpm);
        let gain = |n: f64| {
            let speed = n.abs() * c.gear_ratio * 60.0 / c.power_rpm;
            // Against a propeller still turning the other way it pulls fully.
            let pull = if n * throttle < 0.0 {
                1.0
            } else {
                interp(&TORQUE, speed)
            };
            let brake = ENGINE_BRAKE * (1.0 - throttle.abs()) * n / (n.abs() + 2.0);
            let engine = rated * c.gear_ratio * (throttle * pull - brake);
            let torque = 0.06 * ratio * ratio * d * grip(n, 1.2);
            (engine - torque) / (TAU * c.drive_inertia)
        };
        // A large propeller, and the limiter, hold the speed back too hard to
        // step by what they do now: find the speed whose own gain leads to
        // it, short of that step.
        let step = gain(n) * dt;
        let ahead = |share: f64| gain(n + share * step) * dt / step > share;
        let (mut low, mut high) = (0.0, 1.0);
        if step != 0.0 && !ahead(1.0) {
            for _ in 0..30 {
                let middle = 0.5 * (low + high);
                if ahead(middle) {
                    low = middle;
                } else {
                    high = middle;
                }
            }
        }
        self.spin = n + high * step;
    }
}
