//! A car: one rigid body for the whole vehicle, ray-cast wheels with
//! suspension and anti-roll bars, TMeasy-style tyres, wheels that spin up
//! and lock, and a drivetrain.
//!
//! Wheels are massless apart from their spin inertia (their mass is part of
//! the body). Each wheel's ground force acts on the body at the contact
//! point; its normal load is the suspension force plus the vertical force
//! the suspension links carry, which is what roll centres and anti-dive /
//! anti-squat geometry change.

use crate::body::Body;
use crate::drivetrain::{DiffConfig, Drivetrain, EngineConfig, TransmissionConfig};
use crate::math::{clamp, Mat3, Quat, Vec3};
use crate::shape::Shape;
use crate::tyre::{Tyre, TyreForce, TyreParams};
use crate::world::{raycast_world, Ground};

#[derive(Clone, Debug, PartialEq)]
pub struct WheelConfig {
    /// Wheel centre with the car at rest, in the body frame (from the centre of mass).
    pub position: Vec3,
    pub radius: f64,
    /// Spin inertia of the wheel (kg m^2).
    pub inertia: f64,
    /// 0 front, 1 rear: pairs wheels for anti-roll bars and differentials.
    pub axle: usize,
    /// Static toe angle (rad, positive points the wheel left).
    pub toe: f64,
    /// Steering angle per unit steering input (rad).
    pub steer_gain: f64,
    /// Load on the wheel with the car at rest (N).
    pub static_load: f64,
    /// Spring rate (N/m), and compression and extension travel from rest (m).
    pub spring_rate: f64,
    pub bump_travel: f64,
    pub droop_travel: f64,
    /// Damping in compression and in rebound (N s/m).
    pub damping_bump: f64,
    pub damping_rebound: f64,
    pub max_brake_torque: f64,
    /// Roll centre height above the ground (m).
    pub roll_centre: f64,
    /// Anti-dive (front) / anti-squat and anti-lift (rear): tan of the
    /// side-view angle of the line from contact to the instant centre.
    pub anti_pitch: f64,
    pub tyre: TyreParams,
}

impl Default for WheelConfig {
    fn default() -> WheelConfig {
        WheelConfig {
            position: Vec3::ZERO,
            radius: 0.32,
            inertia: 1.2,
            axle: 0,
            toe: 0.0,
            steer_gain: 0.0,
            static_load: 3500.0,
            spring_rate: 35000.0,
            bump_travel: 0.1,
            droop_travel: 0.12,
            damping_bump: 3000.0,
            damping_rebound: 4000.0,
            max_brake_torque: 2000.0,
            roll_centre: 0.1,
            anti_pitch: 0.0,
            tyre: TyreParams::default(),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct CarConfig {
    pub mass: f64,
    /// Inertia of the whole car about its centre of mass, body frame.
    pub inertia: Mat3,
    pub wheels: Vec<WheelConfig>,
    /// Anti-roll bar rate per axle (N/m of travel difference).
    pub anti_roll: [f64; 2],
    /// Aerodynamic drag: force = drag x speed^2 (N s^2/m^2).
    pub drag: f64,
    /// Aerodynamic downforce at each axle (0 front, 1 rear): force = lift x
    /// speed^2 (N s^2/m^2) down the body's z axis, negative for lift.
    pub lift: [f64; 2],
    /// Friction and restitution of the body's box against the ground,
    /// walls and other bodies.
    pub body_friction: f64,
    pub body_restitution: f64,
    pub engine: EngineConfig,
    pub trans: TransmissionConfig,
    /// Per wheel share of drive torque; couplings (see `DiffConfig`).
    pub drive_share: Vec<f64>,
    pub axle_coupling: f64,
    pub centre_coupling: f64,
    /// Collision box for the body (half extents) and its centre in the body frame.
    pub chassis_half: Vec3,
    pub chassis_offset: Vec3,
    /// Slip speeds are divided by at least this speed (m/s), which keeps
    /// the tyres stable when the car is nearly still.
    pub low_speed: f64,
}

impl Default for CarConfig {
    fn default() -> CarConfig {
        let wheel = |x: f64, y: f64, axle: usize| WheelConfig {
            position: Vec3::new(x, y, -0.25),
            axle,
            steer_gain: if axle == 0 { 0.5 } else { 0.0 },
            static_load: 1500.0 * 9.81 / 4.0,
            ..WheelConfig::default()
        };
        CarConfig {
            mass: 1500.0,
            inertia: Mat3::diagonal(Vec3::new(500.0, 2000.0, 2200.0)),
            wheels: vec![
                wheel(1.35, 0.775, 0),
                wheel(1.35, -0.775, 0),
                wheel(-1.35, 0.775, 1),
                wheel(-1.35, -0.775, 1),
            ],
            anti_roll: [20000.0, 10000.0],
            drag: 0.4,
            lift: [0.0, 0.0],
            body_friction: 0.5,
            body_restitution: 0.1,
            engine: EngineConfig::default(),
            trans: TransmissionConfig::default(),
            drive_share: vec![0.0, 0.0, 0.5, 0.5],
            axle_coupling: 0.0,
            centre_coupling: 0.0,
            chassis_half: Vec3::new(2.2, 0.9, 0.5),
            chassis_offset: Vec3::new(0.0, 0.0, 0.2),
            low_speed: 1.0,
        }
    }
}

/// Driver inputs: steering in [-1, 1] (positive turns left), pedals in [0, 1].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Inputs {
    pub steering: f64,
    pub throttle: f64,
    pub braking: f64,
}

/// A state to put a car in: body pose and velocities (world frame), gear and engine speed.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CarState {
    pub pos: Vec3,
    pub rot: Quat,
    pub vel: Vec3,
    pub ang_vel: Vec3,
    pub gear: i32,
    pub rpm: f64,
}

/// Per-wheel state, readable after each step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WheelState {
    pub omega: f64,
    pub steer: f64,
    /// Compression from rest (m, positive compressed).
    pub travel: f64,
    pub in_contact: bool,
    /// Normal load (N).
    pub load: f64,
    /// Tyre forces along the wheel's heading and to its left (N).
    pub fx: f64,
    pub fy: f64,
    pub contact: Vec3,
    pub normal: Vec3,
    /// Ground grip multiplier at the contact.
    pub grip: f64,
    /// The dynamic body under the wheel, if any.
    pub ground_body: Option<usize>,
    /// The contact point's slip velocity along the ground: forward and left (m/s).
    pub vx: f64,
    pub vy: f64,
    suspension: f64,
    link: f64,
    kx: f64,
    slip_div: f64,
}

#[derive(Clone, Debug)]
pub struct Car {
    pub config: CarConfig,
    pub body: usize,
    pub inputs: Inputs,
    pub wheels: Vec<WheelState>,
    /// Grip multiplier for each wheel, set by the host (the surface under
    /// it: wet, gravel), on top of the ground's own.
    pub wheel_grip: Vec<f64>,
    /// Share of each wheel's brake torque the host lets through (1: all;
    /// less for an anti-lock system easing a locking wheel).
    pub wheel_brake: Vec<f64>,
    pub drivetrain: Drivetrain,
    tyres: Vec<Tyre>,
    omega_buf: Vec<f64>,
    fresh: bool,
}

/// The left and right wheel of an axle, if it has exactly one of each.
fn axle_pair(wheels: &[WheelConfig], axle: usize) -> Option<(usize, usize)> {
    let mut left = None;
    let mut right = None;
    for (i, w) in wheels.iter().enumerate() {
        if w.axle == axle {
            if w.position.y >= 0.0 {
                left = left.or(Some(i));
            } else {
                right = right.or(Some(i));
            }
        }
    }
    left.zip(right)
}

/// Body-frame axes of a wheel steered by `angle`: heading and left.
fn wheel_axes(angle: f64) -> (Vec3, Vec3) {
    let (s, c) = angle.sin_cos();
    (Vec3::new(c, s, 0.0), Vec3::new(-s, c, 0.0))
}

impl Car {
    /// A car for `config`, driving `body` (which `make_body` builds).
    pub fn new(config: CarConfig, body: usize) -> Car {
        let n = config.wheels.len();
        let diff = DiffConfig {
            share: config.drive_share.clone(),
            axle: config.wheels.iter().map(|w| w.axle).collect(),
            axle_coupling: config.axle_coupling,
            centre_coupling: config.centre_coupling,
        };
        let drivetrain = Drivetrain::new(config.engine.clone(), config.trans.clone(), diff);
        Car {
            tyres: config.wheels.iter().map(|w| Tyre::new(&w.tyre)).collect(),
            config,
            body,
            inputs: Inputs::default(),
            wheels: vec![WheelState::default(); n],
            wheel_grip: vec![1.0; n],
            wheel_brake: vec![1.0; n],
            drivetrain,
            omega_buf: vec![0.0; n],
            fresh: true,
        }
    }

    /// The rigid body for a car config: its mass, inertia and collision box.
    pub fn make_body(config: &CarConfig) -> Body {
        let mut b = Body::new(config.mass, config.inertia);
        b.shape = Some(Shape::Box {
            half: config.chassis_half,
        });
        b.shape_offset = config.chassis_offset;
        b.friction = config.body_friction;
        b.restitution = config.body_restitution;
        b
    }

    /// Put the car in a state. Wheel loads and links settle on the next step.
    pub fn reset(&mut self, body: &mut Body, state: &CarState, wheel_omega: &[f64]) {
        body.pos = state.pos;
        body.rot = state.rot.normalized();
        body.vel = state.vel;
        body.ang_vel = state.ang_vel;
        body.force = Vec3::ZERO;
        body.torque = Vec3::ZERO;
        body.update_inertia();
        for (i, w) in self.wheels.iter_mut().enumerate() {
            *w = WheelState {
                omega: wheel_omega.get(i).copied().unwrap_or(0.0),
                ..WheelState::default()
            };
        }
        self.drivetrain.reset(state.gear, state.rpm, wheel_omega);
        self.fresh = true;
    }

    /// Compute this step's suspension, tyre and drive forces, apply them to
    /// the bodies, and advance the wheels and drivetrain.
    pub fn update(&mut self, bodies: &mut [Body], ground: Ground, dt: f64) {
        let me = self.body;
        let (pos, rot, vel, ang_vel) = {
            let b = &bodies[me];
            (b.pos, b.rot, b.vel, b.ang_vel)
        };
        let down = rot.rotate(-Vec3::Z);
        let point_vel = |p: Vec3| vel + ang_vel.cross(p - pos);
        let inputs = self.inputs;
        let n = self.wheels.len();

        // Suspension: ray from above the wheel's highest position.
        for i in 0..n {
            let cfg = &self.config.wheels[i];
            let w = &mut self.wheels[i];
            w.steer = cfg.toe + cfg.steer_gain * clamp(inputs.steering, -1.0, 1.0);
            let up = cfg.bump_travel + 0.05 * cfg.radius;
            let origin = pos + rot.rotate(cfg.position + Vec3::Z * up);
            let free = cfg.static_load / cfg.spring_rate.max(1.0);
            let droop = cfg.droop_travel.min(free);
            let reach = up + droop + cfg.radius;
            match raycast_world(bodies, ground, origin, down, reach, Some(me)) {
                Some(hit) => {
                    let x = up - (hit.hit.t - cfg.radius);
                    let ground_vel = hit
                        .body
                        .map_or(Vec3::ZERO, |j| bodies[j].point_velocity(hit.hit.point));
                    let nd = hit.hit.normal.dot(down);
                    let x_dot = if nd.abs() > 1e-6 {
                        hit.hit.normal.dot(point_vel(origin) - ground_vel) / nd
                    } else {
                        0.0
                    };
                    let damping = if x_dot > 0.0 {
                        cfg.damping_bump
                    } else {
                        cfg.damping_rebound
                    };
                    let mut f = cfg.static_load + cfg.spring_rate * x + damping * x_dot;
                    if x > cfg.bump_travel {
                        // A rubber bump stop: progressive, damped, and giving
                        // back little of what it takes (all of its force
                        // while it compresses, a fifth as it lets go), so a
                        // hard landing doesn't throw the car back up.
                        let over = x - cfg.bump_travel;
                        let stop = 10.0
                            * cfg.spring_rate
                            * over
                            * (1.0 + over / (0.02 + 0.1 * cfg.radius));
                        let share = 0.2 + 0.8 * clamp(0.5 + x_dot / 0.1, 0.0, 1.0);
                        let c = 2.0 * (10.0 * cfg.spring_rate * cfg.static_load / 9.81).sqrt();
                        f += share * stop + c * x_dot.max(0.0);
                    }
                    w.travel = x;
                    w.in_contact = true;
                    w.contact = hit.hit.point;
                    w.normal = hit.hit.normal;
                    w.grip = hit.grip * self.wheel_grip[i];
                    w.ground_body = hit.body;
                    w.suspension = f;
                }
                None => {
                    w.travel = -droop;
                    w.in_contact = false;
                    w.ground_body = None;
                    w.suspension = 0.0;
                    w.load = 0.0;
                    w.fx = 0.0;
                    w.fy = 0.0;
                }
            }
        }
        // Anti-roll bars: between the two wheels of each axle.
        for axle in 0..2 {
            let k = self.config.anti_roll[axle];
            let Some((l, r)) = axle_pair(&self.config.wheels, axle) else {
                continue;
            };
            if k != 0.0 && self.wheels[l].in_contact && self.wheels[r].in_contact {
                let f = k * (self.wheels[l].travel - self.wheels[r].travel);
                self.wheels[l].suspension += f;
                self.wheels[r].suspension -= f;
            }
        }

        // Tyre forces, with the link loads from the last estimate of the tyre
        // forces (settled by a few passes after a reset).
        let passes = if self.fresh { 4 } else { 2 };
        self.fresh = false;
        for _ in 0..passes {
            for i in 0..n {
                let cfg = &self.config.wheels[i];
                let w = &mut self.wheels[i];
                if !w.in_contact {
                    continue;
                }
                // Link loads: lateral force at the roll centre, longitudinal at the anti-pitch line.
                let y = cfg.position.y;
                let (h, l) = wheel_axes(w.steer);
                let fxb = w.fx * h.x + w.fy * l.x;
                let fyb = w.fx * h.y + w.fy * l.y;
                let lat = if y.abs() > 1e-3 {
                    -fyb * cfg.roll_centre / y
                } else {
                    0.0
                };
                let lon = if cfg.axle == 0 {
                    -fxb * cfg.anti_pitch
                } else {
                    fxb * cfg.anti_pitch
                };
                w.link = lat + lon;
                w.load = (w.suspension + w.link).max(0.0);

                let heading = rot.rotate(h);
                let f = (heading - w.normal * w.normal.dot(heading)).normalized();
                let left = w.normal.cross(f);
                let ground_vel = w
                    .ground_body
                    .map_or(Vec3::ZERO, |j| bodies[j].point_velocity(w.contact));
                let v = point_vel(w.contact) - ground_vel;
                let vx = v.dot(f);
                let vy = v.dot(left);
                w.vx = vx;
                w.vy = vy;
                let d = vx.abs().max(self.config.low_speed);
                let sx = (w.omega * cfg.radius - vx) / d;
                let sy = -vy / d;
                let t: TyreForce = self.tyres[i].force(w.load, sx, sy);
                let grip = w.grip;
                w.fx = t.fx * grip;
                w.fy = t.fy * grip;
                w.kx = t.kx * grip;
                w.slip_div = d;
            }
        }

        // Drivetrain and wheel spin (implicit in the tyre's slope, so stiff
        // tyres stay stable at a coarse step).
        for i in 0..n {
            self.omega_buf[i] = self.wheels[i].omega;
        }
        let throttle = inputs.throttle;
        let drive = self.drivetrain.step(throttle, &self.omega_buf, dt);
        for i in 0..n {
            let cfg = &self.config.wheels[i];
            let w = &mut self.wheels[i];
            let r = cfg.radius;
            let tyre_k = if w.in_contact {
                r * r * w.kx / w.slip_div.max(1e-3)
            } else {
                0.0
            };
            let inertia =
                cfg.inertia.max(1e-3) + drive.inertia[i] + dt * (tyre_k + drive.damping[i]);
            let rolling = if w.in_contact {
                self.tyres[i].rolling_resistance * w.load * r * clamp(w.omega * r / 0.5, -1.0, 1.0)
            } else {
                0.0
            };
            let torque = drive.torque[i] - r * w.fx - rolling;
            let mut omega = w.omega + dt * torque / inertia;
            let brake =
                dt * cfg.max_brake_torque * clamp(inputs.braking, 0.0, 1.0) * self.wheel_brake[i]
                    / inertia;
            omega = if omega.abs() <= brake {
                0.0
            } else {
                omega - brake * omega.signum()
            };
            if !omega.is_finite() {
                omega = 0.0;
            }
            w.omega = omega;
        }

        // Apply the ground forces to the body (and their reactions to bodies under the wheels).
        for i in 0..n {
            let w = self.wheels[i];
            if !w.in_contact {
                continue;
            }
            let (h, _) = wheel_axes(w.steer);
            let heading = rot.rotate(h);
            let f = (heading - w.normal * w.normal.dot(heading)).normalized();
            let left = w.normal.cross(f);
            let force = f * w.fx + left * w.fy + w.normal * w.load;
            bodies[me].add_force_at(force, w.contact);
            if let Some(j) = w.ground_body {
                bodies[j].add_force_at(-force, w.contact);
            }
        }
        let speed = vel.length();
        if self.config.drag > 0.0 && speed > 1e-6 {
            bodies[me].force -= vel * (self.config.drag * speed);
        }
        // Downforce at each axle's centre.
        for axle in 0..2 {
            let k = self.config.lift[axle];
            if k == 0.0 {
                continue;
            }
            let mut at = Vec3::ZERO;
            let mut count = 0.0;
            for w in self.config.wheels.iter().filter(|w| w.axle == axle) {
                at += w.position;
                count += 1.0;
            }
            if count > 0.0 {
                let p = pos + rot.rotate(at / count);
                bodies[me].add_force_at(down * (k * speed * speed), p);
            }
        }
    }
}
