//! Sequential-impulse contact solver with Coulomb friction.

use crate::body::Body;
use crate::collide::ContactPoint;
use crate::math::Vec3;

/// What a body met that does not move, by its index in the world.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fixed {
    Static(usize),
    Mesh(usize),
}

/// A contact between body `b` and either body `a` or the static world (`a = None`).
#[derive(Clone, Copy, Debug)]
pub struct Contact {
    pub a: Option<usize>,
    pub b: usize,
    /// What `b` met when `a` is `None`.
    pub fixed: Fixed,
    pub point: ContactPoint,
    pub friction: f64,
    pub restitution: f64,
    ra: Vec3,
    rb: Vec3,
    t1: Vec3,
    t2: Vec3,
    mass_n: f64,
    mass_t1: f64,
    mass_t2: f64,
    target: f64,
    jn: f64,
    jt1: f64,
    jt2: f64,
    /// Against turning on the spot, for a point with a spread.
    mass_turn: f64,
    j_turn: f64,
}

impl Contact {
    pub fn new(
        a: Option<usize>,
        b: usize,
        point: ContactPoint,
        friction: f64,
        restitution: f64,
    ) -> Contact {
        Contact {
            a,
            b,
            fixed: Fixed::Static(0),
            point,
            friction,
            restitution,
            ra: Vec3::ZERO,
            rb: Vec3::ZERO,
            t1: Vec3::ZERO,
            t2: Vec3::ZERO,
            mass_n: 0.0,
            mass_t1: 0.0,
            mass_t2: 0.0,
            target: 0.0,
            jn: 0.0,
            jt1: 0.0,
            jt2: 0.0,
            mass_turn: 0.0,
            j_turn: 0.0,
        }
    }

    /// The impulse along the normal that solving applied, N s.
    pub fn impulse(&self) -> f64 {
        self.jn
    }
}

/// Solver settings.
#[derive(Clone, Copy, Debug)]
pub struct SolverSettings {
    pub iterations: usize,
    /// Share of the penetration removed per step.
    pub baumgarte: f64,
    /// Fastest a penetration is pushed out, m/s: a body that ends up deep
    /// inside something (a corner dropping behind a wall it lay across) is
    /// eased out, not thrown.
    pub max_push: f64,
    /// Penetration left alone, so resting contacts do not jitter.
    pub slop: f64,
    /// Closing speed below which contacts do not bounce.
    pub bounce_threshold: f64,
}

impl Default for SolverSettings {
    fn default() -> SolverSettings {
        SolverSettings {
            iterations: 10,
            baumgarte: 0.2,
            max_push: 2.0,
            slop: 0.005,
            bounce_threshold: 1.0,
        }
    }
}

fn effective_mass(bodies: &[Body], c: &Contact, dir: Vec3) -> f64 {
    let mut k = 0.0;
    let mut add = |b: &Body, r: Vec3| {
        let rn = r.cross(dir);
        k += b.inv_mass + rn.dot(b.inv_inertia_world().mul_vec(rn));
    };
    if let Some(a) = c.a {
        add(&bodies[a], c.ra);
    }
    add(&bodies[c.b], c.rb);
    if k > 0.0 {
        1.0 / k
    } else {
        0.0
    }
}

fn relative_velocity(bodies: &[Body], c: &Contact) -> Vec3 {
    let vb = bodies[c.b].vel + bodies[c.b].ang_vel.cross(c.rb);
    match c.a {
        Some(a) => vb - (bodies[a].vel + bodies[a].ang_vel.cross(c.ra)),
        None => vb,
    }
}

fn apply(bodies: &mut [Body], c: &Contact, j: Vec3) {
    let b = &mut bodies[c.b];
    b.vel += j * b.inv_mass;
    b.ang_vel += b.inv_inertia_world().mul_vec(c.rb.cross(j));
    if let Some(a) = c.a {
        let a = &mut bodies[a];
        a.vel -= j * a.inv_mass;
        a.ang_vel -= a.inv_inertia_world().mul_vec(c.ra.cross(j));
    }
}

/// How fast `b` turns on the spot against `a`, about the contact's normal.
fn relative_turn(bodies: &[Body], c: &Contact) -> f64 {
    let w = bodies[c.b].ang_vel - c.a.map_or(Vec3::ZERO, |a| bodies[a].ang_vel);
    w.dot(c.point.normal)
}

/// Friction against turning on the spot: the point's load, carried
/// `spread` out from it.
fn slow_turning(bodies: &mut [Body], c: &mut Contact) {
    let n = c.point.normal;
    let limit = c.friction * c.jn * c.point.spread;
    let j = (c.j_turn - c.mass_turn * relative_turn(bodies, c)).clamp(-limit, limit);
    let dj = n * (j - c.j_turn);
    c.j_turn = j;
    let b = &mut bodies[c.b];
    b.ang_vel += b.inv_inertia_world().mul_vec(dj);
    if let Some(a) = c.a {
        let a = &mut bodies[a];
        a.ang_vel -= a.inv_inertia_world().mul_vec(dj);
    }
}

/// Solve the contacts' velocity constraints in place.
pub fn solve(bodies: &mut [Body], contacts: &mut [Contact], s: &SolverSettings, dt: f64) {
    for c in contacts.iter_mut() {
        let p = c.point.point;
        let n = c.point.normal;
        c.rb = p - bodies[c.b].pos;
        c.ra = c.a.map_or(Vec3::ZERO, |a| p - bodies[a].pos);
        c.t1 = n.any_perpendicular();
        c.t2 = n.cross(c.t1);
        c.mass_n = effective_mass(bodies, c, n);
        c.mass_t1 = effective_mass(bodies, c, c.t1);
        c.mass_t2 = effective_mass(bodies, c, c.t2);
        let vn = relative_velocity(bodies, c).dot(n);
        let depth = c.point.depth;
        c.target = if depth < 0.0 {
            depth / dt // not touching yet: may close the gap, no more
        } else {
            (s.baumgarte * (depth - s.slop).max(0.0) / dt).min(s.max_push)
        };
        if vn < -s.bounce_threshold {
            c.target = c.target.max(-c.restitution * vn);
        }
        c.jn = 0.0;
        c.jt1 = 0.0;
        c.jt2 = 0.0;
        if c.point.spread > 0.0 {
            let ease = |b: &Body| n.dot(b.inv_inertia_world().mul_vec(n));
            let k = ease(&bodies[c.b]) + c.a.map_or(0.0, |a| ease(&bodies[a]));
            c.mass_turn = if k > 0.0 { 1.0 / k } else { 0.0 };
        }
    }
    for _ in 0..s.iterations {
        for c in contacts.iter_mut() {
            let n = c.point.normal;
            let vrel = relative_velocity(bodies, c);
            let jn_new = (c.jn + c.mass_n * (c.target - vrel.dot(n))).max(0.0);
            let dj = jn_new - c.jn;
            c.jn = jn_new;
            apply(bodies, c, n * dj);

            let vrel = relative_velocity(bodies, c);
            let mut jt1 = c.jt1 - c.mass_t1 * vrel.dot(c.t1);
            let mut jt2 = c.jt2 - c.mass_t2 * vrel.dot(c.t2);
            let limit = c.friction * c.jn;
            let jt = (jt1 * jt1 + jt2 * jt2).sqrt();
            if jt > limit {
                jt1 *= limit / jt;
                jt2 *= limit / jt;
            }
            let dj = c.t1 * (jt1 - c.jt1) + c.t2 * (jt2 - c.jt2);
            c.jt1 = jt1;
            c.jt2 = jt2;
            apply(bodies, c, dj);
            if c.point.spread > 0.0 {
                slow_turning(bodies, c);
            }
        }
    }
}
