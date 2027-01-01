//! A plain C interface, so the engine can be used from JavaScript as a
//! WebAssembly module (or from C). Handles are raw pointers; arrays are
//! `f64` buffers the caller allocates with `bolid_alloc`.
//!
//! State layouts (all `f64`):
//! - body state, 13 values: position (3), quaternion x y z w (4), velocity
//!   (3), angular velocity (3), world frame.
//! - car reset: body state (13), gear, engine rpm, then each wheel's spin
//!   speed.
//! - car sample: body state (13), engine rpm, gear, then per wheel 12
//!   values: spin speed, steering angle, normal load, travel, in contact
//!   (0/1), tyre force forward and left, the contact point's slip velocity
//!   forward and left (along the ground), and the contact point (3).
//! - contact, 11 values: the body, the kind of the other thing (0 a body, 1
//!   a static, 2 a mesh), the other thing's index, the point (3), the normal
//!   from the other thing to the body (3), the depth and the impulse.
//! - boat reset: body state (13), the propeller's speed (turns per second,
//!   negative astern).
//! - boat sample: a boat reset (14), engine rpm, the propeller's thrust and
//!   the share of it under water, the share of the bottom that is wet, and the
//!   wetted length along the keel.
//! - triangle mesh: vertices as `f64` x y z, triangles as `u32` vertex
//!   indices, three each.
#![allow(clippy::missing_safety_doc)]

use crate::boat::{BoatConfig, BoatInputs};
use crate::body::Body;
use crate::car::{CarConfig, CarState, Inputs};
use crate::config::SetError;
use crate::math::{Quat, Vec3};
use crate::mesh::TriMesh;
use crate::shape::{Pose, Shape};
use crate::solver::Fixed;
use crate::world::{StaticCollider, World};

pub const BODY_STATE: usize = 13;
pub const WHEEL_SAMPLE: usize = 12;
pub const CONTACT: usize = 11;
pub const BOAT_RESET: usize = 14;
pub const BOAT_SAMPLE: usize = 19;

unsafe fn slice<'a>(ptr: *const f64, len: usize) -> &'a [f64] {
    core::slice::from_raw_parts(ptr, len)
}

unsafe fn slice_mut<'a>(ptr: *mut f64, len: usize) -> &'a mut [f64] {
    core::slice::from_raw_parts_mut(ptr, len)
}

#[no_mangle]
pub extern "C" fn bolid_alloc(bytes: usize) -> *mut u8 {
    let mut v = Vec::<u64>::with_capacity(bytes.div_ceil(8).max(1));
    let p = v.as_mut_ptr() as *mut u8;
    core::mem::forget(v);
    p
}

#[no_mangle]
pub unsafe extern "C" fn bolid_dealloc(ptr: *mut u8, bytes: usize) {
    if !ptr.is_null() {
        drop(Vec::<u64>::from_raw_parts(
            ptr as *mut u64,
            0,
            bytes.div_ceil(8).max(1),
        ));
    }
}

#[no_mangle]
pub extern "C" fn bolid_world_new() -> *mut World {
    Box::into_raw(Box::new(World::new()))
}

#[no_mangle]
pub unsafe extern "C" fn bolid_world_free(w: *mut World) {
    if !w.is_null() {
        drop(Box::from_raw(w));
    }
}

#[no_mangle]
pub unsafe extern "C" fn bolid_world_step(w: *mut World, dt: f64) {
    (*w).step(dt);
}

/// How many contact points the last step had.
#[no_mangle]
pub unsafe extern "C" fn bolid_world_contact_count(w: *const World) -> u32 {
    (*w).contact_count() as u32
}

/// Writes up to `max` of the last step's contact points, in the order the
/// step found them, and returns how many it wrote. Each is `CONTACT` (11)
/// values:
/// - the body;
/// - the kind of the other thing: 0 a body, 1 a static, 2 a mesh;
/// - the other thing's index (of a static, as adding a plane or a static box
///   returned it; of a mesh, as adding it returned);
/// - the point (3, world);
/// - the normal (3), from the other thing to the body;
/// - the depth, m (negative: not yet touching);
/// - the impulse along the normal that the step applied to the body, and
///   against the normal to another body, N s (0: they did not push).
///
/// Of two bodies, "the body" is the one added later. Point and depth are
/// from where things were before the step moved them.
#[no_mangle]
pub unsafe extern "C" fn bolid_world_contacts(w: *const World, out: *mut f64, max: u32) -> u32 {
    let contacts = (*w).contacts();
    let n = contacts.len().min(max as usize);
    if n == 0 {
        return 0;
    }
    let out = slice_mut(out, CONTACT * n);
    for (k, c) in contacts[..n].iter().enumerate() {
        let (kind, other) = match (c.a, c.fixed) {
            (Some(a), _) => (0.0, a),
            (None, Fixed::Static(i)) => (1.0, i),
            (None, Fixed::Mesh(i)) => (2.0, i),
        };
        let p = c.point;
        out[CONTACT * k..CONTACT * (k + 1)].copy_from_slice(&[
            c.b as f64,
            kind,
            other as f64,
            p.point.x,
            p.point.y,
            p.point.z,
            p.normal.x,
            p.normal.y,
            p.normal.z,
            p.depth,
            c.impulse(),
        ]);
    }
    n as u32
}

#[no_mangle]
pub unsafe extern "C" fn bolid_world_set_gravity(w: *mut World, x: f64, y: f64, z: f64) {
    (*w).gravity = Vec3::new(x, y, z);
}

fn add_static(w: &mut World, shape: Shape, pose: Pose, friction: f64, grip: f64) -> u32 {
    let mut s = StaticCollider::new(shape, pose);
    s.friction = friction;
    s.grip = grip;
    w.add_static(s) as u32
}

/// Static half-space `n . p <= offset` (n is normalised here).
#[no_mangle]
pub unsafe extern "C" fn bolid_world_add_plane(
    w: *mut World,
    nx: f64,
    ny: f64,
    nz: f64,
    offset: f64,
    friction: f64,
    grip: f64,
) -> u32 {
    let normal = Vec3::new(nx, ny, nz).normalized();
    add_static(
        &mut *w,
        Shape::Plane { normal, offset },
        Pose::default(),
        friction,
        grip,
    )
}

/// Static box: centre, orientation, half extents.
#[no_mangle]
pub unsafe extern "C" fn bolid_world_add_static_box(
    w: *mut World,
    pose: *const f64,
    hx: f64,
    hy: f64,
    hz: f64,
    friction: f64,
    grip: f64,
) -> u32 {
    let p = slice(pose, 7);
    let pose = Pose::new(
        Vec3::from_slice(p),
        Quat::new(p[3], p[4], p[5], p[6]).normalized(),
    );
    add_static(
        &mut *w,
        Shape::Box {
            half: Vec3::new(hx, hy, hz),
        },
        pose,
        friction,
        grip,
    )
}

/// How much of a body's closing speed a static plane or box gives back (0.1
/// until set; 1: all of it), by the index adding it returned. Where two
/// things meet, the larger of their two values counts, and a closing speed
/// under 1 m/s does not bounce.
#[no_mangle]
pub unsafe extern "C" fn bolid_static_set_restitution(w: *mut World, index: u32, restitution: f64) {
    (&mut (*w).statics)[index as usize].restitution = restitution;
}

/// Static triangle mesh (two-sided): `n_vertices` x y z values, `n_triangles`
/// triples of vertex indices; returns the mesh index.
#[no_mangle]
pub unsafe extern "C" fn bolid_world_add_mesh(
    w: *mut World,
    vertices: *const f64,
    n_vertices: u32,
    triangles: *const u32,
    n_triangles: u32,
    friction: f64,
    restitution: f64,
    grip: f64,
) -> u32 {
    let v = slice(vertices, 3 * n_vertices as usize);
    let t = core::slice::from_raw_parts(triangles, 3 * n_triangles as usize);
    let verts = v.chunks_exact(3).map(Vec3::from_slice).collect();
    let tris: Vec<[u32; 3]> = t.chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect();
    let mut m = TriMesh::new(verts, &tris);
    m.friction = friction;
    m.restitution = restitution;
    m.grip = grip;
    (*w).add_mesh(m) as u32
}

/// Dynamic solid box or sphere (`radius > 0` makes a sphere); returns the body index.
#[no_mangle]
pub unsafe extern "C" fn bolid_world_add_body(
    w: *mut World,
    mass: f64,
    hx: f64,
    hy: f64,
    hz: f64,
    radius: f64,
) -> u32 {
    let shape = if radius > 0.0 {
        Shape::Sphere { radius }
    } else {
        Shape::Box {
            half: Vec3::new(hx, hy, hz),
        }
    };
    (*w).add_body(Body::solid(shape, mass)) as u32
}

/// Dynamic solid cylinder along its own z axis, so it stands on its end
/// until turned; returns the body index. Like a sphere, it passes through
/// triangle meshes.
#[no_mangle]
pub unsafe extern "C" fn bolid_world_add_cylinder(
    w: *mut World,
    mass: f64,
    radius: f64,
    half_height: f64,
) -> u32 {
    let shape = Shape::Cylinder {
        radius,
        half_height,
    };
    (*w).add_body(Body::solid(shape, mass)) as u32
}

#[no_mangle]
pub unsafe extern "C" fn bolid_body_get_state(w: *const World, body: u32, out: *mut f64) {
    let b = &(&(*w).bodies)[body as usize];
    write_body(b, slice_mut(out, BODY_STATE));
}

#[no_mangle]
pub unsafe extern "C" fn bolid_body_set_state(w: *mut World, body: u32, state: *const f64) {
    let b = &mut (&mut (*w).bodies)[body as usize];
    let s = slice(state, BODY_STATE);
    b.pos = Vec3::from_slice(&s[0..3]);
    b.rot = Quat::new(s[3], s[4], s[5], s[6]).normalized();
    b.vel = Vec3::from_slice(&s[7..10]);
    b.ang_vel = Vec3::from_slice(&s[10..13]);
    b.update_inertia();
}

/// A force (world frame, N) at a point (world frame) on a body, for the next
/// step only (forces are cleared as each step uses them).
#[no_mangle]
pub unsafe extern "C" fn bolid_body_add_force(
    w: *mut World,
    body: u32,
    fx: f64,
    fy: f64,
    fz: f64,
    px: f64,
    py: f64,
    pz: f64,
) {
    let b = &mut (&mut (*w).bodies)[body as usize];
    b.add_force_at(Vec3::new(fx, fy, fz), Vec3::new(px, py, pz));
}

/// Take a body out of the world (no forces, contacts or motion) or put it back.
#[no_mangle]
pub unsafe extern "C" fn bolid_body_set_enabled(w: *mut World, body: u32, enabled: i32) {
    (&mut (*w).bodies)[body as usize].enabled = enabled != 0;
}

/// The same for a body, a car's included: how much of the closing speed it
/// gives back (0.1 until set).
#[no_mangle]
pub unsafe extern "C" fn bolid_body_set_restitution(w: *mut World, body: u32, restitution: f64) {
    (&mut (*w).bodies)[body as usize].restitution = restitution;
}

/// A body's friction against what it slides on and what slides on it (0.6
/// until set; a car's body, its config's `body_friction`). Where two things
/// meet, the square root of their two values multiplied counts, so with 0
/// on either side nothing rubs.
#[no_mangle]
pub unsafe extern "C" fn bolid_body_set_friction(w: *mut World, body: u32, friction: f64) {
    (&mut (*w).bodies)[body as usize].friction = friction;
}

fn write_body(b: &Body, o: &mut [f64]) {
    o[0] = b.pos.x;
    o[1] = b.pos.y;
    o[2] = b.pos.z;
    o[3] = b.rot.x;
    o[4] = b.rot.y;
    o[5] = b.rot.z;
    o[6] = b.rot.w;
    o[7] = b.vel.x;
    o[8] = b.vel.y;
    o[9] = b.vel.z;
    o[10] = b.ang_vel.x;
    o[11] = b.ang_vel.y;
    o[12] = b.ang_vel.z;
}

#[no_mangle]
pub extern "C" fn bolid_config_new() -> *mut CarConfig {
    Box::into_raw(Box::new(CarConfig::default()))
}

#[no_mangle]
pub unsafe extern "C" fn bolid_config_free(c: *mut CarConfig) {
    if !c.is_null() {
        drop(Box::from_raw(c));
    }
}

/// Set a config value by name (UTF-8 bytes). Returns 0, -1 for an unknown
/// name, -2 for a bad index.
#[no_mangle]
pub unsafe extern "C" fn bolid_config_set(
    c: *mut CarConfig,
    key: *const u8,
    key_len: usize,
    index: u32,
    value: f64,
) -> i32 {
    let Ok(key) = core::str::from_utf8(core::slice::from_raw_parts(key, key_len)) else {
        return -1;
    };
    set_result((*c).set(key, index as usize, value))
}

fn set_result(r: Result<(), SetError>) -> i32 {
    match r {
        Ok(()) => 0,
        Err(SetError::UnknownKey) => -1,
        Err(SetError::BadIndex) => -2,
    }
}

/// Add a car built from a config (copied) at a pose (7 values); returns the car index.
#[no_mangle]
pub unsafe extern "C" fn bolid_world_add_car(
    w: *mut World,
    c: *const CarConfig,
    pose: *const f64,
) -> u32 {
    let p = slice(pose, 7);
    let rot = Quat::new(p[3], p[4], p[5], p[6]).normalized();
    (*w).add_car((*c).clone(), Vec3::from_slice(p), rot) as u32
}

#[no_mangle]
pub unsafe extern "C" fn bolid_car_body(w: *const World, car: u32) -> u32 {
    (&(*w).cars)[car as usize].body as u32
}

#[no_mangle]
pub unsafe extern "C" fn bolid_car_set_inputs(
    w: *mut World,
    car: u32,
    steering: f64,
    throttle: f64,
    braking: f64,
) {
    (&mut (*w).cars)[car as usize].inputs = Inputs {
        steering,
        throttle,
        braking,
    };
}

/// Select a gear (-1 reverse, 0 neutral, 1..) and whether the gearbox shifts by itself.
#[no_mangle]
pub unsafe extern "C" fn bolid_car_set_gear(w: *mut World, car: u32, gear: i32, automatic: i32) {
    let d = &mut (&mut (*w).cars)[car as usize].drivetrain;
    d.shift_to(gear);
    d.automatic = automatic != 0;
}

/// Hold the clutch open (1) or let it work (0): with it open the engine turns
/// free of the gearbox, as with a driver's foot on the pedal.
#[no_mangle]
pub unsafe extern "C" fn bolid_car_set_declutched(w: *mut World, car: u32, open: i32) {
    (&mut (*w).cars)[car as usize].drivetrain.declutched = open != 0;
}

#[no_mangle]
pub unsafe extern "C" fn bolid_car_reset(w: *mut World, car: u32, state: *const f64) {
    let w = &mut *w;
    let c = &mut w.cars[car as usize];
    let n = c.wheels.len();
    let s = slice(state, BODY_STATE + 2 + n);
    let body = &mut w.bodies[c.body];
    let state = CarState {
        pos: Vec3::from_slice(&s[0..3]),
        rot: Quat::new(s[3], s[4], s[5], s[6]),
        vel: Vec3::from_slice(&s[7..10]),
        ang_vel: Vec3::from_slice(&s[10..13]),
        gear: s[BODY_STATE].round() as i32,
        rpm: s[BODY_STATE + 1],
    };
    c.reset(body, &state, &s[BODY_STATE + 2..]);
}

#[no_mangle]
pub unsafe extern "C" fn bolid_car_sample(w: *const World, car: u32, out: *mut f64) {
    let w = &*w;
    let c = &w.cars[car as usize];
    let n = c.wheels.len();
    let o = slice_mut(out, BODY_STATE + 2 + WHEEL_SAMPLE * n);
    write_body(&w.bodies[c.body], o);
    o[BODY_STATE] = c.drivetrain.rpm();
    o[BODY_STATE + 1] = c.drivetrain.gear as f64;
    for (i, ws) in c.wheels.iter().enumerate() {
        let k = BODY_STATE + 2 + WHEEL_SAMPLE * i;
        o[k] = ws.omega;
        o[k + 1] = ws.steer;
        o[k + 2] = ws.load;
        o[k + 3] = ws.travel;
        o[k + 4] = if ws.in_contact { 1.0 } else { 0.0 };
        o[k + 5] = ws.fx;
        o[k + 6] = ws.fy;
        o[k + 7] = if ws.in_contact { ws.vx } else { 0.0 };
        o[k + 8] = if ws.in_contact { ws.vy } else { 0.0 };
        o[k + 9] = ws.contact.x;
        o[k + 10] = ws.contact.y;
        o[k + 11] = ws.contact.z;
    }
}

/// A wheel's grip multiplier from the surface under it (1: as the ground gives).
#[no_mangle]
pub unsafe extern "C" fn bolid_car_set_wheel_grip(w: *mut World, car: u32, wheel: u32, grip: f64) {
    let c = &mut (&mut (*w).cars)[car as usize];
    if let Some(g) = c.wheel_grip.get_mut(wheel as usize) {
        *g = grip;
    }
}

/// The share of a wheel's brake torque let through (1: all; an anti-lock
/// system eases it while the wheel locks).
#[no_mangle]
pub unsafe extern "C" fn bolid_car_set_wheel_brake(
    w: *mut World,
    car: u32,
    wheel: u32,
    share: f64,
) {
    let c = &mut (&mut (*w).cars)[car as usize];
    if let Some(b) = c.wheel_brake.get_mut(wheel as usize) {
        *b = share;
    }
}

#[no_mangle]
pub unsafe extern "C" fn bolid_car_wheel_count(w: *const World, car: u32) -> u32 {
    (&(*w).cars)[car as usize].wheels.len() as u32
}

/// Water everywhere under `level` (m), of a density (kg/m3: 1000 fresh, 1025
/// salt; 0: no water), carried along by a current (m/s). Its waves stay.
#[no_mangle]
pub unsafe extern "C" fn bolid_world_set_water(
    w: *mut World,
    level: f64,
    density: f64,
    current_x: f64,
    current_y: f64,
) {
    let water = &mut (*w).water;
    water.level = level;
    water.density = density;
    water.current = (current_x, current_y);
}

/// Waves of one length running towards `heading` (rad, anticlockwise from x):
/// `amplitude` (m) from the still surface to a crest, `length` (m) from crest
/// to crest, `phase` (rad). Their speed follows from their length and gravity.
#[no_mangle]
pub unsafe extern "C" fn bolid_world_add_wave(
    w: *mut World,
    amplitude: f64,
    length: f64,
    heading: f64,
    phase: f64,
) {
    let w = &mut *w;
    w.water
        .add_wave(amplitude, length, heading, phase, -w.gravity.z);
}

#[no_mangle]
pub unsafe extern "C" fn bolid_world_clear_waves(w: *mut World) {
    let w = &mut *w;
    w.water.waves.clear();
}

/// Seconds the waves have run for: with the same waves and current, the
/// surface depends on nothing else.
#[no_mangle]
pub unsafe extern "C" fn bolid_world_water_time(w: *const World) -> f64 {
    (*w).water.time
}

#[no_mangle]
pub unsafe extern "C" fn bolid_world_set_water_time(w: *mut World, time: f64) {
    (*w).water.time = time;
}

/// Height of the surface over a point, now.
#[no_mangle]
pub unsafe extern "C" fn bolid_world_water_height(w: *const World, x: f64, y: f64) -> f64 {
    (*w).water.surface(x, y).height
}

/// Make a loose body (a box, sphere or cylinder) float, its faces having a
/// drag coefficient (about 1). Returns 1, or 0 for a boat's body.
#[no_mangle]
pub unsafe extern "C" fn bolid_body_float(w: *mut World, body: u32, drag: f64) -> i32 {
    (*w).float(body as usize, drag) as i32
}

#[no_mangle]
pub extern "C" fn bolid_boat_config_new() -> *mut BoatConfig {
    Box::into_raw(Box::new(BoatConfig::default()))
}

#[no_mangle]
pub unsafe extern "C" fn bolid_boat_config_free(c: *mut BoatConfig) {
    if !c.is_null() {
        drop(Box::from_raw(c));
    }
}

/// Set a boat's config value by name, as `bolid_config_set` does a car's.
#[no_mangle]
pub unsafe extern "C" fn bolid_boat_config_set(
    c: *mut BoatConfig,
    key: *const u8,
    key_len: usize,
    index: u32,
    value: f64,
) -> i32 {
    let Ok(key) = core::str::from_utf8(core::slice::from_raw_parts(key, key_len)) else {
        return -1;
    };
    set_result((*c).set(key, index as usize, value))
}

/// Add a boat built from a config (copied) at a pose (7 values), its engine
/// stopped; returns the boat index.
#[no_mangle]
pub unsafe extern "C" fn bolid_world_add_boat(
    w: *mut World,
    c: *const BoatConfig,
    pose: *const f64,
) -> u32 {
    let p = slice(pose, 7);
    let rot = Quat::new(p[3], p[4], p[5], p[6]).normalized();
    (*w).add_boat((*c).clone(), Vec3::from_slice(p), rot) as u32
}

#[no_mangle]
pub unsafe extern "C" fn bolid_boat_body(w: *const World, boat: u32) -> u32 {
    (&(*w).boats)[boat as usize].body as u32
}

/// Steering in [-1, 1], positive turning left; throttle in [-1, 1], negative
/// astern; the drive's trim in [-1, 1], positive lifting the bow.
#[no_mangle]
pub unsafe extern "C" fn bolid_boat_set_inputs(
    w: *mut World,
    boat: u32,
    steering: f64,
    throttle: f64,
    trim: f64,
) {
    (&mut (*w).boats)[boat as usize].inputs = BoatInputs {
        steering,
        throttle,
        trim,
    };
}

#[no_mangle]
pub unsafe extern "C" fn bolid_boat_reset(w: *mut World, boat: u32, state: *const f64) {
    let body = (&(*w).boats)[boat as usize].body;
    bolid_body_set_state(w, body as u32, state);
    (&mut (*w).boats)[boat as usize].spin = slice(state, BOAT_RESET)[BODY_STATE];
}

#[no_mangle]
pub unsafe extern "C" fn bolid_boat_sample(w: *const World, boat: u32, out: *mut f64) {
    let w = &*w;
    let b = &w.boats[boat as usize];
    let o = slice_mut(out, BOAT_SAMPLE);
    write_body(&w.bodies[b.body], o);
    o[BODY_STATE..].copy_from_slice(&[b.spin, b.rpm(), b.thrust, b.immersion, b.wet, b.wet_length]);
}
