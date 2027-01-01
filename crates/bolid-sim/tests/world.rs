use bolid_sim::car::CarState;
use bolid_sim::ffi::{
    bolid_body_set_friction, bolid_body_set_restitution, bolid_static_set_restitution,
    bolid_world_contact_count, bolid_world_contacts, CONTACT,
};
use bolid_sim::mesh::TriMesh;
use bolid_sim::shape::{Pose, Shape};
use bolid_sim::{Body, CarConfig, Features, Inputs, Quat, StaticCollider, Vec3, World};

const DT: f64 = 1.0 / 240.0;
const G: f64 = 9.81;

fn world_with_car(config: CarConfig, z: f64) -> World {
    let mut w = World::new();
    w.add_static(StaticCollider::ground());
    w.add_car(config, Vec3::new(0.0, 0.0, z), Quat::IDENTITY);
    w
}

fn run(w: &mut World, steps: usize, inputs: Inputs) {
    w.cars[0].inputs = inputs;
    for _ in 0..steps {
        w.step(DT);
    }
}

fn body(w: &World) -> &Body {
    &w.bodies[w.cars[0].body]
}

fn rest_height(c: &CarConfig) -> f64 {
    c.wheels[0].radius - c.wheels[0].position.z
}

fn moving(w: &mut World, speed: f64) {
    let c = &mut w.cars[0];
    let b = &mut w.bodies[c.body];
    let omega: Vec<f64> = c.config.wheels.iter().map(|wh| speed / wh.radius).collect();
    let rpm = speed / c.config.wheels[2].radius * c.config.trans.ratios[2] * 60.0
        / (2.0 * std::f64::consts::PI);
    let pos = b.pos;
    let state = CarState {
        pos,
        rot: Quat::IDENTITY,
        vel: Vec3::new(speed, 0.0, 0.0),
        gear: 3,
        rpm,
        ..CarState::default()
    };
    c.reset(b, &state, &omega);
}

#[test]
fn settles_at_its_measured_height_with_the_loads_adding_up_to_its_weight() {
    let c = CarConfig::default();
    let h = rest_height(&c);
    let mut w = world_with_car(c.clone(), h + 0.05);
    run(
        &mut w,
        1440,
        Inputs {
            braking: 1.0,
            ..Inputs::default()
        },
    );
    let b = body(&w);
    let loads: f64 = w.cars[0].wheels.iter().map(|x| x.load).sum();
    assert!((loads / (c.mass * G) - 1.0).abs() < 0.01, "loads {loads}");
    assert!((b.pos.z - h).abs() < 0.003, "height {} vs {h}", b.pos.z);
    assert!(b.vel.length() < 1e-3 && w.cars[0].wheels.iter().all(|x| x.travel.abs() < 0.003));
    assert_eq!(
        w.contact_count(),
        0,
        "the body box stays clear of the ground"
    );
}

#[test]
fn accelerates_through_the_gears_brakes_and_turns_left() {
    let c = CarConfig::default();
    let h = rest_height(&c);
    let mut w = world_with_car(c, h);
    run(
        &mut w,
        2400,
        Inputs {
            throttle: 1.0,
            ..Inputs::default()
        },
    );
    let v = body(&w).vel.x;
    assert!(v > 25.0, "speed {v}");
    assert!(w.cars[0].drivetrain.gear >= 3);
    run(
        &mut w,
        2400,
        Inputs {
            braking: 1.0,
            ..Inputs::default()
        },
    );
    assert!(body(&w).vel.length() < 0.05);
    moving(&mut w, 15.0);
    run(
        &mut w,
        480,
        Inputs {
            steering: 0.1,
            throttle: 0.3,
            ..Inputs::default()
        },
    );
    let b = body(&w);
    let yaw_rate = b.ang_vel.z;
    let roll = 2.0 * b.rot.x; // small angles
    assert!(yaw_rate > 0.1, "yaw rate {yaw_rate}");
    assert!(
        roll > 0.0,
        "a left turn rolls the body right (positive roll)"
    );
    let ws = &w.cars[0].wheels;
    assert!(
        ws[1].load > ws[0].load && ws[3].load > ws[2].load,
        "load moves to the outside"
    );
}

#[test]
fn spins_its_wheels_on_low_grip_and_locks_them_braking_hard() {
    let mut c = CarConfig::default();
    for wh in &mut c.wheels {
        wh.tyre.mu_x = 0.3;
        wh.tyre.mu_y = 0.3;
    }
    let h = rest_height(&c);
    let mut w = world_with_car(c, h);
    // Peak wheel speed over the launch (an upshift cuts the drive and lets the wheels slow).
    w.cars[0].inputs = Inputs {
        throttle: 1.0,
        ..Inputs::default()
    };
    let mut rear: f64 = 0.0;
    for _ in 0..120 {
        w.step(DT);
        rear = rear.max(w.cars[0].wheels[2].omega * w.cars[0].config.wheels[2].radius);
    }
    let v = body(&w).vel.x;
    assert!(rear > 2.0 * v + 1.0, "wheel speed {rear} vs road {v}");
    moving(&mut w, 20.0);
    run(
        &mut w,
        60,
        Inputs {
            braking: 1.0,
            ..Inputs::default()
        },
    );
    assert!(w.cars[0].wheels.iter().all(|x| x.omega == 0.0));
    assert!(body(&w).vel.x > 15.0);
}

#[test]
fn a_higher_roll_centre_means_less_roll_for_the_same_corner() {
    let corner = |rc: f64| {
        let mut c = CarConfig {
            features: Features::ALL,
            ..CarConfig::default()
        };
        for wh in &mut c.wheels {
            wh.roll_centre = rc;
        }
        let h = rest_height(&c);
        let mut w = world_with_car(c, h);
        moving(&mut w, 15.0);
        run(
            &mut w,
            720,
            Inputs {
                steering: 0.06,
                throttle: 0.25,
                ..Inputs::default()
            },
        );
        let b = body(&w);
        (2.0 * b.rot.x, b.ang_vel.z * b.vel.length())
    };
    let (low, ay_low) = corner(0.0);
    let (high, ay_high) = corner(0.3);
    assert!((ay_low - ay_high).abs() < 0.5, "{ay_low} {ay_high}");
    assert!(high < 0.7 * low && high > 0.0, "roll {low} -> {high}");
}

#[test]
fn drives_off_the_edge_of_a_platform_and_falls() {
    let c = CarConfig::default();
    let h = rest_height(&c);
    let mut w = World::new();
    let mut platform = StaticCollider::new(
        Shape::Box {
            half: Vec3::new(10.0, 10.0, 1.0),
        },
        Pose::default(),
    );
    platform.pose.pos = Vec3::new(0.0, 0.0, 2.0); // top at z = 3
    w.add_static(platform);
    w.add_static(StaticCollider::ground());
    w.add_car(c, Vec3::new(0.0, 0.0, 3.0 + h), Quat::IDENTITY);
    moving(&mut w, 10.0);
    let mut airborne = false;
    for _ in 0..480 {
        w.step(DT);
        airborne |= w.cars[0].wheels.iter().all(|x| !x.in_contact);
    }
    let b = body(&w);
    assert!(airborne, "all four wheels left the platform");
    assert!(
        b.pos.z < 2.0 && b.pos.z > 0.0 && b.pos.x > 10.0,
        "landed below: {:?}",
        b.pos
    );
    assert!(b.is_finite());
}

#[test]
fn a_rolled_car_rests_on_its_roof_and_body() {
    let c = CarConfig::default();
    let h = rest_height(&c);
    let mut w = world_with_car(c.clone(), h + 0.5);
    let b = &mut w.bodies[0];
    b.vel = Vec3::new(5.0, 0.0, 3.0);
    b.ang_vel = Vec3::new(6.0, 0.0, 0.0);
    run(&mut w, 2400, Inputs::default());
    let b = body(&w);
    assert!(b.is_finite());
    let up = b.rot.rotate(Vec3::Z);
    // At rest, on the ground, not sunk into it.
    assert!(
        b.vel.length() < 0.2 && b.ang_vel.length() < 0.2,
        "{:?} {:?}",
        b.vel,
        b.ang_vel
    );
    let lowest = (0..8)
        .map(|i| {
            let s = |bit: usize| if i & bit != 0 { 1.0 } else { -1.0 };
            let half = c.chassis_half;
            let p = c.chassis_offset + Vec3::new(half.x * s(1), half.y * s(2), half.z * s(4));
            b.pos.z + b.rot.rotate(p).z
        })
        .fold(f64::INFINITY, f64::min);
    assert!(lowest > -0.03, "body sunk {lowest}");
    assert!(up.z < 0.9, "it rolled (up {up:?})");
}

#[test]
fn two_cars_collide_and_do_not_pass_through_each_other() {
    let c = CarConfig::default();
    let h = rest_height(&c);
    let mut w = World::new();
    w.add_static(StaticCollider::ground());
    w.add_car(c.clone(), Vec3::new(-6.0, 0.0, h), Quat::IDENTITY);
    w.add_car(
        c,
        Vec3::new(6.0, 0.0, h),
        Quat::from_roll_pitch_yaw(0.0, 0.0, std::f64::consts::PI),
    );
    w.bodies[0].vel = Vec3::new(8.0, 0.0, 0.0);
    w.bodies[1].vel = Vec3::new(-8.0, 0.0, 0.0);
    let p0: Vec3 = w
        .bodies
        .iter()
        .map(|b| b.vel * b.mass)
        .fold(Vec3::ZERO, |a, b| a + b);
    let mut touched = false;
    for _ in 0..240 {
        w.step(DT);
        touched |= w.contact_count() > 0;
        assert!(w.bodies[0].pos.x < w.bodies[1].pos.x, "passed through");
    }
    assert!(touched);
    let gap = w.bodies[1].pos.x - w.bodies[0].pos.x;
    assert!(gap > 2.0 * 2.2 - 0.1, "overlap: gap {gap}");
    assert!(
        w.bodies[0].vel.x < 1.0 && w.bodies[1].vel.x > -1.0,
        "they stopped each other"
    );
    let p1: Vec3 = w
        .bodies
        .iter()
        .map(|b| b.vel * b.mass)
        .fold(Vec3::ZERO, |a, b| a + b);
    assert!(
        (p1.x - p0.x).abs() < 0.05 * 8.0 * 1500.0,
        "momentum {p0:?} -> {p1:?}"
    );
}

#[test]
fn boxes_and_spheres_fall_and_come_to_rest() {
    let mut w = World::new();
    w.add_static(StaticCollider::ground());
    let mut a = Body::solid(
        Shape::Box {
            half: Vec3::new(0.5, 0.5, 0.5),
        },
        10.0,
    );
    a.pos = Vec3::new(0.0, 0.0, 1.0);
    a.rot = Quat::from_roll_pitch_yaw(0.3, 0.2, 0.0);
    let mut s = Body::solid(Shape::Sphere { radius: 0.3 }, 5.0);
    s.pos = Vec3::new(0.0, 0.0, 3.0);
    w.add_body(a);
    w.add_body(s);
    for _ in 0..2400 {
        w.step(DT);
    }
    for b in &w.bodies {
        assert!(b.vel.length() < 0.05, "{:?}", b.vel);
    }
    let bx = &w.bodies[0];
    assert!(
        (bx.pos.z - 0.5).abs() < 0.02,
        "box rests on a face: z {}",
        bx.pos.z
    );
    assert!(
        w.bodies[1].pos.z > 0.29,
        "the sphere ends up on the ground or the box"
    );
}

#[test]
fn the_same_inputs_give_the_same_bits() {
    let go = || {
        let c = CarConfig::default();
        let h = rest_height(&c);
        let mut w = world_with_car(c, h);
        let mut out = Vec::new();
        for k in 0..1200 {
            let t = k as f64 * DT;
            w.cars[0].inputs = Inputs {
                steering: (2.0 * t).sin() * 0.5,
                throttle: 0.7,
                braking: 0.0,
            };
            w.step(DT);
            let b = body(&w);
            out.push((
                b.pos.x.to_bits(),
                b.pos.y.to_bits(),
                b.rot.z.to_bits(),
                w.cars[0].wheels[3].omega.to_bits(),
            ));
        }
        out
    };
    assert_eq!(go(), go());
}

/// A world without gravity.
fn weightless() -> World {
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    w
}

/// Adds a body at x on the x axis, moving along it at v; returns its index.
fn add_moving(w: &mut World, shape: Shape, mass: f64, x: f64, v: f64) -> usize {
    let mut b = Body::solid(shape, mass);
    b.pos.x = x;
    b.vel.x = v;
    w.add_body(b)
}

fn cube(half: f64) -> Shape {
    Shape::Box {
        half: Vec3::new(half, half, half),
    }
}

const BALL: Shape = Shape::Sphere { radius: 0.3 };

/// Steps one second; returns the body's velocity along x.
fn vx_after_a_second(w: &mut World, body: usize) -> f64 {
    for _ in 0..240 {
        w.step(DT);
    }
    w.bodies[body].vel.x
}

/// What a 1 kg ball thrown at 5 m/s at a plane, a static box and a heavy
/// body comes back with, as a share of its closing speed. `set` is given to
/// what it hits, `ball` to the ball itself.
fn given_back(set: Option<f64>, ball: Option<f64>) -> [f64; 3] {
    [0, 1, 2].map(|what| {
        let mut w = weightless();
        let b = add_moving(&mut w, BALL, 1.0, -2.0, 5.0);
        let target = match what {
            0 => w.add_static(StaticCollider::new(
                Shape::Plane {
                    normal: Vec3::new(-1.0, 0.0, 0.0),
                    offset: 0.0,
                },
                Pose::default(),
            )),
            1 => w.add_static(StaticCollider::new(cube(0.5), Pose::default())),
            _ => add_moving(&mut w, cube(0.5), 1e5, 0.0, 0.0),
        } as u32;
        unsafe {
            if let Some(e) = ball {
                bolid_body_set_restitution(&mut w, b as u32, e);
            }
            match set {
                Some(e) if what < 2 => bolid_static_set_restitution(&mut w, target, e),
                Some(e) => bolid_body_set_restitution(&mut w, target, e),
                None => {}
            }
        }
        -vx_after_a_second(&mut w, b) / 5.0
    })
}

#[test]
fn a_bounce_gives_back_a_tenth_until_set_and_then_what_was_set() {
    let near = |got: [f64; 3], e: f64| {
        assert!(got.iter().all(|g| (g - e).abs() < 1e-3), "{got:?} for {e}");
    };
    near(given_back(None, None), 0.1);
    near(given_back(Some(0.8), None), 0.8);
    near(given_back(Some(0.0), Some(0.0)), 0.0);
    // the larger of the two counts, whichever side it is on
    near(given_back(None, Some(0.8)), 0.8);
    near(given_back(Some(0.5), Some(0.8)), 0.8);
    near(given_back(Some(0.8), Some(0.5)), 0.8);
}

#[test]
fn equal_balls_head_on_swap_velocities_when_all_is_given_back() {
    let mut w = weightless();
    let a = add_moving(&mut w, BALL, 2.0, -1.0, 3.0);
    let b = add_moving(&mut w, BALL, 2.0, 1.0, -5.0);
    unsafe { bolid_body_set_restitution(&mut w, a as u32, 1.0) };
    let va = vx_after_a_second(&mut w, a);
    let vb = w.bodies[b].vel.x;
    assert!(
        (va + 5.0).abs() < 1e-6 && (vb - 3.0).abs() < 1e-6,
        "{va} {vb}"
    );
}

#[test]
fn a_light_box_bounces_off_a_heavy_one_the_host_moves() {
    // The heavy box's state is set before every step, at `speed` along x.
    let hit = |restitution: f64, speed: f64, x: f64| {
        let mut w = weightless();
        let light = add_moving(&mut w, cube(0.1), 1.0, x, -5.0);
        let heavy = add_moving(&mut w, cube(0.5), 1e5, 0.0, speed);
        unsafe { bolid_body_set_restitution(&mut w, heavy as u32, restitution) };
        for k in 0..240 {
            let b = &mut w.bodies[heavy];
            b.pos = Vec3::new(speed * k as f64 * DT, 0.0, 0.0);
            b.rot = Quat::IDENTITY;
            b.vel = Vec3::new(speed, 0.0, 0.0);
            b.ang_vel = Vec3::ZERO;
            w.step(DT);
        }
        w.bodies[light].vel.x
    };
    for (restitution, speed, expected) in [
        (1.0, 0.0, 5.0),
        (0.5, 0.0, 2.5),
        (1.0, 2.0, 9.0), // closing at 7: leaves 7 faster than the heavy box
        (0.5, 2.0, 5.5),
    ] {
        // Within a tenth, wherever in a step they meet: two boxes met before
        // they touch can be given spin, which takes some of the speed.
        for k in 0..20 {
            let v = hit(restitution, speed, 2.0 + 0.001 * k as f64);
            assert!((v - expected).abs() < 0.1 * expected, "{v} vs {expected}");
        }
    }
}

#[test]
fn a_glancing_hit_spins_two_balls_unless_one_is_given_no_friction() {
    // One ball at 5 m/s meets another at rest, off centre; all of the closing
    // speed comes back. Returns how fast the two turn and move afterwards.
    let glance = |friction: Option<f64>| {
        let mut w = weightless();
        let a = add_moving(&mut w, BALL, 1.0, -1.0, 5.0);
        let b = add_moving(&mut w, BALL, 1.0, 1.0, 0.0);
        w.bodies[b].pos.y = 0.3;
        unsafe {
            bolid_body_set_restitution(&mut w, a as u32, 1.0);
            if let Some(f) = friction {
                bolid_body_set_friction(&mut w, a as u32, f);
            }
        }
        vx_after_a_second(&mut w, a);
        let (a, b) = (&w.bodies[a], &w.bodies[b]);
        (
            a.ang_vel.length() + b.ang_vel.length(),
            a.vel.length_squared() + b.vel.length_squared(),
        )
    };
    // as they start, they rub: some of the speed goes into spin
    let (spin, speed2) = glance(None);
    assert!(spin > 0.5 && speed2 < 24.5, "{spin} {speed2}");
    // one side's 0 is enough: nothing rubs, nothing spins, no speed is lost
    let (spin, speed2) = glance(Some(0.0));
    assert!(
        spin < 1e-12 && (speed2 - 25.0).abs() < 1e-9,
        "{spin} {speed2}"
    );
}

/// The last step's contacts, as a host reads them.
fn contacts(w: &World) -> Vec<[f64; CONTACT]> {
    let n = unsafe { bolid_world_contact_count(w) };
    let mut out = vec![0.0; CONTACT * n as usize];
    assert_eq!(
        unsafe { bolid_world_contacts(w, out.as_mut_ptr(), n) },
        n,
        "all are written"
    );
    (0..n as usize)
        .map(|k| core::array::from_fn(|i| out[CONTACT * k + i]))
        .collect()
}

/// Body, kind and the other's index.
fn who(c: &[f64; CONTACT]) -> [f64; 3] {
    [c[0], c[1], c[2]]
}

fn normal(c: &[f64; CONTACT]) -> Vec3 {
    Vec3::new(c[6], c[7], c[8])
}

#[test]
fn a_ball_at_a_plane_is_reported_before_it_is_pushed_and_as_it_bounces() {
    let setup = |speed: f64| {
        let mut w = weightless();
        w.add_static(StaticCollider::new(cube(0.5), {
            Pose::new(Vec3::new(0.0, 50.0, 0.0), Quat::IDENTITY)
        }));
        let mut wall = StaticCollider::new(
            Shape::Plane {
                normal: Vec3::new(-1.0, 0.0, 0.0),
                offset: 0.0,
            },
            Pose::default(),
        );
        wall.restitution = 0.8;
        let wall = w.add_static(wall) as f64;
        let b = add_moving(&mut w, BALL, 2.0, -1.0, speed);
        (w, b, wall)
    };
    // slowly: first a contact that has not touched and does not push
    let (mut w, b, wall) = setup(0.5);
    let mut seen = None;
    for _ in 0..600 {
        let gap = -w.bodies[b].pos.x - 0.3;
        w.step(DT);
        if gap > w.margin {
            assert_eq!(w.contact_count(), 0, "gap {gap}");
        } else {
            let c = contacts(&w);
            assert_eq!(c.len(), 1);
            assert_eq!(who(&c[0]), [b as f64, 1.0, wall]);
            assert!((c[0][9] + gap).abs() < 1e-12, "depth {} gap {gap}", c[0][9]);
            seen = Some(c[0]);
            break;
        }
    }
    let c = seen.expect("the ball arrives");
    println!("near: depth {} impulse {}", c[9], c[10]);
    assert!(c[9] < 0.0 && c[10] == 0.0);
    // fast: the first contact is the bounce
    let (mut w, b, wall) = setup(5.0);
    for _ in 0..240 {
        let before = w.bodies[b].vel.x;
        w.step(DT);
        if w.contact_count() == 0 {
            assert_eq!(w.bodies[b].vel.x, before);
            continue;
        }
        let c = contacts(&w);
        assert_eq!(c.len(), 1);
        assert_eq!(who(&c[0]), [b as f64, 1.0, wall]);
        assert_eq!(normal(&c[0]), Vec3::new(-1.0, 0.0, 0.0));
        assert!((c[0][3]).abs() < 0.02, "point x {}", c[0][3]);
        let expected = 2.0 * (before - w.bodies[b].vel.x);
        println!(
            "bounce: depth {} impulse {} expected {expected}",
            c[0][9], c[0][10]
        );
        assert!((c[0][10] - expected).abs() < 1e-9);
        assert!((c[0][10] - 2.0 * 5.0 * 1.8).abs() < 1e-9);
        return;
    }
    panic!("the ball never arrived");
}

/// Steps until something is met; returns that step's contacts and how much
/// the body's velocity changed in it.
fn first_meeting(w: &mut World, body: usize) -> (Vec<[f64; CONTACT]>, Vec3) {
    for _ in 0..480 {
        let before = w.bodies[body].vel;
        w.step(DT);
        if w.contact_count() > 0 {
            return (contacts(w), w.bodies[body].vel - before);
        }
    }
    panic!("nothing met");
}

#[test]
fn a_static_box_and_a_mesh_are_told_apart_by_kind_and_index() {
    let square = |x: f64| {
        TriMesh::new(
            vec![
                Vec3::new(x, -2.0, -2.0),
                Vec3::new(x, 2.0, -2.0),
                Vec3::new(x, 2.0, 2.0),
                Vec3::new(x, -2.0, 2.0),
            ],
            &[[0, 1, 2], [0, 2, 3]],
        )
    };
    let mut w = weightless();
    w.add_static(StaticCollider::new(
        Shape::Plane {
            normal: Vec3::Z,
            offset: -50.0,
        },
        Pose::default(),
    ));
    let wall = w.add_static(StaticCollider::new(cube(0.5), Pose::default()));
    let b = add_moving(&mut w, BALL, 1.0, -2.0, 5.0);
    let (c, dv) = first_meeting(&mut w, b);
    assert_eq!((wall, c.len()), (1, 1));
    assert_eq!(who(&c[0]), [b as f64, 1.0, 1.0]);
    assert!((normal(&c[0]) - Vec3::new(-1.0, 0.0, 0.0)).length() < 1e-12);
    println!("static box: impulse {} expected {}", c[0][10], -dv.x);
    assert!((c[0][10] + dv.x).abs() < 1e-9);

    let mut w = weightless();
    w.add_mesh(square(100.0));
    let mesh = w.add_mesh(square(0.0));
    let b = add_moving(&mut w, cube(0.2), 3.0, -2.0, 5.0);
    // (off the triangles' shared edge, where a corner counts once for each)
    w.bodies[b].pos.y = 0.3;
    let (c, dv) = first_meeting(&mut w, b);
    assert_eq!((mesh, c.len()), (1, 4));
    for p in &c {
        assert_eq!(who(p), [b as f64, 2.0, 1.0]);
        assert!((normal(p) - Vec3::new(-1.0, 0.0, 0.0)).length() < 1e-12);
    }
    let sum: f64 = c.iter().map(|p| p[10]).sum();
    println!("mesh: impulses {sum} expected {}", -3.0 * dv.x);
    assert!((sum + 3.0 * dv.x).abs() < 1e-9);
}

#[test]
fn two_bodies_are_both_named_with_the_impulse_each_took() {
    let mut w = weightless();
    let a = add_moving(&mut w, BALL, 2.0, -1.0, 3.0);
    let b = add_moving(&mut w, BALL, 3.0, 1.0, -5.0);
    let va = w.bodies[a].vel.x;
    let (c, dvb) = first_meeting(&mut w, b);
    assert_eq!(c.len(), 1);
    // the body is the one added later, the other the earlier one
    assert_eq!(who(&c[0]), [b as f64, 0.0, a as f64]);
    assert_eq!(normal(&c[0]), Vec3::new(1.0, 0.0, 0.0));
    let (to_b, from_a) = (3.0 * dvb.x, 2.0 * (va - w.bodies[a].vel.x));
    println!(
        "two bodies: impulse {} gained {to_b} lost {from_a}",
        c[0][10]
    );
    assert!((c[0][10] - to_b).abs() < 1e-9 && (c[0][10] - from_a).abs() < 1e-9);
}

/// A 10 kg box at rest on the ground.
fn resting_box() -> World {
    let mut w = World::new();
    w.add_static(StaticCollider::ground());
    let mut b = Body::solid(cube(0.5), 10.0);
    b.pos.z = 0.5;
    w.add_body(b);
    for _ in 0..480 {
        w.step(DT);
    }
    w
}

#[test]
fn a_resting_box_is_held_up_by_impulses_that_add_up_to_its_weight() {
    let w = resting_box();
    let c = contacts(&w);
    assert_eq!((c.len(), w.contact_count()), (4, 4));
    let sum: f64 = c.iter().map(|p| p[10]).sum();
    let expected = 10.0 * G * DT;
    println!("resting: impulses {sum} expected {expected}");
    assert!((sum - expected).abs() < 1e-3 * expected);
}

#[test]
fn no_more_contacts_are_written_than_asked_for_and_only_the_last_steps() {
    let mut w = resting_box();
    let all = contacts(&w);
    let mut out = [-7.0; 4 * CONTACT];
    assert_eq!(unsafe { bolid_world_contacts(&w, out.as_mut_ptr(), 2) }, 2);
    assert_eq!(out[..CONTACT], all[0]);
    assert_eq!(out[CONTACT..2 * CONTACT], all[1]);
    assert!(out[2 * CONTACT..].iter().all(|&v| v == -7.0));
    out = [-7.0; 4 * CONTACT];
    assert_eq!(unsafe { bolid_world_contacts(&w, out.as_mut_ptr(), 0) }, 0);
    assert!(out.iter().all(|&v| v == -7.0));
    w.bodies[0].pos.z = 10.0;
    w.step(DT);
    assert_eq!(unsafe { bolid_world_contact_count(&w) }, 0);
    assert_eq!(unsafe { bolid_world_contacts(&w, out.as_mut_ptr(), 4) }, 0);
    assert!(out.iter().all(|&v| v == -7.0));
}

#[test]
fn a_cylinder_on_a_static_box_is_reported_like_the_others() {
    let mut w = World::new();
    w.add_static(StaticCollider::ground());
    let table = w.add_static(StaticCollider::new(
        cube(0.5),
        Pose::new(Vec3::new(0.0, 0.0, 0.5), Quat::IDENTITY),
    ));
    let mut b = Body::solid(
        Shape::Cylinder {
            radius: 0.3,
            half_height: 0.1,
        },
        4.0,
    );
    b.pos.z = 1.1;
    let b = w.add_body(b);
    for _ in 0..480 {
        w.step(DT);
    }
    let c = contacts(&w);
    assert!(c.len() >= 3, "{}", c.len());
    for p in &c {
        assert_eq!(who(p), [b as f64, 1.0, table as f64]);
        assert!((normal(p) - Vec3::Z).length() < 1e-6);
    }
    let sum: f64 = c.iter().map(|p| p[10]).sum();
    let expected = 4.0 * G * DT;
    println!(
        "cylinder: {} points, impulses {sum} expected {expected}",
        c.len()
    );
    assert!((sum - expected).abs() < 1e-3 * expected);
}

#[test]
fn the_same_run_gives_the_same_bytes_of_contacts() {
    let go = || {
        let mut w = World::new();
        w.add_static(StaticCollider::ground());
        for k in 0..6 {
            let shape = [cube(0.3), BALL][k % 2];
            let mut b = Body::solid(shape, 2.0);
            b.pos = Vec3::new(0.1 * k as f64, 0.0, 0.4 + 0.7 * k as f64);
            w.add_body(b);
        }
        let mut out = Vec::new();
        for _ in 0..600 {
            w.step(DT);
            for c in contacts(&w) {
                out.extend(c.map(f64::to_bits));
            }
        }
        out
    };
    let first = go();
    assert!(!first.is_empty());
    assert_eq!(first, go());
}
