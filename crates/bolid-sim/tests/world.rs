use bolid_sim::car::CarState;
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
