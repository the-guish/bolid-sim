// Cars on a triangle-mesh ground: wheels ride it, walls stop the body,
// and the host's extras (downforce, surface grip, forces, parking a car).
use bolid_sim_lite::mesh::TriMesh;
use bolid_sim_lite::{CarConfig, Inputs, Quat, StaticCollider, Vec3, World};

const DT: f64 = 1.0 / 240.0;

/// A 200 m by 40 m strip of ground at z = 0 in 2 m squares, between walls
/// 1.2 m high at y = ±20, and a wall across its end at x = 100.
fn track() -> TriMesh {
    let mut v = Vec::new();
    let mut t = Vec::new();
    let (nx, ny) = (100, 20);
    for j in 0..=ny {
        for i in 0..=nx {
            v.push(Vec3::new(
                i as f64 * 2.0 - 100.0,
                j as f64 * 2.0 - 20.0,
                0.0,
            ));
        }
    }
    let r = (nx + 1) as u32;
    for j in 0..ny {
        for i in 0..nx {
            let k = j as u32 * r + i as u32;
            t.push([k, k + 1, k + r + 1]);
            t.push([k, k + r + 1, k + r]);
        }
    }
    let mut wall = |a: Vec3, b: Vec3| {
        let w = v.len() as u32;
        v.extend([a, b, b + Vec3::Z * 1.2, a + Vec3::Z * 1.2]);
        t.push([w, w + 1, w + 2]);
        t.push([w, w + 2, w + 3]);
    };
    wall(Vec3::new(-100.0, 20.0, 0.0), Vec3::new(100.0, 20.0, 0.0));
    wall(Vec3::new(100.0, -20.0, 0.0), Vec3::new(-100.0, -20.0, 0.0));
    wall(Vec3::new(100.0, -20.0, 0.0), Vec3::new(100.0, 20.0, 0.0));
    TriMesh::new(v, &t)
}

fn rest_height(c: &CarConfig) -> f64 {
    c.wheels[0].radius - c.wheels[0].position.z
}

fn on(ground: &str, c: CarConfig, x: f64) -> World {
    let mut w = World::new();
    if ground == "mesh" {
        w.add_mesh(track());
    } else {
        w.add_static(StaticCollider::ground());
    }
    let h = rest_height(&c);
    w.add_car(c, Vec3::new(x, 0.0, h), Quat::IDENTITY);
    w
}

fn run(w: &mut World, steps: usize, inputs: Inputs) {
    for c in &mut w.cars {
        c.inputs = inputs;
    }
    for _ in 0..steps {
        w.step(DT);
    }
}

const HOLD: Inputs = Inputs {
    steering: 0.0,
    throttle: 0.0,
    braking: 1.0,
};
const FLOOR: Inputs = Inputs {
    steering: 0.0,
    throttle: 1.0,
    braking: 0.0,
};

#[test]
fn a_car_sits_and_drives_on_a_mesh_as_on_a_plane() {
    let mut plane = on("plane", CarConfig::default(), -60.0);
    let mut mesh = on("mesh", CarConfig::default(), -60.0);
    for w in [&mut plane, &mut mesh] {
        run(w, 960, HOLD);
        run(w, 960, FLOOR);
    }
    let (p, m) = (&plane.bodies[0], &mesh.bodies[0]);
    assert!(
        (p.pos - m.pos).length() < 0.02,
        "{:?} vs {:?}",
        p.pos,
        m.pos
    );
    assert!((p.vel - m.vel).length() < 0.02);
    let load: f64 = mesh.cars[0].wheels.iter().map(|w| w.load).sum();
    assert!(
        (load - CarConfig::default().mass * 9.81).abs() < 0.05 * load,
        "{load}"
    );
}

#[test]
fn a_wall_stops_the_car() {
    let mut w = on("mesh", CarConfig::default(), 60.0);
    run(&mut w, 240, HOLD);
    run(&mut w, 240 * 8, FLOOR);
    let b = &w.bodies[0];
    let front = b.pos.x + CarConfig::default().chassis_half.x;
    assert!(front < 100.1, "through the wall: nose at {front}");
    assert!(front > 99.0, "stopped short of the wall: nose at {front}");
    assert!(b.rot.rotate(Vec3::Z).z > 0.9, "still upright");
}

#[test]
fn downforce_loads_the_wheels_with_speed() {
    let mut c = CarConfig {
        drag: 0.0,
        ..CarConfig::default()
    };
    let mut plain = on("plane", c.clone(), 0.0);
    c.lift = [0.3, 0.5];
    let mut aero = on("plane", c, 0.0);
    for w in [&mut plain, &mut aero] {
        run(w, 480, HOLD);
        let b = &mut w.bodies[0];
        b.vel = Vec3::new(40.0, 0.0, 0.0);
        for wh in &mut w.cars[0].wheels {
            wh.omega = 40.0 / 0.32;
        }
        run(w, 120, Inputs::default());
    }
    let load = |w: &World, axle: usize| -> f64 {
        w.cars[0]
            .wheels
            .iter()
            .zip(&w.cars[0].config.wheels)
            .filter(|(_, c)| c.axle == axle)
            .map(|(w, _)| w.load)
            .sum()
    };
    let v2 = aero.bodies[0].vel.x.powi(2);
    let front = load(&aero, 0) - load(&plain, 0);
    let rear = load(&aero, 1) - load(&plain, 1);
    assert!(
        (front - 0.3 * v2).abs() < 0.15 * 0.3 * v2,
        "front {front} vs {}",
        0.3 * v2
    );
    assert!(
        (rear - 0.5 * v2).abs() < 0.15 * 0.5 * v2,
        "rear {rear} vs {}",
        0.5 * v2
    );
}

#[test]
fn the_hosts_surface_grip_scales_the_tyres() {
    let stop = |grip: f64| {
        let mut w = on("mesh", CarConfig::default(), -80.0);
        run(&mut w, 480, HOLD);
        w.bodies[0].vel = Vec3::new(20.0, 0.0, 0.0);
        for wh in &mut w.cars[0].wheels {
            wh.omega = 20.0 / 0.32;
        }
        for g in &mut w.cars[0].wheel_grip {
            *g = grip;
        }
        run(&mut w, 240, HOLD);
        w.bodies[0].vel.x
    };
    let (dry, wet) = (stop(1.0), stop(0.3));
    assert!(dry < 20.0 - 5.0, "dry: {dry} m/s after a second's braking");
    assert!(wet > dry + 3.0, "wet {wet} vs dry {dry}");
}

#[test]
fn a_parked_car_takes_no_part() {
    let mut w = on("mesh", CarConfig::default(), 0.0);
    let h = rest_height(&CarConfig::default());
    w.add_car(
        CarConfig::default(),
        Vec3::new(10.0, 0.0, h + 1.0),
        Quat::IDENTITY,
    );
    let parked = w.cars[1].body;
    w.bodies[parked].enabled = false;
    run(&mut w, 480, HOLD);
    assert_eq!(w.bodies[parked].pos, Vec3::new(10.0, 0.0, h + 1.0));
    // a force on a parked body does nothing, and is gone when it comes back
    w.bodies[parked].add_force_at(Vec3::new(1e6, 0.0, 0.0), Vec3::new(10.0, 0.0, h + 1.0));
    w.step(DT);
    assert_eq!(w.bodies[parked].vel, Vec3::ZERO);
    w.bodies[parked].enabled = true;
    run(&mut w, 960, HOLD);
    let b = &w.bodies[parked];
    assert!(
        (b.pos.z - h).abs() < 0.05 && b.vel.length() < 0.05,
        "{:?}",
        b.pos
    );
}

#[test]
fn the_host_can_ease_each_wheels_brake() {
    let stop = |share: f64| {
        let mut w = on("mesh", CarConfig::default(), -80.0);
        run(&mut w, 480, HOLD);
        w.bodies[0].vel = Vec3::new(20.0, 0.0, 0.0);
        for wh in &mut w.cars[0].wheels {
            wh.omega = 20.0 / 0.32;
        }
        for b in &mut w.cars[0].wheel_brake {
            *b = share;
        }
        run(&mut w, 240, HOLD);
        w.bodies[0].vel.x
    };
    let (full, eased, none) = (stop(1.0), stop(0.3), stop(0.0));
    assert!(full < eased && eased < none, "{full} {eased} {none}");
    assert!(none > 19.0, "no brakes: {none} m/s");
}

#[test]
fn with_the_clutch_held_open_the_engine_drives_nothing() {
    let mut w = on("mesh", CarConfig::default(), 0.0);
    run(&mut w, 480, HOLD);
    w.cars[0].drivetrain.declutched = true;
    run(&mut w, 480, FLOOR);
    assert!(w.bodies[0].vel.length() < 0.02, "{:?}", w.bodies[0].vel);
    assert!(w.cars[0].drivetrain.rpm() > 2000.0, "the engine revs free");
    w.cars[0].drivetrain.declutched = false;
    run(&mut w, 480, FLOOR);
    assert!(w.bodies[0].vel.x > 3.0, "and pulls away once it bites");
}

/// A slope falling 0.27 m per m along x (about 15°), from x = 0 to 40, in
/// 0.5 m squares: one smooth surface.
fn slope() -> TriMesh {
    let mut v = Vec::new();
    let mut t = Vec::new();
    let (nx, ny) = (80, 20);
    for j in 0..=ny {
        for i in 0..=nx {
            let x = i as f64 * 0.5;
            v.push(Vec3::new(x, j as f64 * 0.5 - 5.0, -0.27 * x));
        }
    }
    let r = (nx + 1) as u32;
    for j in 0..ny {
        for i in 0..nx {
            let k = j as u32 * r + i as u32;
            t.push([k, k + 1, k + r + 1]);
            t.push([k, k + r + 1, k + r]);
        }
    }
    TriMesh::new(v, &t)
}

#[test]
fn only_borders_and_bends_are_sharp_edges() {
    let m = slope();
    let sharp = |i: usize| m.sharp[i].count_ones();
    // inside the slope no edge is sharp; along its border a triangle has one or two
    let inner = (0..m.triangles.len()).filter(|&i| sharp(i) == 0).count();
    assert!(
        inner > m.triangles.len() * 8 / 10,
        "{inner} of {}",
        m.triangles.len()
    );
    assert!((0..m.triangles.len()).all(|i| sharp(i) <= 2));
    // a wall's top and ends are sharp
    let w = track();
    let walls = (w.triangles.len() - 6)..w.triangles.len();
    assert!(walls.clone().all(|i| w.sharp[i] != 0));
}

#[test]
fn a_box_landing_nose_first_on_a_slope_slides_on() {
    // a 2 t box 3.5 m long, pitched 30° nose down, coming down at 8 m/s and
    // forward at 14 m/s onto the smooth slope: it slows by friction, but the
    // grid's lines inside the slope don't stop it like a wall
    let mut w = World::new();
    w.add_mesh(slope());
    let mut b = bolid_sim_lite::Body::solid(
        bolid_sim_lite::Shape::Box {
            half: Vec3::new(1.74, 0.82, 0.75),
        },
        2000.0,
    );
    b.pos = Vec3::new(10.0, 0.0, -1.42);
    b.rot = Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_6);
    b.vel = Vec3::new(14.0, 0.0, -8.0);
    let i = w.add_body(b);
    for _ in 0..48 {
        w.step(DT);
    }
    let v = w.bodies[i].vel;
    assert!(v.x > 7.0, "forward speed {:.1} m/s", v.x);
}

/// A body's energy, J: moving, spinning and height.
fn energy(b: &bolid_sim_lite::Body) -> f64 {
    let r = b.rot.to_mat3();
    let spin = b.ang_vel.dot(b.inertia.rotated(&r).mul_vec(b.ang_vel));
    0.5 * b.mass * b.vel.dot(b.vel) + 0.5 * spin + b.mass * 9.81 * b.pos.z
}

#[test]
fn a_box_with_a_corner_deep_behind_a_wall_is_eased_out_not_thrown() {
    // a car-sized box at rest over a wall 1.2 m high, one end 1 m past it
    // and below its top: it was thrown out at 60 m/s
    let mut w = World::new();
    w.add_mesh(track());
    let mut b = bolid_sim_lite::Body::solid(
        bolid_sim_lite::Shape::Box {
            half: Vec3::new(2.2, 0.9, 0.6),
        },
        1600.0,
    );
    b.pos = Vec3::new(0.0, 18.9, 1.3);
    b.rot = Quat::from_axis_angle(Vec3::Z, 1.5) * Quat::from_axis_angle(Vec3::Y, 0.3);
    let start = energy(&b);
    let i = w.add_body(b);
    let mut fastest: f64 = 0.0;
    for _ in 0..(3.0 / DT) as usize {
        w.step(DT);
        fastest = fastest.max(w.bodies[i].vel.length());
        assert!(w.bodies[i].is_finite());
        // the push gives it about 15 kJ (1500 kJ in the race trace this came from)
        assert!(energy(&w.bodies[i]) < start + 20e3);
    }
    assert!(fastest < 6.0, "{fastest} m/s");
}

#[test]
fn a_box_passes_over_the_edge_of_a_steep_drop_without_touching_it() {
    // flat ground, then a 50° slope down: a car-sized box flying level
    // 0.25 m above the flat has its front corners beyond the edge and its
    // centre before it, under the slope's plane carried on upwards
    let v = [(-50.0, 0.0), (0.0, 0.0), (8.0, -9.5), (60.0, -9.5)];
    let points = v
        .iter()
        .flat_map(|&(x, z)| [Vec3::new(x, -20.0, z), Vec3::new(x, 20.0, z)])
        .collect();
    let faces: Vec<[u32; 3]> = (0..3u32)
        .flat_map(|k| {
            let a = 2 * k;
            [[a, a + 2, a + 3], [a, a + 3, a + 1]]
        })
        .collect();
    let mut w = World::new();
    w.add_mesh(TriMesh::new(points, &faces));
    let mut b = bolid_sim_lite::Body::solid(
        bolid_sim_lite::Shape::Box {
            half: Vec3::new(2.2, 0.9, 0.6),
        },
        1600.0,
    );
    b.pos = Vec3::new(-6.0, 0.0, 0.85);
    b.vel = Vec3::new(40.0, 0.0, 0.5);
    let i = w.add_body(b);
    for _ in 0..(0.3 / DT) as usize {
        w.step(DT);
        let v = w.bodies[i].vel;
        assert!((v.x - 40.0).abs() < 1e-9, "pushed back at {v:?}");
        assert!(w.bodies[i].ang_vel.length() < 1e-9);
    }
    assert!(w.bodies[i].pos.x > 5.0);
}

#[test]
fn a_tumbling_body_keeps_its_spin_in_the_air() {
    // the car of a race trace, thrown spinning on every axis: its spin's
    // energy grew by three quarters over a 4.5 s flight
    let mut w = World::new();
    let inertia = bolid_sim_lite::Mat3::diagonal(Vec3::new(712.0, 2350.0, 2350.0));
    let mut b = bolid_sim_lite::Body::new(1600.0, inertia);
    b.ang_vel = Vec3::new(-10.2, 7.7, 0.55);
    b.vel = Vec3::new(33.3, -2.9, 21.8);
    let momentum = |b: &bolid_sim_lite::Body| {
        let r = b.rot.to_mat3();
        b.inertia.rotated(&r).mul_vec(b.ang_vel)
    };
    let spin = |b: &bolid_sim_lite::Body| 0.5 * b.ang_vel.dot(momentum(b));
    let (l0, e0) = (momentum(&b), spin(&b));
    let i = w.add_body(b);
    for _ in 0..(4.5 / DT) as usize {
        w.step(DT);
    }
    let b = &w.bodies[i];
    assert!((momentum(b) - l0).length() < 1e-6 * l0.length());
    let drift = spin(b) / e0 - 1.0;
    assert!(drift.abs() < 0.01, "spin energy off by {drift}");
}
