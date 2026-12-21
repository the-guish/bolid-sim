use bolid_sim::car::CarState;
use bolid_sim::{CarConfig, Features, Inputs, Quat, StaticCollider, Vec3, World};

const DT: f64 = 1.0 / 240.0;

fn rest_height(c: &CarConfig) -> f64 {
    c.wheels[0].radius - c.wheels[0].position.z
}

fn world(c: CarConfig, speed: f64) -> World {
    let mut w = World::new();
    w.add_static(StaticCollider::ground());
    let h = rest_height(&c);
    let car = w.add_car(c, Vec3::new(0.0, 0.0, h), Quat::IDENTITY);
    let cr = &mut w.cars[car];
    let omega: Vec<f64> = cr.config.wheels.iter().map(|x| speed / x.radius).collect();
    let rpm = speed / cr.config.wheels[2].radius * cr.config.trans.ratios[2] * 60.0
        / (2.0 * std::f64::consts::PI);
    let state = CarState {
        pos: Vec3::new(0.0, 0.0, h),
        rot: Quat::IDENTITY,
        vel: Vec3::new(speed, 0.0, 0.0),
        gear: if speed > 0.0 { 3 } else { 1 },
        rpm,
        ..CarState::default()
    };
    cr.reset(&mut w.bodies[cr.body], &state, &omega);
    w
}

fn run(w: &mut World, steps: usize, inputs: Inputs) {
    w.cars[0].inputs = inputs;
    for _ in 0..steps {
        w.step(DT);
    }
}

#[test]
fn the_basic_model_still_drives_brakes_and_turns() {
    let c = CarConfig {
        features: Features::NONE,
        ..CarConfig::default()
    };
    let mut w = world(c, 0.0);
    run(
        &mut w,
        1200,
        Inputs {
            throttle: 1.0,
            ..Inputs::default()
        },
    );
    let v = w.bodies[0].vel.x;
    assert!(v > 15.0, "speed {v}");
    let ws = &w.cars[0].wheels;
    assert!(
        (ws[2].omega * 0.32 - v).abs() < 0.1,
        "wheels roll with the ground"
    );
    run(
        &mut w,
        2400,
        Inputs {
            braking: 1.0,
            ..Inputs::default()
        },
    );
    assert!(w.bodies[0].vel.length() < 0.05, "{:?}", w.bodies[0].vel);
    let mut w = world(
        CarConfig {
            features: Features::NONE,
            ..CarConfig::default()
        },
        15.0,
    );
    run(
        &mut w,
        480,
        Inputs {
            steering: 0.1,
            throttle: 0.3,
            ..Inputs::default()
        },
    );
    assert!(w.bodies[0].ang_vel.z > 0.1);
}

#[test]
fn every_feature_can_be_switched_off_on_its_own() {
    for name in Features::NAMES {
        let mut f = Features::ALL;
        *f.get_mut(name).unwrap() = false;
        let mut w = world(
            CarConfig {
                features: f,
                ..CarConfig::default()
            },
            12.0,
        );
        for k in 0..960 {
            let t = k as f64 * DT;
            w.cars[0].inputs = Inputs {
                steering: 0.3 * (2.0 * t).sin(),
                throttle: 0.5,
                braking: if t > 3.0 { 0.6 } else { 0.0 },
            };
            w.step(DT);
        }
        let b = &w.bodies[0];
        assert!(
            b.is_finite() && b.pos.z > 0.3 && b.vel.length() < 20.0,
            "{name}: {:?}",
            b.pos
        );
    }
}

#[test]
fn relaxation_delays_the_side_force_after_a_steering_step() {
    let ay_after = |relax: bool| {
        let mut f = Features::ALL;
        f.relaxation = relax;
        let mut c = CarConfig {
            features: f,
            ..CarConfig::default()
        };
        for wh in &mut c.wheels {
            wh.relaxation_y = 1.0;
        }
        let mut w = world(c, 15.0);
        run(
            &mut w,
            6,
            Inputs {
                steering: 0.1,
                throttle: 0.2,
                ..Inputs::default()
            },
        );
        w.cars[0].wheels[0].fy
    };
    let instant = ay_after(false);
    let relaxed = ay_after(true);
    assert!(
        relaxed > 0.0 && relaxed < 0.8 * instant,
        "{relaxed} vs {instant}"
    );
}

#[test]
fn compliance_steer_against_the_side_force_gives_understeer() {
    let yaw = |c_steer: f64| {
        let mut c = CarConfig {
            features: Features::ALL,
            ..CarConfig::default()
        };
        for wh in c.wheels.iter_mut().filter(|w| w.axle == 0) {
            wh.compliance_steer = c_steer;
        }
        let mut w = world(c, 15.0);
        run(
            &mut w,
            720,
            Inputs {
                steering: 0.08,
                throttle: 0.25,
                ..Inputs::default()
            },
        );
        w.bodies[0].ang_vel.z
    };
    let stiff = yaw(0.0);
    let compliant = yaw(-2e-5);
    assert!(
        compliant < 0.95 * stiff && compliant > 0.0,
        "{compliant} vs {stiff}"
    );
}

#[test]
fn camber_thrust_leans_with_the_wheel() {
    let mut c = CarConfig {
        features: Features::ALL,
        ..CarConfig::default()
    };
    for wh in &mut c.wheels {
        wh.static_camber = 0.0;
        wh.camber_recovery = 0.0;
        wh.camber_stiffness = 0.2;
    }
    let mut w = world(c, 15.0);
    run(
        &mut w,
        480,
        Inputs {
            steering: 0.05,
            throttle: 0.25,
            ..Inputs::default()
        },
    );
    let ws = &w.cars[0].wheels;
    // A left turn rolls the body right: the wheels lean right (negative), against the turn.
    assert!(
        ws.iter().all(|x| x.lean < 0.0),
        "{:?}",
        ws.iter().map(|x| x.lean).collect::<Vec<_>>()
    );
}
