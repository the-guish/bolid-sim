use bolid_sim_lite::shape::Shape;
use bolid_sim_lite::{BoatConfig, BoatInputs, Body, Quat, Vec3, World};

const DT: f64 = 1.0 / 240.0;
const G: f64 = 9.81;
const RHO: f64 = 1000.0;

fn sea() -> World {
    let mut w = World::new();
    w.water.density = RHO;
    w
}

fn chop(w: &mut World) {
    w.water.add_wave(0.12, 9.0, 2.8, 0.0, G);
    w.water.add_wave(0.06, 4.0, 2.2, 1.0, G);
}

fn with_boat(mut w: World, c: BoatConfig) -> World {
    w.add_boat(c, Vec3::new(0.0, 0.0, 0.2), Quat::IDENTITY);
    w
}

fn run(w: &mut World, seconds: f64, steering: f64, throttle: f64) {
    w.boats[0].inputs = BoatInputs {
        steering,
        throttle,
        trim: 0.0,
    };
    for _ in 0..(seconds / DT).round() as usize {
        w.step(DT);
    }
}

fn speed(w: &World) -> f64 {
    w.bodies[0].vel.length()
}

/// Degrees: bow up, and port side up (leaning right).
fn pitch_roll(b: &Body) -> (f64, f64) {
    (
        b.rot.rotate(Vec3::X).z.asin().to_degrees(),
        b.rot.rotate(Vec3::Y).z.asin().to_degrees(),
    )
}

// ---------- water and what floats ----------

#[test]
fn what_floats_lies_as_deep_as_archimedes_says() {
    let mut w = sea();
    let shapes = [
        Shape::Box {
            half: Vec3::new(1.0, 0.8, 0.2),
        },
        Shape::Cylinder {
            radius: 0.5,
            half_height: 0.2,
        },
        Shape::Sphere { radius: 0.4 },
    ];
    let volume = [1.28, 0.25 * std::f64::consts::PI * 0.4, 0.268];
    for (i, shape) in shapes.into_iter().enumerate() {
        let mut b = Body::solid(shape, 0.5 * RHO * volume[i]);
        b.pos = Vec3::new(0.0, 10.0 * i as f64, 0.3);
        let b = w.add_body(b);
        assert!(w.float(b, 1.0));
    }
    let mut lead = Body::solid(Shape::Sphere { radius: 0.1 }, 47.0);
    lead.pos = Vec3::new(30.0, 0.0, 0.0);
    let lead = w.add_body(lead);
    w.float(lead, 1.0);
    for _ in 0..7200 {
        w.step(DT);
    }
    // Half as heavy as water: half under, so the middle is at the surface.
    for b in &w.bodies[..3] {
        assert!(b.pos.z.abs() < 0.01, "{}", b.pos.z);
        assert!(b.vel.length() < 0.02, "{}", b.vel.length());
    }
    assert!(w.bodies[lead].pos.z < -10.0, "lead sinks");
}

#[test]
fn waves_run_at_the_speed_of_their_length_and_start_again_from_their_time() {
    let mut w = sea();
    w.water.add_wave(0.3, 20.0, 0.0, 0.0, G);
    assert!((w.water.surface(0.0, 5.0).height - 0.3).abs() < 1e-12);
    let c = (G * 20.0 / (2.0 * std::f64::consts::PI)).sqrt();
    w.water.time = 3.0;
    assert!((w.water.surface(3.0 * c, 0.0).height - 0.3).abs() < 1e-9);
    // a current carries them on top
    w.water.current = (2.0, 0.0);
    assert!((w.water.surface(3.0 * (c + 2.0), 0.0).height - 0.3).abs() < 1e-9);
    let was = w.water.surface(1.0, 1.0);
    for _ in 0..100 {
        w.step(DT);
    }
    assert_ne!(w.water.surface(1.0, 1.0), was);
    w.water.time = 3.0;
    assert_eq!(w.water.surface(1.0, 1.0), was);
}

#[test]
fn the_current_carries_a_buoy_and_a_boat() {
    let mut w = sea();
    w.water.current = (1.0, -0.5);
    w = with_boat(w, BoatConfig::default());
    let mut b = Body::solid(Shape::Sphere { radius: 0.3 }, 20.0);
    b.pos = Vec3::new(0.0, 20.0, 0.0);
    let b = w.add_body(b);
    w.float(b, 1.0);
    run(&mut w, 90.0, 0.0, 0.0);
    for b in &w.bodies {
        let off = b.vel - Vec3::new(1.0, -0.5, 0.0);
        assert!(off.length() < 0.15, "{off:?}");
    }
}

#[test]
fn light_things_in_fast_water_stay_finite_at_sixty_steps_a_second() {
    let mut w = sea();
    chop(&mut w);
    for (i, r) in [0.05, 0.1, 0.3].into_iter().enumerate() {
        let mut b = Body::solid(Shape::Sphere { radius: r }, 200.0 * r * r * r);
        b.pos.y = 5.0 * i as f64;
        b.vel = Vec3::new(40.0, 0.0, -20.0);
        let b = w.add_body(b);
        w.float(b, 1.0);
    }
    for _ in 0..1200 {
        w.step(1.0 / 60.0);
    }
    for b in &w.bodies {
        assert!(b.pos.z.abs() < 1.0 && b.vel.length() < 3.0, "{b:?}");
    }
}

// ---------- the hull ----------

#[test]
fn lies_level_and_still_with_its_weight_afloat() {
    let c = BoatConfig::default();
    let com = c.com_z;
    let mut w = with_boat(sea(), c);
    run(&mut w, 20.0, 0.0, 0.0);
    let b = &w.bodies[0];
    let (pitch, roll) = pitch_roll(b);
    let draught = com - b.pos.z;
    assert!((0.1..0.35).contains(&draught), "draught {draught}");
    assert!(pitch.abs() < 1.5 && roll.abs() < 0.01, "{pitch} {roll}");
    assert!(speed(&w) < 0.02, "{}", speed(&w));
    // Leant on, it comes back upright.
    w.bodies[0].rot = Quat::from_roll_pitch_yaw(0.5, 0.0, 0.0);
    run(&mut w, 10.0, 0.0, 0.0);
    assert!(pitch_roll(&w.bodies[0]).1.abs() < 1.0);
}

/// Savitsky's equations for a prismatic planing hull whose forces all pass
/// through its centre of mass: trim (degrees), drag over weight, and whether
/// they apply, which is while the water reaches the chines ahead of the
/// transom. D. Savitsky, "Hydrodynamic Design of Planing Hulls", Marine
/// Technology 1(1), 1964.
fn savitsky(c: &BoatConfig, v: f64) -> (f64, f64, bool) {
    let b = c.beam;
    let cv2 = v * v / (G * b);
    let q = 0.5 * RHO * v * v * b * b;
    // Wetted length in beams, from where the lift must be.
    let (mut lo, mut hi) = (0.05, 8.0);
    for _ in 0..60 {
        let l: f64 = 0.5 * (lo + hi);
        if b * l * (0.75 - 1.0 / (5.21 * cv2 / (l * l) + 2.39)) < c.com_x {
            lo = l;
        } else {
            hi = l;
        }
    }
    let l: f64 = 0.5 * (lo + hi);
    let weight = c.mass * G;
    let mut lift = weight / q;
    for _ in 0..100 {
        lift = weight / q + 0.0065 * c.deadrise.to_degrees() * lift.powf(0.6);
    }
    let trim = (lift / (0.012 * l.sqrt() + 0.0055 * l.powf(2.5) / cv2)).powf(1.0 / 1.1);
    let t = trim.to_radians();
    let reynolds = v * l * b / 1e-6;
    let friction = 0.075 / (reynolds.log10() - 2.0).powi(2);
    let drag = weight * t.tan() + q * l * friction / (c.deadrise.cos() * t.cos());
    let chines = l > c.deadrise.tan() / (2.0 * std::f64::consts::PI * t.tan());
    (trim, drag / weight, chines)
}

#[test]
fn planes_as_savitskys_equations_say() {
    let (mut trims, mut drags, mut n) = (0.0, 0.0, 0.0);
    for (mass, com_x, deadrise) in [
        (1100.0, 2.4, 0.35),
        (1100.0, 2.0, 0.35),
        (1600.0, 2.4, 0.35),
        (1600.0, 2.0, 0.35),
        (1100.0, 2.4, 0.17),
        (1600.0, 2.0, 0.17),
        (1100.0, 2.4, 0.0),
    ] {
        // The bare hull, towed through its centre of mass.
        let c = BoatConfig {
            mass,
            com_x,
            deadrise,
            air_drag: 0.0,
            leg_area: 0.0,
            leg_drag: 0.0,
            ..BoatConfig::default()
        };
        for v in [6.0, 8.0, 10.0, 12.0, 15.0, 20.0, 25.0] {
            let (trim, drag, applies) = savitsky(&c, v);
            if !applies {
                continue;
            }
            let mut w = with_boat(sea(), c.clone());
            let (mut got_trim, mut got_drag) = (0.0, 0.0);
            let (mut low, mut high) = (f64::MAX, f64::MIN);
            for i in 0..4800 {
                w.bodies[0].vel.x = v;
                w.step(DT);
                if i >= 3600 {
                    let (p, _) = pitch_roll(&w.bodies[0]);
                    got_trim += p / 1200.0;
                    got_drag += (v - w.bodies[0].vel.x) / DT / G / 1200.0;
                    (low, high) = (low.min(p), high.max(p));
                }
            }
            let case = format!("{mass} kg, {com_x} m, {deadrise} rad, {v} m/s");
            println!("{case}: trim {got_trim:.2} ({trim:.2}), drag {got_drag:.3} ({drag:.3})");
            assert!((got_trim - trim).abs() < 1.0, "{case}: {got_trim} {trim}");
            assert!(
                (got_drag / drag - 1.0).abs() < 0.4,
                "{case}: {got_drag} {drag}"
            );
            assert!(high - low < 0.3, "{case}: pitches by {}", high - low);
            trims += (got_trim - trim).powi(2);
            drags += (got_drag / drag - 1.0).powi(2);
            n += 1.0;
        }
    }
    let (trims, drags) = ((trims / n).sqrt(), (drags / n).sqrt());
    println!("{n} cases: trim within {trims:.2} degrees, drag within {drags:.2} (rms)");
    assert!(n > 30.0 && trims < 0.5 && drags < 0.2);
}

// ---------- driving ----------

#[test]
fn climbs_onto_the_plane_and_lifts_its_bow_on_the_way() {
    let mut w = with_boat(sea(), BoatConfig::default());
    run(&mut w, 5.0, 0.0, 0.0);
    let (rest, wet) = (w.bodies[0].pos.z, w.boats[0].wet);
    let mut most: f64 = 0.0;
    for _ in 0..100 {
        run(&mut w, 0.2, 0.0, 1.0);
        most = most.max(pitch_roll(&w.bodies[0]).0);
    }
    let (pitch, _) = pitch_roll(&w.bodies[0]);
    assert!((22.0..32.0).contains(&speed(&w)), "{}", speed(&w));
    assert!(most > pitch + 1.5, "{most} then {pitch}");
    assert!(w.bodies[0].pos.z > rest + 0.1 && w.boats[0].wet < 0.5 * wet);
    assert!((4800.0..6000.0).contains(&w.boats[0].rpm()));
}

#[test]
fn turns_the_way_it_is_steered_leaning_in() {
    for steering in [0.3, 0.6, 1.0, -1.0] {
        let mut w = with_boat(sea(), BoatConfig::default());
        run(&mut w, 20.0, 0.0, 1.0);
        let (mut lean, mut turned) = (0.0, 0.0);
        for _ in 0..80 {
            run(&mut w, 0.1, steering, 1.0);
            let (_, roll) = pitch_roll(&w.bodies[0]);
            assert!(roll.abs() < 25.0, "{steering}: {roll}");
            lean += roll / 80.0;
            turned += w.bodies[0].ang_vel.z / 80.0;
        }
        let side: f64 = steering.signum();
        assert!(turned * side > 0.15, "{steering}: {turned}");
        assert!(lean * side < -2.0, "{steering}: {lean}");
    }
}

#[test]
fn steers_little_without_throttle_and_stops_by_going_astern() {
    let from = |steering: f64, throttle: f64, seconds: f64| {
        let mut w = with_boat(sea(), BoatConfig::default());
        run(&mut w, 20.0, 0.0, 1.0);
        run(&mut w, 4.0, 0.0, 0.0);
        run(&mut w, seconds, steering, throttle);
        w
    };
    let yaw = |w: &World| w.bodies[0].ang_vel.z;
    let (on, off) = (yaw(&from(1.0, 0.5, 2.0)), yaw(&from(1.0, 0.0, 2.0)));
    assert!(on > 2.0 * off && off > 0.0, "{on} {off}");
    let ahead = |w: &World| w.bodies[0].vel.x;
    let (coasting, astern) = (ahead(&from(0.0, 0.0, 3.0)), ahead(&from(0.0, -1.0, 3.0)));
    assert!(astern < 0.5 * coasting, "{astern} {coasting}");
    assert!(ahead(&from(0.0, -1.0, 12.0)) < -2.0, "then backs away");
}

#[test]
fn a_full_boat_speeds_up_more_slowly() {
    let reach = |mass: f64| {
        let mut w = with_boat(
            sea(),
            BoatConfig {
                mass,
                ..BoatConfig::default()
            },
        );
        run(&mut w, 5.0, 0.0, 1.0);
        speed(&w)
    };
    let (light, full) = (reach(1100.0), reach(1600.0));
    assert!(full < 0.9 * light, "{light} {full}");
}

#[test]
fn the_propeller_races_out_of_the_water_and_the_boat_lands() {
    let mut w = with_boat(sea(), BoatConfig::default());
    run(&mut w, 20.0, 0.0, 1.0);
    let rpm = w.boats[0].rpm();
    w.bodies[0].pos.z += 1.5;
    run(&mut w, 0.3, 0.0, 1.0);
    let b = &w.boats[0];
    assert!(b.wet == 0.0 && b.immersion == 0.0 && b.thrust == 0.0);
    assert!(b.rpm() > rpm + 300.0, "{} {rpm}", b.rpm());
    run(&mut w, 5.0, 0.0, 1.0);
    let (pitch, roll) = pitch_roll(&w.bodies[0]);
    assert!(pitch.abs() < 6.0 && roll.abs() < 6.0, "{pitch} {roll}");
    assert!(w.boats[0].wet > 0.05 && speed(&w) > 20.0);
}

#[test]
fn drives_the_same_at_sixty_steps_a_second_and_exactly_the_same_twice() {
    let drive = |dt: f64| {
        let mut w = with_boat(sea(), BoatConfig::default());
        for (seconds, steering) in [(15.0, 0.0), (4.0, 0.5)] {
            w.boats[0].inputs = BoatInputs {
                steering,
                throttle: 1.0,
                trim: 0.0,
            };
            for _ in 0..(seconds / dt).round() as usize {
                w.step(dt);
            }
        }
        w
    };
    let (a, b, slow) = (drive(DT), drive(DT), drive(1.0 / 60.0));
    assert_eq!(a.bodies[0].pos, b.bodies[0].pos);
    assert_eq!(a.bodies[0].rot, b.bodies[0].rot);
    let far = a.bodies[0].pos.length();
    let off = (a.bodies[0].pos - slow.bodies[0].pos).length();
    assert!(off < 0.03 * far, "{off} m in {far}");
}

#[test]
fn hits_a_buoy_another_boat_and_a_wall() {
    let c = BoatConfig::default();
    let mut w = with_boat(sea(), c.clone());
    w.add_boat(c, Vec3::new(160.0, 1.0, 0.2), Quat::IDENTITY);
    let mut buoy = Body::solid(Shape::Sphere { radius: 0.4 }, 30.0);
    buoy.pos = Vec3::new(60.0, 0.5, 0.0);
    let buoy = w.add_body(buoy);
    w.float(buoy, 1.0);
    w.add_static(bolid_sim_lite::StaticCollider::new(
        Shape::Box {
            half: Vec3::new(1.0, 50.0, 3.0),
        },
        bolid_sim_lite::Pose::new(Vec3::new(260.0, 0.0, 0.0), Quat::IDENTITY),
    ));
    run(&mut w, 40.0, 0.0, 1.0);
    let moved = (w.bodies[buoy].pos - Vec3::new(60.0, 0.5, 0.0)).length();
    assert!(moved > 1.0, "the buoy is knocked away: {moved}");
    assert!(w.bodies[1].pos.x > 165.0, "the other boat is shoved along");
    for b in &w.bodies {
        assert!(
            b.is_finite() && b.pos.x < 259.5 && b.pos.z.abs() < 3.0,
            "{b:?}"
        );
    }
}

#[test]
fn config_values_are_set_by_name() {
    let mut c = BoatConfig::default();
    c.set("mass", 0, 900.0).unwrap();
    c.set("inertia", 2, 4000.0).unwrap();
    assert_eq!((c.mass, c.inertia.z), (900.0, 4000.0));
    assert!(c.set("inertia", 3, 1.0).is_err() && c.set("wheels", 0, 4.0).is_err());
    let w = with_boat(sea(), c);
    assert_eq!(w.bodies[0].inertia.m[2][2], 4000.0);
}

#[test]
fn full_steering_in_waves_rolls_it_over_only_without_the_righting_aid() {
    let rolled = |righting: f64| {
        let mut over = 0;
        for k in 0..18 {
            let (turn, start) = (0.5 * k as f64, k as f64);
            let mut w = sea();
            w.water.add_wave(0.18, 9.0, 2.8 + turn, start, G);
            w.water.add_wave(0.09, 4.0, 2.2 + turn, 1.0, G);
            let c = BoatConfig {
                righting,
                ..BoatConfig::default()
            };
            let mut w = with_boat(w, c);
            w.bodies[0].vel.x = 20.0;
            w.boats[0].spin = 43.0;
            run(&mut w, 2.0, 0.0, 1.0);
            let steering = if k % 2 == 0 { 1.0 } else { -1.0 };
            let mut lowest: f64 = 1.0;
            for _ in 0..70 {
                run(&mut w, 0.1, steering, 1.0);
                lowest = lowest.min(w.bodies[0].rot.rotate(Vec3::Z).z);
            }
            over += (lowest < 0.0) as usize;
        }
        over
    };
    assert_eq!(rolled(1.0), 0);
    assert!(rolled(0.0) > 0);
}

#[test]
fn comes_up_from_upside_down() {
    let mut w = with_boat(sea(), BoatConfig::default());
    w.bodies[0].rot = Quat::from_roll_pitch_yaw(3.1, 0.0, 0.0);
    run(&mut w, 6.0, 0.0, 0.0);
    assert!(pitch_roll(&w.bodies[0]).1.abs() < 3.0);
    assert!(w.bodies[0].rot.rotate(Vec3::Z).z > 0.99);
}

#[test]
fn a_large_propeller_turns_the_same_at_sixty_steps_a_second() {
    let c = BoatConfig {
        mass: 8000.0,
        length: 12.0,
        beam: 3.6,
        depth: 1.7,
        com_x: 4.4,
        com_z: 0.7,
        power: 700e3,
        power_rpm: 3000.0,
        gear_ratio: 2.0,
        prop_diameter: 0.7,
        prop_pitch: 0.9,
        ..BoatConfig::default()
    };
    // Ahead until it is steady, then full astern.
    let drive = |rate: f64| {
        let mut w = with_boat(sea(), c.clone());
        let (mut low, mut high) = (f64::MAX, f64::MIN);
        w.boats[0].inputs.throttle = 1.0;
        for i in 0..(20.0 * rate) as usize {
            w.step(1.0 / rate);
            if i as f64 > 18.0 * rate {
                (low, high) = (low.min(w.boats[0].spin), high.max(w.boats[0].spin));
            }
        }
        assert!(high - low < 0.1, "{rate}: it swings from {low} to {high}");
        let v = speed(&w);
        w.boats[0].inputs.throttle = -1.0;
        for _ in 0..(3.0 * rate) as usize {
            w.step(1.0 / rate);
        }
        (high, v, w.boats[0].spin, speed(&w))
    };
    let (a, b) = (drive(60.0), drive(960.0));
    let near = |a: f64, b: f64| (a - b).abs() < 0.03 * b.abs();
    assert!(a.0 > 20.0 && a.2 < -5.0, "{a:?}");
    assert!(
        near(a.0, b.0) && near(a.1, b.1) && near(a.2, b.2) && near(a.3, b.3),
        "{a:?} {b:?}"
    );
}
