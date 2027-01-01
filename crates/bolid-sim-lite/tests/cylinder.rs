// Cylinders: where and how they touch planes, boxes, balls and each other,
// against slow searches that share no code with the engine's, and how they
// bounce, stand, roll and stack.
use bolid_sim_lite::collide::{collide, ContactPoint};
use bolid_sim_lite::ffi::{bolid_body_set_restitution, bolid_static_set_restitution};
use bolid_sim_lite::shape::{raycast, Pose, Shape};
use bolid_sim_lite::{Body, Quat, StaticCollider, Vec3, World};

const DT: f64 = 1.0 / 240.0;

fn cylinder(radius: f64, half_height: f64) -> Shape {
    Shape::Cylinder {
        radius,
        half_height,
    }
}

fn cuboid(x: f64, y: f64, z: f64) -> Shape {
    Shape::Box {
        half: Vec3::new(x, y, z),
    }
}

fn at(x: f64, y: f64, z: f64) -> Pose {
    Pose::new(Vec3::new(x, y, z), Quat::IDENTITY)
}

fn touch(a: &Shape, pa: &Pose, b: &Shape, pb: &Pose, margin: f64) -> Vec<ContactPoint> {
    let mut out = Vec::new();
    collide(a, pa, b, pb, margin, &mut out);
    out
}

/// The same numbers on every run.
struct Random(u64);

impl Random {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 33) as f64 / (1u64 << 31) as f64
    }

    fn within(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.next()
    }

    fn vector(&mut self, size: f64) -> Vec3 {
        Vec3::new(
            self.within(-size, size),
            self.within(-size, size),
            self.within(-size, size),
        )
    }

    fn rotation(&mut self) -> Quat {
        loop {
            let (v, w) = (self.vector(1.0), self.within(-1.0, 1.0));
            let l = v.length_squared() + w * w;
            if l > 0.01 && l < 1.0 {
                return Quat::new(v.x, v.y, v.z, w).normalized();
            }
        }
    }
}

// ---------- slow searches to compare with ----------

/// The shape's point furthest along `n`.
fn furthest(s: &Shape, p: &Pose, n: Vec3) -> Vec3 {
    let l = p.rot.rotate_inv(n);
    p.to_world(match *s {
        Shape::Box { half } => Vec3::new(
            half.x.copysign(l.x),
            half.y.copysign(l.y),
            half.z.copysign(l.z),
        ),
        Shape::Cylinder {
            radius,
            half_height,
        } => {
            let across = l.x.hypot(l.y).max(1e-300);
            Vec3::new(
                radius * l.x / across,
                radius * l.y / across,
                half_height.copysign(l.z),
            )
        }
        Shape::Sphere { radius } => l * radius,
        Shape::Plane { .. } => unreachable!(),
    })
}

/// The shape's point nearest to `q`.
fn nearest(s: &Shape, p: &Pose, q: Vec3) -> Vec3 {
    let l = p.to_local(q);
    p.to_world(match *s {
        Shape::Box { half } => Vec3::new(
            l.x.clamp(-half.x, half.x),
            l.y.clamp(-half.y, half.y),
            l.z.clamp(-half.z, half.z),
        ),
        Shape::Cylinder {
            radius,
            half_height,
        } => {
            let shrink = radius / l.x.hypot(l.y).max(radius);
            let z = l.z.clamp(-half_height, half_height);
            Vec3::new(l.x * shrink, l.y * shrink, z)
        }
        Shape::Sphere { radius } => l * (radius / l.length().max(radius)),
        Shape::Plane { .. } => unreachable!(),
    })
}

/// The width of the empty slab between two shapes across `n`.
fn gap(a: &Shape, pa: &Pose, b: &Shape, pb: &Pose, n: Vec3) -> f64 {
    n.dot(furthest(b, pb, -n) - furthest(a, pa, n))
}

/// The widest gap over directions spread evenly over the sphere, each of
/// the best of them then moved as long as that widens it.
fn widest_gap(a: &Shape, pa: &Pose, b: &Shape, pb: &Pose) -> f64 {
    const N: usize = 1500;
    let mut all: Vec<(f64, Vec3)> = (0..N)
        .map(|i| {
            let z = 1.0 - (2 * i + 1) as f64 / N as f64;
            let (r, turn) = ((1.0 - z * z).sqrt(), 2.399963229728653 * i as f64);
            let n = Vec3::new(r * turn.cos(), r * turn.sin(), z);
            (gap(a, pa, b, pb, n), n)
        })
        .collect();
    all.sort_by(|p, q| q.0.total_cmp(&p.0));
    let mut best = all[0].0;
    for (mut g, mut n) in all.into_iter().take(8) {
        let mut step = 0.05;
        for _ in 0..80 {
            let u = n.any_perpendicular();
            let v = n.cross(u);
            let moved = (0..12)
                .map(|k| {
                    let turn = k as f64 * std::f64::consts::TAU / 12.0;
                    (n + (u * turn.cos() + v * turn.sin()) * step).normalized()
                })
                .map(|m| (gap(a, pa, b, pb, m), m))
                .max_by(|p, q| p.0.total_cmp(&q.0))
                .unwrap();
            if moved.0 > g {
                (g, n) = moved;
            } else {
                step *= 0.6;
            }
        }
        best = best.max(g);
    }
    best
}

/// From A's nearest point to B's, by going back and forth between them.
/// None if they get there too slowly.
fn between(a: &Shape, pa: &Pose, b: &Shape, pb: &Pose) -> Option<Vec3> {
    let mut p = pa.pos;
    let mut v = Vec3::ZERO;
    for _ in 0..5000 {
        let q = nearest(b, pb, p);
        p = nearest(a, pa, q);
        let next = q - p;
        if (next - v).length() < 1e-15 {
            return Some(next);
        }
        v = next;
    }
    None
}

// ---------- geometry ----------

/// The worst errors met over many poses.
#[derive(Debug, Default)]
struct Worst {
    /// How much wider a gap the slow search found than the contacts show.
    missed: f64,
    /// And how much narrower: what the slow search itself is worth.
    slow: f64,
    /// Distance and direction against the nearest points, for shapes apart.
    distance: f64,
    direction: f64,
    /// Between the deepest contact and the gap across the normal.
    depth: f64,
    /// How far a contact's two ends are from the shapes they are on.
    ends: f64,
    /// With the shapes the other way round.
    mirrored: f64,
    apart: usize,
    inside: usize,
}

impl Worst {
    fn compare(&mut self, a: &Shape, pa: &Pose, b: &Shape, pb: &Pose) {
        let deepest = |points: &[ContactPoint]| {
            let d = points.iter().map(|p| p.depth);
            d.fold(f64::NEG_INFINITY, f64::max)
        };
        let worse = |worst: &mut f64, x: f64| *worst = worst.max(x);
        let points = touch(a, pa, b, pb, 10.0);
        assert!(!points.is_empty());
        let n = points[0].normal;
        assert!((n.length() - 1.0).abs() < 1e-12);
        let width = gap(a, pa, b, pb, n);
        worse(&mut self.depth, (width + deepest(&points)).abs());
        for p in &points {
            assert_eq!(p.normal, n);
            let (on_a, on_b) = (p.point + n * (0.5 * p.depth), p.point - n * (0.5 * p.depth));
            worse(&mut self.ends, (nearest(a, pa, on_a) - on_a).length());
            worse(&mut self.ends, (nearest(b, pb, on_b) - on_b).length());
        }
        let slow = widest_gap(a, pa, b, pb);
        // as near the shortest way out as the engine promises
        assert!(
            slow - width < 1e-4 * (-width).max(0.0) + 1e-7,
            "{slow} {width}"
        );
        worse(&mut self.missed, slow - width);
        worse(&mut self.slow, width - slow);
        if width < 0.0 {
            self.inside += 1;
        } else if let Some(v) = between(a, pa, b, pb).filter(|v| v.length() > 1e-3) {
            self.apart += 1;
            worse(&mut self.distance, (v.length() - width).abs());
            worse(&mut self.direction, (v.normalized() - n).length());
        }
        let mirrored = touch(b, pb, a, pa, 10.0);
        assert_eq!(mirrored.len(), points.len());
        worse(&mut self.mirrored, (deepest(&mirrored) + width).abs());
        worse(&mut self.mirrored, (mirrored[0].normal + n).length());
    }

    fn check(&self) {
        println!("{self:?}");
        assert!(self.missed < 5e-5 && self.slow < 0.01);
        assert!(self.distance < 1e-6 && self.direction < 2e-6);
        assert!(self.depth < 1e-5 && self.mirrored < 1e-5);
        // (the side of a cylinder nearly along an edge is taken as along it)
        assert!(self.ends < 0.02);
        assert!(self.apart > 20 && self.inside > 20);
    }
}

/// How many poses to compare: `n`, or what POSES says.
fn poses(n: usize) -> usize {
    std::env::var("POSES").map_or(n, |p| p.parse().unwrap())
}

fn sizes(r: &mut Random, k: usize) -> (Shape, Shape) {
    let c = cylinder(r.within(0.05, 1.0), r.within(0.05, 1.0));
    let mut size = || r.within(0.05, 1.0);
    let other = match k % 5 {
        0 | 1 => cuboid(size(), size(), size()),
        2 | 3 => cylinder(size(), size()),
        _ => Shape::Sphere { radius: size() },
    };
    (other, c)
}

#[test]
fn any_attitude_matches_slow_searches() {
    let mut r = Random(1);
    let mut worst = Worst::default();
    for k in 0..poses(500) {
        let (a, b) = sizes(&mut r, k);
        let pa = Pose::new(r.vector(0.1), r.rotation());
        let pb = Pose::new(r.vector(1.5), r.rotation());
        worst.compare(&a, &pa, &b, &pb);
    }
    worst.check();
}

#[test]
fn nearly_square_poses_match_slow_searches() {
    // Side by side, end to end and side to end, tilted by nothing up to a
    // tenth of a radian, a little apart or a little inside.
    let mut r = Random(2);
    let mut worst = Worst::default();
    for k in 0..poses(500) {
        let (a, b) = sizes(&mut r, k);
        let quarter = std::f64::consts::FRAC_PI_2 * (k % 2) as f64;
        let tilt = [0.0, 1e-9, 1e-6, 1e-3, 0.03, 0.1, 0.0][k % 7];
        let turn = Quat::from_roll_pitch_yaw(quarter, 0.0, 0.0)
            * Quat::from_axis_angle(r.vector(1.0).normalized(), tilt);
        let pa = Pose::default();
        let way = [Vec3::X, Vec3::Y, Vec3::Z, r.vector(1.0).normalized()][k % 4];
        let mut pb = Pose::new(way * 5.0, turn);
        pb.pos -= way * (gap(&a, &pa, &b, &pb, way) + r.within(-0.02, 0.05));
        pb.pos += r.vector(0.1);
        worst.compare(&a, &pa, &b, &pb);
    }
    worst.check();
}

#[test]
fn very_different_sizes_and_shared_centres_have_a_way_out_too() {
    // From a 1 cm coin to a 100 m floor.
    let mut r = Random(9);
    for k in 0..poses(300) {
        let mut size = || 10f64.powf(r.within(-2.0, 2.0));
        let c = cylinder(size().min(2.0), size().min(2.0));
        let other = if k % 2 == 0 {
            cuboid(size(), size(), size())
        } else {
            cylinder(size(), size())
        };
        let pa = Pose::new(Vec3::ZERO, r.rotation());
        let way = r.vector(1.0).normalized();
        let mut pb = Pose::new(Vec3::ZERO, r.rotation());
        if k % 3 > 0 {
            pb.pos = way * -gap(&other, &pa, &c, &pb, way) * r.within(0.5, 1.0);
        }
        let points = touch(&other, &pa, &c, &pb, 0.02);
        let slow = widest_gap(&other, &pa, &c, &pb);
        if slow > 0.02 {
            assert!(points.is_empty());
            continue;
        }
        if let Some(p) = points.first() {
            let width = gap(&other, &pa, &c, &pb, p.normal);
            // (a metre deep in round shapes, the rounds can run out)
            let close = 1e-3 * slow.abs() + 1e-7;
            assert!(slow - width < close, "{k}: {width}, not {slow}");
            let deepest = points.iter().map(|p| p.depth).fold(f64::MIN, f64::max);
            assert!((deepest + width).abs() < close, "{k}: {deepest} {width}");
        } else {
            // (the slow search can miss a narrow top) a gap proves them apart
            let n = touch(&other, &pa, &c, &pb, 1e9)[0].normal;
            assert!(gap(&other, &pa, &c, &pb, n) >= 0.02, "{k}: {slow}");
        }
    }
}

#[test]
fn a_plane_is_met_at_the_lowest_point_and_all_along_what_lies_on_it() {
    let mut r = Random(3);
    for k in 0..2000 {
        let (size, n) = (
            (r.within(0.05, 1.0), r.within(0.05, 1.0)),
            r.vector(1.0).normalized(),
        );
        let plane = Shape::Plane {
            normal: n,
            offset: 0.3,
        };
        let c = cylinder(size.0, size.1);
        // any attitude, standing on it or lying on it
        let rot = match k % 3 {
            0 => r.rotation(),
            1 => upright_on(n),
            _ => upright_on(n.any_perpendicular()),
        };
        let pose = Pose::new(n * r.within(-1.0, 1.0), rot);
        let lowest = n.dot(furthest(&c, &pose, -n)) - 0.3;
        let points = touch(&plane, &Pose::default(), &c, &pose, 10.0);
        let deepest = points.iter().map(|p| p.depth).fold(f64::MIN, f64::max);
        assert!((deepest + lowest).abs() < 1e-12, "{deepest} {lowest}");
        for p in &points {
            let (on_plane, on_c) = (p.point + n * (0.5 * p.depth), p.point - n * (0.5 * p.depth));
            assert!(p.normal == n && (n.dot(on_plane) - 0.3).abs() < 1e-12);
            assert!((nearest(&c, &pose, on_c) - on_c).length() < 1e-12);
        }
        match k % 3 {
            1 => assert_eq!(points.len(), 5),
            2 => assert_eq!(points.len(), 3),
            _ => {}
        }
        let swapped = touch(&c, &pose, &plane, &Pose::default(), 10.0);
        assert_eq!(swapped.len(), points.len());
        assert!(swapped.iter().all(|p| p.normal == -n));
    }
}

/// A rotation that points a cylinder's axis along `n`.
fn upright_on(n: Vec3) -> Quat {
    let across = Vec3::Z.cross(n);
    Quat::from_axis_angle(across.normalized(), across.length().atan2(n.z))
}

#[test]
fn upright_cylinders_are_circles_seen_from_above() {
    let mut r = Random(4);
    let wall = cuboid(0.7, 0.3, 0.5);
    let mut worst = 0.0f64;
    for _ in 0..5000 {
        let (radius, other) = (r.within(0.1, 0.6), r.within(0.1, 0.6));
        let c = cylinder(radius, 0.4);
        let p = Vec3::new(r.within(-1.5, 1.5), r.within(-1.0, 1.0), 0.0);
        let pose = Pose::new(p, Quat::from_axis_angle(Vec3::Z, r.within(-3.0, 3.0)));
        // the rectangle's nearest point, or its nearest side from inside
        let q = Vec3::new(p.x.clamp(-0.7, 0.7), p.y.clamp(-0.3, 0.3), 0.0);
        let (sx, sy) = (0.7 - p.x.abs(), 0.3 - p.y.abs());
        let (n, depth) = if q != p {
            ((p - q).normalized(), radius - (p - q).length())
        } else if sx < sy {
            (Vec3::new(p.x.signum(), 0.0, 0.0), radius + sx)
        } else {
            (Vec3::new(0.0, p.y.signum(), 0.0), radius + sy)
        };
        let mut same = |points: Vec<ContactPoint>, n: Vec3, depth: f64| {
            if depth > 0.85 {
                return; // nearer out of the end
            }
            for p in &points {
                worst = worst
                    .max((p.normal - n).length())
                    .max((p.depth - depth).abs());
            }
            assert_eq!(points.len(), if depth > -5.0 { 3 } else { 0 });
        };
        same(touch(&wall, &Pose::default(), &c, &pose, 5.0), n, depth);
        let circle = cylinder(other, 0.7);
        let depth = radius + other - p.length();
        let points = touch(&circle, &Pose::default(), &c, &pose, 5.0);
        same(points, p.normalized(), depth);
    }
    println!("circles: worst {worst:e}");
    assert!(worst < 1e-9, "{worst}");
}

#[test]
fn a_cylinder_deep_inside_a_box_goes_back_out_of_the_face_it_came_in_by() {
    let (wall, disc) = (cuboid(2.0, 0.225, 0.5), cylinder(0.45, 0.05));
    for x in [0.0, 0.7, -1.3] {
        for tilt in [0.0, 0.02, -0.3] {
            let pose = Pose::new(
                Vec3::new(x, 0.225 + 0.45 - 0.25, 0.0),
                Quat::from_roll_pitch_yaw(0.0, tilt, 0.4),
            );
            let points = touch(&wall, &Pose::default(), &disc, &pose, 0.02);
            assert!(!points.is_empty());
            for p in &points {
                assert!((p.normal - Vec3::Y).length() < 1e-9, "{p:?}");
                assert!((p.depth - 0.25).abs() < 1e-9 || tilt != 0.0, "{p:?}");
            }
        }
    }
}

#[test]
fn a_cylinder_s_inertia_is_that_of_the_points_in_it() {
    let (mut over, mut round, mut n) = (0.0, 0.0, 0.0);
    for i in 0..200 {
        for j in 0..200 {
            let at = |k: i32, half: f64| half * ((k as f64 + 0.5) / 100.0 - 1.0);
            let (x, y) = (at(i, 0.5), at(j, 0.5));
            if x * x + y * y < 0.25 {
                // the mean of z squared is a third of the half height's
                over += y * y + 0.09 / 3.0;
                round += x * x + y * y;
                n += 1.0;
            }
        }
    }
    let i = cylinder(0.5, 0.3).inertia(7.0);
    let (x, y, z) = (i.mul_vec(Vec3::X), i.mul_vec(Vec3::Y), i.mul_vec(Vec3::Z));
    assert!((x - Vec3::X * (7.0 * over / n)).length() < 1e-3);
    assert!((y - Vec3::Y * (7.0 * over / n)).length() < 1e-3);
    assert!((z - Vec3::Z * (7.0 * round / n)).length() < 1e-3);
    let corner = Vec3::new(0.5, 0.0, 0.3).length();
    assert!((cylinder(0.5, 0.3).bounding_radius() - corner).abs() < 1e-12);
}

#[test]
fn rays_hit_a_cylinder_s_side_and_ends_from_outside() {
    let mut r = Random(5);
    let c = cylinder(0.5, 0.3);
    let mut hits = 0;
    for _ in 0..2000 {
        let pose = Pose::new(r.vector(0.5), r.rotation());
        let from = r.vector(1.0).normalized() * 3.0;
        let dir = (r.vector(0.8) - from).normalized();
        // walk along the ray by the distance left, which never oversteps
        let (mut t, mut left) = (0.0, 1.0);
        while t < 6.0 && left > 1e-12 {
            let p = from + dir * t;
            left = (p - nearest(&c, &pose, p)).length();
            t += left;
        }
        let hit = raycast(&c, &pose, from, dir, 6.0);
        if t < 6.0 {
            let h = hit.expect("a hit");
            assert!((h.t - t).abs() < 1e-5, "{} {t}", h.t);
            assert!((h.normal.length() - 1.0).abs() < 1e-9 && h.normal.dot(dir) < 0.0);
            let out = h.point + h.normal * 0.1;
            assert!((nearest(&c, &pose, out) - h.point).length() < 1e-9);
            hits += 1;
        } else {
            assert!(hit.is_none(), "{hit:?}");
        }
    }
    assert!(hits > 500, "{hits}");
    let inside = raycast(&c, &Pose::default(), Vec3::ZERO, Vec3::X, 6.0);
    assert!(inside.is_none());
}

// ---------- motion in a plane, without gravity or friction ----------

const DISC: Shape = Shape::Cylinder {
    radius: 0.45,
    half_height: 0.05,
};

/// A world without gravity.
fn weightless() -> World {
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    w
}

/// Adds a smooth body at (x, y), moving at (vx, vy); returns its index.
fn add(w: &mut World, shape: Shape, mass: f64, pos: (f64, f64), vel: (f64, f64)) -> usize {
    let mut b = Body::solid(shape, mass);
    b.pos = Vec3::new(pos.0, pos.1, 0.0);
    b.vel = Vec3::new(vel.0, vel.1, 0.0);
    b.friction = 0.0;
    w.add_body(b)
}

/// Adds a static box at the origin that gives back `restitution`.
fn add_wall(w: &mut World, shape: Shape, restitution: f64) {
    let i = w.add_static(StaticCollider::new(shape, Pose::default()));
    unsafe { bolid_static_set_restitution(w, i as u32, restitution) };
}

fn steps(w: &mut World, n: usize) {
    for _ in 0..n {
        w.step(DT);
    }
}

/// What a body does that it can't do in the plane, and how it spins.
fn strays(b: &Body) -> f64 {
    [b.pos.z, b.vel.z, b.ang_vel.x, b.ang_vel.y, b.ang_vel.z]
        .into_iter()
        .fold(0.0, |worst, x| worst.max(x.abs()))
}

#[test]
fn a_disc_leaves_a_face_with_what_it_is_told_to_give_back() {
    let (mut off, mut stray) = (0.0f64, 0.0f64);
    for restitution in [0.5, 0.8, 1.0] {
        for along in [0.0, 6.0] {
            for k in 0..40 {
                let mut w = weightless();
                add_wall(&mut w, cuboid(0.5, 4.0, 0.3), restitution);
                // it comes to the face at 6 m/s, square on or at 45 degrees
                let x = -2.0 + 0.001 * k as f64;
                let b = add(&mut w, DISC, 0.2, (x, -1.0), (6.0, along));
                steps(&mut w, 120);
                let b = &w.bodies[b];
                off = off.max((-b.vel.x / 6.0 - restitution).abs());
                off = off.max((b.vel.y - along).abs());
                stray = stray.max(strays(b));
            }
        }
    }
    println!("off a face: {off:e}, strays {stray:e}");
    assert!(off < 1e-9 && stray < 1e-9, "{off} {stray}");
}

#[test]
fn a_disc_leaves_a_corner_along_the_line_from_it_to_its_centre() {
    let (mut off, mut stray) = (0.0f64, 0.0f64);
    for aim in [-0.3, -0.1, 0.0, 0.2, 0.3] {
        for k in 0..40 {
            let mut w = weightless();
            add_wall(&mut w, cuboid(0.5, 0.5, 0.3), 0.8);
            // towards the corner (-0.5, -0.5) at 45 degrees, `aim` to its side
            let s = std::f64::consts::FRAC_1_SQRT_2;
            let back = 1.5 + 0.001 * k as f64;
            let from = (-0.5 - (back + aim) * s, -0.5 - (back - aim) * s);
            let b = add(&mut w, DISC, 0.2, from, (6.0 * s, 6.0 * s));
            let before = w.bodies[b].vel;
            // stop at the step that turns it, where it still is where it hit
            let mut at = Vec3::ZERO;
            for _ in 0..120 {
                if w.bodies[b].vel != before {
                    break;
                }
                at = w.bodies[b].pos;
                w.step(DT);
            }
            let n = (at - Vec3::new(-0.5, -0.5, 0.0)).normalized();
            let change = w.bodies[b].vel - before;
            assert!(change.length() > 1.0, "it hit");
            off = off.max((change.normalized() - n).length());
            off = off.max((w.bodies[b].vel.dot(n) / -before.dot(n) - 0.8).abs());
            steps(&mut w, 60);
            stray = stray.max(strays(&w.bodies[b]));
        }
    }
    println!("off a corner: {off:e}, strays {stray:e}");
    assert!(off < 1e-9 && stray < 1e-9, "{off} {stray}");
}

#[test]
fn equal_discs_swap_velocities_head_on_and_keep_momentum_and_energy_glancing() {
    let (mut off, mut stray) = (0.0f64, 0.0f64);
    for aside in [0.0, 0.1, 0.4, 0.8] {
        for k in 0..40 {
            let mut w = weightless();
            let a = add(
                &mut w,
                DISC,
                0.2,
                (-1.5 + 0.001 * k as f64, 0.0),
                (5.0, 0.0),
            );
            let b = add(&mut w, DISC, 0.2, (1.5, aside), (-3.0, 0.0));
            unsafe { bolid_body_set_restitution(&mut w, a as u32, 1.0) };
            let (va, vb) = (w.bodies[a].vel, w.bodies[b].vel);
            let mut line = Vec3::ZERO;
            for _ in 0..240 {
                if w.bodies[a].vel != va {
                    break;
                }
                line = (w.bodies[b].pos - w.bodies[a].pos).normalized();
                w.step(DT);
            }
            steps(&mut w, 60);
            let (ua, ub) = (w.bodies[a].vel, w.bodies[b].vel);
            if aside == 0.0 {
                off = off.max((ua - vb).length()).max((ub - va).length());
            }
            let energy = |p: Vec3, q: Vec3| p.length_squared() + q.length_squared();
            off = off.max((ua + ub - va - vb).length());
            off = off.max((energy(ua, ub) - energy(va, vb)).abs());
            // pushed along the line between their centres, both of them
            off = off.max(((ub - vb).normalized() - line).length());
            off = off.max(((ua - va).normalized() + line).length());
            stray = stray.max(strays(&w.bodies[a])).max(strays(&w.bodies[b]));
        }
    }
    println!("disc on disc: {off:e}, strays {stray:e}");
    assert!(off < 1e-9 && stray < 1e-9, "{off} {stray}");
}

#[test]
fn a_disc_leaves_a_heavy_box_the_host_moves_at_its_closing_speed_on_top() {
    let (mut off, mut stray) = (0.0f64, 0.0f64);
    for restitution in [0.5, 0.8, 1.0] {
        for speed in [0.0, 2.0, -2.0] {
            for k in 0..40 {
                let mut w = weightless();
                let x = 2.0 + 0.001 * k as f64;
                let disc = add(&mut w, DISC, 0.2, (x, 0.0), (-5.0, 1.0));
                let heavy = add(&mut w, cuboid(0.3, 0.8, 0.1), 1e5, (0.0, 0.0), (0.0, 0.0));
                unsafe { bolid_body_set_restitution(&mut w, heavy as u32, restitution) };
                for i in 0..120 {
                    let b = &mut w.bodies[heavy];
                    b.pos = Vec3::new(speed * i as f64 * DT, 0.0, 0.0);
                    b.rot = Quat::IDENTITY;
                    b.vel = Vec3::new(speed, 0.0, 0.0);
                    b.ang_vel = Vec3::ZERO;
                    w.step(DT);
                }
                let b = &w.bodies[disc];
                off = off.max(((b.vel.x - speed) / (5.0 + speed) - restitution).abs());
                off = off.max((b.vel.y - 1.0).abs());
                stray = stray.max(strays(b));
            }
        }
    }
    println!("off a heavy box: {off:e}, strays {stray:e}");
    // the heavy box is not infinitely heavy: 0.2 kg against 1e5
    assert!(off < 1e-5 && stray < 1e-9, "{off} {stray}");
}

#[test]
fn a_disc_and_a_ball_trade_velocities_like_two_balls() {
    for ball_first in [false, true] {
        let mut w = weightless();
        let ball = Shape::Sphere { radius: 0.2 };
        let (left, right) = if ball_first {
            (ball, DISC)
        } else {
            (DISC, ball)
        };
        let a = add(&mut w, left, 0.5, (-1.0, 0.0), (4.0, 0.0));
        let b = add(&mut w, right, 0.5, (1.0, 0.0), (-2.0, 0.0));
        unsafe { bolid_body_set_restitution(&mut w, b as u32, 1.0) };
        steps(&mut w, 120);
        let (a, b) = (&w.bodies[a], &w.bodies[b]);
        assert!((a.vel - Vec3::new(-2.0, 0.0, 0.0)).length() < 1e-9);
        assert!((b.vel - Vec3::new(4.0, 0.0, 0.0)).length() < 1e-9);
        assert!(strays(a) < 1e-9 && strays(b) < 1e-9);
    }
}

// ---------- with gravity ----------

/// A world with the ground and, if asked, a static box 1 m high at the
/// origin; the height things stand on comes with it.
fn ground(on_box: bool) -> (World, f64) {
    let mut w = World::new();
    w.add_static(StaticCollider::ground());
    if on_box {
        w.add_static(StaticCollider::new(
            cuboid(2.0, 2.0, 0.5),
            at(0.0, 0.0, 0.5),
        ));
    }
    (w, if on_box { 1.0 } else { 0.0 })
}

/// Steps five seconds; returns the furthest the body got from where it
/// started and the fastest it or its ends moved in the last second.
fn rest(w: &mut World, body: usize) -> (f64, f64) {
    let from = w.bodies[body].pos;
    let (mut moved, mut speed) = (0.0f64, 0.0f64);
    for i in 0..1200 {
        w.step(DT);
        let b = &w.bodies[body];
        moved = moved.max((b.pos - from).length());
        if i >= 960 {
            speed = speed.max(b.vel.length()).max(b.ang_vel.length());
        }
    }
    (moved, speed)
}

#[test]
fn a_cylinder_stands_on_the_ground_and_on_a_box_without_moving() {
    for on_box in [false, true] {
        for shape in [DISC, cylinder(0.2, 0.4), cylinder(0.05, 0.3)] {
            let (mut w, floor) = ground(on_box);
            let Shape::Cylinder { half_height, .. } = shape else {
                unreachable!()
            };
            let b = add(&mut w, shape, 2.0, (0.3, 0.2), (0.0, 0.0));
            w.bodies[b].pos.z = floor + half_height;
            w.bodies[b].friction = 0.6;
            let (moved, speed) = rest(&mut w, b);
            let up = w.bodies[b].rot.rotate(Vec3::Z);
            println!("standing: {moved:e} m, {speed:e}, leaning {:e}", 1.0 - up.z);
            assert!(moved < 1e-9 && speed < 1e-9 && 1.0 - up.z < 1e-12);
        }
    }
}

#[test]
fn a_dropped_cylinder_lands_and_comes_to_rest_however_it_is_held() {
    let mut r = Random(6);
    for on_box in [false, true] {
        for k in 0..20 {
            let (mut w, floor) = ground(on_box);
            let shape = [DISC, cylinder(0.2, 0.3)][k % 2];
            let b = add(&mut w, shape, 2.0, (0.0, 0.0), (0.0, 0.0));
            w.bodies[b].pos.z = floor + 0.8;
            w.bodies[b].rot = r.rotation();
            w.bodies[b].friction = 0.6;
            steps(&mut w, 2400);
            let b = &w.bodies[b];
            let floor = if b.pos.x.abs().max(b.pos.y.abs()) < 2.0 {
                floor
            } else {
                0.0
            };
            let lowest = furthest(&shape, &b.shape_pose(), -Vec3::Z).z - floor;
            assert!(lowest > -0.01 && lowest < 1e-3, "{k}: lowest {lowest}");
            // at rest, or on its side and rolling
            let up = b.rot.rotate(Vec3::Z).z.abs();
            assert!(up < 1e-2 || up > 1.0 - 1e-4, "{k}: {up}");
            assert!(up < 1e-2 || b.vel.length() < 1e-3, "{k}: {:?}", b.vel);
        }
    }
}

#[test]
fn a_cylinder_on_its_side_rolls_with_friction_and_slides_without() {
    for friction in [0.0, 0.6] {
        let (mut w, _) = ground(false);
        let b = add(&mut w, cylinder(0.2, 0.3), 2.0, (0.0, 0.0), (3.0, 0.0));
        w.bodies[b].pos.z = 0.2;
        w.bodies[b].rot = Quat::from_roll_pitch_yaw(std::f64::consts::FRAC_PI_2, 0.0, 0.0);
        w.bodies[b].friction = friction;
        steps(&mut w, 1200);
        let b = &w.bodies[b];
        println!("rolling: {:?} {:?} {:?}", b.pos, b.vel, b.ang_vel);
        // a solid cylinder set sliding ends up rolling at two thirds of its speed
        let speed = if friction > 0.0 { 2.0 } else { 3.0 };
        assert!(
            (b.vel - Vec3::new(speed, 0.0, 0.0)).length() < 0.01,
            "{:?}",
            b.vel
        );
        let spin = if friction > 0.0 { speed / 0.2 } else { 0.0 };
        assert!((b.ang_vel - Vec3::new(0.0, spin, 0.0)).length() < 0.05);
        assert!(b.pos.y.abs() < 1e-3 && (b.pos.z - 0.2).abs() < 0.006);
    }
}

#[test]
fn a_cylinder_spinning_on_the_ground_is_stopped_by_friction() {
    // Spread evenly over a disc, friction slows its spin by
    // 4 mu g / (3 r) a second: here from 20 rad/s in about a second.
    for (shape, flat) in [(DISC, true), (cylinder(0.1, 0.4), false)] {
        let (mut w, _) = ground(false);
        let b = add(&mut w, shape, 2.0, (0.0, 0.0), (0.0, 0.0));
        let body = &mut w.bodies[b];
        body.pos.z = if flat { 0.05 } else { 0.1 };
        if !flat {
            body.rot = Quat::from_roll_pitch_yaw(std::f64::consts::FRAC_PI_2, 0.0, 0.0);
        }
        body.ang_vel.z = 20.0;
        body.friction = 0.6;
        steps(&mut w, 120);
        let half_a_second_on = w.bodies[b].ang_vel.z;
        if flat {
            let slowing = 4.0 * 0.6 * 9.81 / (3.0 * 0.45);
            let expected = 20.0 - 0.5 * slowing;
            assert!(
                (half_a_second_on - expected).abs() < 0.5,
                "{half_a_second_on} {expected}"
            );
        }
        steps(&mut w, 600);
        assert!(
            w.bodies[b].ang_vel.length() < 1e-3,
            "{:?}",
            w.bodies[b].ang_vel
        );
    }
}

#[test]
fn stacked_cylinders_stay_put() {
    // Squarely on each other they only sink, by micrometres. Off centre the
    // solver, which starts from nothing each step, leaves a creep of up to a
    // millimetre a second, as it does for boxes.
    for (aside, most, fastest) in [(0.0, 1e-5, 1e-6), (0.03, 5e-3, 2e-3)] {
        for on_box in [false, true] {
            let (mut w, floor) = ground(on_box);
            let low = add(&mut w, cylinder(0.3, 0.2), 4.0, (0.0, 0.0), (0.0, 0.0));
            let high = add(&mut w, cylinder(0.2, 0.15), 2.0, (aside, 0.0), (0.0, 0.0));
            w.bodies[low].pos.z = floor + 0.2;
            w.bodies[high].pos.z = floor + 0.55;
            w.bodies[low].friction = 0.6;
            w.bodies[high].friction = 0.6;
            let (moved, speed) = rest(&mut w, high);
            println!("stacked {aside} off centre: {moved:e} m, {speed:e}");
            assert!(moved < most && speed < fastest, "{moved} {speed}");
            assert!((w.bodies[low].pos.z - floor - 0.2).abs() < 1e-3);
            for b in &w.bodies {
                assert!(1.0 - b.rot.rotate(Vec3::Z).z < 1e-4);
            }
        }
    }
}

#[test]
fn cylinders_give_the_same_bits_every_time() {
    let go = || {
        let (mut w, floor) = ground(true);
        let mut r = Random(8);
        for k in 0..12 {
            let shape = [DISC, cylinder(0.2, 0.3), cuboid(0.2, 0.3, 0.1)][k % 3];
            let b = add(
                &mut w,
                shape,
                2.0,
                (r.within(-1.0, 1.0), r.within(-1.0, 1.0)),
                (0.0, 0.0),
            );
            w.bodies[b].pos.z = floor + 0.5 + 0.3 * k as f64;
            w.bodies[b].rot = r.rotation();
            w.bodies[b].friction = 0.6;
        }
        let mut out = Vec::new();
        for _ in 0..1200 {
            w.step(DT);
            for b in &w.bodies {
                assert!(b.is_finite());
                out.extend([b.pos.x, b.pos.y, b.pos.z, b.rot.w, b.vel.z].map(f64::to_bits));
            }
        }
        out
    };
    assert_eq!(go(), go());
}
