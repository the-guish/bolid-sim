//! Contacts of a cylinder with a plane, a box or another cylinder, in any
//! attitude.
//!
//! A box and a cylinder are each described by how far they reach along a
//! direction, which has a simple formula. For a unit direction `n` from
//! shape A to shape B, `gap(n)` is the width of the empty slab between them
//! across `n` (negative: how far they overlap along it). The largest gap
//! over all directions is the distance between the shapes or, overlapping,
//! minus the shortest way out, and its direction is the contact normal.
//!
//! The search for that direction:
//! 1. try the directions that are exact for flat faces and parallel sides;
//! 2. apart, walk to the closest points (GJK); overlapping, grow a polytope
//!    inside the shapes' difference until nothing on it is nearer to the way
//!    out (EPA). Both stop once the best direction so far is known to be
//!    within `TOLERANCE` of the best there is;
//! 3. each time a better direction is found, climb `gap` to its top (Newton's
//!    method, also along the directions square to an axis, where it has a
//!    ridge), which takes the normal to rounding error.
//!
//! The contact points are then where the two shapes' faces, edges or corners
//! that look at each other along the normal overlap (`touch`).
//!
//! Everything is on the stack with a fixed size and a fixed number of
//! rounds. If the rounds run out, the best direction found so far is used.

use crate::collide::{closest_points_on_lines, ContactPoint};
use crate::math::Vec3;
use crate::shape::Pose;

/// How much deeper than the shortest way out, or how much nearer than the
/// true distance, the answer may be (m).
const TOLERANCE: f64 = 1e-8;
/// The same as a share of the depth, for shapes deep inside each other.
const SHARE: f64 = 1e-4;
const GJK_ROUNDS: usize = 64;
const EPA_ROUNDS: usize = 96;
const MAX_VERTICES: usize = EPA_ROUNDS + 6;
/// A closed surface of triangles on V vertices has 2 V - 4 of them.
const MAX_FACES: usize = 2 * MAX_VERTICES;
/// A face, a side or an edge within this angle (rad) of square to the normal
/// counts as facing it, and touches along its length, not at one end.
const FLAT: f64 = 0.05;

/// A box or a solid cylinder (axis: its third) somewhere in the world.
#[derive(Clone, Copy)]
pub(crate) struct Solid {
    pos: Vec3,
    axes: [Vec3; 3],
    kind: Kind,
}

#[derive(Clone, Copy)]
enum Kind {
    Box(Vec3),
    Cylinder(f64, f64),
}

fn sign(x: f64) -> f64 {
    if x > 0.0 {
        1.0
    } else if x < 0.0 {
        -1.0
    } else {
        0.0
    }
}

impl Solid {
    pub(crate) fn cuboid(half: Vec3, pose: &Pose) -> Solid {
        Solid::new(Kind::Box(half), pose)
    }

    pub(crate) fn cylinder(radius: f64, half_height: f64, pose: &Pose) -> Solid {
        Solid::new(Kind::Cylinder(radius, half_height), pose)
    }

    fn new(kind: Kind, pose: &Pose) -> Solid {
        let m = pose.rot.to_mat3();
        Solid {
            pos: pose.pos,
            axes: [m.col(0), m.col(1), m.col(2)],
            kind,
        }
    }

    /// How far the shape reaches from its centre along the unit vector `n`.
    fn reach(&self, n: Vec3) -> f64 {
        let along = self.axes.map(|a| a.dot(n));
        match self.kind {
            Kind::Box(h) => h.x * along[0].abs() + h.y * along[1].abs() + h.z * along[2].abs(),
            Kind::Cylinder(r, h) => r * (n - self.axes[2] * along[2]).length() + h * along[2].abs(),
        }
    }

    /// The shape's furthest point along `n`, from its centre; the middle of
    /// them where a face, side or edge is square to `n`.
    fn furthest(&self, n: Vec3) -> Vec3 {
        let [x, y, z] = self.axes;
        let along = self.axes.map(|a| a.dot(n));
        match self.kind {
            Kind::Box(h) => {
                x * (h.x * sign(along[0])) + y * (h.y * sign(along[1])) + z * (h.z * sign(along[2]))
            }
            Kind::Cylinder(r, h) => (n - z * along[2]).normalized() * r + z * (h * sign(along[2])),
        }
    }

    /// How fast the furthest point along `n` moves as `n` turns: the unit
    /// direction it moves in and the rate (a box's corners do not move).
    fn curve(&self, n: Vec3) -> (Vec3, f64) {
        let Kind::Cylinder(r, _) = self.kind else {
            return (Vec3::ZERO, 0.0);
        };
        let side = self.axes[2].cross(n);
        let l = side.length();
        if l > 1e-9 {
            (side / l, r / l)
        } else {
            (Vec3::ZERO, 0.0)
        }
    }

    /// The axes across which the shape's reach has a ridge.
    fn ridges(&self) -> &[Vec3] {
        match self.kind {
            Kind::Box(_) => &self.axes,
            Kind::Cylinder(..) => &self.axes[2..],
        }
    }
}

/// A direction and the gap across it, the best so far.
#[derive(Clone, Copy, Debug)]
struct Gap {
    normal: Vec3,
    width: f64,
    /// Rounds the search took, GJK's and EPA's.
    #[cfg(test)]
    rounds: (usize, usize),
}

struct Pair<'a> {
    a: &'a Solid,
    b: &'a Solid,
    /// From A's centre to B's.
    d: Vec3,
    /// What a gap must be wider by to count as wider, above rounding error.
    eps: f64,
}

impl Pair<'_> {
    fn gap(&self, n: Vec3) -> f64 {
        n.dot(self.d) - self.a.reach(n) - self.b.reach(n)
    }

    /// From the furthest point of A along `n` to the furthest of B against
    /// it: a corner of the shapes' difference, both being symmetric.
    fn between(&self, n: Vec3) -> Vec3 {
        self.d - self.a.furthest(n) - self.b.furthest(n)
    }

    fn offer(&self, n: Vec3, best: &mut Gap) -> bool {
        let width = self.gap(n);
        let better = width > best.width + self.eps;
        if better {
            best.normal = n;
            best.width = width;
        }
        better
    }

    /// Takes `n` if it is better than the best so far, and then the top of
    /// the slope it is on.
    fn climb(&self, n: Vec3, best: &mut Gap) {
        if !self.offer(n, best) {
            return;
        }
        let from = best.normal;
        for ridge in self.a.ridges().iter().chain(self.b.ridges()) {
            if from.dot(*ridge).abs() < 0.3 {
                self.climb_along(from, *ridge, best);
            }
        }
        self.climb_freely(from, best);
    }

    /// Newton's method over the directions square to `ridge`.
    fn climb_along(&self, from: Vec3, ridge: Vec3, best: &mut Gap) {
        let mut n = (from - ridge * from.dot(ridge)).normalized();
        for _ in 0..8 {
            self.offer(n, best);
            let t = ridge.cross(n);
            let (ua, ka) = self.a.curve(n);
            let (ub, kb) = self.b.curve(n);
            let bend = self.gap(n) + ka * ua.dot(t).powi(2) + kb * ub.dot(t).powi(2);
            let slope = self.between(n).dot(t);
            if bend <= 1e-12 || slope.abs() <= 1e-16 {
                return; // no top on this side, or there already
            }
            n += t * (slope / bend).clamp(-0.5, 0.5);
            n = (n - ridge * n.dot(ridge)).normalized();
        }
        self.offer(n, best);
    }

    /// Newton's method over all directions.
    fn climb_freely(&self, from: Vec3, best: &mut Gap) {
        let mut n = from;
        for _ in 0..8 {
            let t1 = n.any_perpendicular();
            let t2 = n.cross(t1);
            let gap = self.gap(n);
            let (mut xx, mut xy, mut yy) = (gap, 0.0, gap);
            for s in [self.a, self.b] {
                let (u, k) = s.curve(n);
                let (x, y) = (u.dot(t1), u.dot(t2));
                xx += k * x * x;
                xy += k * x * y;
                yy += k * y * y;
            }
            let det = xx * yy - xy * xy;
            if det <= 1e-15 || xx + yy <= 0.0 {
                return;
            }
            let w = self.between(n);
            let (gx, gy) = (w.dot(t1), w.dot(t2));
            let (sx, sy) = ((yy * gx - xy * gy) / det, (xx * gy - xy * gx) / det);
            let shrink = 0.5 / (sx * sx + sy * sy).sqrt().max(0.5);
            n = (n + t1 * (sx * shrink) + t2 * (sy * shrink)).normalized();
            self.offer(n, best);
            if sx.abs() + sy.abs() < 1e-15 {
                return;
            }
        }
    }

    /// The direction with the widest gap, or None if that is over `margin`.
    fn widest(&self, margin: f64) -> Option<Gap> {
        let mut best = Gap {
            normal: Vec3::Z,
            width: f64::NEG_INFINITY,
            #[cfg(test)]
            rounds: (0, 0),
        };
        let towards_b = |l: Vec3| if l.dot(self.d) < 0.0 { -l } else { l };
        for l in self.a.ridges().iter().chain(self.b.ridges()) {
            self.offer(towards_b(*l), &mut best);
        }
        for l in self.a.ridges() {
            for m in self.b.ridges() {
                let across = l.cross(*m);
                let length = across.length();
                if length > 1e-6 {
                    self.offer(towards_b(across / length), &mut best);
                }
            }
        }
        if best.width > margin {
            return None;
        }
        if self.d.length() > 1e-9 {
            self.climb(self.d.normalized(), &mut best);
        }
        if best.width > margin {
            return None;
        }
        if !self.closest(margin, &mut best) {
            self.way_out(&mut best);
        }
        (best.width <= margin).then_some(best)
    }

    /// GJK: walks a simplex of `between` points to the one nearest the
    /// origin. Returns false if the shapes touch or overlap.
    fn closest(&self, margin: f64, best: &mut Gap) -> bool {
        let mut simplex = [Vec3::ZERO; 4];
        simplex[0] = self.between(best.normal);
        let mut len = 1;
        let mut v = simplex[0];
        for _round in 0..GJK_ROUNDS {
            #[cfg(test)]
            {
                best.rounds.0 = _round + 1;
            }
            let distance = v.length();
            if distance < TOLERANCE {
                return false;
            }
            if best.width > margin || distance - best.width < TOLERANCE {
                return true;
            }
            let n = v / distance;
            self.climb(n, best);
            let w = self.between(n);
            if distance - w.dot(n) < 1e-3 * TOLERANCE || simplex[..len].contains(&w) {
                break; // as near as it gets
            }
            simplex[len] = w;
            len += 1;
            match nearest_on_simplex(&mut simplex, &mut len) {
                Some(next) if next.length_squared() < v.length_squared() => v = next,
                Some(_) => break,
                None => return false,
            }
        }
        best.width > TOLERANCE
    }

    /// EPA: grows a polytope inside the shapes' difference, which holds the
    /// origin, where its surface is nearest the origin. The origin may start
    /// outside the polytope: that face's distance is then negative, and it is
    /// the first to grow.
    fn way_out(&self, best: &mut Gap) {
        let mut vertices = [Vec3::ZERO; MAX_VERTICES];
        let mut faces = [Face::default(); MAX_FACES];
        // Three independent reaches and their opposites, around the centre of
        // the difference, make an octahedron inside it.
        let out = |n: Vec3| self.a.furthest(n) + self.b.furthest(n);
        let x = out(best.normal);
        let y = out(x.normalized().any_perpendicular());
        let z = out(x.cross(y).normalized());
        for (i, p) in [x, -x, y, -y, z, -z].into_iter().enumerate() {
            vertices[i] = self.d + p;
        }
        let mut n_vertices = 6;
        let mut n_faces = 0;
        for i in 0..8 {
            let (x, y, z) = (i & 1, 2 + (i >> 1 & 1), 4 + (i >> 2));
            let even = (i & 1) ^ (i >> 1 & 1) ^ (i >> 2) == 0;
            let corners = if even { [x, y, z] } else { [x, z, y] };
            faces[n_faces] = Face::new(&vertices, corners);
            n_faces += 1;
        }

        for _round in 0..EPA_ROUNDS {
            #[cfg(test)]
            {
                best.rounds.1 = _round + 1;
            }
            let mut nearest = 0;
            for (i, f) in faces[..n_faces].iter().enumerate() {
                if f.distance < faces[nearest].distance {
                    nearest = i;
                }
            }
            let Face {
                normal, distance, ..
            } = faces[nearest];
            // No way out is shorter than to the polytope's nearest face.
            if distance >= -best.width * (1.0 - SHARE) - TOLERANCE {
                return;
            }
            self.climb(-normal, best);
            let w = self.between(-normal);
            if w.dot(normal) - distance < 0.5 * TOLERANCE {
                return;
            }
            // Take away the faces `w` sees and close the hole from `w`.
            let mut rim = [(0u8, 0u8); MAX_FACES];
            let mut n_rim = 0;
            let mut i = 0;
            while i < n_faces {
                let f = faces[i];
                if f.normal.dot(w) - f.plane <= 1e-3 * TOLERANCE {
                    i += 1;
                    continue;
                }
                for k in 0..3 {
                    let edge = (f.corners[k], f.corners[(k + 1) % 3]);
                    let shared = rim[..n_rim].iter().position(|e| *e == (edge.1, edge.0));
                    if let Some(j) = shared {
                        n_rim -= 1;
                        rim[j] = rim[n_rim];
                    } else if n_rim < MAX_FACES {
                        rim[n_rim] = edge;
                        n_rim += 1;
                    }
                }
                n_faces -= 1;
                faces[i] = faces[n_faces];
            }
            if n_rim == 0 || n_faces + n_rim > MAX_FACES || n_vertices == MAX_VERTICES {
                return;
            }
            vertices[n_vertices] = w;
            for (p, q) in &rim[..n_rim] {
                let corners = [*p as usize, *q as usize, n_vertices];
                faces[n_faces] = Face::new(&vertices, corners);
                n_faces += 1;
            }
            n_vertices += 1;
        }
    }
}

/// A triangle of EPA's polytope, its normal pointing out.
#[derive(Clone, Copy, Default)]
struct Face {
    normal: Vec3,
    /// From the origin to its plane, along the normal.
    plane: f64,
    /// The same, or out of the running for a face with no area.
    distance: f64,
    corners: [u8; 3],
}

impl Face {
    fn new(vertices: &[Vec3], corners: [usize; 3]) -> Face {
        let [p, q, r] = corners.map(|i| vertices[i]);
        let normal = (q - p).cross(r - p).normalized();
        let plane = normal.dot(p);
        let flat = normal == Vec3::ZERO;
        Face {
            normal,
            plane,
            distance: if flat { f64::INFINITY } else { plane },
            corners: corners.map(|i| i as u8),
        }
    }
}

/// The point of a simplex nearest the origin, keeping only the corners it
/// takes; None if the origin is inside. The last corner is the newest: the
/// nearest point of the others is known to be further.
fn nearest_on_simplex(s: &mut [Vec3; 4], len: &mut usize) -> Option<Vec3> {
    let last = s[*len - 1];
    let others = *s;
    let others = &others[..*len - 1];
    if let [a, b, c] = *others {
        // Inside if, from each face, the origin is on the last corner's side.
        let inside = [
            (a, b, c, last),
            (a, b, last, c),
            (a, c, last, b),
            (b, c, last, a),
        ]
        .iter()
        .all(|(p, q, r, apex)| {
            let n = (*q - *p).cross(*r - *p);
            let (o, t) = (-p.dot(n), (*apex - *p).dot(n));
            t != 0.0 && o * t >= 0.0
        });
        if inside {
            return None;
        }
    }
    let mut nearest = last;
    let mut keep = ([Vec3::ZERO; 2], 0);
    let mut offer = |v: Vec3, with: [Vec3; 2], n: usize| {
        if v.length_squared() < nearest.length_squared() {
            nearest = v;
            keep = (with, n);
        }
    };
    for (i, p) in others.iter().enumerate() {
        let e = *p - last;
        let t = -last.dot(e) / e.length_squared();
        if t > 0.0 && t <= 1.0 {
            offer(last + e * t, [*p, Vec3::ZERO], 1);
        }
        for q in &others[i + 1..] {
            let f = *q - last;
            let n = e.cross(f);
            let n2 = n.length_squared();
            if n2 <= 1e-24 * e.length_squared() * f.length_squared() {
                continue;
            }
            let v = n * (last.dot(n) / n2);
            let (s, t) = (
                (v - last).cross(f).dot(n) / n2,
                e.cross(v - last).dot(n) / n2,
            );
            if s >= 0.0 && t >= 0.0 && s + t <= 1.0 {
                offer(v, [*p, *q], 2);
            }
        }
    }
    s[..2].copy_from_slice(&keep.0);
    s[keep.1] = last;
    *len = keep.1 + 1;
    Some(nearest)
}

/// What a shape shows along a direction.
#[derive(Clone, Copy)]
enum Feature {
    Corner(Vec3),
    Edge(Edge),
    Flat(Flat),
}

/// A box's edge, or the line down a cylinder's side.
#[derive(Clone, Copy)]
struct Edge {
    middle: Vec3,
    along: Vec3,
    half: f64,
    /// How round it is across its length: the cylinder's radius.
    radius: f64,
}

/// A rectangle or a disc.
#[derive(Clone, Copy)]
struct Flat {
    middle: Vec3,
    normal: Vec3,
    u: Vec3,
    v: Vec3,
    size: Size,
}

#[derive(Clone, Copy)]
enum Size {
    Rectangle(f64, f64),
    Disc(f64),
    /// No edges: a plane's surface.
    Endless,
}

impl Solid {
    fn feature(&self, n: Vec3) -> Feature {
        let along = self.axes.map(|a| a.dot(n));
        match self.kind {
            Kind::Box(half) => {
                let flat = along.map(|c| c.abs() < FLAT);
                let mut middle = self.pos;
                for i in 0..3 {
                    if !flat[i] {
                        middle += self.axes[i] * (half.component(i) * sign(along[i]));
                    }
                }
                let edge = |i: usize| {
                    Feature::Edge(Edge {
                        middle,
                        along: self.axes[i],
                        half: half.component(i),
                        radius: 0.0,
                    })
                };
                let face = |k: usize, i: usize, j: usize| {
                    Feature::Flat(Flat {
                        middle,
                        normal: self.axes[k] * sign(along[k]),
                        u: self.axes[i],
                        v: self.axes[j],
                        size: Size::Rectangle(half.component(i), half.component(j)),
                    })
                };
                match flat {
                    [false, true, true] => face(0, 1, 2),
                    [true, false, true] => face(1, 2, 0),
                    [true, true, false] => face(2, 0, 1),
                    [true, false, false] => edge(0),
                    [false, true, false] => edge(1),
                    [false, false, true] => edge(2),
                    _ => Feature::Corner(middle),
                }
            }
            Kind::Cylinder(radius, half) => {
                let axis = self.axes[2];
                let across = n - axis * along[2];
                let end = axis * (half * sign(along[2]));
                if across.length() < FLAT {
                    return Feature::Flat(Flat {
                        middle: self.pos + end,
                        normal: axis * sign(along[2]),
                        u: self.axes[0],
                        v: self.axes[1],
                        size: Size::Disc(radius),
                    });
                }
                let side = self.pos + across.normalized() * radius;
                if along[2].abs() < FLAT {
                    Feature::Edge(Edge {
                        middle: side,
                        along: axis,
                        half,
                        radius,
                    })
                } else {
                    Feature::Corner(side + end)
                }
            }
        }
    }
}

/// Room for a point on or just past an edge (m).
const EDGE: f64 = 1e-6;

impl Flat {
    /// How far from `p` along `n` its plane is.
    fn ahead(&self, p: Vec3, n: Vec3) -> f64 {
        (self.middle - p).dot(self.normal) / n.dot(self.normal)
    }

    fn holds(&self, p: Vec3) -> bool {
        let r = p - self.middle;
        let (x, y) = (r.dot(self.u), r.dot(self.v));
        match self.size {
            Size::Rectangle(a, b) => x.abs() <= a + EDGE && y.abs() <= b + EDGE,
            Size::Disc(r) => x * x + y * y <= (r + EDGE) * (r + EDGE),
            Size::Endless => true,
        }
    }

    /// The part, as shares of the way from `p` to `q` (both in its plane),
    /// that it holds.
    fn part_held(&self, p: Vec3, q: Vec3) -> Option<(f64, f64)> {
        let (o, d) = (p - self.middle, q - p);
        let (ox, oy) = (o.dot(self.u), o.dot(self.v));
        let (dx, dy) = (d.dot(self.u), d.dot(self.v));
        let (mut from, mut to) = (0.0f64, 1.0f64);
        match self.size {
            Size::Endless => {}
            Size::Rectangle(a, b) => {
                for (o, d, h) in [(ox, dx, a + EDGE), (oy, dy, b + EDGE)] {
                    if d.abs() > 1e-12 {
                        let (s, t) = ((-h - o) / d, (h - o) / d);
                        from = from.max(s.min(t));
                        to = to.min(s.max(t));
                    } else if o.abs() > h {
                        return None;
                    }
                }
            }
            Size::Disc(r) => {
                let a = dx * dx + dy * dy;
                let b = ox * dx + oy * dy;
                let c = ox * ox + oy * oy - (r + EDGE) * (r + EDGE);
                let root = b * b - a * c;
                if root < 0.0 || a < 1e-24 {
                    return None;
                }
                from = from.max((-b - root.sqrt()) / a);
                to = to.min((-b + root.sqrt()) / a);
            }
        }
        (from <= to).then_some((from, to))
    }
}

/// Where two shapes touch: points, each with the gap there.
struct Patch<'a> {
    normal: Vec3,
    margin: f64,
    points: [(Vec3, f64); 18],
    len: usize,
    out: &'a mut Vec<ContactPoint>,
}

impl Patch<'_> {
    /// Halfway between `p` on A and the point `gap` ahead of it on B.
    fn add(&mut self, p: Vec3, gap: f64) {
        if gap < self.margin && self.len < self.points.len() {
            self.points[self.len] = (p + self.normal * (0.5 * gap), gap);
            self.len += 1;
        }
    }

    fn push(&mut self, (point, gap): (Vec3, f64), spread: f64) {
        self.out.push(ContactPoint {
            point,
            normal: self.normal,
            depth: -gap,
            spread,
        });
    }

    /// Reports the points, `middle` first. It lies under the body's centre
    /// where the patch reaches that far, so a push there alone stops the body
    /// squarely and the points around it, which the solver takes one after
    /// the other, have nothing to add that would turn it.
    fn report(&mut self, middle: Option<(Vec3, f64)>) {
        // Four points hold a patch as well as more: the deepest, the one
        // furthest from it and the ones furthest to each side of their line.
        if self.len > 4 {
            let p = &mut self.points[..self.len];
            let pick = |p: &mut [(Vec3, f64)], to: usize, of: &dyn Fn(Vec3, f64) -> f64| {
                let mut best = to;
                for i in to + 1..p.len() {
                    if of(p[i].0, p[i].1) > of(p[best].0, p[best].1) + 1e-9 {
                        best = i;
                    }
                }
                p.swap(to, best);
            };
            pick(p, 0, &|_, gap| -gap);
            let first = p[0].0;
            pick(p, 1, &|q, _| (q - first).length_squared());
            let side = self.normal.cross(p[1].0 - first);
            pick(p, 2, &|q, _| (q - first).dot(side));
            pick(p, 3, &|q, _| -(q - first).dot(side));
            self.len = 4;
        }
        if let Some((p, gap)) = middle {
            if gap < self.margin {
                let m = (p + self.normal * (0.5 * gap), gap);
                // Friction against turning on the spot, which the points
                // around would give if they carried the load: as of a load
                // spread evenly over a disc or along a line.
                let share = if self.len > 2 { 2.0 / 3.0 } else { 0.5 };
                let sum: f64 = self.points[..self.len]
                    .iter()
                    .map(|p| (p.0 - m.0).length())
                    .sum();
                self.push(m, share * sum / self.len.max(1) as f64);
            }
        }
        for i in 0..self.len {
            self.push(self.points[i], 0.0);
        }
    }
}

/// The contacts of what A shows along `n` with what B shows against it.
/// `under` is the point the middle of the patch should be in line with, and
/// `tip` where the shapes are nearest, should rounding leave no patch.
fn touch(a: Feature, b: Feature, gap: f64, under: Vec3, tip: Vec3, patch: &mut Patch) {
    let n = patch.normal;
    let middle = match (a, b) {
        (Feature::Corner(p), _) => {
            patch.add(p, gap);
            None
        }
        (_, Feature::Corner(p)) => {
            patch.add(p - n * gap, gap);
            None
        }
        (Feature::Edge(e), Feature::Edge(f)) => edges(&e, &f, gap, under, patch),
        (Feature::Edge(e), Feature::Flat(f)) => edge_on_flat(&e, &f, 1.0, under, patch),
        (Feature::Flat(f), Feature::Edge(e)) => edge_on_flat(&e, &f, -1.0, under, patch),
        (Feature::Flat(f), Feature::Flat(g)) => flats(&f, &g, under, patch),
    };
    if patch.len == 0 {
        patch.add(tip - n * (0.5 * gap), gap);
    }
    patch.report(middle);
}

type Middle = Option<(Vec3, f64)>;

fn edges(e: &Edge, f: &Edge, gap: f64, under: Vec3, patch: &mut Patch) -> Middle {
    let n = patch.normal;
    if e.along.cross(f.along).length() >= FLAT {
        // Crossed: they touch at an end if the normal leans that way, and
        // otherwise where they pass nearest each other.
        let (le, lf) = (n.dot(e.along), n.dot(f.along));
        let p = if le.abs() > EDGE {
            e.middle + e.along * (e.half * sign(le))
        } else if lf.abs() > EDGE {
            f.middle - f.along * (f.half * sign(lf)) - n * gap
        } else {
            closest_points_on_lines(e.middle, e.along, f.middle, f.along).0
        };
        patch.add(p, gap);
        return None;
    }
    // Side by side: the stretch of E that F is beside, level with it along S.
    let s = n.cross(e.along).cross(n).normalized();
    let (es, fs) = (e.along.dot(s), f.along.dot(s));
    let (at, reach) = ((f.middle - e.middle).dot(s) / es, f.half * (fs / es).abs());
    let (from, to) = ((at - reach).max(-e.half), (at + reach).min(e.half));
    let (from, to) = if from <= to {
        (from, to)
    } else {
        let t = 0.5 * (from + to);
        (t, t)
    };
    let point = |t: f64| {
        let p = e.middle + e.along * t;
        let q = f.middle + f.along * ((p - f.middle).dot(s) / fs);
        let gap = (q - p).dot(n);
        // Where they cross at an angle, round sides curve away.
        let aside = (q - p - n * gap).length_squared();
        let round = e.radius + f.radius;
        (
            p,
            gap + if round > 0.0 {
                aside / (2.0 * round)
            } else {
                0.0
            },
        )
    };
    let under = (under - e.middle).dot(s) / es;
    line(point, from, to, 2.0 * e.half, under, patch)
}

/// An edge on a flat; `side` is 1 for the edge on A and -1 for it on B.
fn edge_on_flat(e: &Edge, f: &Flat, side: f64, under: Vec3, patch: &mut Patch) -> Middle {
    let n = patch.normal;
    let end = |t: f64| {
        let p = e.middle + e.along * t;
        p + n * f.ahead(p, n)
    };
    let (s, t) = f.part_held(end(-e.half), end(e.half))?;
    let point = |t: f64| {
        let p = e.middle + e.along * t;
        let ahead = f.ahead(p, n);
        if side > 0.0 {
            (p, ahead)
        } else {
            (p + n * ahead, -ahead)
        }
    };
    let whole = 2.0 * e.half;
    line(
        point,
        s * whole - e.half,
        t * whole - e.half,
        whole,
        (under - e.middle).dot(e.along),
        patch,
    )
}

/// The two ends of a contact along a line, and its middle: at `at` if the
/// line reaches it, or at the nearer end.
fn line(
    point: impl Fn(f64) -> (Vec3, f64),
    from: f64,
    to: f64,
    whole: f64,
    at: f64,
    patch: &mut Patch,
) -> Middle {
    let middle = point(at.clamp(from, to));
    if to - from <= EDGE.max(1e-6 * whole) {
        patch.add(middle.0, middle.1);
        return None;
    }
    for t in [from, to] {
        let (p, gap) = point(t);
        patch.add(p, gap);
    }
    Some(middle)
}

/// A disc on a rectangle, a plane or a disc.
fn flats(f: &Flat, g: &Flat, under: Vec3, patch: &mut Patch) -> Middle {
    let n = patch.normal;
    // A point on F or on G, and the gap there.
    let on_f = |p: Vec3| (p, g.ahead(p, n));
    let on_g = |q: Vec3| {
        let back = f.ahead(q, n);
        (q + n * back, -back)
    };
    let mut points = [(Vec3::ZERO, 0.0); 18];
    let mut len = 0;
    let mut keep = |p: (Vec3, f64)| {
        points[len] = p;
        len += 1;
    };
    for (this, other) in [(f, g), (g, f)] {
        let on_this = |p: Vec3| {
            if core::ptr::eq(this, f) {
                on_f(p)
            } else {
                on_g(p)
            }
        };
        match this.size {
            Size::Endless => {}
            Size::Rectangle(a, b) => {
                let (a, b) = (this.u * a, this.v * b);
                let corners = [a + b, b - a, -a - b, a - b].map(|c| this.middle + c);
                for i in 0..4 {
                    let (p, q) = (corners[i], corners[(i + 1) % 4]);
                    let (s, t) = (p + n * other.ahead(p, n), q + n * other.ahead(q, n));
                    if let Some((s, t)) = other.part_held(s, t) {
                        keep(on_this(p + (q - p) * s));
                        keep(on_this(p + (q - p) * t));
                    }
                }
            }
            Size::Disc(r) => {
                // Eight points of its rim, one of them where the gap is the
                // smallest if the two are not quite parallel.
                let tilt = other.normal - this.normal * other.normal.dot(this.normal);
                let u = if tilt.length() > 1e-7 {
                    tilt.normalized()
                } else {
                    this.u
                };
                let v = this.normal.cross(u);
                const C: f64 = core::f64::consts::FRAC_1_SQRT_2;
                for (x, y) in [
                    (1.0, 0.0),
                    (C, C),
                    (0.0, 1.0),
                    (-C, C),
                    (-1.0, 0.0),
                    (-C, -C),
                    (0.0, -1.0),
                    (C, -C),
                ] {
                    let p = this.middle + (u * x + v * y) * r;
                    if other.holds(p + n * other.ahead(p, n)) {
                        keep(on_this(p));
                    }
                }
            }
        }
    }
    if let (Size::Disc(r), Size::Disc(s)) = (f.size, g.size) {
        // And where the two rims cross.
        let c = g.middle + n * f.ahead(g.middle, n) - f.middle;
        let apart = c.length();
        if apart > (r - s).abs() && apart < r + s {
            let x = (apart * apart + r * r - s * s) / (2.0 * apart);
            let y = (r * r - x * x).max(0.0).sqrt();
            let c = c / apart;
            let d = f.normal.cross(c);
            keep(on_f(f.middle + c * x + d * y));
            keep(on_f(f.middle + c * x - d * y));
        }
    }
    let points = &points[..len];
    for (p, gap) in points {
        patch.add(*p, *gap);
    }
    let middle = under + n * f.ahead(under, n);
    let (p, gap) = on_f(middle);
    if f.holds(p) && g.holds(p + n * gap) {
        return Some((p, gap));
    }
    let centre = points.iter().fold(Vec3::ZERO, |sum, (p, _)| sum + *p) / len.max(1) as f64;
    (len > 2).then(|| on_f(centre))
}

fn patch<'a>(normal: Vec3, margin: f64, out: &'a mut Vec<ContactPoint>) -> Patch<'a> {
    Patch {
        normal,
        margin,
        points: [(Vec3::ZERO, 0.0); 18],
        len: 0,
        out,
    }
}

/// Contacts of a cylinder (A or B) with a box or another cylinder.
pub(crate) fn contacts(a: &Solid, b: &Solid, margin: f64, out: &mut Vec<ContactPoint>) {
    let d = b.pos - a.pos;
    let size = |s: &Solid| match s.kind {
        Kind::Box(h) => h.x + h.y + h.z,
        Kind::Cylinder(r, h) => r + h,
    };
    let pair = Pair {
        a,
        b,
        d,
        eps: 1e-14 * (size(a) + size(b) + d.length()),
    };
    let Some(Gap {
        normal: n, width, ..
    }) = pair.widest(margin)
    else {
        return;
    };
    // In line with the cylinder's centre; of two, with the smaller one's,
    // which is the one that leans on the other.
    let bulk = |s: &Solid| match s.kind {
        Kind::Box(_) => f64::INFINITY,
        Kind::Cylinder(r, h) => r * r * h,
    };
    let (ka, kb) = (bulk(a), bulk(b));
    let under = if ka < kb {
        a.pos
    } else if kb < ka {
        b.pos
    } else {
        (a.pos + b.pos) * 0.5
    };
    let tip = (a.pos + a.furthest(n) + b.pos - b.furthest(n)) * 0.5;
    touch(
        a.feature(n),
        b.feature(-n),
        width,
        under,
        tip,
        &mut patch(n, margin, out),
    );
}

/// Contacts of a plane `n . p <= offset` (A) with a cylinder.
pub(crate) fn plane_contacts(
    n: Vec3,
    offset: f64,
    b: &Solid,
    margin: f64,
    out: &mut Vec<ContactPoint>,
) {
    let gap = n.dot(b.pos) - offset - b.reach(n);
    if gap >= margin {
        return;
    }
    let u = n.any_perpendicular();
    let plane = Feature::Flat(Flat {
        middle: n * offset,
        normal: n,
        u,
        v: n.cross(u),
        size: Size::Endless,
    });
    let tip = b.pos - b.furthest(n) - n * (0.5 * gap);
    touch(
        plane,
        b.feature(-n),
        gap,
        b.pos,
        tip,
        &mut patch(n, margin, out),
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    /// The most rounds the searches took over many random poses, apart and
    /// overlapping, of shapes from flat to long.
    #[test]
    fn the_search_ends_well_before_its_rounds_run_out() {
        let mut seed = 7u64;
        let mut random = move || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (seed >> 33) as f64 / (1u64 << 31) as f64
        };
        let mut most = (0, 0);
        let mut counts = (0, 0);
        for k in 0..20000 {
            let mut v = || Vec3::new(random() - 0.5, random() - 0.5, random() - 0.5);
            let pose = |p: Vec3, q: Vec3, w: f64| {
                Pose::new(p, Quat::new(q.x, q.y, q.z, w - 0.5).normalized())
            };
            let (size, more) = (v() + Vec3::new(0.55, 0.55, 0.55), v());
            let pa = pose(Vec3::ZERO, v(), v().x + 0.5);
            let pb = pose(v() * 3.0, v(), v().x + 0.5);
            let b = Solid::cylinder(size.x, size.y, &pb);
            let a = if k % 2 == 0 {
                Solid::cuboid(more + Vec3::new(0.52, 0.52, 0.52), &pa)
            } else {
                Solid::cylinder(more.x + 0.52, more.y + 0.52, &pa)
            };
            let pair = Pair {
                a: &a,
                b: &b,
                d: pb.pos,
                eps: 1e-14,
            };
            if let Some(g) = pair.widest(1.0) {
                most = (most.0.max(g.rounds.0), most.1.max(g.rounds.1));
                counts = (counts.0 + g.rounds.0, counts.1 + g.rounds.1);
            }
        }
        println!("most rounds {most:?}, total {counts:?}");
        assert!(most.0 < GJK_ROUNDS && most.1 < EPA_ROUNDS, "{most:?}");
    }
}
