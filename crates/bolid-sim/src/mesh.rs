//! Static triangle meshes: ground, banking, kerbs, walls, ramps and bridges
//! given as triangles, for wheels to ride on and bodies to hit.
//!
//! Triangles are two-sided: a ray hits whichever face it meets, and a body
//! is pushed out to the side its centre is on. A uniform grid over x and y
//! finds the triangles near a ray or a body, so a query costs the same on a
//! long track as on a short one. Building a mesh allocates; querying it
//! does not.
//!
//! A box is pushed out of a triangle's edges (a wall's top against a box
//! side) only where the edge is sharp: on the mesh's border, or where the
//! triangle next to it bends away by more than `SHARP_BEND`. The edges
//! inside a smooth surface (a grid over a slope) are left to the faces, so
//! a box landing on one at an angle slides on instead of catching on them.

use crate::collide::ContactPoint;
use crate::math::Vec3;
use crate::shape::{Pose, RayHit};

/// Most grid cells a mesh may have (it picks a coarser cell to stay under).
const MAX_CELLS: usize = 1 << 20;
/// Bend between two triangles (rad) past which their shared edge is sharp.
pub const SHARP_BEND: f64 = core::f64::consts::FRAC_PI_6;
/// Vertices closer than this (m) are taken as one when matching edges.
const WELD: f64 = 1e-4;

#[derive(Clone, Debug, PartialEq)]
pub struct TriMesh {
    pub vertices: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
    /// Unit normal of each triangle (by its winding: a, b, c counter-clockwise).
    pub normals: Vec<Vec3>,
    /// Which of each triangle's edges (bit k: from vertex k to k + 1) are sharp.
    pub sharp: Vec<u8>,
    /// Friction and restitution for bodies sliding on it or hitting it.
    pub friction: f64,
    pub restitution: f64,
    /// Tyre grip multiplier on it (1: the tyres' own grip).
    pub grip: f64,
    lo: [f64; 2],
    cell: f64,
    dims: [usize; 2],
    /// The triangles in each cell: `cell_tris[cell_start[c]..cell_start[c + 1]]`.
    cell_start: Vec<u32>,
    cell_tris: Vec<u32>,
}

impl TriMesh {
    /// A mesh from vertices and triangles (three vertex indices each).
    /// Degenerate triangles and out-of-range indices are left out.
    pub fn new(vertices: Vec<Vec3>, triangles: &[[u32; 3]]) -> TriMesh {
        let n = vertices.len() as u32;
        let mut tris = Vec::with_capacity(triangles.len());
        let mut normals = Vec::with_capacity(triangles.len());
        for t in triangles {
            if t.iter().any(|&i| i >= n) {
                continue;
            }
            let [a, b, c] = t.map(|i| vertices[i as usize]);
            let cross = (b - a).cross(c - a);
            let len = cross.length();
            if len < 1e-12 {
                continue;
            }
            tris.push(*t);
            normals.push(cross / len);
        }
        let mut m = TriMesh {
            vertices,
            triangles: tris,
            normals,
            sharp: Vec::new(),
            friction: 0.6,
            restitution: 0.1,
            grip: 1.0,
            lo: [0.0; 2],
            cell: 1.0,
            dims: [1, 1],
            cell_start: Vec::new(),
            cell_tris: Vec::new(),
        };
        m.build_grid();
        m.find_sharp_edges();
        m
    }

    /// Marks each edge that is on the border, shared by more than two
    /// triangles, or bent by more than `SHARP_BEND` (vertices matched by
    /// position, so a mesh need not share them).
    fn find_sharp_edges(&mut self) {
        let key = |v: Vec3| {
            [
                (v.x / WELD).round() as i64,
                (v.y / WELD).round() as i64,
                (v.z / WELD).round() as i64,
            ]
        };
        // (lower vertex key, upper vertex key, triangle, edge, forward)
        let mut edges = Vec::with_capacity(3 * self.triangles.len());
        for i in 0..self.triangles.len() {
            let t = self.tri(i);
            for k in 0..3 {
                let (p, q) = (key(t[k]), key(t[(k + 1) % 3]));
                let forward = p <= q;
                let (lo, hi) = if forward { (p, q) } else { (q, p) };
                edges.push((lo, hi, i as u32, k as u8, forward));
            }
        }
        edges.sort_unstable_by_key(|e| (e.0, e.1));
        let mut sharp = vec![0u8; self.triangles.len()];
        let cos_bend = SHARP_BEND.cos();
        let mut s = 0;
        while s < edges.len() {
            let mut e = s + 1;
            while e < edges.len() && (edges[e].0, edges[e].1) == (edges[s].0, edges[s].1) {
                e += 1;
            }
            let smooth = e - s == 2 && {
                let (a, b) = (edges[s], edges[s + 1]);
                // consistently wound neighbours run the edge opposite ways
                let flip = if a.4 == b.4 { -1.0 } else { 1.0 };
                let bend = self.normals[a.2 as usize].dot(self.normals[b.2 as usize]) * flip;
                bend > cos_bend
            };
            if !smooth {
                for ed in &edges[s..e] {
                    sharp[ed.2 as usize] |= 1 << ed.3;
                }
            }
            s = e;
        }
        self.sharp = sharp;
    }

    fn tri(&self, i: usize) -> [Vec3; 3] {
        self.triangles[i].map(|k| self.vertices[k as usize])
    }

    fn build_grid(&mut self) {
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        for t in &self.triangles {
            for &k in t {
                let v = self.vertices[k as usize];
                lo = [lo[0].min(v.x), lo[1].min(v.y)];
                hi = [hi[0].max(v.x), hi[1].max(v.y)];
            }
        }
        if self.triangles.is_empty() {
            lo = [0.0; 2];
            hi = [1.0; 2];
        }
        let size = [(hi[0] - lo[0]).max(1e-6), (hi[1] - lo[1]).max(1e-6)];
        // about four triangles to a cell, no finer than 1 m
        let mut cell = ((size[0] * size[1]) / (self.triangles.len().max(1) as f64 / 4.0))
            .sqrt()
            .max(1.0);
        while (size[0] / cell).ceil() * (size[1] / cell).ceil() > MAX_CELLS as f64 {
            cell *= 1.5;
        }
        let dims = [
            ((size[0] / cell).ceil() as usize).max(1),
            ((size[1] / cell).ceil() as usize).max(1),
        ];
        self.lo = lo;
        self.cell = cell;
        self.dims = dims;
        // count, then fill
        let cells = dims[0] * dims[1];
        let mut count = vec![0u32; cells + 1];
        for i in 0..self.triangles.len() {
            let (c0, c1) = self.tri_cells(i);
            for cy in c0[1]..=c1[1] {
                for cx in c0[0]..=c1[0] {
                    count[cy * dims[0] + cx] += 1;
                }
            }
        }
        let mut start = vec![0u32; cells + 1];
        for c in 0..cells {
            start[c + 1] = start[c] + count[c];
        }
        let mut fill = start.clone();
        let mut list = vec![0u32; start[cells] as usize];
        for i in 0..self.triangles.len() {
            let (c0, c1) = self.tri_cells(i);
            for cy in c0[1]..=c1[1] {
                for cx in c0[0]..=c1[0] {
                    let c = cy * dims[0] + cx;
                    list[fill[c] as usize] = i as u32;
                    fill[c] += 1;
                }
            }
        }
        self.cell_start = start;
        self.cell_tris = list;
    }

    fn tri_cells(&self, i: usize) -> ([usize; 2], [usize; 2]) {
        let [a, b, c] = self.tri(i);
        let lo = Vec3::new(a.x.min(b.x).min(c.x), a.y.min(b.y).min(c.y), 0.0);
        let hi = Vec3::new(a.x.max(b.x).max(c.x), a.y.max(b.y).max(c.y), 0.0);
        self.cell_range(lo, hi)
    }

    /// The cells covering the box [lo, hi] in x and y, clamped to the grid.
    fn cell_range(&self, lo: Vec3, hi: Vec3) -> ([usize; 2], [usize; 2]) {
        let at = |v: f64, axis: usize| {
            let k = ((v - self.lo[axis]) / self.cell).floor();
            k.clamp(0.0, (self.dims[axis] - 1) as f64) as usize
        };
        ([at(lo.x, 0), at(lo.y, 1)], [at(hi.x, 0), at(hi.y, 1)])
    }

    /// Whether the box [lo, hi] (x and y) misses the mesh's extent entirely.
    fn outside(&self, lo: Vec3, hi: Vec3) -> bool {
        hi.x < self.lo[0]
            || hi.y < self.lo[1]
            || lo.x > self.lo[0] + self.cell * self.dims[0] as f64
            || lo.y > self.lo[1] + self.cell * self.dims[1] as f64
    }

    /// Calls `f` with each triangle in the cells under the box [lo, hi]
    /// (a triangle in several cells comes more than once).
    fn each_near(&self, lo: Vec3, hi: Vec3, mut f: impl FnMut(usize)) {
        if self.triangles.is_empty() || self.outside(lo, hi) {
            return;
        }
        let (c0, c1) = self.cell_range(lo, hi);
        for cy in c0[1]..=c1[1] {
            for cx in c0[0]..=c1[0] {
                let c = cy * self.dims[0] + cx;
                for k in self.cell_start[c]..self.cell_start[c + 1] {
                    f(self.cell_tris[k as usize] as usize);
                }
            }
        }
    }

    /// The nearest hit along a ray (unit direction) within `max_t`; the
    /// normal faces the ray.
    pub fn raycast(&self, origin: Vec3, dir: Vec3, max_t: f64) -> Option<RayHit> {
        let end = origin + dir * max_t;
        let lo = Vec3::new(origin.x.min(end.x), origin.y.min(end.y), 0.0);
        let hi = Vec3::new(origin.x.max(end.x), origin.y.max(end.y), 0.0);
        let mut best: Option<RayHit> = None;
        let mut reach = max_t;
        self.each_near(lo, hi, |i| {
            let [a, b, c] = self.tri(i);
            if let Some(t) = ray_triangle(origin, dir, a, b, c) {
                if t <= reach && t >= 0.0 {
                    reach = t;
                    let n = self.normals[i];
                    best = Some(RayHit {
                        t,
                        point: origin + dir * t,
                        normal: if n.dot(dir) > 0.0 { -n } else { n },
                    });
                }
            }
        });
        best
    }

    /// Contacts of a box (half extents, pose) against the mesh, normals
    /// from the mesh into the box. `scratch` collects the triangles near it
    /// (kept between calls so this allocates nothing once warm).
    pub fn collide_box(
        &self,
        half: Vec3,
        pose: &Pose,
        margin: f64,
        scratch: &mut Vec<u32>,
        out: &mut Vec<ContactPoint>,
    ) {
        let r = half.length() + margin;
        let lo = pose.pos - Vec3::new(r, r, r);
        let hi = pose.pos + Vec3::new(r, r, r);
        scratch.clear();
        self.each_near(lo, hi, |i| scratch.push(i as u32));
        scratch.sort_unstable();
        scratch.dedup();
        let corners: [Vec3; 8] = core::array::from_fn(|i| {
            pose.to_world(Vec3::new(
                if i & 1 == 0 { -half.x } else { half.x },
                if i & 2 == 0 { -half.y } else { half.y },
                if i & 4 == 0 { -half.z } else { half.z },
            ))
        });
        let thickness = half.x.min(half.y).min(half.z);
        for &i in scratch.iter() {
            let i = i as usize;
            let [a, b, c] = self.tri(i);
            let zmin = a.z.min(b.z).min(c.z);
            let zmax = a.z.max(b.z).max(c.z);
            if zmax < pose.pos.z - r || zmin > pose.pos.z + r {
                continue;
            }
            // the triangle's face towards the box's centre
            let mut n = self.normals[i];
            let centre_side = n.dot(pose.pos - a);
            if centre_side < 0.0 {
                n = -n;
            }
            if centre_side.abs() > r {
                continue;
            }
            // box corners within the margin of the face, over the triangle, or
            // through it: where the line from the box's centre crosses its
            // plane is on the triangle (a corner past a wall's top or a
            // ledge's edge is behind the plane, but not through the face)
            for &p in &corners {
                let d = n.dot(p - a);
                let depth = -d;
                if depth > -margin && depth < 2.0 * thickness + margin {
                    let q = if depth > 0.0 {
                        p + (pose.pos - p) * (depth / (depth + centre_side.abs()))
                    } else {
                        p - n * d
                    };
                    if inside_triangle(q, a, b, c, n) {
                        out.push(ContactPoint {
                            point: p + n * (0.5 * depth),
                            normal: n,
                            depth,
                            spread: 0.0,
                        });
                    }
                }
            }
            // the triangle's sharp edges inside the box (a wall's top
            // against a box side): pushed out across the box face they are least deep
            // behind, unless that face lies along the triangle, where its
            // corners above have it
            for k in 0..3 {
                if self.sharp[i] & (1 << k) == 0 {
                    continue;
                }
                let (p, q) = ([a, b, c][k], [a, b, c][(k + 1) % 3]);
                if let Some(cp) = segment_in_box(p, q, half, pose, margin) {
                    if cp.normal.dot(n).abs() < 0.7 {
                        out.push(cp);
                    }
                }
            }
        }
    }
}

/// Distance along the ray to the triangle, if it crosses it (either face).
fn ray_triangle(o: Vec3, d: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Option<f64> {
    let e1 = b - a;
    let e2 = c - a;
    let p = d.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv = 1.0 / det;
    let s = o - a;
    let u = s.dot(p) * inv;
    if !(-1e-9..=1.0 + 1e-9).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = d.dot(q) * inv;
    if v < -1e-9 || u + v > 1.0 + 1e-9 {
        return None;
    }
    Some(e2.dot(q) * inv)
}

/// Whether a point on the triangle's plane lies within it.
fn inside_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3, n: Vec3) -> bool {
    let e = 1e-9;
    (b - a).cross(p - a).dot(n) * (b - a).cross(c - a).dot(n) >= -e
        && (c - b).cross(p - b).dot(n) * (c - b).cross(a - b).dot(n) >= -e
        && (a - c).cross(p - c).dot(n) * (a - c).cross(b - c).dot(n) >= -e
}

/// Where the segment p–q passes through the box (grown by the margin): a
/// contact at the middle of the part inside, pushing the box away from the
/// segment across the box face that part is least deep behind.
fn segment_in_box(p: Vec3, q: Vec3, half: Vec3, pose: &Pose, margin: f64) -> Option<ContactPoint> {
    let a = pose.to_local(p);
    let b = pose.to_local(q);
    let d = b - a;
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for i in 0..3 {
        let (ai, di, hi) = (a.component(i), d.component(i), half.component(i) + margin);
        if di.abs() < 1e-12 {
            if ai.abs() > hi {
                return None;
            }
            continue;
        }
        let mut u0 = (-hi - ai) / di;
        let mut u1 = (hi - ai) / di;
        if u0 > u1 {
            core::mem::swap(&mut u0, &mut u1);
        }
        t0 = t0.max(u0);
        t1 = t1.min(u1);
        if t0 > t1 {
            return None;
        }
    }
    let m = a + d * (0.5 * (t0 + t1));
    let mut axis = 0;
    let mut depth = f64::INFINITY;
    for i in 0..3 {
        let pen = half.component(i) - m.component(i).abs();
        if pen < depth {
            depth = pen;
            axis = i;
        }
    }
    let mut local = Vec3::ZERO;
    let s = if m.component(axis) >= 0.0 { -1.0 } else { 1.0 };
    match axis {
        0 => local.x = s,
        1 => local.y = s,
        _ => local.z = s,
    }
    Some(ContactPoint {
        point: pose.to_world(m),
        normal: pose.rot.rotate(local),
        depth,
        spread: 0.0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    /// A 100 m square of ground at z = 0 in 2 m squares, and a wall along x = 20.
    pub(crate) fn ground_and_wall() -> TriMesh {
        let mut v = Vec::new();
        let mut t = Vec::new();
        let n = 50;
        for j in 0..=n {
            for i in 0..=n {
                v.push(Vec3::new(i as f64 * 2.0 - 50.0, j as f64 * 2.0 - 50.0, 0.0));
            }
        }
        for j in 0..n {
            for i in 0..n {
                let k = (j * (n + 1) + i) as u32;
                let r = (n + 1) as u32;
                t.push([k, k + 1, k + r + 1]);
                t.push([k, k + r + 1, k + r]);
            }
        }
        let w = v.len() as u32;
        v.extend([
            Vec3::new(20.0, -50.0, 0.0),
            Vec3::new(20.0, 50.0, 0.0),
            Vec3::new(20.0, 50.0, 1.2),
            Vec3::new(20.0, -50.0, 1.2),
        ]);
        t.push([w, w + 1, w + 2]);
        t.push([w, w + 2, w + 3]);
        TriMesh::new(v, &t)
    }

    #[test]
    fn rays_hit_the_nearest_triangle_from_either_side() {
        let m = ground_and_wall();
        let down = Vec3::new(0.0, 0.0, -1.0);
        let h = m.raycast(Vec3::new(3.3, -7.1, 2.0), down, 5.0).unwrap();
        assert!((h.t - 2.0).abs() < 1e-12 && h.normal == Vec3::Z);
        // from below, the normal faces the ray
        let h = m.raycast(Vec3::new(3.3, 7.1, -1.0), Vec3::Z, 5.0).unwrap();
        assert!((h.t - 1.0).abs() < 1e-12 && h.normal == -Vec3::Z);
        assert!(m.raycast(Vec3::new(3.0, 3.0, 2.0), down, 1.5).is_none());
        assert!(m.raycast(Vec3::new(80.0, 0.0, 2.0), down, 5.0).is_none());
        // across the wall
        let h = m.raycast(Vec3::new(18.0, 0.0, 0.5), Vec3::X, 5.0).unwrap();
        assert!((h.t - 2.0).abs() < 1e-12 && (h.normal + Vec3::X).length() < 1e-12);
    }

    #[test]
    fn a_box_on_the_ground_touches_at_its_four_lower_corners_and_a_wall_pushes_it_back() {
        let m = ground_and_wall();
        let half = Vec3::new(2.0, 0.9, 0.5);
        let mut scratch = Vec::new();
        let mut out = Vec::new();
        let pose = Pose::new(Vec3::new(0.3, 0.2, 0.49), Quat::IDENTITY);
        m.collide_box(half, &pose, 0.02, &mut scratch, &mut out);
        let down: Vec<_> = out.iter().filter(|c| c.normal == Vec3::Z).collect();
        assert_eq!(down.len(), 4, "{out:?}");
        assert!(down.iter().all(|c| (c.depth - 0.01).abs() < 1e-9));
        // nose into the wall, lifted off the ground
        out.clear();
        let pose = Pose::new(Vec3::new(18.1, 0.0, 0.6), Quat::IDENTITY);
        m.collide_box(half, &pose, 0.02, &mut scratch, &mut out);
        assert!(!out.is_empty());
        assert!(
            out.iter()
                .all(|c| (c.normal + Vec3::X).length() < 1e-9 && c.depth > 0.0),
            "{out:?}"
        );
        // well away from everything
        out.clear();
        let pose = Pose::new(Vec3::new(0.0, 0.0, 3.0), Quat::IDENTITY);
        m.collide_box(half, &pose, 0.02, &mut scratch, &mut out);
        assert!(out.is_empty());
    }
}
