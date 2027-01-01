//! Contact generation between pairs of posed shapes.
//!
//! Every function appends contact points to `out`, each with a world-space
//! point, a unit normal pointing from shape A to shape B, and a depth
//! (positive when the shapes overlap). Points are reported up to `margin`
//! before the shapes touch, so the solver can stop them closing the gap
//! (speculative contacts).

use crate::convex::{self, Solid};
use crate::math::Vec3;
use crate::shape::{Pose, Shape};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactPoint {
    pub point: Vec3,
    pub normal: Vec3,
    pub depth: f64,
    /// How far out around the point the load it stands for is carried (m, a
    /// mean): what friction against turning on the spot acts on. 0 for a
    /// bare point.
    pub spread: f64,
}

/// Contacts between shape `a` at `pa` and shape `b` at `pb`.
pub fn collide(
    a: &Shape,
    pa: &Pose,
    b: &Shape,
    pb: &Pose,
    margin: f64,
    out: &mut Vec<ContactPoint>,
) {
    let start = out.len();
    match (*a, *b) {
        (Shape::Plane { normal, offset }, _) => plane_vs(normal, offset, b, pb, margin, out),
        (_, Shape::Plane { .. }) => {
            collide(b, pb, a, pa, margin, out);
            flip(&mut out[start..]);
        }
        (Shape::Sphere { radius: ra }, Shape::Sphere { radius: rb }) => {
            let d = pb.pos - pa.pos;
            let dist = d.length();
            let depth = ra + rb - dist;
            if depth > -margin {
                let n = if dist > 1e-9 { d / dist } else { Vec3::Z };
                out.push(ContactPoint {
                    point: pa.pos + n * (ra - 0.5 * depth),
                    normal: n,
                    depth,
                    spread: 0.0,
                });
            }
        }
        (Shape::Box { half }, Shape::Sphere { radius }) => {
            box_sphere(half, pa, pb.pos, radius, margin, out)
        }
        (Shape::Sphere { .. }, Shape::Box { .. }) => {
            collide(b, pb, a, pa, margin, out);
            flip(&mut out[start..]);
        }
        (Shape::Box { half: ha }, Shape::Box { half: hb }) => box_box(ha, pa, hb, pb, margin, out),
        (
            Shape::Cylinder {
                radius: r,
                half_height: h,
            },
            Shape::Sphere { radius },
        ) => cylinder_sphere(r, h, pa, pb.pos, radius, margin, out),
        (
            Shape::Box { half },
            Shape::Cylinder {
                radius: r,
                half_height: h,
            },
        ) => convex::contacts(
            &Solid::cuboid(half, pa),
            &Solid::cylinder(r, h, pb),
            margin,
            out,
        ),
        (
            Shape::Cylinder {
                radius: ra,
                half_height: ha,
            },
            Shape::Cylinder {
                radius: rb,
                half_height: hb,
            },
        ) => convex::contacts(
            &Solid::cylinder(ra, ha, pa),
            &Solid::cylinder(rb, hb, pb),
            margin,
            out,
        ),
        (Shape::Sphere { .. } | Shape::Cylinder { .. }, _) => {
            collide(b, pb, a, pa, margin, out);
            flip(&mut out[start..]);
        }
    }
}

fn flip(points: &mut [ContactPoint]) {
    for c in points {
        c.normal = -c.normal;
    }
}

/// The plane is shape A: the normal points out of the plane into B.
fn plane_vs(n: Vec3, offset: f64, b: &Shape, pb: &Pose, margin: f64, out: &mut Vec<ContactPoint>) {
    match *b {
        Shape::Sphere { radius } => {
            let depth = offset + radius - n.dot(pb.pos);
            if depth > -margin {
                out.push(ContactPoint {
                    point: pb.pos - n * (radius - 0.5 * depth),
                    normal: n,
                    depth,
                    spread: 0.0,
                });
            }
        }
        Shape::Box { half } => {
            for i in 0..8 {
                let v = pb.to_world(corner(half, i));
                let depth = offset - n.dot(v);
                if depth > -margin {
                    out.push(ContactPoint {
                        point: v + n * (0.5 * depth),
                        normal: n,
                        depth,
                        spread: 0.0,
                    });
                }
            }
        }
        Shape::Cylinder {
            radius,
            half_height,
        } => {
            let cylinder = Solid::cylinder(radius, half_height, pb);
            convex::plane_contacts(n, offset, &cylinder, margin, out);
        }
        Shape::Plane { .. } => {}
    }
}

fn corner(half: Vec3, i: usize) -> Vec3 {
    let s = |bit: usize| if i & bit != 0 { 1.0 } else { -1.0 };
    Vec3::new(half.x * s(1), half.y * s(2), half.z * s(4))
}

fn box_sphere(
    half: Vec3,
    pa: &Pose,
    centre: Vec3,
    radius: f64,
    margin: f64,
    out: &mut Vec<ContactPoint>,
) {
    let c = pa.to_local(centre);
    let q = Vec3::new(
        c.x.clamp(-half.x, half.x),
        c.y.clamp(-half.y, half.y),
        c.z.clamp(-half.z, half.z),
    );
    let d = c - q;
    let dist = d.length();
    let (normal_local, depth, surface) = if dist > 1e-9 {
        (d / dist, radius - dist, q)
    } else {
        // Centre inside the box: push out through the nearest face.
        let gaps = [half.x - c.x.abs(), half.y - c.y.abs(), half.z - c.z.abs()];
        let i = if gaps[0] < gaps[1] && gaps[0] < gaps[2] {
            0
        } else if gaps[1] < gaps[2] {
            1
        } else {
            2
        };
        let mut n = Vec3::ZERO;
        let mut s = c;
        match i {
            0 => {
                n.x = c.x.signum();
                s.x = half.x * n.x;
            }
            1 => {
                n.y = c.y.signum();
                s.y = half.y * n.y;
            }
            _ => {
                n.z = c.z.signum();
                s.z = half.z * n.z;
            }
        }
        (n, radius + gaps[i], s)
    };
    if depth > -margin {
        let normal = pa.rot.rotate(normal_local);
        out.push(ContactPoint {
            point: pa.to_world(surface) + normal * (-0.5 * depth.min(0.0)),
            normal,
            depth,
            spread: 0.0,
        });
    }
}

/// The sphere against the nearest point of the solid cylinder.
fn cylinder_sphere(
    r: f64,
    half_height: f64,
    pa: &Pose,
    centre: Vec3,
    radius: f64,
    margin: f64,
    out: &mut Vec<ContactPoint>,
) {
    let c = pa.to_local(centre);
    let across = Vec3::new(c.x, c.y, 0.0);
    let off_axis = across.length();
    let side = if off_axis > 1e-9 {
        across / off_axis
    } else {
        Vec3::X
    };
    let end = Vec3::new(0.0, 0.0, if c.z < 0.0 { -1.0 } else { 1.0 });
    let q = side * off_axis.min(r) + Vec3::Z * c.z.clamp(-half_height, half_height);
    let d = c - q;
    let dist = d.length();
    let (past_side, past_end) = (off_axis - r, c.z.abs() - half_height);
    let (normal_local, depth, surface) = if dist > 1e-9 {
        (d / dist, radius - dist, q)
    } else if past_side > past_end {
        // Centre inside the cylinder: out through the side or the nearer end.
        (side, radius - past_side, c - side * past_side)
    } else {
        (end, radius - past_end, c - end * past_end)
    };
    if depth > -margin {
        let normal = pa.rot.rotate(normal_local);
        out.push(ContactPoint {
            point: pa.to_world(surface) + normal * (-0.5 * depth),
            normal,
            depth,
            spread: 0.0,
        });
    }
}

/// Box against box by the separating axis test, with the contact patch
/// found by clipping the incident face against the reference face.
fn box_box(ha: Vec3, pa: &Pose, hb: Vec3, pb: &Pose, margin: f64, out: &mut Vec<ContactPoint>) {
    let ra = pa.rot.to_mat3();
    let rb = pb.rot.to_mat3();
    let axes_a = [ra.col(0), ra.col(1), ra.col(2)];
    let axes_b = [rb.col(0), rb.col(1), rb.col(2)];
    let d = pb.pos - pa.pos;
    let project = |h: Vec3, axes: &[Vec3; 3], l: Vec3| {
        h.x * axes[0].dot(l).abs() + h.y * axes[1].dot(l).abs() + h.z * axes[2].dot(l).abs()
    };

    // (overlap, axis, kind): kind 0..3 face of A, 3..6 face of B, 6.. edge pair.
    let mut best = (f64::INFINITY, Vec3::ZERO, 0usize);
    let test = |l: Vec3, kind: usize, best: &mut (f64, Vec3, usize)| -> bool {
        let len = l.length();
        if len < 1e-6 {
            return true; // parallel edges: covered by the face axes
        }
        let l = l / len;
        let dist = d.dot(l);
        let overlap = project(ha, &axes_a, l) + project(hb, &axes_b, l) - dist.abs();
        if overlap < -margin {
            return false;
        }
        // Prefer face axes: an edge axis must be clearly better to win.
        let score = if kind >= 6 {
            overlap * 1.05 + 1e-4
        } else {
            overlap
        };
        if score < best.0 {
            *best = (score, if dist < 0.0 { -l } else { l }, kind);
        }
        true
    };
    for i in 0..3 {
        if !test(axes_a[i], i, &mut best) || !test(axes_b[i], 3 + i, &mut best) {
            return;
        }
    }
    for i in 0..3 {
        for j in 0..3 {
            if !test(axes_a[i].cross(axes_b[j]), 6 + 3 * i + j, &mut best) {
                return;
            }
        }
    }
    let (_, n, kind) = best;
    let overlap = project(ha, &axes_a, n) + project(hb, &axes_b, n) - d.dot(n).abs();

    if kind >= 6 {
        let i = (kind - 6) / 3;
        let j = (kind - 6) % 3;
        // Support edges: the edge of A furthest along n, of B furthest along -n.
        let mut pa_edge = pa.pos;
        let mut pb_edge = pb.pos;
        for k in 0..3 {
            if k != i {
                pa_edge += axes_a[k] * (ha.component(k) * axes_a[k].dot(n).signum());
            }
            if k != j {
                pb_edge -= axes_b[k] * (hb.component(k) * axes_b[k].dot(n).signum());
            }
        }
        let (ca, cb) = closest_points_on_lines(pa_edge, axes_a[i], pb_edge, axes_b[j]);
        out.push(ContactPoint {
            point: (ca + cb) * 0.5,
            normal: n,
            depth: overlap,
            spread: 0.0,
        });
        return;
    }

    // Face contact. The reference face belongs to the box that owns the axis.
    let (ref_pose, ref_half, ref_axes, inc_pose, inc_half, inc_axes, ref_n) = if kind < 3 {
        (pa, ha, &axes_a, pb, hb, &axes_b, n)
    } else {
        (pb, hb, &axes_b, pa, ha, &axes_a, -n)
    };
    let ref_axis = kind % 3;
    // Incident face: the face of the other box most opposed to the reference normal.
    let mut inc_axis = 0;
    let mut min_dot = f64::INFINITY;
    let mut inc_sign = 1.0;
    for (k, ax) in inc_axes.iter().enumerate() {
        let dp = ax.dot(ref_n);
        if -dp.abs() < min_dot {
            min_dot = -dp.abs();
            inc_axis = k;
            inc_sign = -dp.signum();
        }
    }
    let (u, v) = ((inc_axis + 1) % 3, (inc_axis + 2) % 3);
    let centre = inc_pose.pos + inc_axes[inc_axis] * (inc_sign * inc_half.component(inc_axis));
    let eu = inc_axes[u] * inc_half.component(u);
    let ev = inc_axes[v] * inc_half.component(v);
    let mut poly = [Vec3::ZERO; 8];
    let mut tmp = [Vec3::ZERO; 8];
    poly[0] = centre + eu + ev;
    poly[1] = centre - eu + ev;
    poly[2] = centre - eu - ev;
    poly[3] = centre + eu - ev;
    let mut n_poly = 4;

    // Clip against the four side planes of the reference face.
    for k in 0..3 {
        if k == ref_axis {
            continue;
        }
        for s in [1.0, -1.0] {
            let pn = ref_axes[k] * s;
            let po = pn.dot(ref_pose.pos) + ref_half.component(k);
            n_poly = clip(&poly[..n_poly], pn, po, &mut tmp);
            poly[..n_poly].copy_from_slice(&tmp[..n_poly]);
            if n_poly == 0 {
                return;
            }
        }
    }
    let face_offset = ref_n.dot(ref_pose.pos) + ref_half.component(ref_axis);
    for p in &poly[..n_poly] {
        let depth = face_offset - ref_n.dot(*p);
        if depth > -margin {
            out.push(ContactPoint {
                point: *p + ref_n * (0.5 * depth),
                normal: n,
                depth,
                spread: 0.0,
            });
        }
    }
}

/// Keep the part of a polygon with `n . p <= offset` (Sutherland-Hodgman).
fn clip(poly: &[Vec3], n: Vec3, offset: f64, out: &mut [Vec3; 8]) -> usize {
    let mut count = 0;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        let da = n.dot(a) - offset;
        let db = n.dot(b) - offset;
        if da <= 0.0 && count < 8 {
            out[count] = a;
            count += 1;
        }
        if (da < 0.0) != (db < 0.0) && count < 8 {
            out[count] = a + (b - a) * (da / (da - db));
            count += 1;
        }
    }
    count
}

pub(crate) fn closest_points_on_lines(p1: Vec3, d1: Vec3, p2: Vec3, d2: Vec3) -> (Vec3, Vec3) {
    let r = p1 - p2;
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let b = d1.dot(d2);
    let c = d1.dot(r);
    let f = d2.dot(r);
    let denom = a * e - b * b;
    let s = if denom.abs() > 1e-12 {
        (b * f - c * e) / denom
    } else {
        0.0
    };
    let t = (b * s + f) / e;
    (p1 + d1 * s, p2 + d2 * t)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    #[test]
    fn a_box_resting_on_a_plane_touches_at_four_corners() {
        let mut out = Vec::new();
        let plane = Shape::Plane {
            normal: Vec3::Z,
            offset: 0.0,
        };
        let bx = Shape::Box {
            half: Vec3::new(1.0, 0.5, 0.25),
        };
        let pose = Pose::new(Vec3::new(0.0, 0.0, 0.24), Quat::IDENTITY);
        collide(&plane, &Pose::default(), &bx, &pose, 0.0, &mut out);
        assert_eq!(out.len(), 4);
        assert!(out
            .iter()
            .all(|c| (c.depth - 0.01).abs() < 1e-12 && c.normal == Vec3::Z));
        out.clear();
        collide(&bx, &pose, &plane, &Pose::default(), 0.0, &mut out);
        assert!(out.iter().all(|c| c.normal == -Vec3::Z));
    }

    #[test]
    fn stacked_boxes_give_a_face_patch_and_crossed_boxes_an_edge_contact() {
        let mut out = Vec::new();
        let bx = Shape::Box {
            half: Vec3::new(1.0, 1.0, 0.5),
        };
        let lower = Pose::new(Vec3::ZERO, Quat::IDENTITY);
        let upper = Pose::new(
            Vec3::new(0.3, 0.0, 0.95),
            Quat::from_roll_pitch_yaw(0.0, 0.0, 0.3),
        );
        collide(&bx, &lower, &bx, &upper, 0.0, &mut out);
        assert!(out.len() >= 4, "{out:?}");
        assert!(out
            .iter()
            .all(|c| (c.normal - Vec3::Z).length() < 1e-9 && (c.depth - 0.05).abs() < 1e-9));

        out.clear();
        let bar = Shape::Box {
            half: Vec3::new(2.0, 0.1, 0.1),
        };
        let a = Pose::new(
            Vec3::ZERO,
            Quat::from_roll_pitch_yaw(core::f64::consts::FRAC_PI_4, 0.0, 0.0),
        );
        let b = Pose::new(
            Vec3::new(0.0, 0.0, 0.27),
            Quat::from_roll_pitch_yaw(
                core::f64::consts::FRAC_PI_4,
                0.0,
                core::f64::consts::FRAC_PI_2,
            ),
        );
        collide(&bar, &a, &bar, &b, 0.0, &mut out);
        assert_eq!(out.len(), 1, "{out:?}");
        let c = out[0];
        assert!(
            c.normal.z > 0.99 && c.depth > 0.0 && c.depth < 0.02,
            "{c:?}"
        );
    }

    #[test]
    fn spheres_touch_boxes_and_each_other() {
        let mut out = Vec::new();
        let sp = Shape::Sphere { radius: 0.5 };
        let bx = Shape::Box {
            half: Vec3::new(1.0, 1.0, 1.0),
        };
        collide(
            &bx,
            &Pose::default(),
            &sp,
            &Pose::new(Vec3::new(1.4, 0.0, 0.0), Quat::IDENTITY),
            0.0,
            &mut out,
        );
        assert_eq!(out.len(), 1);
        assert!((out[0].normal - Vec3::X).length() < 1e-12 && (out[0].depth - 0.1).abs() < 1e-12);
        out.clear();
        collide(
            &sp,
            &Pose::new(Vec3::new(1.4, 0.0, 0.0), Quat::IDENTITY),
            &bx,
            &Pose::default(),
            0.0,
            &mut out,
        );
        assert!((out[0].normal + Vec3::X).length() < 1e-12);
        out.clear();
        collide(
            &sp,
            &Pose::default(),
            &sp,
            &Pose::new(Vec3::new(0.0, 0.9, 0.0), Quat::IDENTITY),
            0.0,
            &mut out,
        );
        assert!((out[0].depth - 0.1).abs() < 1e-12 && (out[0].normal - Vec3::Y).length() < 1e-12);
    }
}
