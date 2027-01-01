// The little vector arithmetic the viewer needs. Vectors are [x, y, z],
// quaternions [x, y, z, w], as in the engine.

export const LEVEL = Object.freeze([0, 0, 0, 1]); // not turned

export const add = (a, b, k = 1) => [a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]];
export const scale = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
export const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
export const length = (a) => Math.hypot(...a);

export function turned(axis, angle) {
  const s = Math.sin(angle / 2);
  return [axis[0] * s, axis[1] * s, axis[2] * s, Math.cos(angle / 2)];
}

// One turn after another: b first, then a.
export function after(a, b) {
  const [x, y, z] = add(add(cross(a, b), a, b[3]), b, a[3]);
  return [x, y, z, a[3] * b[3] - dot(a, b)];
}

// A vector of the body's frame, in the world's.
export function rotate(q, v) {
  const t = scale(cross(q, v), 2);
  return add(add(v, t, q[3]), cross(q, t));
}

// The angle between two attitudes, radians.
export function between(a, b) {
  const d = Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
  return 2 * Math.acos(Math.min(1, d));
}
