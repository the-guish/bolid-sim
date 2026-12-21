// Conversions between dataset rows (body-frame channels, ZYX angles) and the
// world-frame state engine adapters set and report.
import { WHEELS } from './describe.mjs';

export function quatFromRPY(roll, pitch, yaw) {
  const [cr, sr] = [Math.cos(roll / 2), Math.sin(roll / 2)];
  const [cp, sp] = [Math.cos(pitch / 2), Math.sin(pitch / 2)];
  const [cy, sy] = [Math.cos(yaw / 2), Math.sin(yaw / 2)];
  return [
    sr * cp * cy - cr * sp * sy,
    cr * sp * cy + sr * cp * sy,
    cr * cp * sy - sr * sp * cy,
    cr * cp * cy + sr * sp * sy,
  ]; // x, y, z, w
}

export function rpyFromQuat([x, y, z, w]) {
  const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  const pitch = Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x))));
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  return [roll, pitch, yaw];
}

/** Rotate v by q (body to world). */
export function rotate([qx, qy, qz, qw], [vx, vy, vz], out = [0, 0, 0]) {
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  out[0] = vx + qw * tx + (qy * tz - qz * ty);
  out[1] = vy + qw * ty + (qz * tx - qx * tz);
  out[2] = vz + qw * tz + (qx * ty - qy * tx);
  return out;
}

/** Rotate v by the inverse of q (world to body). */
export function rotateInv(q, v, out) {
  return rotate([-q[0], -q[1], -q[2], q[3]], v, out);
}

/** The engine state that reproduces dataset row i, placed at x = y = 0. */
export function stateFromRow(col, i) {
  const quat = quatFromRPY(col.roll[i], col.pitch[i], col.yaw[i]);
  return {
    pos: [0, 0, col.z[i]],
    quat,
    vel: rotate(quat, [col.vx[i], col.vy[i], col.vz[i]]),
    angVel: rotate(quat, [col.roll_rate[i], col.pitch_rate[i], col.yaw_rate[i]]),
    wheelOmega: WHEELS.map((w) => col[`${w}_omega`][i]),
    gear: col.gear[i],
    engineRPM: col.engine_rpm[i],
  };
}

export function newSample(nWheels = 4) {
  return {
    pos: [0, 0, 0], quat: [0, 0, 0, 1], vel: [0, 0, 0], angVel: [0, 0, 0],
    wheelOmega: new Array(nWheels).fill(0), wheelSteer: new Array(nWheels).fill(0),
    wheelFz: new Array(nWheels).fill(0), wheelTravel: new Array(nWheels).fill(0),
    engineRPM: 0, gear: 0,
  };
}

const tmp = [0, 0, 0];

/**
 * Dataset channels from an engine sample. prevVel: world velocity one engine
 * step earlier, for the (kinematic, gravity-free) acceleration.
 */
export function channelsFromSample(s, prevVel, dt, out = {}) {
  const [roll, pitch, yaw] = rpyFromQuat(s.quat);
  out.roll = roll; out.pitch = pitch; out.yaw = yaw;
  out.z = s.pos[2];
  rotateInv(s.quat, s.vel, tmp);
  out.vx = tmp[0]; out.vy = tmp[1]; out.vz = tmp[2];
  out.speed = Math.hypot(tmp[0], tmp[1]);
  out.sideslip = Math.atan2(tmp[1], Math.abs(tmp[0]));
  rotateInv(s.quat, s.angVel, tmp);
  out.roll_rate = tmp[0]; out.pitch_rate = tmp[1]; out.yaw_rate = tmp[2];
  rotateInv(s.quat, [(s.vel[0] - prevVel[0]) / dt, (s.vel[1] - prevVel[1]) / dt, (s.vel[2] - prevVel[2]) / dt], tmp);
  out.ax = tmp[0]; out.ay = tmp[1]; out.az = tmp[2];
  for (let i = 0; i < WHEELS.length; i++) {
    const w = WHEELS[i];
    out[`${w}_omega`] = s.wheelOmega[i];
    out[`${w}_steer`] = s.wheelSteer[i];
    out[`${w}_fz`] = s.wheelFz[i];
    out[`${w}_travel`] = s.wheelTravel[i];
  }
  out.engine_rpm = s.engineRPM;
  out.gear = s.gear;
  return out;
}
