// Builds a Rapier ray-cast vehicle (DynamicRayCastVehicleController) from a
// bench vehicle description and a set of Rapier parameter values
// (params.mjs), and drives it one step at a time.
//
// Rapier gives the suspension (spring, separate bump and rebound damping),
// the tyre forces (a friction circle per wheel) and kinematic wheel spin.
// The car adds what Rapier lacks and Jolt has built in, so both are tuned
// over the same kind of vehicle: an engine and gearbox (drivetrain.mjs),
// anti-roll bars, a height at which tyre forces act, rolling resistance and
// drag.
//
// Frames: the Rapier body frame is the reference vehicle frame of the dataset
// (x forward, y left, z up), with its origin at the centre of mass, so the
// measured wheel positions and inertia are used as they are.
import { eigSym } from '@bolid-bench/shared/cmaes';
import { rotate } from '@bolid-bench/shared/kinematics';
import { Drivetrain } from './drivetrain.mjs';
import { createWorld, initRapier } from './world.mjs';

// Height of Rapier's side impulses above the contact, as a fraction of the
// contact's depth below the centre of mass (1 - roll influence 0.1).
const SIDE_HEIGHT = 0.9;

export async function createRapierCar(desc, p, { dt }) {
  const R = await initRapier();
  return new RapierCar(R, desc, p, dt);
}

class RapierCar {
  constructor(R, desc, p, dt) {
    this.R = R;
    this.desc = desc;
    this.dt = dt;
    const { mass } = desc;
    this.principal = eigSym(desc.inertia);

    // Wheels. Rapier's spring and damper rates are per kilogram of the body.
    this.wheels = desc.wheels.map((w) => {
      const axle = w.axle === 0 ? 'f' : 'r';
      const r = w.rollingRadius;
      const cornerMass = w.staticLoad / 9.81;
      const k = cornerMass * (2 * Math.PI * p[`spring_hz_${axle}`]) ** 2;
      const c = 2 * p[`damping_ratio_${axle}`] * Math.sqrt(k * cornerMass);
      // Suspension geometry: the wheel sits at its measured position when the
      // spring carries the measured static load, whatever the stiffness.
      const lMin = 0.05 * r;
      const lStatic = lMin + p.bump_travel * r;
      const [, , z] = w.position;
      return {
        k, lMin, lStatic, rest: lStatic + w.staticLoad / k, radius: r, toe: w.staticSteer,
        stiffness: k / mass,
        compression: c / mass,
        relaxation: (c * p.rebound_scale) / mass,
        mu: p[`lat_mu_${axle}`],
        side: p[`side_stiffness_${axle}`],
        // Contact height below the centre of mass at rest, for the force point.
        contactDepth: r - z,
        forcePoint: p[`force_point_${axle}`],
        steer: w.steerGain * (w.axle === 0 ? p.steer_scale_f : p.steer_scale_r),
        brake: (brakeTorque(desc, w) * p[`brake_scale_${axle}`]) / r,
        lonMu: p[`lon_mu_${axle}`],
        driveShare: 0,
        angle: 0, // current steering angle, without toe
        omega: 0,
        rotation: 0,
        load: w.staticLoad,
        length: lStatic,
        restNow: 0,
      };
    });
    this.build();

    // Anti-roll bars, one per axle, as a fraction of a corner spring rate.
    this.bars = [0, 1].map((axle) => {
      const l = desc.wheels.findIndex((w) => w.axle === axle && w.left);
      const r = desc.wheels.findIndex((w) => w.axle === axle && !w.left);
      const k = p[`antiroll_${axle === 0 ? 'f' : 'r'}`] * 0.5 * (this.wheels[l].k + this.wheels[r].k);
      return { l, r, k };
    }).filter((b) => b.l >= 0 && b.r >= 0 && b.k > 0);

    // Driving torque split: by the measured front share between driven
    // axles, evenly between the two sides (open differentials).
    const driven = desc.drive.wheels;
    const axles = [0, 1].filter((a) => desc.wheels.some((w) => w.axle === a && driven.includes(w.name)));
    this.driven = [];
    desc.wheels.forEach((w, i) => {
      if (!driven.includes(w.name) || !axles.includes(w.axle)) return;
      const axleShare = axles.length === 1 ? 1 : (w.axle === 0 ? desc.drive.frontShare : 1 - desc.drive.frontShare);
      const onAxle = desc.wheels.filter((o) => o.axle === w.axle && driven.includes(o.name)).length;
      this.wheels[i].driveShare = axleShare / onAxle;
      this.driven.push(i);
    });
    this.drivetrain = new Drivetrain(desc, p);
    this.resistance = { c0: p.rolling_resistance * desc.weight, c2: p.drag };

    // Scratch objects reused every step.
    this.vec = { x: 0, y: 0, z: 0 };
    this.quat = { x: 0, y: 0, z: 0, w: 1 };
    this.q = [0, 0, 0, 1];
    this.tb = [0, 0, 0];
    this.tw = [0, 0, 0];
  }

  // The Rapier world, body and vehicle. Built again after a step went
  // non-finite: a car that has rolled over can put NaNs inside Rapier's
  // vehicle (its rays start under the ground), and they would stay there.
  build() {
    const { R, desc } = this;
    if (this.world) this.world.free();
    this.world = createWorld(R, this.dt);
    // Body: no collider (it never touches anything), the measured mass and
    // inertia about the centre of mass, given as principal moments and axes.
    const { values, vectors } = this.principal;
    this.body = this.world.createRigidBody(R.RigidBodyDesc.dynamic()
      .setTranslation(0, 0, 10)
      .setCanSleep(false)
      .setAdditionalMassProperties(desc.mass, { x: 0, y: 0, z: 0 },
        { x: values[0], y: values[1], z: values[2] }, quatFromColumns(vectors)));
    const v = this.world.createVehicleController(this.body);
    v.indexUpAxis = 2;
    v.setIndexForwardAxis = 0; // (a setter, despite its name)
    this.vehicle = v;
    desc.wheels.forEach((dw, i) => {
      const w = this.wheels[i];
      const [x, y, z] = dw.position;
      v.addWheel({ x, y, z: z + w.lStatic }, { x: 0, y: 0, z: -1 },
        { x: Math.sin(w.toe), y: -Math.cos(w.toe), z: 0 }, w.rest, w.radius);
      v.setWheelMaxSuspensionTravel(i, w.rest - w.lMin);
      v.setWheelSuspensionStiffness(i, w.stiffness);
      v.setWheelSuspensionCompression(i, w.compression);
      v.setWheelSuspensionRelaxation(i, w.relaxation);
      v.setWheelMaxSuspensionForce(i, 1e3 * desc.weight);
      v.setWheelFrictionSlip(i, w.mu);
      v.setWheelSideFrictionStiffness(i, w.side);
    });
    this.broken = false;
  }

  /** Put the car in a recorded state. s: position, quaternion, world velocities, wheel speeds, gear, rpm. */
  reset(s) {
    if (this.broken) this.build();
    const b = this.body;
    const set = (o, a) => { o.x = a[0]; o.y = a[1]; o.z = a[2]; return o; };
    b.setTranslation(set(this.vec, s.pos), true);
    this.quat.x = s.quat[0]; this.quat.y = s.quat[1]; this.quat.z = s.quat[2]; this.quat.w = s.quat[3];
    b.setRotation(this.quat, true);
    b.setLinvel(set(this.vec, s.vel), true);
    b.setAngvel(set(this.vec, s.angVel), true);
    b.resetForces(true);
    b.resetTorques(true);
    const v = this.vehicle;
    this.wheels.forEach((w, i) => {
      w.omega = Number.isFinite(s.wheelOmega[i]) ? s.wheelOmega[i] : 0;
      w.angle = 0;
      w.rotation = v.wheelRotation(i);
      w.load = this.desc.wheels[i].staticLoad;
      w.length = w.lStatic;
      v.setWheelSuspensionRestLength(i, w.rest);
    });
    this.drivetrain.reset(s.gear, s.engineRPM);
  }

  step(steering, throttle, braking) {
    if (this.broken) return;
    const { dt, vehicle: v, wheels, body } = this;

    // Anti-roll bars: each pushes its loaded wheel down and lifts the other,
    // by moving the springs' rest lengths (from the last step's travel), so
    // the extra load reaches the tyres as well as the body.
    for (const w of wheels) w.restNow = w.rest;
    for (const bar of this.bars) {
      const L = wheels[bar.l];
      const Rw = wheels[bar.r];
      const f = bar.k * ((L.lStatic - L.length) - (Rw.lStatic - Rw.length));
      L.restNow += f / L.k;
      Rw.restNow -= f / Rw.k;
    }

    // Drivetrain: torque at the driven wheels from their mean speed.
    let omega = 0;
    for (const i of this.driven) omega += wheels[i].omega;
    omega = this.driven.length ? omega / this.driven.length : 0;
    const torque = this.drivetrain.step(throttle, omega, dt);

    for (let i = 0; i < wheels.length; i++) {
      const w = wheels[i];
      w.angle = w.steer * steering;
      v.setWheelSteering(i, w.angle);
      v.setWheelSuspensionRestLength(i, w.restNow);
      // Net longitudinal force asked of the wheel: drive minus brakes,
      // capped at what the tyre can take at its last load.
      const engine = (torque * w.driveShare) / w.radius;
      const net = engine - braking * w.brake;
      const cap = w.lonMu * Math.max(w.load, 0);
      if (net > 0) {
        v.setWheelEngineForce(i, Math.min(net, cap));
        v.setWheelBrake(i, 0);
      } else {
        // Rapier brakes only wheels with no engine force, with an impulse
        // that slows the wheel to a stop and never reverses it.
        v.setWheelEngineForce(i, 0);
        v.setWheelBrake(i, Math.min(-net, cap) * dt);
      }
    }

    // Rolling resistance and drag on the body.
    body.resetForces(false);
    const vel = body.linvel();
    const sp = Math.hypot(vel.x, vel.y);
    if (sp > 1e-3) {
      const { c0, c2 } = this.resistance;
      const f = (Math.min(1, sp / 0.5) * c0 + c2 * sp * sp) / sp;
      this.vec.x = -f * vel.x; this.vec.y = -f * vel.y; this.vec.z = 0;
      body.addForce(this.vec, false);
    }

    // Suspension and tyre impulses go straight onto the body here.
    v.updateVehicle(dt);
    this.liftTyreForces();
    this.world.step();

    for (let i = 0; i < wheels.length; i++) {
      const w = wheels[i];
      const rot = v.wheelRotation(i);
      w.omega = (rot - w.rotation) / dt;
      w.rotation = rot;
      w.load = v.wheelIsInContact(i) ? v.wheelSuspensionForce(i) : 0;
      w.length = v.wheelSuspensionLength(i);
      if (!Number.isFinite(w.omega) || !Number.isFinite(w.load)) this.broken = true;
    }
    const t = body.translation();
    if (!Number.isFinite(t.x + t.y + t.z)) this.broken = true;
  }

  // Rapier applies each wheel's forward impulse at the contact point and its
  // side impulse a tenth of the contact's depth below the centre of mass
  // (Bullet's fixed "roll influence" of 0.1, which Rapier does not expose).
  // Moving both to force_point x depth above the contact, as Jolt's
  // suspension force point does, is the same as adding the couples
  // (shift x impulse).
  liftTyreForces() {
    const { vehicle: v, wheels, body, tb, tw, q } = this;
    let any = false;
    tb[0] = 0; tb[1] = 0; tb[2] = 0;
    for (let i = 0; i < wheels.length; i++) {
      const w = wheels[i];
      if (!v.wheelIsInContact(i)) continue;
      const a = w.angle + w.toe;
      const fwd = v.wheelForwardImpulse(i);
      const side = v.wheelSideImpulse(i);
      // Impulse in the body frame: forward along (cos a, sin a), side along the axle (sin a, -cos a).
      const c = Math.cos(a);
      const s = Math.sin(a);
      const hf = w.forcePoint * w.contactDepth; // forward impulse: from the contact
      const hs = (w.forcePoint - SIDE_HEIGHT) * w.contactDepth; // side impulse: from Rapier's point
      // (0, 0, h) x (jx, jy, 0) = (-h jy, h jx, 0)
      tb[0] -= hf * fwd * s - hs * side * c;
      tb[1] += hf * fwd * c + hs * side * s;
      any = true;
    }
    if (!any) return;
    const r = body.rotation();
    q[0] = r.x; q[1] = r.y; q[2] = r.z; q[3] = r.w;
    rotate(q, tb, tw);
    this.vec.x = tw[0]; this.vec.y = tw[1]; this.vec.z = tw[2];
    body.applyTorqueImpulse(this.vec, false);
  }

  /** Current state in world terms (shared/kinematics.mjs turns it into channels). */
  sample(out) {
    if (this.broken) return brokenSample(out);
    const b = this.body;
    const p = b.translation();
    out.pos[0] = p.x; out.pos[1] = p.y; out.pos[2] = p.z;
    const q = b.rotation();
    out.quat[0] = q.x; out.quat[1] = q.y; out.quat[2] = q.z; out.quat[3] = q.w;
    const v = b.linvel();
    out.vel[0] = v.x; out.vel[1] = v.y; out.vel[2] = v.z;
    const w = b.angvel();
    out.angVel[0] = w.x; out.angVel[1] = w.y; out.angVel[2] = w.z;
    for (let i = 0; i < this.wheels.length; i++) {
      const wh = this.wheels[i];
      out.wheelOmega[i] = wh.omega;
      out.wheelSteer[i] = wh.angle + wh.toe;
      out.wheelFz[i] = wh.load;
      out.wheelTravel[i] = wh.lStatic - wh.length;
    }
    out.engineRPM = this.drivetrain.rpm;
    out.gear = this.drivetrain.gear;
    return out;
  }

  dispose() {
    this.world.free();
    this.world = null;
  }
}

// What a car that went non-finite reports: the bench scores the window as failed.
function brokenSample(out) {
  for (const k of ['pos', 'vel', 'angVel', 'wheelOmega', 'wheelSteer', 'wheelFz', 'wheelTravel']) out[k].fill(NaN);
  out.quat.fill(NaN);
  out.engineRPM = NaN;
  return out;
}

function brakeTorque(desc, w) {
  const t = desc.brakeTorque[w.name];
  if (Number.isFinite(t) && t > 0) return t;
  // No braking data: enough to lock the wheel at 1 g.
  return w.staticLoad * w.rollingRadius;
}

/** Quaternion {x, y, z, w} of the rotation whose matrix columns are the given axes (made right-handed). */
export function quatFromColumns(V) {
  const m = V.map((r) => r.slice());
  const det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
    - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
    + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  if (det < 0) for (let k = 0; k < 3; k++) m[k][2] = -m[k][2];
  const t = m[0][0] + m[1][1] + m[2][2];
  let x, y, z, w;
  if (t > 0) {
    const s = 2 * Math.sqrt(t + 1);
    w = s / 4; x = (m[2][1] - m[1][2]) / s; y = (m[0][2] - m[2][0]) / s; z = (m[1][0] - m[0][1]) / s;
  } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
    const s = 2 * Math.sqrt(1 + m[0][0] - m[1][1] - m[2][2]);
    w = (m[2][1] - m[1][2]) / s; x = s / 4; y = (m[0][1] + m[1][0]) / s; z = (m[0][2] + m[2][0]) / s;
  } else if (m[1][1] > m[2][2]) {
    const s = 2 * Math.sqrt(1 + m[1][1] - m[0][0] - m[2][2]);
    w = (m[0][2] - m[2][0]) / s; x = (m[0][1] + m[1][0]) / s; y = s / 4; z = (m[1][2] + m[2][1]) / s;
  } else {
    const s = 2 * Math.sqrt(1 + m[2][2] - m[0][0] - m[1][1]);
    w = (m[1][0] - m[0][1]) / s; x = (m[0][2] + m[2][0]) / s; y = (m[1][2] + m[2][1]) / s; z = s / 4;
  }
  return { x, y, z, w };
}
