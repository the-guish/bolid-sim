// Builds a Jolt wheeled vehicle from a bench vehicle description and a set
// of Jolt parameter values (params.mjs), and drives it one step at a time.
//
// Frames: the Jolt body frame is the reference vehicle frame of the dataset
// (x forward, y left, z up), with its origin at the centre of mass, so the
// measured wheel positions and inertia are used as they are.
import { LAYER_MOVING, getWorld } from './world.mjs';
import { frictionCurve, normalisedTorqueCurve } from './params.mjs';

const G = 9.81;

export async function createJoltCar(desc, p, { dt }) {
  const world = await getWorld();
  return new JoltCar(world, desc, p, dt);
}

class JoltCar {
  constructor(world, desc, p, dt) {
    const { Jolt, physics, bodies } = world;
    this.world = world;
    this.desc = desc;
    this.p = p;
    this.dt = dt;
    const owned = []; // Jolt objects to destroy with the car
    const own = (o) => (owned.push(o), o);
    const v3 = (x, y, z) => own(new Jolt.Vec3(x, y, z));

    // Body: a box for the shape (it never touches anything), with the
    // measured mass and inertia about the centre of mass.
    const halfLen = 0.5 * desc.wheelbase;
    const halfWid = 0.5 * Math.max(...desc.track);
    const halfHt = 0.25 * desc.comHeight;
    const boxSettings = own(new Jolt.BoxShapeSettings(v3(halfLen, halfWid, halfHt), 0.01 * halfHt));
    const shape = boxSettings.Create().Get();
    const bcs = own(new Jolt.BodyCreationSettings(shape, own(new Jolt.RVec3(0, 0, 10)),
      own(new Jolt.Quat(0, 0, 0, 1)), Jolt.EMotionType_Dynamic, LAYER_MOVING));
    bcs.mOverrideMassProperties = Jolt.EOverrideMassProperties_MassAndInertiaProvided;
    bcs.mMassPropertiesOverride.mMass = desc.mass;
    const inertia = own(new Jolt.Mat44());
    const I = desc.inertia;
    for (let c = 0; c < 3; c++) inertia.SetColumn4(c, own(new Jolt.Vec4(I[0][c], I[1][c], I[2][c], 0)));
    inertia.SetColumn4(3, own(new Jolt.Vec4(0, 0, 0, 1)));
    bcs.mMassPropertiesOverride.mInertia = inertia;
    bcs.mLinearDamping = 0;
    bcs.mAngularDamping = 0;
    bcs.mAllowSleeping = false;
    bcs.mMaxAngularVelocity = 100;
    bcs.mFriction = 0;
    this.body = bodies.CreateBody(bcs);
    bodies.AddBody(this.body.GetID(), Jolt.EActivation_Activate);

    // Vehicle constraint.
    const vcs = own(new Jolt.VehicleConstraintSettings());
    vcs.mUp = v3(0, 0, 1);
    vcs.mForward = v3(1, 0, 0);
    vcs.mMaxPitchRollAngle = Math.PI;
    vcs.mWheels.clear();
    this.wheelSetup = [];
    for (const w of desc.wheels) {
      const axle = w.axle === 0 ? 'f' : 'r';
      const ws = new Jolt.WheelSettingsWV(); // owned by the constraint settings
      const cornerMass = w.staticLoad / G;
      const k = cornerMass * (2 * Math.PI * p[`spring_hz_${axle}`]) ** 2;
      const c = 2 * p[`damping_ratio_${axle}`] * Math.sqrt(k * cornerMass);
      // Suspension geometry: the wheel sits at its measured position when the
      // spring carries the measured static load, whatever the stiffness.
      const r = w.rollingRadius;
      const lMin = 0.05 * r;
      const l0 = lMin + p.bump_travel * r;
      const deflection = w.staticLoad / k;
      const droop = Math.min(p.droop_travel * r, 0.99 * deflection);
      const [x, y, z] = w.position;
      ws.mPosition = v3(x, y, z + l0);
      ws.mSuspensionDirection = v3(0, 0, -1);
      ws.mSteeringAxis = v3(0, 0, 1);
      ws.mWheelUp = v3(0, 0, 1);
      const toe = w.staticSteer;
      ws.mWheelForward = v3(Math.cos(toe), Math.sin(toe), 0);
      const h = p[`force_point_${axle}`];
      if (h > 0) {
        ws.mEnableSuspensionForcePoint = true;
        ws.mSuspensionForcePoint = v3(x, y, (z - r) * (1 - h));
      }
      ws.mSuspensionMinLength = lMin;
      ws.mSuspensionMaxLength = l0 + droop;
      ws.mSuspensionPreloadLength = deflection - droop;
      ws.mSuspensionSpring.mMode = Jolt.ESpringMode_StiffnessAndDamping;
      ws.mSuspensionSpring.mStiffness = k;
      ws.mSuspensionSpring.mDamping = c;
      ws.mRadius = r;
      ws.mWidth = w.width;
      ws.mInertia = w.inertia * p.wheel_inertia_scale;
      ws.mAngularDamping = p.wheel_angular_damping;
      ws.mMaxSteerAngle = w.steerGain * (w.axle === 0 ? p.steer_scale_f : p.steer_scale_r);
      ws.mMaxBrakeTorque = brakeTorque(desc, w) * p[`brake_scale_${axle}`];
      ws.mMaxHandBrakeTorque = 0;
      setCurve(ws.mLongitudinalFriction, frictionCurve(p, 'lon', axle));
      setCurve(ws.mLateralFriction, frictionCurve(p, 'lat', axle));
      vcs.mWheels.push_back(ws);
      this.wheelSetup.push({ k, l0, z });
    }

    // Anti-roll bars, one per axle, as a fraction of a corner spring rate.
    vcs.mAntiRollBars.clear();
    for (const axle of [0, 1]) {
      const li = desc.wheels.findIndex((w) => w.axle === axle && w.left);
      const ri = desc.wheels.findIndex((w) => w.axle === axle && !w.left);
      const bar = own(new Jolt.VehicleAntiRollBar());
      bar.mLeftWheel = li;
      bar.mRightWheel = ri;
      bar.mStiffness = p[`antiroll_${axle === 0 ? 'f' : 'r'}`] * 0.5 * (this.wheelSetup[li].k + this.wheelSetup[ri].k);
      vcs.mAntiRollBars.push_back(bar);
    }

    // Drivetrain.
    const cs = new Jolt.WheeledVehicleControllerSettings(); // owned by the constraint settings
    const curve = normalisedTorqueCurve(desc);
    cs.mEngine.mMaxTorque = curve.maxTorque * p.engine_torque_scale;
    cs.mEngine.mMinRPM = desc.engine.minRPM;
    cs.mEngine.mMaxRPM = desc.engine.maxRPM;
    setCurve(cs.mEngine.mNormalizedTorque, curve.points);
    cs.mEngine.mInertia = p.engine_inertia;
    cs.mEngine.mAngularDamping = p.engine_damping;
    const tr = cs.mTransmission;
    tr.mMode = Jolt.ETransmissionMode_Auto;
    const ratios = desc.gears.map((g) => g.ratio);
    const final = ratios[ratios.length - 1];
    tr.mGearRatios.clear();
    for (const r of ratios) tr.mGearRatios.push_back(r / final);
    tr.mReverseGearRatios.clear();
    tr.mReverseGearRatios.push_back(-ratios[0] / final);
    tr.mShiftUpRPM = desc.shiftUpRPM * p.shift_up_scale;
    tr.mShiftDownRPM = desc.shiftDownRPM * p.shift_down_scale;
    tr.mSwitchTime = p.shift_time;
    tr.mClutchReleaseTime = p.clutch_release_time;
    tr.mSwitchLatency = 0.5;
    tr.mClutchStrength = p.clutch_strength;
    cs.mDifferentials.clear();
    const driven = desc.drive.wheels;
    const axles = [0, 1].filter((a) => desc.wheels.some((w) => w.axle === a && driven.includes(w.name)));
    for (const a of axles) {
      const d = own(new Jolt.VehicleDifferentialSettings());
      d.mLeftWheel = desc.wheels.findIndex((w) => w.axle === a && w.left);
      d.mRightWheel = desc.wheels.findIndex((w) => w.axle === a && !w.left);
      d.mDifferentialRatio = final;
      d.mLeftRightSplit = 0.5;
      d.mLimitedSlipRatio = p.diff_limited_slip;
      d.mEngineTorqueRatio = axles.length === 1 ? 1 : (a === 0 ? desc.drive.frontShare : 1 - desc.drive.frontShare);
      cs.mDifferentials.push_back(d);
    }
    cs.mDifferentialLimitedSlipRatio = p.diff_limited_slip;
    vcs.mController = cs;

    this.constraint = new Jolt.VehicleConstraint(this.body, vcs);
    this.constraint.AddRef(); // the physics system releases it on removal; we release it last
    this.tester = new Jolt.VehicleCollisionTesterRay(LAYER_MOVING, v3(0, 0, 1), Math.PI / 2);
    this.constraint.SetVehicleCollisionTester(this.tester);
    physics.AddConstraint(this.constraint);
    this.listener = new Jolt.VehicleConstraintStepListener(this.constraint);
    physics.AddStepListener(this.listener);
    this.controller = Jolt.castObject(this.constraint.GetController(), Jolt.WheeledVehicleController);
    this.wheels = desc.wheels.map((_, i) => Jolt.castObject(this.constraint.GetWheel(i), Jolt.WheelWV));
    for (const o of owned) if (o !== shape) Jolt.destroy(o);

    // Scratch objects reused every step.
    this.tmpV = new Jolt.Vec3(0, 0, 0);
    this.tmpV2 = new Jolt.Vec3(0, 0, 0);
    this.tmpR = new Jolt.RVec3(0, 0, 0);
    this.tmpQ = new Jolt.Quat(0, 0, 0, 1);
    this.resistance = { c0: p.rolling_resistance * desc.weight, c2: p.drag };
  }

  /** Put the car in a recorded state. s: position, quaternion, world velocities, wheel speeds, gear, rpm. */
  reset(s) {
    const { Jolt, bodies } = this.world;
    const id = this.body.GetID();
    this.tmpR.Set(s.pos[0], s.pos[1], s.pos[2]);
    this.tmpQ.Set(s.quat[0], s.quat[1], s.quat[2], s.quat[3]);
    bodies.SetPositionAndRotation(id, this.tmpR, this.tmpQ, Jolt.EActivation_Activate);
    this.tmpV.Set(s.vel[0], s.vel[1], s.vel[2]);
    this.tmpV2.Set(s.angVel[0], s.angVel[1], s.angVel[2]);
    bodies.SetLinearAndAngularVelocity(id, this.tmpV, this.tmpV2);
    for (let i = 0; i < this.wheels.length; i++) this.wheels[i].SetAngularVelocity(s.wheelOmega[i]);
    const gear = Math.max(1, Math.min(Math.round(s.gear), this.desc.gears.length));
    this.controller.GetTransmission().Set(gear, 1);
    this.controller.GetEngine().SetCurrentRPM(Math.max(s.engineRPM, this.desc.engine.minRPM));
  }

  step(steering, throttle, braking) {
    const dt = this.dt;
    // Positive steering turns left; Jolt's "right" input turns right.
    this.controller.SetDriverInput(throttle, -steering, braking, 0);
    const v = this.body.GetLinearVelocity();
    const vx = v.GetX();
    const vy = v.GetY();
    const sp = Math.hypot(vx, vy);
    if (sp > 1e-3) {
      const { c0, c2 } = this.resistance;
      const f = (Math.min(1, sp / 0.5) * c0 + c2 * sp * sp) / sp;
      this.tmpV.Set(-f * vx, -f * vy, 0);
      this.body.AddForce(this.tmpV);
    }
    this.world.jolt.Step(dt, 1);
  }

  /** Current state in world terms (shared/kinematics.mjs turns it into channels). */
  sample(out) {
    const b = this.body;
    const p = b.GetCenterOfMassPosition();
    out.pos[0] = p.GetX(); out.pos[1] = p.GetY(); out.pos[2] = p.GetZ();
    const q = b.GetRotation();
    out.quat[0] = q.GetX(); out.quat[1] = q.GetY(); out.quat[2] = q.GetZ(); out.quat[3] = q.GetW();
    const v = b.GetLinearVelocity();
    out.vel[0] = v.GetX(); out.vel[1] = v.GetY(); out.vel[2] = v.GetZ();
    const w = b.GetAngularVelocity();
    out.angVel[0] = w.GetX(); out.angVel[1] = w.GetY(); out.angVel[2] = w.GetZ();
    for (let i = 0; i < this.wheels.length; i++) {
      const wh = this.wheels[i];
      out.wheelOmega[i] = wh.GetAngularVelocity();
      out.wheelSteer[i] = wh.GetSteerAngle() + this.desc.wheels[i].staticSteer;
      out.wheelFz[i] = wh.HasContact() ? wh.GetSuspensionLambda() / this.dt : 0;
      out.wheelTravel[i] = this.wheelSetup[i].l0 - wh.GetSuspensionLength();
    }
    out.engineRPM = this.controller.GetEngine().GetCurrentRPM();
    out.gear = this.controller.GetTransmission().GetCurrentGear();
    return out;
  }

  dispose() {
    const { Jolt, physics, bodies } = this.world;
    physics.RemoveStepListener(this.listener);
    physics.RemoveConstraint(this.constraint);
    bodies.RemoveBody(this.body.GetID());
    bodies.DestroyBody(this.body.GetID());
    Jolt.destroy(this.listener);
    this.constraint.Release();
    for (const o of [this.tmpV, this.tmpV2, this.tmpR, this.tmpQ]) Jolt.destroy(o);
  }
}

function brakeTorque(desc, w) {
  const t = desc.brakeTorque[w.name];
  if (Number.isFinite(t) && t > 0) return t;
  // No braking data: enough to lock the wheel at 1 g.
  return w.staticLoad * w.rollingRadius;
}

function setCurve(curve, points) {
  curve.Clear();
  for (const [x, y] of points) curve.AddPoint(x, y);
  curve.Sort();
}
