// A bolid-sim-lite car for the bench: one world (flat ground z = 0) per car.
import {
  BODY, CAR_RESET, CAR_SAMPLE, POSE, WHEEL, WHEEL_SAMPLE, carResetLength, carSampleLength,
} from '../../../../js/bolid.mjs';
import { configEntries } from './params.mjs';
import { loadEngine } from './wasm.mjs';

export async function createLiteCar(desc, p, { dt }) {
  const engine = await loadEngine();
  return new LiteCar(engine, desc, p, dt);
}

class LiteCar {
  constructor(engine, desc, p, dt) {
    this.dt = dt;
    this.n = desc.wheels.length;
    this.world = engine.world();
    this.world.addPlane(0, 0, 1, 0, 0.6, 1);
    const pose = engine.buffer(POSE);
    pose.values.set([0, 0, 1, 0, 0, 0, 1]);
    this.car = this.world.addCar(configEntries(desc, p), pose);
    pose.free();
    this.state = engine.buffer(carResetLength(this.n));
    this.readout = engine.buffer(carSampleLength(this.n));
  }

  reset(s) {
    const st = this.state.values;
    st.set(s.pos, BODY.position);
    st.set(s.quat, BODY.quaternion);
    st.set(s.vel, BODY.velocity);
    st.set(s.angVel, BODY.angularVelocity);
    st[CAR_RESET.gear] = s.gear;
    st[CAR_RESET.rpm] = s.engineRPM;
    for (let i = 0; i < this.n; i++) st[CAR_RESET.wheels + i] = Number.isFinite(s.wheelOmega[i]) ? s.wheelOmega[i] : 0;
    this.world.resetCar(this.car, this.state);
  }

  /** The driver's gear and clutch, in place of the automatic gearbox. */
  gear(gear, open) {
    this.world.setGear(this.car, gear, false);
    this.world.setDeclutched(this.car, open);
  }

  step(steering, throttle, braking) {
    this.world.setInputs(this.car, steering, throttle, braking);
    this.world.step(this.dt);
  }

  sample(out) {
    this.world.sampleCar(this.car, this.readout);
    const o = this.readout.values;
    for (let k = 0; k < 3; k++) {
      out.pos[k] = o[BODY.position + k];
      out.vel[k] = o[BODY.velocity + k];
      out.angVel[k] = o[BODY.angularVelocity + k];
    }
    for (let k = 0; k < 4; k++) out.quat[k] = o[BODY.quaternion + k];
    out.engineRPM = o[CAR_SAMPLE.rpm];
    out.gear = o[CAR_SAMPLE.gear];
    for (let i = 0; i < this.n; i++) {
      const b = CAR_SAMPLE.wheels + WHEEL_SAMPLE * i;
      out.wheelOmega[i] = o[b + WHEEL.spin];
      out.wheelSteer[i] = o[b + WHEEL.steer];
      out.wheelFz[i] = o[b + WHEEL.load];
      out.wheelTravel[i] = o[b + WHEEL.travel];
    }
    return out;
  }

  dispose() {
    this.world.free();
    this.state.free();
    this.readout.free();
  }
}
