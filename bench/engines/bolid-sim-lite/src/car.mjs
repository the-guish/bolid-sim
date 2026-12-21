// A bolid-sim-lite car for the bench: one world (flat ground z = 0) per car.
import { configEntries } from './params.mjs';
import { BODY_STATE, WHEEL_SAMPLE, loadEngine } from './wasm.mjs';

export async function createLiteCar(desc, p, { dt }) {
  const engine = await loadEngine();
  return new LiteCar(engine, desc, p, dt);
}

class LiteCar {
  constructor(engine, desc, p, dt) {
    const x = engine.x;
    this.engine = engine;
    this.x = x;
    this.dt = dt;
    this.n = desc.wheels.length;
    this.world = x.bolid_world_new();
    x.bolid_world_add_plane(this.world, 0, 0, 1, 0, 0.6, 1);
    const cfg = engine.config(configEntries(desc, p));
    this.pose = engine.alloc(7);
    engine.f64(this.pose, 7).set([0, 0, 1, 0, 0, 0, 1]);
    this.car = x.bolid_world_add_car(this.world, cfg, this.pose);
    x.bolid_config_free(cfg);
    this.stateLen = BODY_STATE + 2 + this.n;
    this.sampleLen = BODY_STATE + 2 + WHEEL_SAMPLE * this.n;
    this.statePtr = engine.alloc(this.stateLen);
    this.samplePtr = engine.alloc(this.sampleLen);
  }

  reset(s) {
    const st = this.engine.f64(this.statePtr, this.stateLen);
    st.set(s.pos, 0);
    st.set(s.quat, 3);
    st.set(s.vel, 7);
    st.set(s.angVel, 10);
    st[BODY_STATE] = s.gear;
    st[BODY_STATE + 1] = s.engineRPM;
    for (let i = 0; i < this.n; i++) st[BODY_STATE + 2 + i] = Number.isFinite(s.wheelOmega[i]) ? s.wheelOmega[i] : 0;
    this.x.bolid_car_reset(this.world, this.car, this.statePtr);
  }

  step(steering, throttle, braking) {
    this.x.bolid_car_set_inputs(this.world, this.car, steering, throttle, braking);
    this.x.bolid_world_step(this.world, this.dt);
  }

  sample(out) {
    this.x.bolid_car_sample(this.world, this.car, this.samplePtr);
    const o = this.engine.f64(this.samplePtr, this.sampleLen);
    for (let k = 0; k < 3; k++) {
      out.pos[k] = o[k];
      out.vel[k] = o[7 + k];
      out.angVel[k] = o[10 + k];
    }
    for (let k = 0; k < 4; k++) out.quat[k] = o[3 + k];
    out.engineRPM = o[BODY_STATE];
    out.gear = o[BODY_STATE + 1];
    for (let i = 0; i < this.n; i++) {
      const b = BODY_STATE + 2 + WHEEL_SAMPLE * i;
      out.wheelOmega[i] = o[b];
      out.wheelSteer[i] = o[b + 1];
      out.wheelFz[i] = o[b + 2];
      out.wheelTravel[i] = o[b + 3];
    }
    return out;
  }

  dispose() {
    const { x } = this;
    x.bolid_world_free(this.world);
    x.bolid_dealloc(this.pose, 56);
    x.bolid_dealloc(this.statePtr, 8 * this.stateLen);
    x.bolid_dealloc(this.samplePtr, 8 * this.sampleLen);
  }
}
