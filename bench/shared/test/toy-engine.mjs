// A toy engine for the tests: a body on a straight line with
// vx' = gain * throttle. The bench should find gain = TOY_GAIN.
export default {
  name: 'toy',
  version: '0',
  description: 'straight-line toy',
  init: async () => {},
  parameterSpace: () => [
    { name: 'gain', init: 1, min: 0.2, max: 10, log: true, stages: ['longitudinal'] },
    { name: 'unused', init: 1, min: 0, max: 2, log: false, stages: [] },
  ],
  createCar: async (desc, p, { dt }) => {
    let s = null;
    return {
      reset(state) { s = { vx: Math.hypot(state.vel[0], state.vel[1]), z: state.pos[2], omega: state.wheelOmega.slice() }; },
      step(steering, throttle) { s.vx += p.gain * throttle * dt; },
      sample(out) {
        out.pos[0] = 0; out.pos[1] = 0; out.pos[2] = s.z;
        out.quat[0] = 0; out.quat[1] = 0; out.quat[2] = 0; out.quat[3] = 1;
        out.vel[0] = s.vx; out.vel[1] = 0; out.vel[2] = 0;
        out.angVel[0] = 0; out.angVel[1] = 0; out.angVel[2] = 0;
        for (let i = 0; i < 4; i++) {
          out.wheelOmega[i] = s.vx / desc.wheels[i].rollingRadius;
          out.wheelSteer[i] = 0; out.wheelFz[i] = 2452.5; out.wheelTravel[i] = 0;
        }
        out.engineRPM = 1000 + 100 * s.vx;
        out.gear = 1;
        return out;
      },
      dispose() {},
    };
  },
};
