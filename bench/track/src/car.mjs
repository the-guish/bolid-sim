// The car as the bench describes one (shared/src/describe.mjs), from what was
// measured of it (car.json) and, where nothing was, a first guess that the
// fit then moves.
import { WHEELS } from '../../shared/src/describe.mjs';
import { UNKNOWNS } from '../../shared/src/unknowns.mjs';

const G = 9.81;
export const STEERING_LOCK = 360; // degrees of the steering wheel taken as full steering

export function describeCar(car) {
  const [a, b] = [car.front_axle_to_centre_of_mass, car.centre_of_mass_to_rear_axle];
  const loads = car.wheel_mass_on_scales;
  const total = WHEELS.reduce((sum, w) => sum + loads[w], 0);
  const left = (loads.fl + loads.rl) / total; // the centre of mass is not quite in the middle
  const height = 0.42; // guessed
  const turning = car.mass * a * b; // guessed
  const wheels = WHEELS.map((name) => {
    const front = name[0] === 'f';
    const axle = front ? 'front' : 'rear';
    const radius = car.rolling_circumference[axle] / (2 * Math.PI);
    return {
      name,
      axle: front ? 0 : 1,
      left: name[1] === 'l',
      position: [front ? a : -b, car.track[axle] * (name[1] === 'l' ? 1 - left : -left), radius - height],
      radius,
      rollingRadius: radius,
      width: 0.2,
      mass: 20, // guessed
      inertia: 0.7 * 20 * radius * radius,
      staticLoad: loads[name] * G,
      staticSpindleZ: 0,
      staticSteer: 0,
      steerGain: front ? STEERING_LOCK * car.road_wheel_degrees_per_steering_wheel_degree * (Math.PI / 180) : 0,
    };
  });
  const ratio = (gear) => gear * car.final_drive;
  return {
    id: 'track-car',
    mass: car.mass,
    inertia: [[car.mass * 0.45 ** 2, 0, 0], [0, 0.95 * turning, 0], [0, 0, turning]], // guessed
    comHeight: height,
    wheelbase: a + b,
    track: [car.track.front, car.track.rear],
    maxSteerAngle: wheels[0].steerGain,
    staticRoll: 0,
    staticPitch: 0,
    minSpeed: 5,
    wheels,
    drive: { wheels: ['rl', 'rr'], frontShare: 0 },
    engine: { torqueCurve: TORQUE, minRPM: 1000, maxRPM: 7700 },
    gears: car.gear_ratios.map((g, i) => ({ gear: i + 1, ratio: ratio(g), measured: true })),
    manual: true, // the driver shifts: the gear and the clutch are inputs
    shiftUpRPM: 7200,
    shiftDownRPM: 4000,
    brakeTorque: {}, // full braking: each tyre as much as its load
    throttleKnee: 0.15,
    resistance: { constant: NaN, quadratic: 0.35, rolling: 0.015 },
    topSpeed: 61,
    weight: car.mass * G,
    unknowns: UNKNOWNS,
  };
}

// Full throttle torque: published about 295 N m at 5500 rpm, the rest guessed.
const TORQUE = [[1000, 150], [3000, 250], [5500, 295], [7000, 290], [7700, 260]];
