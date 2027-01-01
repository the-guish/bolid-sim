// What nobody measured of a real car. A simulated reference is described
// whole (describe.mjs); a real car's description comes with guesses, listed in
// desc.unknowns, and the fit moves them for every engine alike, next to the
// engine's own parameters.

const p = (name, init, min, max, stages, log = false) => ({ name, init, min, max, log, stages });

export const UNKNOWNS = [
  p('car_height', 0.42, 0.3, 0.6, ['longitudinal', 'steady']), // of the centre of mass (m)
  p('car_turning_inertia', 1, 0.6, 1.6, ['steady', 'transient']), // in yaw and pitch, times the guess
  p('car_torque_low', 1, 0.5, 1.3, ['longitudinal']), // full throttle torque below its peak, times the guess
  p('car_torque_high', 1, 0.5, 1.3, ['longitudinal']), // and above it
  p('car_throttle_knee', 0.15, 0.03, 1, ['longitudinal'], true), // pedal(), below
];

/** The description with its unknowns at the values of a fit. */
export function withUnknowns(desc, values) {
  if (!desc.unknowns) return desc;
  const inertia = desc.inertia.map((row, i) => row.map((n) => (i > 0 ? n * values.car_turning_inertia : n)));
  const curve = desc.engine.torqueCurve;
  const peak = curve.reduce((a, b) => (b[1] > a[1] ? b : a))[0];
  const share = (rpm) => (rpm < peak ? values.car_torque_low : rpm > peak ? values.car_torque_high : 1);
  return {
    ...desc,
    inertia,
    comHeight: values.car_height,
    wheels: desc.wheels.map((w) => ({ ...w, position: [w.position[0], w.position[1], w.rollingRadius - values.car_height] })),
    engine: { ...desc.engine, torqueCurve: curve.map(([rpm, torque]) => [rpm, torque * share(rpm)]) },
    throttleKnee: values.car_throttle_knee,
  };
}

/**
 * The share of full torque a throttle pedal asks for: most of it comes early
 * in the pedal's travel, the earlier the smaller the knee. Without one
 * (a simulated car), the pedal is the share.
 */
export function pedal(throttle, knee) {
  return knee ? (1 - Math.exp(-throttle / knee)) / (1 - Math.exp(-1 / knee)) : throttle;
}
