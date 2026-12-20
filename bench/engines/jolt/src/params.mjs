// The Jolt parameters the bench tunes for each vehicle, with their starting
// values (from the measured vehicle description) and bounds. Everything not
// listed here is taken as measured (mass, inertia, wheel positions, toe,
// radii, gear ratios, the shape of the engine's torque curve).
//
// `stages` says which fitting stages may move a parameter (shared/protocol.json).

const L = 'longitudinal';
const S = 'steady';
const T = 'transient';

export function parameterSpace(desc) {
  const scale = desc.wheels[0].rollingRadius; // rough size of the vehicle
  const small = scale < 0.15; // RC-scale vehicles have stiffer, faster suspensions
  const c0 = Number.isFinite(desc.resistance.constant) ? Math.max(desc.resistance.constant, 0) / desc.weight : 0.015;
  const c2 = Number.isFinite(desc.resistance.quadratic) ? Math.max(desc.resistance.quadratic, 0) : 0;
  // A saloon's drag is about 0.4 N/(m/s)^2; scale by frontal area ~ mass^(2/3).
  const dragMax = Math.max(4 * c2, 2 * 0.4 * (desc.mass / 1500) ** (2 / 3));
  return [
    // Suspension
    p('spring_hz_f', small ? 3 : 1.4, 0.5, small ? 12 : 5, [L, S, T], { log: true }),
    p('spring_hz_r', small ? 3 : 1.5, 0.5, small ? 12 : 5, [L, S, T], { log: true }),
    p('damping_ratio_f', 0.4, 0.05, 1.5, [L, S, T], { log: true }),
    p('damping_ratio_r', 0.4, 0.05, 1.5, [L, S, T], { log: true }),
    // Where the tyre forces act, from the contact point (0) up to the centre
    // of mass height (1): Jolt's stand-in for roll and pitch centres.
    p('force_point_f', 0, 0, 0.95, [L, S, T]),
    p('force_point_r', 0, 0, 0.95, [L, S, T]),
    p('antiroll_f', 0.5, 0, 4, [S, T]),
    p('antiroll_r', 0.3, 0, 4, [S, T]),
    p('bump_travel', 0.4, 0.1, 1, [], {}),
    p('droop_travel', 0.4, 0.1, 1, [], {}),
    // Tyres: friction curves (effective friction coefficient)
    p('lon_mu_f', 1.0, 0.3, 2, [L]),
    p('lon_mu_r', 1.0, 0.3, 2, [L]),
    p('lon_slip_peak', 0.1, 0.02, 0.4, [L], { log: true }),
    p('lon_slide', 0.85, 0.4, 1, [L]),
    p('lat_mu_f', 1.0, 0.3, 2, [S]),
    p('lat_mu_r', 1.0, 0.3, 2, [S]),
    p('lat_peak_deg_f', 6, 1, 25, [S, T], { log: true }),
    p('lat_peak_deg_r', 6, 1, 25, [S, T], { log: true }),
    p('lat_shape_f', 0.7, 0.5, 1, [S, T]),
    p('lat_shape_r', 0.7, 0.5, 1, [S, T]),
    p('lat_slide', 0.85, 0.4, 1, [S]),
    // Wheels and brakes
    p('wheel_inertia_scale', 1, 0.3, 3, [L, T], { log: true }),
    p('wheel_angular_damping', 0.2, 0, 3, [L]),
    p('brake_scale_f', 1, 0.3, 3, [L], { log: true }),
    p('brake_scale_r', 1, 0.3, 3, [L], { log: true }),
    p('steer_scale_f', 1, 0.8, 1.25, [S, T]),
    p('steer_scale_r', 1, 0, 2, [S, T]),
    // Engine and transmission
    p('engine_torque_scale', 1, 0.5, 1.5, [L]),
    p('engine_inertia', small ? 0.001 : 0.3, small ? 1e-5 : 0.02, small ? 0.05 : 3, [L], { log: true }),
    p('engine_damping', 0.2, 0, 2, [L]),
    p('clutch_strength', 10, 0.5, 200, [L], { log: true }),
    p('shift_up_scale', 1, 0.7, 1.3, [L]),
    p('shift_down_scale', 1, 0.5, 1.5, [L]),
    p('shift_time', 0.3, 0, 1, [L]),
    p('clutch_release_time', 0.3, 0.01, 1, [L], { log: true }),
    p('diff_limited_slip', 1.4, 1.05, 50, [L, S], { log: true }),
    // Resistance applied to the body (Jolt has neither rolling resistance nor drag)
    p('rolling_resistance', Math.max(c0, 0.002), 0, 0.08, [L]),
    p('drag', c2, 0, dragMax, [L]),
  ];
}

function p(name, init, min, max, stages, { log = false } = {}) {
  const value = Math.min(Math.max(init, min), max);
  return { name, init: value, min, max, log: log && min > 0, stages };
}

/** Friction curve points for one axle: x is slip ratio (lon) or slip angle in degrees (lat). */
export function frictionCurve(p, kind, axle) {
  let pts;
  if (kind === 'lon') {
    const mu = p[`lon_mu_${axle}`];
    const k = p.lon_slip_peak;
    pts = [[0, 0], [0.5 * k, 0.85 * mu], [k, mu], [Math.max(3 * k, 1), mu * p.lon_slide]];
  } else {
    const mu = p[`lat_mu_${axle}`];
    const a = p[`lat_peak_deg_${axle}`];
    pts = [[0, 0], [0.5 * a, p[`lat_shape_${axle}`] * mu], [a, mu], [Math.max(3 * a, 30), mu * p.lat_slide]];
  }
  // Jolt combines the tyre value with the ground's friction (1) as sqrt(tyre * ground).
  return pts.map(([x, y]) => [x, y * y]);
}

/** The engine's full-throttle torque curve, as Jolt wants it (x: rpm / max rpm, y: torque / max torque). */
export function normalisedTorqueCurve(desc) {
  const pts = desc.engine.torqueCurve;
  if (!pts.length) return { maxTorque: 0, points: [[0, 1], [1, 1]] };
  const maxTorque = Math.max(...pts.map(([, t]) => t));
  const xs = pts.map(([rpm, t]) => [rpm / desc.engine.maxRPM, Math.max(t, 0) / maxTorque]);
  return { maxTorque, points: [[0, xs[0][1]], ...xs, [1, xs[xs.length - 1][1]]] };
}
