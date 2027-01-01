// The bolid-sim-lite parameters the bench tunes for each vehicle, with their
// starting values and bounds, and how they become an engine config.
// Everything not listed is taken as measured (mass, inertia, wheel
// positions, toe, radii, loads, steering gains, gear ratios, the engine's
// torque curve and speeds, which wheels are driven and the torque split).

const L = 'longitudinal';
const S = 'steady';
const T = 'transient';
const G = 9.81;

export function parameterSpace(desc) {
  const scale = desc.wheels[0].rollingRadius;
  const small = scale < 0.15;
  const c2 = Number.isFinite(desc.resistance.quadratic) ? Math.max(desc.resistance.quadratic, 0) : 0;
  const c0 = Number.isFinite(desc.resistance.rolling) ? Math.max(desc.resistance.rolling, 0) : 0.015;
  const dragMax = Math.max(4 * c2, 2 * 0.4 * (desc.mass / 1500) ** (2 / 3));
  const AUTO = desc.manual ? [] : [L]; // the gearbox's own shifts, unless the driver shifts
  return [
    // Suspension
    p('spring_hz_f', small ? 3 : 1.4, 0.5, small ? 12 : 5, [L, S, T], { log: true }),
    p('spring_hz_r', small ? 3 : 1.5, 0.5, small ? 12 : 5, [L, S, T], { log: true }),
    p('damping_ratio_f', 0.4, 0.05, 2, [L, S, T], { log: true }),
    p('damping_ratio_r', 0.4, 0.05, 2, [L, S, T], { log: true }),
    p('rebound_scale', 1.3, 0.3, 3, [L, S, T], { log: true }),
    p('antiroll_f', 0.5, 0, 4, [S, T]),
    p('antiroll_r', 0.3, 0, 4, [S, T]),
    // Roll centre height as a share of the centre of mass height; anti-pitch as tan of the link angle.
    p('roll_centre_f', 0.15, 0, 0.9, [S, T]),
    p('roll_centre_r', 0.2, 0, 0.9, [S, T]),
    p('anti_pitch_f', 0.1, 0, 1, [L]),
    p('anti_pitch_r', 0.1, 0, 1, [L]),
    p('bump_travel', 0.35, 0.1, 1, []),
    p('droop_travel', 0.4, 0.1, 1, []),
    // Tyres (TMeasy-style curves, relative to the static load)
    p('lat_mu_f', 0.95, 0.3, 2, [S]),
    p('lat_mu_r', 0.95, 0.3, 2, [S]),
    p('lat_stiffness_f', 12, 2, 60, [S, T], { log: true }),
    p('lat_stiffness_r', 12, 2, 60, [S, T], { log: true }),
    p('lat_peak', 0.15, 0.03, 0.6, [S], { log: true }),
    p('lat_slide', 0.85, 0.4, 1, [S]),
    p('lon_mu', 1.0, 0.3, 2, [L]),
    p('lon_stiffness', 15, 2, 80, [L], { log: true }),
    p('lon_peak', 0.12, 0.02, 0.6, [L], { log: true }),
    p('lon_slide', 0.85, 0.4, 1, [L]),
    p('load_sensitivity', 0.1, 0, 0.45, [S]),
    p('stiffness_load_sensitivity', 0.2, 0, 0.6, [S, T]),
    p('rolling_resistance', Math.min(Math.max(c0, 0.005), 0.05), 0.001, 0.06, [L], { log: true }),
    // Wheels, brakes, steering
    p('wheel_inertia_scale', 1, 0.3, 3, [L, T], { log: true }),
    p('brake_scale_f', 1, 0.25, 4, [L], { log: true }),
    p('brake_scale_r', 1, 0.25, 4, [L], { log: true }),
    p('steer_scale_f', 1, 0.8, 1.25, [S, T]),
    p('steer_scale_r', 1, 0, 2, [S, T]),
    // Engine, converter and gearbox
    p('engine_torque_scale', 1, 0.5, 1.5, [L]),
    p('engine_inertia', small ? 0.001 : 0.3, small ? 1e-5 : 0.02, small ? 0.05 : 3, [L], { log: true }),
    p('engine_friction', 0.05, 0, 0.4, [L]),
    p('engine_friction_rpm', 0.1, 0, 0.6, [L]),
    p('stall_rpm', 0.35, 0.12, 0.8, [L]),
    p('stall_torque_ratio', 1.8, 1, 3, [L]),
    p('lockup_ratio', 0.85, 0.5, 1.2, [L]),
    p('shift_up_scale', 1, 0.7, 1.3, AUTO),
    p('shift_down_scale', 1, 0.5, 1.5, AUTO),
    p('shift_time', desc.manual ? 0 : 0.2, 0, 1, AUTO),
    p('axle_coupling', 2, 0.1, 3000, [L, S], { log: true }),
    p('centre_coupling', 20, 0.1, 30000, [L, S], { log: true }),
    p('drag', c2, 0, dragMax, [L]),
  ];
}

function p(name, init, min, max, stages, { log = false } = {}) {
  const value = Math.min(Math.max(init, min), max);
  return { name, init: value, min, max, log: log && min > 0, stages };
}

function brakeTorque(desc, w) {
  const t = desc.brakeTorque[w.name];
  if (Number.isFinite(t) && t > 0) return t;
  return w.staticLoad * w.rollingRadius; // no braking data: enough to lock at 1 g
}

/** The engine config for a vehicle description and parameter values: [name, index, value] entries. */
export function configEntries(desc, p) {
  const out = [];
  const set = (name, index, value) => out.push([name, index, value]);
  const n = desc.wheels.length;
  set('wheels', 0, n);
  set('mass', 0, desc.mass);
  for (let i = 0; i < 9; i++) set('inertia', i, desc.inertia[Math.floor(i / 3)][i % 3]);
  set('drag', 0, p.drag);
  set('low_speed', 0, 1);

  const corner = [];
  const driven = desc.drive.wheels;
  const drivenAxles = [0, 1].filter((a) => desc.wheels.some((w) => w.axle === a && driven.includes(w.name)));
  desc.wheels.forEach((w, i) => {
    const ax = w.axle === 0 ? 'f' : 'r';
    const r = w.rollingRadius;
    const m = w.staticLoad / G;
    const k = m * (2 * Math.PI * p[`spring_hz_${ax}`]) ** 2;
    const c = 2 * p[`damping_ratio_${ax}`] * Math.sqrt(k * m);
    corner[i] = k;
    const hcg = r - w.position[2]; // centre of mass height above this wheel's contact
    set('wheel.x', i, w.position[0]);
    set('wheel.y', i, w.position[1]);
    set('wheel.z', i, w.position[2]);
    set('wheel.radius', i, r);
    set('wheel.inertia', i, (w.inertia > 0 ? w.inertia : 0.5 * 20 * r * r) * p.wheel_inertia_scale);
    set('wheel.axle', i, w.axle);
    set('wheel.toe', i, w.staticSteer);
    set('wheel.steer_gain', i, w.steerGain * (w.axle === 0 ? p.steer_scale_f : p.steer_scale_r));
    set('wheel.static_load', i, w.staticLoad);
    set('wheel.spring_rate', i, k);
    set('wheel.bump_travel', i, p.bump_travel * r);
    set('wheel.droop_travel', i, p.droop_travel * r);
    set('wheel.damping_bump', i, c);
    set('wheel.damping_rebound', i, c * p.rebound_scale);
    set('wheel.max_brake_torque', i, brakeTorque(desc, w) * p[`brake_scale_${ax}`]);
    set('wheel.roll_centre', i, p[`roll_centre_${ax}`] * hcg);
    set('wheel.anti_pitch', i, p[`anti_pitch_${ax}`]);
    set('tyre.nominal_load', i, w.staticLoad);
    set('tyre.mu_x', i, p.lon_mu);
    set('tyre.mu_y', i, p[`lat_mu_${ax}`]);
    set('tyre.stiffness_x', i, p.lon_stiffness);
    set('tyre.stiffness_y', i, p[`lat_stiffness_${ax}`]);
    set('tyre.slip_peak_x', i, p.lon_peak);
    set('tyre.slip_peak_y', i, p.lat_peak);
    set('tyre.slide_x', i, p.lon_slide);
    set('tyre.slide_y', i, p.lat_slide);
    set('tyre.slide_slip_factor', i, 4);
    set('tyre.load_sensitivity', i, p.load_sensitivity);
    set('tyre.stiffness_load_sensitivity', i, p.stiffness_load_sensitivity);
    set('tyre.rolling_resistance', i, p.rolling_resistance);
    // Drive torque share: by the measured front share between driven axles, evenly per axle.
    let share = 0;
    if (driven.includes(w.name) && drivenAxles.includes(w.axle)) {
      const axleShare = drivenAxles.length === 1 ? 1 : (w.axle === 0 ? desc.drive.frontShare : 1 - desc.drive.frontShare);
      share = axleShare / desc.wheels.filter((o) => o.axle === w.axle && driven.includes(o.name)).length;
    }
    set('drive_share', i, share);
  });
  for (const axle of [0, 1]) {
    const ks = desc.wheels.map((w, i) => (w.axle === axle ? corner[i] : null)).filter((k) => k !== null);
    const mean = ks.length ? ks.reduce((a, b) => a + b, 0) / ks.length : 0;
    set('anti_roll', axle, p[`antiroll_${axle === 0 ? 'f' : 'r'}`] * mean);
  }
  set('axle_coupling', 0, p.axle_coupling);
  set('centre_coupling', 0, drivenAxles.length > 1 ? p.centre_coupling : 0);

  // Collision box: from the wheel centres up past the centre of mass.
  const r = desc.wheels[0].rollingRadius;
  const bottom = Math.max(...desc.wheels.map((w) => w.position[2])) ;
  const top = 0.6 * (r - desc.wheels[0].position[2]);
  set('chassis_half', 0, 0.5 * desc.wheelbase + r);
  set('chassis_half', 1, 0.5 * Math.max(...desc.track));
  set('chassis_half', 2, 0.5 * (top - bottom));
  set('chassis_offset', 2, 0.5 * (top + bottom));

  const e = desc.engine;
  const curve = e.torqueCurve.length ? e.torqueCurve : [[e.minRPM, 0], [e.maxRPM, 0]];
  const peak = Math.max(1, ...curve.map(([, t]) => t));
  set('engine.torque_points', 0, curve.length);
  curve.forEach(([rpm, t], i) => {
    set('engine.torque_rpm', i, rpm);
    set('engine.torque_nm', i, Math.max(t, 0));
  });
  set('engine.torque_scale', 0, p.engine_torque_scale);
  set('engine.idle_rpm', 0, e.minRPM);
  set('engine.max_rpm', 0, e.maxRPM);
  set('engine.inertia', 0, p.engine_inertia);
  set('engine.friction', 0, p.engine_friction * peak);
  set('engine.friction_max_rpm', 0, p.engine_friction_rpm * peak);
  set('trans.gears', 0, desc.gears.length);
  desc.gears.forEach((g, i) => set('trans.ratio', i, g.ratio));
  set('trans.reverse_ratio', 0, desc.gears[0].ratio);
  set('trans.shift_up_rpm', 0, desc.shiftUpRPM * p.shift_up_scale);
  set('trans.shift_down_rpm', 0, desc.shiftDownRPM * p.shift_down_scale);
  set('trans.shift_time', 0, p.shift_time);
  set('trans.shift_latency', 0, 0.5);
  set('trans.stall_rpm', 0, Math.max(e.minRPM * 1.05, p.stall_rpm * e.maxRPM));
  set('trans.stall_torque_ratio', 0, p.stall_torque_ratio);
  set('trans.lockup_ratio', 0, p.lockup_ratio);
  set('trans.lockup_capacity', 0, 2);
  return out;
}
