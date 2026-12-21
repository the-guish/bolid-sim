// Measures an engine-independent description of a vehicle from its dataset:
// the static parameters refgen measured (params.json / run.json) plus what
// the runs show about the drivetrain, the brakes, the steering and the
// rolling radius. Every engine adapter builds its car from this description
// and tunes what it cannot take as given.

export const WHEELS = ['fl', 'fr', 'rl', 'rr'];
const G = 9.81;

const median = (xs) => {
  if (!xs.length) return NaN;
  const s = Float64Array.from(xs).sort();
  const m = s.length >> 1;
  return s.length % 2 ? s[m] : 0.5 * (s[m - 1] + s[m]);
};

const quantile = (xs, q) => {
  const s = Float64Array.from(xs).sort();
  return s[Math.min(s.length - 1, Math.max(0, Math.round(q * (s.length - 1))))];
};

function* rows(run, phases = ['runup', 'manoeuvre']) {
  const { n, text } = run.state;
  for (let i = 0; i < n; i++) if (phases.includes(text.phase[i])) yield i;
}

/**
 * @param runs loaded runs of one vehicle (dataset.loadRun), all clean.
 */
export function describeVehicle(runs) {
  if (!runs.length) throw new Error('describeVehicle: no runs');
  const meta = runs[0].meta;
  const sp = meta.static_params;
  const minSpeed = Math.max(meta.quality?.min_speed ?? 1, 1);
  const byScenario = (name) => runs.filter((r) => r.meta.scenario === name);

  const wheels = WHEELS.map((name) => {
    const w = sp.wheels[name];
    return {
      name,
      axle: name[0] === 'f' ? 0 : 1,
      left: name[1] === 'l',
      position: w.centre_from_com.slice(), // wheel centre from the COM, vehicle frame
      radius: w.tire_radius,
      width: w.tire_width,
      mass: (w.wheel_mass ?? 0) + (w.tire_mass ?? 0),
      staticLoad: w.static_fz,
      staticSpindleZ: w.static_spindle_z,
      staticSteer: w.static_steer,
    };
  });

  // Rolling radius: wheel-centre speed over spin speed while the tyre carries
  // almost no longitudinal force.
  for (const w of wheels) {
    const ratios = [];
    for (const run of runs) {
      const c = run.state.col;
      for (const i of rows(run)) {
        if (c.speed[i] < Math.max(3, minSpeed) || Math.abs(c[`${w.name}_omega`][i]) < 1e-3) continue;
        if (Math.abs(c[`${w.name}_fx`][i]) > 0.02 * c[`${w.name}_fz`][i]) continue;
        ratios.push(c[`${w.name}_vx`][i] / c[`${w.name}_omega`][i]);
      }
    }
    w.rollingRadius = ratios.length > 20 ? median(ratios) : w.radius;
    w.inertia = 0.7 * w.mass * w.radius * w.radius; // refined by each engine's fit
  }

  // Steering: road-wheel angle change per unit of steering input.
  for (const w of wheels) {
    let sxy = 0;
    let sxx = 0;
    for (const run of runs) {
      const c = run.state.col;
      for (let i = 0; i < run.state.n; i++) {
        const s = c.steering[i];
        if (Math.abs(s) < 0.005) continue;
        sxy += s * (c[`${w.name}_steer`][i] - w.staticSteer);
        sxx += s * s;
      }
    }
    w.steerGain = sxx > 0 ? sxy / sxx : (w.axle === 0 ? sp.max_steer_angle : 0);
    if (Math.abs(w.steerGain) < 1e-3) w.steerGain = 0;
  }

  // Drivetrain, from the full-throttle run from rest.
  const ft = byScenario('full_throttle')[0];
  const drive = { wheels: [], frontShare: 0 };
  const engine = { torqueCurve: [], maxRPM: NaN, minRPM: NaN };
  const gears = [];
  let shiftUpRPM = NaN;
  if (ft) {
    const c = ft.state.col;
    const sumFx = Object.fromEntries(WHEELS.map((n) => [n, 0]));
    const sumFz = Object.fromEntries(WHEELS.map((n) => [n, 0]));
    const full = [...rows(ft, ['manoeuvre'])].filter((i) => c.throttle[i] > 0.99);
    for (const i of full) for (const n of WHEELS) { sumFx[n] += c[`${n}_fx`][i]; sumFz[n] += c[`${n}_fz`][i]; }
    // Driven axles: those whose tyres push forward at full throttle.
    const axleFx = (a) => WHEELS.filter((n) => n[0] === a).reduce((s, n) => s + sumFx[n], 0);
    const axleFz = (a) => WHEELS.filter((n) => n[0] === a).reduce((s, n) => s + sumFz[n], 0);
    const driven = ['f', 'r'].filter((a) => axleFx(a) > 0.03 * axleFz(a));
    drive.wheels = WHEELS.filter((n) => driven.includes(n[0]));
    const tot = driven.reduce((s, a) => s + axleFx(a), 0);
    drive.frontShare = driven.includes('f') ? axleFx('f') / tot : 0;

    // Overall ratio (gearbox and final drive) per gear.
    const perGear = {};
    for (const i of full) {
      if (c.speed[i] < 1) continue;
      const om = drive.wheels.reduce((a, n) => a + c[`${n}_omega`][i], 0) / drive.wheels.length;
      if (om < 1) continue;
      (perGear[c.gear[i]] ??= []).push((c.engine_rpm[i] * Math.PI) / 30 / om);
    }
    // Gears are numbered 1..N as in the dataset; a gear held too briefly to
    // measure gets the geometric mean of its neighbours. The 10th percentile
    // of the engine-to-wheel ratio, not the median: behind a torque
    // converter the ratio is larger while the converter slips, and its
    // lowest values are the gear's own ratio.
    const top = Math.max(0, ...Object.keys(perGear).map(Number).filter((g) => perGear[g].length >= 3));
    for (let g = 1; g <= top; g++) {
      const xs = perGear[g] ?? [];
      gears.push({ gear: g, ratio: xs.length >= 3 ? quantile(xs, 0.1) : NaN, measured: xs.length >= 3 });
    }
    for (let k = 0; k < gears.length; k++) {
      if (gears[k].measured) continue;
      const lo = gears.slice(0, k).reverse().find((x) => x.measured);
      const hi = gears.slice(k + 1).find((x) => x.measured);
      gears[k].ratio = lo && hi ? Math.sqrt(lo.ratio * hi.ratio) : (lo ?? hi).ratio;
    }
    // Upshift engine speed: engine speed just before each upshift.
    const ups = [];
    for (const i of full) if (i > 0 && c.gear[i] > c.gear[i - 1] && c.gear[i - 1] >= 1) ups.push(c.engine_rpm[i - 1]);
    shiftUpRPM = ups.length ? median(ups) : NaN;

    // Full-throttle engine torque against engine speed, in 24 bins.
    let maxRPM = 0;
    for (const i of full) maxRPM = Math.max(maxRPM, c.engine_rpm[i]);
    const bins = Array.from({ length: 24 }, () => []);
    for (const i of full) {
      const k = Math.min(23, Math.floor((c.engine_rpm[i] / maxRPM) * 24));
      bins[k].push(c.engine_torque[i]);
    }
    engine.torqueCurve = bins
      .map((b, k) => (b.length > 5 ? [((k + 0.5) / 24) * maxRPM, median(b)] : null))
      .filter(Boolean);
    engine.maxRPM = maxRPM;
    let minRPM = Infinity;
    for (const i of full) if (c.speed[i] > 0.5) minRPM = Math.min(minRPM, c.engine_rpm[i]);
    engine.minRPM = Number.isFinite(minRPM) ? minRPM : 0.1 * maxRPM;
  }

  // Downshift engine speed, from any run.
  const downs = [];
  for (const run of runs) {
    const c = run.state.col;
    for (const i of rows(run)) if (i > 0 && c.gear[i] < c.gear[i - 1] && c.gear[i] >= 1) downs.push(c.engine_rpm[i - 1]);
  }
  const shiftDownRPM = downs.length ? median(downs) : 0.4 * shiftUpRPM;

  // Brake torque per wheel at full braking input, from the straight-braking
  // runs while the wheel still rolls.
  const brakeTorque = {};
  for (const w of wheels) {
    const est = [];
    for (const run of byScenario('straight_braking')) {
      const c = run.state.col;
      for (const i of rows(run, ['manoeuvre'])) {
        const b = c.braking[i];
        if (b < 0.05 || c.throttle[i] > 0 || c.speed[i] < Math.max(3, minSpeed)) continue;
        if (c[`${w.name}_slip_ratio`][i] < -0.1) continue;
        est.push((-c[`${w.name}_fx`][i] * w.rollingRadius) / b);
      }
    }
    brakeTorque[w.name] = est.length > 20 ? median(est) : NaN;
  }

  // Resistance while coasting (throttle and brakes off): F = a0 + c2 v^2,
  // by least squares over the coast-down runs. Includes engine braking.
  let resistance = { constant: NaN, quadratic: NaN };
  {
    let s0 = 0, s1 = 0, s2 = 0, sy = 0, sxy = 0;
    for (const run of byScenario('coast_down')) {
      const c = run.state.col;
      for (const i of rows(run, ['manoeuvre'])) {
        if (c.throttle[i] > 0 || c.braking[i] > 0 || c.speed[i] < Math.max(3, minSpeed)) continue;
        const x = c.speed[i] ** 2;
        const y = -sp.mass * c.ax[i];
        s0 += 1; s1 += x; s2 += x * x; sy += y; sxy += x * y;
      }
    }
    if (s0 > 50) {
      const det = s0 * s2 - s1 * s1;
      resistance = { constant: (s2 * sy - s1 * sxy) / det, quadratic: (s0 * sxy - s1 * sy) / det };
    }
  }

  // Rolling resistance: the share of its load an undriven, unbraked wheel
  // pulls back with (none on four-wheel-drive vehicles: a usual value).
  const rr = [];
  for (const run of runs) {
    const c = run.state.col;
    for (const i of rows(run, ['manoeuvre'])) {
      if (c.braking[i] > 0 || c.speed[i] < Math.max(3, minSpeed) || Math.abs(c.steering[i]) > 0.01) continue;
      for (const w of wheels) {
        if (drive.wheels.includes(w.name) || !drive.wheels.length) continue;
        rr.push(-c[`${w.name}_fx`][i] / c[`${w.name}_fz`][i]);
      }
    }
  }
  resistance.rolling = rr.length > 50 ? median(rr) : NaN;

  let topSpeed = 0;
  if (ft) for (const i of rows(ft, ['manoeuvre'])) topSpeed = Math.max(topSpeed, ft.state.col.speed[i]);

  return {
    id: meta.vehicle,
    mass: sp.mass,
    inertia: sp.inertia_about_com,
    comHeight: sp.com_height,
    wheelbase: sp.wheelbase,
    track: sp.track,
    maxSteerAngle: sp.max_steer_angle,
    staticRoll: sp.static_roll,
    staticPitch: sp.static_pitch,
    minSpeed,
    wheels,
    drive,
    engine,
    gears,
    shiftUpRPM,
    shiftDownRPM,
    brakeTorque,
    resistance,
    topSpeed,
    weight: sp.mass * G,
  };
}
