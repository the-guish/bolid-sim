// The drivetrain Rapier lacks: its ray-cast vehicle takes a driving force and
// a braking impulse per wheel and nothing else. This is a plain, stateful
// engine and automatic gearbox with no allocation per step. The clutch is
// locked to the wheels except at launch, where it slips to hold the engine at
// a launch speed that rises with the throttle.
const RPM = 60 / (2 * Math.PI);

export class Drivetrain {
  /**
   * desc: bench vehicle description; p: parameter values (params.mjs).
   */
  constructor(desc, p) {
    this.ratios = desc.gears.map((g) => g.ratio);
    this.curve = desc.engine.torqueCurve.map(([rpm, t]) => [rpm, Math.max(t, 0)]);
    this.minRPM = desc.engine.minRPM;
    this.maxRPM = desc.engine.maxRPM;
    this.maxTorque = this.curve.length ? Math.max(...this.curve.map(([, t]) => t)) : 0;
    this.torqueScale = p.engine_torque_scale;
    this.launchRPM = Math.max(this.minRPM, p.launch_rpm * this.maxRPM);
    this.braking = p.engine_braking * this.maxTorque;
    this.upRPM = desc.shiftUpRPM * p.shift_up_scale;
    this.downRPM = desc.shiftDownRPM * p.shift_down_scale;
    this.shiftTime = p.shift_time;
    this.latency = 0.5; // least time between two shifts
    this.gear = 1;
    this.rpm = this.minRPM;
    this.shifting = 0; // time left with the clutch open for a shift
    this.sinceShift = Infinity;
  }

  reset(gear, rpm) {
    this.gear = Math.max(1, Math.min(Math.round(gear), this.ratios.length));
    this.rpm = Math.max(rpm, this.minRPM);
    this.shifting = 0;
    this.sinceShift = Infinity;
  }

  /** Full-throttle engine torque at an engine speed (none past the top of the curve). */
  torqueAt(rpm) {
    const c = this.curve;
    if (!c.length || rpm > this.maxRPM) return 0;
    if (rpm <= c[0][0]) return c[0][1];
    for (let i = 1; i < c.length; i++) {
      if (rpm <= c[i][0]) {
        const [x0, y0] = c[i - 1];
        const [x1, y1] = c[i];
        return y0 + ((y1 - y0) * (rpm - x0)) / (x1 - x0);
      }
    }
    return c[c.length - 1][1];
  }

  /**
   * One step. wheelOmega: mean angular speed of the driven wheels (rad/s).
   * Returns the total torque at the driven wheels: positive drives, negative
   * is engine braking (the car turns it into a braking impulse).
   */
  step(throttle, wheelOmega, dt) {
    this.sinceShift += dt;
    if (this.shifting > 0) this.shifting = Math.max(0, this.shifting - dt);
    const wheelRPM = Math.max(wheelOmega, 0) * RPM;
    let locked = wheelRPM * this.ratios[this.gear - 1];
    // Automatic shifts, one gear at a time, never hunting.
    if (this.sinceShift >= this.latency) {
      const n = this.ratios.length;
      if (locked > this.upRPM && this.gear < n) this.shift(this.gear + 1);
      else if (locked < this.downRPM && this.gear > 1
        && wheelRPM * this.ratios[this.gear - 2] < this.upRPM) this.shift(this.gear - 1);
      locked = wheelRPM * this.ratios[this.gear - 1];
    }
    const launch = this.minRPM + throttle * (this.launchRPM - this.minRPM);
    this.rpm = Math.max(locked, launch, this.minRPM);
    if (this.shifting > 0) return 0;
    const ratio = this.ratios[this.gear - 1];
    const drive = throttle * this.torqueAt(this.rpm) * this.torqueScale;
    // Engine braking only while the clutch is locked to the wheels.
    const engaged = Math.min(1, Math.max(0, (locked - this.minRPM) / (0.25 * this.minRPM)));
    const drag = (1 - throttle) * engaged * this.braking * (this.rpm / this.maxRPM);
    return (drive - drag) * ratio;
  }

  shift(gear) {
    this.gear = gear;
    this.shifting = this.shiftTime;
    this.sinceShift = 0;
  }
}
