//! Engine, torque converter with lock-up clutch, automatic gearbox and
//! differentials.
//!
//! The drivetrain turns the throttle and the driven wheels' speeds into a
//! drive torque per wheel. With the lock-up clutch closed the engine turns
//! with the wheels and its inertia is added to theirs; with it open the
//! torque converter couples engine and gearbox through fluid, which lets a
//! car pull away from rest. A clutch car is a converter that locks early.

use crate::math::interp;

const RPM: f64 = 60.0 / (2.0 * core::f64::consts::PI);

#[derive(Clone, Debug, PartialEq)]
pub struct EngineConfig {
    /// Full-throttle torque curve: (rpm, N m), sorted by rpm.
    pub torque_curve: Vec<(f64, f64)>,
    pub torque_scale: f64,
    pub idle_rpm: f64,
    /// No drive torque above this speed (rev limiter).
    pub max_rpm: f64,
    /// Rotating inertia of the engine and flywheel (kg m^2).
    pub inertia: f64,
    /// Friction torque with the throttle closed: constant part, and the part
    /// that grows to `friction_max_rpm` at the maximum speed (N m).
    pub friction: f64,
    pub friction_max_rpm: f64,
}

impl Default for EngineConfig {
    fn default() -> EngineConfig {
        EngineConfig {
            torque_curve: vec![(1000.0, 200.0), (4000.0, 250.0), (6500.0, 200.0)],
            torque_scale: 1.0,
            idle_rpm: 800.0,
            max_rpm: 6500.0,
            inertia: 0.2,
            friction: 10.0,
            friction_max_rpm: 40.0,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct TransmissionConfig {
    /// Overall ratio (engine speed over wheel speed) of each forward gear.
    pub ratios: Vec<f64>,
    /// Reverse overall ratio (positive number; the car drives backwards).
    pub reverse_ratio: f64,
    /// Shift up and down at these gearbox input speeds (rpm).
    pub shift_up_rpm: f64,
    pub shift_down_rpm: f64,
    /// Drive is cut for this long during a shift (s).
    pub shift_time: f64,
    /// Least time between two shifts (s).
    pub shift_latency: f64,
    /// Converter: engine speed at which it absorbs full engine torque with
    /// the gearbox held still (stall speed, rpm).
    pub stall_rpm: f64,
    /// Torque multiplication at stall.
    pub stall_torque_ratio: f64,
    /// Lock-up clutch closes above this turbine/engine speed ratio (> 1: never).
    pub lockup_ratio: f64,
    /// Torque the lock-up clutch can hold, as a multiple of peak engine torque.
    pub lockup_capacity: f64,
}

impl Default for TransmissionConfig {
    fn default() -> TransmissionConfig {
        TransmissionConfig {
            ratios: vec![14.0, 8.5, 5.6, 4.2, 3.4],
            reverse_ratio: 13.0,
            shift_up_rpm: 5000.0,
            shift_down_rpm: 2000.0,
            shift_time: 0.2,
            shift_latency: 0.6,
            stall_rpm: 2200.0,
            stall_torque_ratio: 2.0,
            lockup_ratio: 0.85,
            lockup_capacity: 1.5,
        }
    }
}

/// Differentials: the share of drive torque each wheel gets with all wheels
/// turning together, and viscous couplings that resist speed differences.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DiffConfig {
    /// Per wheel: share of the drive torque (sums to 1 over driven wheels).
    pub share: Vec<f64>,
    /// Per wheel: axle index (wheels on one axle share an axle differential).
    pub axle: Vec<usize>,
    /// Axle differential locking (N m s/rad between the two sides).
    pub axle_coupling: f64,
    /// Centre differential locking (N m s/rad between axles).
    pub centre_coupling: f64,
}

/// What the drivetrain asks of the wheels this step.
#[derive(Clone, Debug, Default)]
pub struct DriveOutput {
    /// Drive torque per wheel (N m).
    pub torque: Vec<f64>,
    /// Extra inertia per wheel, from a locked engine (kg m^2).
    pub inertia: Vec<f64>,
    /// Extra damping per wheel, for the implicit wheel update (N m s/rad).
    pub damping: Vec<f64>,
}

#[derive(Clone, Debug)]
pub struct Drivetrain {
    pub engine: EngineConfig,
    pub trans: TransmissionConfig,
    pub diff: DiffConfig,
    /// Current gear: 1.. forward, -1 reverse, 0 neutral.
    pub gear: i32,
    /// Automatic shifting (otherwise `gear` stays where it is set).
    pub automatic: bool,
    /// The clutch held open by the host (a driver at rest off the throttle):
    /// the engine turns free of the gearbox, whatever the gear.
    pub declutched: bool,
    pub engine_omega: f64,
    pub locked: bool,
    /// Torque converter (else a clutch that slips at the launch speed,
    /// `TransmissionConfig::stall_rpm`, and then locks).
    pub converter: bool,
    /// Viscous couplings in the differentials (else open differentials).
    pub couplings: bool,
    shift_left: f64,
    since_shift: f64,
    peak_torque: f64,
    k_factor: f64,
    out: DriveOutput,
}

impl Drivetrain {
    pub fn new(engine: EngineConfig, trans: TransmissionConfig, diff: DiffConfig) -> Drivetrain {
        let n = diff.share.len();
        let mut d = Drivetrain {
            engine,
            trans,
            diff,
            gear: 1,
            automatic: true,
            declutched: false,
            engine_omega: 0.0,
            locked: false,
            converter: true,
            couplings: true,
            shift_left: 0.0,
            since_shift: 1e9,
            peak_torque: 0.0,
            k_factor: 1.0,
            out: DriveOutput {
                torque: vec![0.0; n],
                inertia: vec![0.0; n],
                damping: vec![0.0; n],
            },
        };
        d.prepare();
        d.engine_omega = d.engine.idle_rpm / RPM;
        d
    }

    /// Recompute derived values after the configs change.
    pub fn prepare(&mut self) {
        let e = &self.engine;
        self.peak_torque = e.torque_curve.iter().map(|p| p.1).fold(0.0, f64::max) * e.torque_scale;
        let stall = self.trans.stall_rpm.max(100.0) / RPM;
        let t_stall = self.full_torque(self.trans.stall_rpm).max(1.0);
        self.k_factor = stall / t_stall.sqrt();
        let n = self.diff.share.len();
        self.out = DriveOutput {
            torque: vec![0.0; n],
            inertia: vec![0.0; n],
            damping: vec![0.0; n],
        };
    }

    pub fn rpm(&self) -> f64 {
        self.engine_omega * RPM
    }

    fn full_torque(&self, rpm: f64) -> f64 {
        if rpm > self.engine.max_rpm {
            return 0.0;
        }
        interp(&self.engine.torque_curve, rpm).max(0.0) * self.engine.torque_scale
    }

    /// Net engine torque at a speed and throttle.
    fn engine_torque(&self, omega: f64, throttle: f64) -> f64 {
        let e = &self.engine;
        let rpm = omega * RPM;
        let friction = e.friction + e.friction_max_rpm * (rpm / e.max_rpm).max(0.0);
        let mut t = throttle * self.full_torque(rpm) - (1.0 - throttle) * friction * omega.signum();
        // Idle governor: holds the idle speed with the throttle closed.
        let idle = e.idle_rpm / RPM;
        if omega < idle {
            t = t.max(((idle - omega) * e.inertia * 50.0).min(self.full_torque(e.idle_rpm)));
        }
        t
    }

    fn ratio(&self) -> f64 {
        match self.gear {
            g if g > 0 => self.trans.ratios[(g as usize - 1).min(self.trans.ratios.len() - 1)],
            g if g < 0 => -self.trans.reverse_ratio,
            _ => 0.0,
        }
    }

    /// Converter pump torque (on the engine) for engine and turbine speeds.
    fn converter_torque(&self, we: f64, wt: f64) -> f64 {
        let hi = we.abs().max(wt.abs());
        if hi < 1e-6 {
            return 0.0;
        }
        let lo = we.abs().min(wt.abs());
        let r = lo / hi;
        (hi / self.k_factor).powi(2) * (1.0 - r * r * r * r) * (we - wt).signum()
    }

    fn torque_ratio(&self, sr: f64) -> f64 {
        let coupling = 0.85;
        if sr >= coupling {
            1.0
        } else {
            let tr0 = self.trans.stall_torque_ratio.max(1.0);
            tr0 + (1.0 - tr0) * sr.max(0.0) / coupling
        }
    }

    /// Put the drivetrain in a state: gear and engine speed.
    pub fn reset(&mut self, gear: i32, rpm: f64, wheel_omega: &[f64]) {
        let n = self.trans.ratios.len() as i32;
        self.gear = gear.clamp(-1, n.max(1));
        self.engine_omega = (rpm.max(self.engine.idle_rpm)) / RPM;
        self.shift_left = 0.0;
        self.since_shift = 1e9;
        let wt = self.ratio() * self.mean_driven(wheel_omega);
        self.locked = self.gear != 0
            && wt / self.engine_omega >= self.trans.lockup_ratio
            && (self.engine_omega - wt).abs() < 0.03 * self.engine_omega;
        if self.locked {
            self.engine_omega = wt;
        }
    }

    fn mean_driven(&self, w: &[f64]) -> f64 {
        self.diff.share.iter().zip(w).map(|(s, w)| s * w).sum()
    }

    /// One step. `wheel_omega`: wheel spin speeds. Returns the torque, extra
    /// inertia and extra damping for each wheel.
    pub fn step(&mut self, throttle: f64, wheel_omega: &[f64], dt: f64) -> &DriveOutput {
        self.since_shift += dt;
        self.shift_left = (self.shift_left - dt).max(0.0);
        let w_out = self.mean_driven(wheel_omega);
        if self.automatic && self.gear > 0 {
            self.auto_shift(w_out);
        }
        let ratio = if self.declutched { 0.0 } else { self.ratio() };
        let wt = ratio * w_out; // gearbox input (turbine) speed
        let throttle = throttle.clamp(0.0, 1.0);
        let shifting = self.shift_left > 0.0;
        let e_inertia = self.engine.inertia.max(1e-4);

        // Lock-up clutch: closes when the converter nearly couples, opens
        // when the engine would drop to idle or the gearbox is in neutral.
        let idle = self.engine.idle_rpm / RPM;
        let sr = if self.engine_omega.abs() > 1e-6 {
            wt / self.engine_omega
        } else {
            0.0
        };
        if ratio == 0.0 || shifting || wt < idle * 0.95 {
            self.locked = false;
        } else if !self.locked {
            // Converter: locks once it nearly couples. Clutch: once the
            // gearbox catches up with the launch speed.
            let catch_up = if self.converter {
                sr >= self.trans.lockup_ratio
            } else {
                wt >= self.launch_omega(throttle)
            };
            self.locked = catch_up;
        }

        let mut drive = 0.0; // torque at the gearbox output
        let mut inertia = 0.0; // engine inertia seen at the output
        let mut damping = 0.0;
        if self.locked {
            let te = self.engine_torque(wt, throttle);
            let cap = self.trans.lockup_capacity * self.peak_torque.max(1.0);
            if te.abs() <= cap {
                self.engine_omega = wt;
                drive = te * ratio;
                inertia = e_inertia * ratio * ratio;
            } else {
                self.locked = false;
            }
        }
        if !self.locked && !self.converter {
            // Slipping clutch: the engine holds the launch speed and the
            // clutch passes its torque (none with the throttle closed).
            self.engine_omega = self.launch_omega(throttle);
            if ratio != 0.0 && throttle > 0.02 {
                drive = self.engine_torque(self.engine_omega, throttle).max(0.0) * ratio;
            }
        } else if !self.locked {
            let we = self.engine_omega;
            let te = self.engine_torque(we, throttle);
            let tp = if ratio == 0.0 {
                0.0
            } else {
                self.converter_torque(we, wt)
            };
            // Implicit in the engine's own speed (the pump torque is stiff).
            let h = 1e-3 * we.abs().max(1.0);
            let dtp = if ratio == 0.0 {
                0.0
            } else {
                (self.converter_torque(we + h, wt) - tp) / h
            };
            let dte = (self.engine_torque(we + h, throttle) - te) / h;
            let denom = e_inertia + dt * (dtp - dte).max(0.0);
            self.engine_omega = (we + dt * (te - tp) / denom).max(0.0);
            let tr = if tp > 0.0 { self.torque_ratio(sr) } else { 1.0 };
            drive = tp * tr * ratio;
            let dtt = (self.converter_torque(we, wt) - self.converter_torque(we, wt + h)) / h;
            damping = dtt.max(0.0) * tr * ratio * ratio;
        }
        if shifting {
            drive = 0.0;
            damping = 0.0;
        }

        // Split by the differentials, then their viscous couplings.
        let n = self.diff.share.len();
        for i in 0..n {
            let s = self.diff.share[i];
            self.out.torque[i] = drive * s;
            self.out.inertia[i] = inertia * s;
            self.out.damping[i] = damping * s;
        }
        self.couplings(wheel_omega);
        &self.out
    }

    /// Engine speed of a slipping clutch at launch: from idle up to the
    /// launch speed with the throttle.
    fn launch_omega(&self, throttle: f64) -> f64 {
        let idle = self.engine.idle_rpm;
        (idle + throttle * (self.trans.stall_rpm - idle).max(0.0)) / RPM
    }

    fn couplings(&mut self, w: &[f64]) {
        if !self.couplings {
            return;
        }
        let d = &self.diff;
        let n = d.share.len();
        let driven = |i: usize| d.share[i] > 0.0;
        // Axle differentials: between driven wheels on the same axle.
        for i in 0..n {
            for j in (i + 1)..n {
                if driven(i) && driven(j) && d.axle[i] == d.axle[j] {
                    let t = d.axle_coupling * (w[i] - w[j]);
                    self.out.torque[i] -= t;
                    self.out.torque[j] += t;
                    self.out.damping[i] += d.axle_coupling;
                    self.out.damping[j] += d.axle_coupling;
                }
            }
        }
        // Centre differential: between the mean speeds of driven axles.
        if d.centre_coupling > 0.0 {
            let mut axle_speed = [0.0f64; 2];
            let mut count = [0usize; 2];
            for i in 0..n {
                if driven(i) {
                    let a = d.axle[i].min(1);
                    axle_speed[a] += w[i];
                    count[a] += 1;
                }
            }
            if count[0] > 0 && count[1] > 0 {
                let diff = axle_speed[0] / count[0] as f64 - axle_speed[1] / count[1] as f64;
                let t = d.centre_coupling * diff;
                for i in 0..n {
                    if driven(i) {
                        let a = d.axle[i].min(1);
                        let sign = if a == 0 { -1.0 } else { 1.0 };
                        self.out.torque[i] += sign * t / count[a] as f64;
                        self.out.damping[i] += d.centre_coupling / count[a] as f64;
                    }
                }
            }
        }
    }

    fn auto_shift(&mut self, w_out: f64) {
        if self.since_shift < self.trans.shift_latency {
            return;
        }
        let n = self.trans.ratios.len() as i32;
        let rpm_in = |g: i32| w_out * self.trans.ratios[(g - 1) as usize] * RPM;
        if self.gear < n && rpm_in(self.gear) > self.trans.shift_up_rpm {
            self.shift_to(self.gear + 1);
        } else if self.gear > 1
            && rpm_in(self.gear) < self.trans.shift_down_rpm
            && rpm_in(self.gear - 1) < self.trans.shift_up_rpm * 0.9
        {
            self.shift_to(self.gear - 1);
        }
    }

    pub fn shift_to(&mut self, gear: i32) {
        if gear != self.gear {
            self.gear = gear;
            self.shift_left = self.trans.shift_time;
            self.since_shift = 0.0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rear_drive() -> Drivetrain {
        let diff = DiffConfig {
            share: vec![0.0, 0.0, 0.5, 0.5],
            axle: vec![0, 0, 1, 1],
            axle_coupling: 0.0,
            centre_coupling: 0.0,
        };
        Drivetrain::new(EngineConfig::default(), TransmissionConfig::default(), diff)
    }

    #[test]
    fn the_converter_drives_a_car_held_still_and_the_engine_settles_near_stall() {
        let mut d = rear_drive();
        d.reset(1, 800.0, &[0.0; 4]);
        for _ in 0..2400 {
            d.step(1.0, &[0.0; 4], 1.0 / 240.0);
        }
        assert!(!d.locked);
        assert!((d.rpm() - 2200.0).abs() < 300.0, "rpm {}", d.rpm());
        let out = d.step(1.0, &[0.0; 4], 1.0 / 240.0);
        // Stall torque ratio 2 x engine torque x first gear, split in two.
        let want = 0.5 * 2.0 * 14.0 * 210.0;
        assert!(
            (out.torque[2] / want - 1.0).abs() < 0.2,
            "{}",
            out.torque[2]
        );
        assert_eq!(out.torque[0], 0.0);
    }

    #[test]
    fn locks_up_when_the_wheels_catch_up_and_shifts_up_at_speed() {
        let mut d = rear_drive();
        let w = 3000.0 / RPM / 14.0;
        d.reset(1, 3000.0, &[w; 4]);
        assert!(d.locked);
        let out = d.step(1.0, &[w; 4], 1.0 / 240.0);
        assert!(out.inertia[2] > 0.0 && out.torque[2] > 0.0);
        assert!((d.rpm() - 3000.0).abs() < 1.0);
        let fast = 5200.0 / RPM / 14.0;
        d.step(1.0, &[fast; 4], 1.0 / 240.0);
        assert_eq!(d.gear, 2);
        assert_eq!(
            d.step(1.0, &[fast; 4], 1.0 / 240.0).torque[2],
            0.0,
            "drive is cut while shifting"
        );
    }

    #[test]
    fn engine_brakes_with_the_throttle_closed_and_couplings_resist_slip() {
        let mut d = rear_drive();
        let w = 4000.0 / RPM / 14.0;
        d.reset(1, 4000.0, &[w; 4]);
        assert!(d.step(0.0, &[w; 4], 1.0 / 240.0).torque[2] < 0.0);
        d.diff.axle_coupling = 10.0;
        let out = d.step(0.0, &[w, w, w + 2.0, w], 1.0 / 240.0);
        assert!(out.torque[2] < out.torque[3]);
    }
}
