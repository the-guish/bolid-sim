//! A TMeasy-style tyre (after G. Rill's semi-empirical model): each
//! direction has a force-slip curve with an initial slope, a peak and a
//! sliding value; curve parameters change with the load (load
//! sensitivity); longitudinal and lateral slip are combined through a
//! normalised slip vector, so braking in a turn costs side grip. Each of
//! the three can be switched off (`Features`).

use crate::features::Features;

/// One direction's force-slip curve at one load.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Curve {
    /// Initial slope dF/ds (N per unit slip).
    pub slope: f64,
    /// Slip and force at the peak.
    pub slip_peak: f64,
    pub force_peak: f64,
    /// Slip from which the tyre slides, and the sliding force.
    pub slip_slide: f64,
    pub force_slide: f64,
}

impl Curve {
    /// Force at a (non-negative) slip.
    pub fn force(&self, s: f64) -> f64 {
        self.force_shaped(s, true)
    }

    /// Force at a slip, with the rounded peak and sliding fall-off (`shaped`)
    /// or linear up to the peak force and flat after it.
    pub fn force_shaped(&self, s: f64, shaped: bool) -> f64 {
        if !shaped {
            return (self.slope * s).min(self.force_peak);
        }
        let (sm, fm, ss, fs) = (
            self.slip_peak,
            self.force_peak,
            self.slip_slide,
            self.force_slide,
        );
        if s <= sm {
            let sig = s / sm;
            self.slope * s / (1.0 + sig * (sig + self.slope * sm / fm - 2.0))
        } else if s < ss {
            let sig = (s - sm) / (ss - sm);
            fm - (fm - fs) * sig * sig * (3.0 - 2.0 * sig)
        } else {
            fs
        }
    }

    fn at_load(c1: &Curve, c2: &Curve, z: f64, sensitive: bool) -> Curve {
        if !sensitive {
            // Forces in proportion to the load, slips as at the nominal load.
            return Curve {
                slope: c1.slope * z,
                force_peak: c1.force_peak * z,
                force_slide: c1.force_slide * z,
                ..*c1
            };
        }
        // Forces: quadratic through 0, the nominal and twice the nominal load.
        let f = |p1: f64, p2: f64| z * (2.0 * p1 - 0.5 * p2 - (p1 - 0.5 * p2) * z);
        // Slips: linear in the load.
        let s = |s1: f64, s2: f64| (s1 + (s2 - s1) * (z - 1.0)).max(1e-4);
        let slip_peak = s(c1.slip_peak, c2.slip_peak);
        Curve {
            slope: f(c1.slope, c2.slope).max(1e-6),
            slip_peak,
            force_peak: f(c1.force_peak, c2.force_peak).max(1e-6),
            slip_slide: s(c1.slip_slide, c2.slip_slide).max(slip_peak * 1.01),
            force_slide: f(c1.force_slide, c2.force_slide).max(0.0),
        }
    }
}

/// Simple parameters a tyre is made from, all relative to the nominal load.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TyreParams {
    pub nominal_load: f64,
    /// Peak friction coefficients at the nominal load.
    pub mu_x: f64,
    pub mu_y: f64,
    /// Initial slopes over the load (per unit slip ratio / per unit tan slip angle).
    pub stiffness_x: f64,
    pub stiffness_y: f64,
    /// Slip at the peak.
    pub slip_peak_x: f64,
    pub slip_peak_y: f64,
    /// Sliding force over peak force.
    pub slide_x: f64,
    pub slide_y: f64,
    /// Slip at which sliding starts, over the slip at the peak.
    pub slide_slip_factor: f64,
    /// Fraction of friction lost per unit of load past nominal (0: none).
    pub load_sensitivity: f64,
    /// Same, for the initial slopes.
    pub stiffness_load_sensitivity: f64,
    /// Rolling resistance coefficient.
    pub rolling_resistance: f64,
}

impl Default for TyreParams {
    fn default() -> TyreParams {
        TyreParams {
            nominal_load: 4000.0,
            mu_x: 1.0,
            mu_y: 0.95,
            stiffness_x: 18.0,
            stiffness_y: 12.0,
            slip_peak_x: 0.12,
            slip_peak_y: 0.16,
            slide_x: 0.85,
            slide_y: 0.85,
            slide_slip_factor: 4.0,
            load_sensitivity: 0.1,
            stiffness_load_sensitivity: 0.2,
            rolling_resistance: 0.012,
        }
    }
}

/// Tyre forces for one wheel.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TyreForce {
    pub fx: f64,
    pub fy: f64,
    /// Secant longitudinal stiffness dFx/dsx, for the implicit wheel spin update.
    pub kx: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tyre {
    pub nominal_load: f64,
    pub lon: [Curve; 2],
    pub lat: [Curve; 2],
    pub rolling_resistance: f64,
}

impl Tyre {
    pub fn new(p: &TyreParams) -> Tyre {
        let fz = p.nominal_load.max(1.0);
        let make = |mu: f64, k: f64, sm: f64, slide: f64, scale_f: f64, scale_k: f64| Curve {
            slope: k * fz * scale_k,
            slip_peak: sm,
            force_peak: mu * fz * scale_f,
            slip_slide: sm * p.slide_slip_factor.max(1.05),
            force_slide: mu * fz * scale_f * slide,
        };
        // At twice the nominal load, forces grow by 2 * (1 - sensitivity).
        let f2 = 2.0 * (1.0 - p.load_sensitivity);
        let k2 = 2.0 * (1.0 - p.stiffness_load_sensitivity);
        Tyre {
            nominal_load: fz,
            lon: [
                make(p.mu_x, p.stiffness_x, p.slip_peak_x, p.slide_x, 1.0, 1.0),
                make(
                    p.mu_x,
                    p.stiffness_x,
                    p.slip_peak_x * 1.1,
                    p.slide_x,
                    f2,
                    k2,
                ),
            ],
            lat: [
                make(p.mu_y, p.stiffness_y, p.slip_peak_y, p.slide_y, 1.0, 1.0),
                make(
                    p.mu_y,
                    p.stiffness_y,
                    p.slip_peak_y * 1.1,
                    p.slide_y,
                    f2,
                    k2,
                ),
            ],
            rolling_resistance: p.rolling_resistance,
        }
    }

    /// Forces at load `fz` for longitudinal slip `sx` (slip ratio) and
    /// lateral slip `sy` (tan of the slip angle, positive pushes to +y).
    pub fn force(&self, fz: f64, sx: f64, sy: f64) -> TyreForce {
        self.force_with(fz, sx, sy, &Features::ALL)
    }

    /// Forces with the tyre features in `f` (curve shape, load sensitivity, combined slip).
    pub fn force_with(&self, fz: f64, sx: f64, sy: f64, f: &Features) -> TyreForce {
        if fz <= 0.0 {
            return TyreForce::default();
        }
        let z = fz / self.nominal_load;
        let x = Curve::at_load(&self.lon[0], &self.lon[1], z, f.load_sensitivity);
        let y = Curve::at_load(&self.lat[0], &self.lat[1], z, f.load_sensitivity);
        if !f.combined_slip {
            return Self::ellipse(&x, &y, sx, sy, f.tyre_curve);
        }
        // Normalising factors, so the combined curve meets both pure ones.
        let ax = x.force_peak / x.slope;
        let ay = y.force_peak / y.slope;
        let nx = x.slip_peak / (x.slip_peak + y.slip_peak) + ax / (ax + ay);
        let ny = y.slip_peak / (x.slip_peak + y.slip_peak) + ay / (ax + ay);
        let sxn = sx / nx;
        let syn = sy / ny;
        let s = (sxn * sxn + syn * syn).sqrt();
        let (c, sn) = if s > 1e-9 {
            (sxn / s, syn / s)
        } else {
            (1.0, 0.0)
        };
        let h = |a: f64, b: f64| (a * a + b * b).sqrt();
        let g = Curve {
            slope: h(x.slope * nx * c, y.slope * ny * sn),
            slip_peak: h(x.slip_peak / nx * c, y.slip_peak / ny * sn),
            force_peak: h(x.force_peak * c, y.force_peak * sn),
            slip_slide: h(x.slip_slide / nx * c, y.slip_slide / ny * sn),
            force_slide: h(x.force_slide * c, y.force_slide * sn),
        };
        let g = Curve {
            slip_slide: g.slip_slide.max(g.slip_peak * 1.01),
            ..g
        };
        // F / s, finite at s = 0.
        let f_over_s = if s > 1e-9 {
            g.force_shaped(s, f.tyre_curve) / s
        } else {
            g.slope
        };
        TyreForce {
            fx: f_over_s * sxn,
            fy: f_over_s * syn,
            kx: f_over_s / nx,
        }
    }
}

impl Tyre {
    /// For wheels that roll with the ground: the longitudinal force is the
    /// drivetrain's and brakes' demand, capped at the peak, with the lateral
    /// force from its slip; both scaled back onto the friction ellipse.
    pub fn force_demand(&self, fz: f64, fx: f64, sy: f64, f: &Features) -> TyreForce {
        if fz <= 0.0 {
            return TyreForce::default();
        }
        let z = fz / self.nominal_load;
        let x = Curve::at_load(&self.lon[0], &self.lon[1], z, f.load_sensitivity);
        let y = Curve::at_load(&self.lat[0], &self.lat[1], z, f.load_sensitivity);
        let fx = fx.clamp(-x.force_peak, x.force_peak);
        let fy = y.force_shaped(sy.abs(), f.tyre_curve) * sy.signum();
        let e = (fx / x.force_peak).powi(2) + (fy / y.force_peak).powi(2);
        let scale = if e > 1.0 { 1.0 / e.sqrt() } else { 1.0 };
        TyreForce {
            fx: fx * scale,
            fy: fy * scale,
            kx: 0.0,
        }
    }

    /// Pure-slip forces in each direction, scaled back onto the friction
    /// ellipse whose axes are the two peak forces when together they exceed it.
    fn ellipse(x: &Curve, y: &Curve, sx: f64, sy: f64, shaped: bool) -> TyreForce {
        let fx = x.force_shaped(sx.abs(), shaped) * sx.signum();
        let fy = y.force_shaped(sy.abs(), shaped) * sy.signum();
        let e = (fx / x.force_peak).powi(2) + (fy / y.force_peak).powi(2);
        let scale = if e > 1.0 { 1.0 / e.sqrt() } else { 1.0 };
        let kx = if sx.abs() > 1e-9 { fx / sx } else { x.slope };
        TyreForce {
            fx: fx * scale,
            fy: fy * scale,
            kx: kx * scale,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pure_slip_curves_rise_peak_and_slide() {
        let t = Tyre::new(&TyreParams::default());
        let fz = 4000.0;
        let f = |s: f64| t.force(fz, s, 0.0).fx;
        assert!((f(0.001) / 0.001 - 18.0 * fz).abs() / (18.0 * fz) < 0.02);
        assert!((f(0.12) - 4000.0).abs() < 1.0, "{}", f(0.12));
        assert!((f(2.0) - 0.85 * 4000.0).abs() < 1.0);
        assert!(f(-0.12) < -3999.0);
        let fy = t.force(fz, 0.0, 0.16).fy;
        assert!((fy - 0.95 * 4000.0).abs() < 1.0, "{fy}");
    }

    #[test]
    fn grip_grows_less_than_load_and_combined_slip_costs_side_force() {
        let t = Tyre::new(&TyreParams::default());
        let peak = |fz: f64| {
            (0..200)
                .map(|i| t.force(fz, 0.0, i as f64 * 0.005).fy)
                .fold(0.0, f64::max)
        };
        let mu1 = peak(4000.0) / 4000.0;
        let mu2 = peak(8000.0) / 8000.0;
        assert!((mu2 / mu1 - 0.9).abs() < 0.01, "{mu1} {mu2}");
        let pure = t.force(4000.0, 0.0, 0.1).fy;
        let braking = t.force(4000.0, -0.1, 0.1);
        assert!(braking.fy < 0.8 * pure && braking.fx < 0.0);
        let total = (braking.fx * braking.fx + braking.fy * braking.fy).sqrt();
        assert!(total <= 4000.0 * 1.0001);
    }

    #[test]
    fn switched_off_features_give_the_simpler_tyre() {
        let t = Tyre::new(&TyreParams::default());
        let mut f = Features::NONE;
        // Linear to the peak, flat after it, in proportion to the load.
        assert!((t.force_with(4000.0, 2.0, 0.0, &f).fx - 4000.0).abs() < 1e-9);
        assert!((t.force_with(8000.0, 2.0, 0.0, &f).fx - 8000.0).abs() < 1e-9);
        assert!((t.force_with(4000.0, 0.01, 0.0, &f).fx - 18.0 * 4000.0 * 0.01).abs() < 1e-9);
        // Friction ellipse: full slip both ways stays on it.
        let c = t.force_with(4000.0, 1.0, 1.0, &f);
        let e = (c.fx / 4000.0).powi(2) + (c.fy / 3800.0).powi(2);
        assert!((e - 1.0).abs() < 1e-9, "{e}");
        f.tyre_curve = true;
        assert!((t.force_with(4000.0, 2.0, 0.0, &f).fx - 0.85 * 4000.0).abs() < 1.0);
    }
}
