//! Switches for the vehicle model's features. Every feature can be turned
//! off, which falls back to the simpler model described on each field, so
//! a game can trade fidelity for cost and the bench can measure what each
//! feature buys.

/// Which parts of the vehicle model are on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Features {
    /// Wheels spin up and lock (spin integrated against the tyre). Off: the
    /// wheels roll with the ground and drive and brake forces go straight to
    /// the tyres.
    pub wheel_spin: bool,
    /// Tyre force-slip curves with a rounded peak and a sliding fall-off.
    /// Off: force grows linearly with slip up to the peak and stays there.
    pub tyre_curve: bool,
    /// Grip per newton falls as load rises. Off: grip is friction x load.
    pub load_sensitivity: bool,
    /// Longitudinal and lateral slip combine through a normalised slip
    /// vector. Off: the pure forces are clipped to a friction ellipse.
    pub combined_slip: bool,
    /// Anti-roll bars.
    pub anti_roll: bool,
    /// Suspension links carry load transfer to the tyres (roll centres and
    /// anti-pitch). Off: all load transfer goes through the springs.
    pub link_geometry: bool,
    /// Torque converter with lock-up. Off: a clutch that slips at a launch
    /// speed and then locks.
    pub converter: bool,
    /// Viscous couplings in the differentials. Off: open differentials.
    pub couplings: bool,
    /// Tyre forces build up over a relaxation length. Off: they follow slip at once.
    pub relaxation: bool,
    /// Wheels steer with suspension travel (bump and roll steer) and with
    /// their side force (compliance). Off: steering angle is input x gain.
    pub steer_compliance: bool,
    /// Wheel camber relative to the ground (static, body roll, camber
    /// recovery) and camber thrust. Off: wheels stay upright.
    pub camber: bool,
}

impl Features {
    pub const NONE: Features = Features {
        wheel_spin: false,
        tyre_curve: false,
        load_sensitivity: false,
        combined_slip: false,
        anti_roll: false,
        link_geometry: false,
        converter: false,
        couplings: false,
        relaxation: false,
        steer_compliance: false,
        camber: false,
    };
    pub const ALL: Features = Features {
        wheel_spin: true,
        tyre_curve: true,
        load_sensitivity: true,
        combined_slip: true,
        anti_roll: true,
        link_geometry: true,
        converter: true,
        couplings: true,
        relaxation: true,
        steer_compliance: true,
        camber: true,
    };
    /// The default set: the features that measurably improve the fit to the
    /// reference vehicles (see the crate README). The others stay available.
    pub const DEFAULT: Features = Features {
        wheel_spin: true,
        tyre_curve: true,
        load_sensitivity: true,
        combined_slip: true,
        anti_roll: true,
        link_geometry: false,
        converter: false,
        couplings: false,
        relaxation: false,
        steer_compliance: false,
        camber: false,
    };
    pub const NAMES: [&'static str; 11] = [
        "wheel_spin",
        "tyre_curve",
        "load_sensitivity",
        "combined_slip",
        "anti_roll",
        "link_geometry",
        "converter",
        "couplings",
        "relaxation",
        "steer_compliance",
        "camber",
    ];

    /// The switch for a feature name.
    pub fn get_mut(&mut self, name: &str) -> Option<&mut bool> {
        Some(match name {
            "wheel_spin" => &mut self.wheel_spin,
            "tyre_curve" => &mut self.tyre_curve,
            "load_sensitivity" => &mut self.load_sensitivity,
            "combined_slip" => &mut self.combined_slip,
            "anti_roll" => &mut self.anti_roll,
            "link_geometry" => &mut self.link_geometry,
            "converter" => &mut self.converter,
            "couplings" => &mut self.couplings,
            "relaxation" => &mut self.relaxation,
            "steer_compliance" => &mut self.steer_compliance,
            "camber" => &mut self.camber,
            _ => return None,
        })
    }
}

impl Default for Features {
    fn default() -> Features {
        Features::DEFAULT
    }
}
