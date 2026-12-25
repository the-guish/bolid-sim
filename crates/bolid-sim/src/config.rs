//! Setting car config values by name, for callers outside Rust (the C
//! interface in `ffi`). Names are `group.field`; `index` picks the wheel,
//! gear, curve point or vector component where the field has several.

use crate::car::{CarConfig, WheelConfig};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SetError {
    UnknownKey,
    BadIndex,
}

fn grow<T: Clone>(v: &mut Vec<T>, index: usize, fill: T) {
    if v.len() <= index {
        v.resize(index + 1, fill);
    }
}

impl CarConfig {
    /// Set one value. Lists (wheels, gears, torque curve points) grow as
    /// needed; set `wheels` first to give a car its number of wheels.
    pub fn set(&mut self, key: &str, index: usize, value: f64) -> Result<(), SetError> {
        let vec3 = |v: &mut crate::math::Vec3| -> Result<(), SetError> {
            match index {
                0 => v.x = value,
                1 => v.y = value,
                2 => v.z = value,
                _ => return Err(SetError::BadIndex),
            }
            Ok(())
        };
        match key {
            "wheels" => {
                let n = value.max(0.0) as usize;
                if n > 64 {
                    return Err(SetError::BadIndex);
                }
                self.wheels.resize(n, WheelConfig::default());
                self.drive_share.resize(n, 0.0);
            }
            "mass" => self.mass = value,
            "inertia" => {
                if index > 8 {
                    return Err(SetError::BadIndex);
                }
                self.inertia.m[index / 3][index % 3] = value;
            }
            "anti_roll" => *self.anti_roll.get_mut(index).ok_or(SetError::BadIndex)? = value,
            "drag" => self.drag = value,
            "lift" => *self.lift.get_mut(index).ok_or(SetError::BadIndex)? = value,
            "body_friction" => self.body_friction = value,
            "body_restitution" => self.body_restitution = value,
            "low_speed" => self.low_speed = value,
            "axle_coupling" => self.axle_coupling = value,
            "centre_coupling" => self.centre_coupling = value,
            "chassis_half" => vec3(&mut self.chassis_half)?,
            "chassis_offset" => vec3(&mut self.chassis_offset)?,
            "drive_share" => *self.drive_share.get_mut(index).ok_or(SetError::BadIndex)? = value,
            _ => {
                if let Some(field) = key.strip_prefix("engine.") {
                    return self.set_engine(field, index, value);
                }
                if let Some(field) = key.strip_prefix("trans.") {
                    return self.set_trans(field, index, value);
                }
                if let Some(field) = key.strip_prefix("wheel.") {
                    let w = self.wheels.get_mut(index).ok_or(SetError::BadIndex)?;
                    return set_wheel(w, field, value);
                }
                if let Some(name) = key.strip_prefix("feature.") {
                    let on = self.features.get_mut(name).ok_or(SetError::UnknownKey)?;
                    *on = value != 0.0;
                    return Ok(());
                }
                if let Some(field) = key.strip_prefix("tyre.") {
                    let w = self.wheels.get_mut(index).ok_or(SetError::BadIndex)?;
                    return set_tyre(w, field, value);
                }
                return Err(SetError::UnknownKey);
            }
        }
        Ok(())
    }

    fn set_engine(&mut self, field: &str, index: usize, value: f64) -> Result<(), SetError> {
        let e = &mut self.engine;
        match field {
            "torque_points" => e.torque_curve.resize(value.max(0.0) as usize, (0.0, 0.0)),
            "torque_rpm" => {
                grow(&mut e.torque_curve, index, (0.0, 0.0));
                e.torque_curve[index].0 = value;
            }
            "torque_nm" => {
                grow(&mut e.torque_curve, index, (0.0, 0.0));
                e.torque_curve[index].1 = value;
            }
            "torque_scale" => e.torque_scale = value,
            "idle_rpm" => e.idle_rpm = value,
            "max_rpm" => e.max_rpm = value,
            "inertia" => e.inertia = value,
            "friction" => e.friction = value,
            "friction_max_rpm" => e.friction_max_rpm = value,
            _ => return Err(SetError::UnknownKey),
        }
        Ok(())
    }

    fn set_trans(&mut self, field: &str, index: usize, value: f64) -> Result<(), SetError> {
        let t = &mut self.trans;
        match field {
            "gears" => t.ratios.resize(value.max(1.0) as usize, 1.0),
            "ratio" => {
                grow(&mut t.ratios, index, 1.0);
                t.ratios[index] = value;
            }
            "reverse_ratio" => t.reverse_ratio = value,
            "shift_up_rpm" => t.shift_up_rpm = value,
            "shift_down_rpm" => t.shift_down_rpm = value,
            "shift_time" => t.shift_time = value,
            "shift_latency" => t.shift_latency = value,
            "stall_rpm" => t.stall_rpm = value,
            "stall_torque_ratio" => t.stall_torque_ratio = value,
            "lockup_ratio" => t.lockup_ratio = value,
            "lockup_capacity" => t.lockup_capacity = value,
            _ => return Err(SetError::UnknownKey),
        }
        Ok(())
    }
}

fn set_wheel(w: &mut WheelConfig, field: &str, value: f64) -> Result<(), SetError> {
    match field {
        "x" => w.position.x = value,
        "y" => w.position.y = value,
        "z" => w.position.z = value,
        "radius" => w.radius = value,
        "inertia" => w.inertia = value,
        "axle" => w.axle = value.max(0.0) as usize,
        "toe" => w.toe = value,
        "steer_gain" => w.steer_gain = value,
        "static_load" => w.static_load = value,
        "spring_rate" => w.spring_rate = value,
        "bump_travel" => w.bump_travel = value,
        "droop_travel" => w.droop_travel = value,
        "damping_bump" => w.damping_bump = value,
        "damping_rebound" => w.damping_rebound = value,
        "max_brake_torque" => w.max_brake_torque = value,
        "roll_centre" => w.roll_centre = value,
        "anti_pitch" => w.anti_pitch = value,
        "relaxation_x" => w.relaxation_x = value,
        "relaxation_y" => w.relaxation_y = value,
        "bump_steer" => w.bump_steer = value,
        "compliance_steer" => w.compliance_steer = value,
        "static_camber" => w.static_camber = value,
        "camber_recovery" => w.camber_recovery = value,
        "camber_stiffness" => w.camber_stiffness = value,
        _ => return Err(SetError::UnknownKey),
    }
    Ok(())
}

fn set_tyre(w: &mut WheelConfig, field: &str, value: f64) -> Result<(), SetError> {
    let t = &mut w.tyre;
    match field {
        "nominal_load" => t.nominal_load = value,
        "mu_x" => t.mu_x = value,
        "mu_y" => t.mu_y = value,
        "stiffness_x" => t.stiffness_x = value,
        "stiffness_y" => t.stiffness_y = value,
        "slip_peak_x" => t.slip_peak_x = value,
        "slip_peak_y" => t.slip_peak_y = value,
        "slide_x" => t.slide_x = value,
        "slide_y" => t.slide_y = value,
        "slide_slip_factor" => t.slide_slip_factor = value,
        "load_sensitivity" => t.load_sensitivity = value,
        "stiffness_load_sensitivity" => t.stiffness_load_sensitivity = value,
        "rolling_resistance" => t.rolling_resistance = value,
        _ => return Err(SetError::UnknownKey),
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn values_are_set_by_name_and_lists_grow() {
        let mut c = CarConfig::default();
        c.set("wheels", 0, 6.0).unwrap();
        assert_eq!(c.wheels.len(), 6);
        c.set("wheel.spring_rate", 5, 1234.0).unwrap();
        assert_eq!(c.wheels[5].spring_rate, 1234.0);
        c.set("tyre.mu_y", 2, 1.3).unwrap();
        assert_eq!(c.wheels[2].tyre.mu_y, 1.3);
        c.set("trans.ratio", 6, 2.5).unwrap();
        assert_eq!(c.trans.ratios.len(), 7);
        c.set("engine.torque_points", 0, 0.0).unwrap();
        c.set("engine.torque_rpm", 1, 3000.0).unwrap();
        assert_eq!(c.engine.torque_curve, vec![(0.0, 0.0), (3000.0, 0.0)]);
        c.set("inertia", 4, 99.0).unwrap();
        assert_eq!(c.inertia.m[1][1], 99.0);
        c.set("feature.camber", 0, 1.0).unwrap();
        c.set("feature.anti_roll", 0, 0.0).unwrap();
        assert!(c.features.camber && !c.features.anti_roll && !c.features.relaxation);
        assert_eq!(c.set("feature.nope", 0, 1.0), Err(SetError::UnknownKey));
        assert_eq!(c.set("nope", 0, 1.0), Err(SetError::UnknownKey));
        assert_eq!(c.set("wheel.radius", 9, 1.0), Err(SetError::BadIndex));
        assert_eq!(c.set("chassis_half", 3, 1.0), Err(SetError::BadIndex));
    }
}
