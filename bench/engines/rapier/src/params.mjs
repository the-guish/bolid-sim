// The Rapier parameters the bench tunes for each vehicle, with their starting
// values (from the measured vehicle description) and bounds. Everything not
// listed here is taken as measured (mass, inertia, wheel positions, toe,
// radii, gear ratios, the engine's torque curve).
//
// `stages` says which fitting stages may move a parameter (shared/protocol.json).

const L = 'longitudinal';
const S = 'steady';
const T = 'transient';

export function parameterSpace(desc) {
  const scale = desc.wheels[0].rollingRadius; // rough size of the vehicle
  const small = scale < 0.15; // RC-scale vehicles have stiffer, faster suspensions
  const c0 = Number.isFinite(desc.resistance.rolling) ? Math.max(desc.resistance.rolling, 0) : 0.015;
  const c2 = Number.isFinite(desc.resistance.quadratic) ? Math.max(desc.resistance.quadratic, 0) : 0;
  // A saloon's drag is about 0.4 N/(m/s)^2; scale by frontal area ~ mass^(2/3).
  const dragMax = Math.max(4 * c2, 2 * 0.4 * (desc.mass / 1500) ** (2 / 3));
  return [
    // Suspension
    p('spring_hz_f', small ? 3 : 1.4, 0.5, small ? 12 : 5, [L, S, T], { log: true }),
    p('spring_hz_r', small ? 3 : 1.5, 0.5, small ? 12 : 5, [L, S, T], { log: true }),
    p('damping_ratio_f', 0.4, 0.05, 2, [L, S, T], { log: true }),
    p('damping_ratio_r', 0.4, 0.05, 2, [L, S, T], { log: true }),
    p('rebound_scale', 1, 0.3, 3, [L, S, T], { log: true }),
    // Height, from the contact point (0) up to the centre of mass (1), at
    // which the tyre forces act on the body: a stand-in for roll and pitch
    // centres (the car applies it, Rapier applies them at the contact).
    p('force_point_f', 0, 0, 0.95, [L, S, T]),
    p('force_point_r', 0, 0, 0.95, [L, S, T]),
    p('antiroll_f', 0.5, 0, 4, [S, T]),
    p('antiroll_r', 0.3, 0, 4, [S, T]),
    p('bump_travel', 0.4, 0.1, 1, []),
    // Tyres. Rapier's ray-cast vehicle has one friction coefficient per
    // wheel (friction circle) and a side stiffness for the grip below it;
    // the car also caps drive and brake forces at lon_mu x load.
    p('lat_mu_f', 1.0, 0.3, 2, [S]),
    p('lat_mu_r', 1.0, 0.3, 2, [S]),
    p('side_stiffness_f', 0.1, 0.003, 3, [S, T], { log: true }),
    p('side_stiffness_r', 0.1, 0.003, 3, [S, T], { log: true }),
    p('lon_mu_f', 1.0, 0.3, 2, [L]),
    p('lon_mu_r', 1.0, 0.3, 2, [L]),
    // Brakes and steering
    p('brake_scale_f', 1, 0.25, 4, [L], { log: true }),
    p('brake_scale_r', 1, 0.25, 4, [L], { log: true }),
    p('steer_scale_f', 1, 0.8, 1.25, [S, T]),
    p('steer_scale_r', 1, 0, 2, [S, T]),
    // Engine and gearbox (drivetrain.mjs)
    p('engine_torque_scale', 1, 0.5, 1.5, [L]),
    p('launch_rpm', 0.35, 0.1, 0.9, [L]),
    p('engine_braking', 0.1, 0, 1, [L]),
    p('shift_up_scale', 1, 0.7, 1.3, [L]),
    p('shift_down_scale', 1, 0.5, 1.5, [L]),
    p('shift_time', 0.3, 0, 1, [L]),
    // Resistance applied to the body (Rapier has neither rolling resistance nor drag)
    p('rolling_resistance', Math.max(c0, 0.002), 0, 0.08, [L]),
    p('drag', c2, 0, dragMax, [L]),
  ];
}

function p(name, init, min, max, stages, { log = false } = {}) {
  const value = Math.min(Math.max(init, min), max);
  return { name, init: value, min, max, log: log && min > 0, stages };
}
