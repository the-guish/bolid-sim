# Rapier adapter

This adapter builds a car on Rapier's `DynamicRayCastVehicleController`
(`@dimforge/rapier3d-deterministic-compat` 0.21.0, Apache-2.0: the
build of rapier3d that gives the same results on every platform), stepped
at 240 Hz on a flat static ground, one Rapier world per car. Rapier's
ray-cast vehicle is a port of Bullet's `btRaycastVehicle`, so this is also
the bench's stand-in for Bullet's vehicle model (the JavaScript builds of
Bullet itself, such as ammo.js, are unmaintained and carry no licence in
their package).

Measured values are used as they are: mass and inertia (as principal
moments and axes), wheel positions, toe (as each wheel's axle direction),
rolling radius, steering gains (rear gains included), gear ratios, the
engine's torque curve, the driven wheels and the front/rear torque split.
The suspension is laid out so the car rests at its measured height under
its measured loads, whatever the spring rate.

## What Rapier does, and what the adapter adds

Rapier's ray-cast vehicle gives each wheel a spring with separate bump and
rebound damping, a driving force, a braking impulse, a steering angle and a
friction circle: the forward and side impulses together are limited to
`friction slip × load`. Below that limit the side impulse removes a fixed
share of the wheel's sideways velocity every step, scaled by the side
friction stiffness. The wheels roll with the ground: they never spin up or
lock.

It has no engine, gearbox, differential, anti-roll bar, rolling resistance
or drag. So that it is tuned over the same kind of car as Jolt, the adapter
adds them (`src/car.mjs`, `src/drivetrain.mjs`):

- **Drivetrain.** An engine on the measured torque curve, an automatic
  gearbox on the measured ratios with shift speeds, a shift time and a
  least time between shifts, a clutch that slips at launch to hold a launch
  speed that rises with the throttle, engine braking while the clutch is
  locked, and open differentials (torque split by the measured front share,
  then evenly left and right). Drive and brake forces are capped at
  `lon_mu × load`.
- **Anti-roll bars**, by moving each spring's rest length every step so the
  extra load reaches the tyre as well as the body.
- **The height at which tyre forces act**, as in Jolt's suspension force
  point: Rapier applies the forward impulse at the contact and the side
  impulse a tenth of the contact's depth below the centre of mass (Bullet's
  roll influence of 0.1, fixed in Rapier's JavaScript API); the adapter adds
  the couples that move both to the tuned height.
- **Rolling resistance and drag**, as forces on the body.

Tuned (`src/params.mjs`): spring frequency and damping ratio per axle, a
rebound scale, anti-roll bars, the force height per axle, lateral friction
and side stiffness per axle, longitudinal grip per axle, brake and steering
scales, engine torque scale, launch speed, engine braking, shift speeds and
time, rolling resistance and drag.

A car that rolls over can leave NaNs inside Rapier's vehicle (its rays then
start under the ground). The adapter reports that window as non-finite,
which the bench scores as failed, and builds the Rapier world again at the
next reset.

## Limits of Rapier's vehicle model

- **No tyre slip curve.** Side force grows with sideways *velocity* at the
  contact, not with slip angle, until the friction circle; there is no
  peak and fall-off. At a fixed step the effective cornering stiffness
  grows with speed, so one side stiffness cannot match a tyre at both low
  and high speed, and toe produces a side force that grows with speed.
- **No wheel spin.** Wheels roll with the ground, so wheel speeds never
  show wheelspin or lock-up, and the engine speed follows the road speed
  exactly once the clutch is locked.
- **No load sensitivity.** As in Jolt, grip is friction times load.
- **Combined slip is a circle on (½ forward, side)**: the forward impulse
  counts half in the circle, so braking or driving in a turn costs little
  side grip.
- **Wheel loads only come through the springs.** Tyre forces act on the
  body, not through the suspension, so load transfer beyond what the body's
  roll and pitch put into the springs (and the anti-roll bars) is missing,
  as it is in Jolt.

## Results

Fitted to the 11 Chrono reference vehicles of the full generation
(`docs/datasets.md`) with the default protocol and a budget of 3000
evaluations per vehicle, seed 1: **global score 0.498** (median over the
6 vehicles scored on every stage), against 0.516 for Jolt on the same
protocol. Median NRMSE per stage, Rapier then Jolt: longitudinal 0.258 /
0.334, steady 1.288 / 1.073, transient 0.229 / 0.355, combined 0.824 /
0.931.

Rapier wins longitudinally and in transients and loses in steady
cornering, as its tyre model predicts:

- In steady circles at low speed the side stiffness the fit needs near
  the limit is far too soft, so the car runs at several degrees of slip
  angle where the reference has a fraction of one and scrubs speed
  (steady sideslip is the worst channel of any stage).
- On the ramp steer, the reference's inside driven wheel spins up (to
  three times road speed on `audi`); Rapier's wheels cannot, so the wheel
  speed channels cannot follow.
- Near the limit, small changes of grip front and rear tip the car from
  understeer into a spin, so the steady stage's loss has cliffs: on `audi`
  the steady stage found no better point than its start in 589
  evaluations.

The fit is about 35 % faster than Jolt's (473 s against 719 s for
`sedan` with 4 workers).
