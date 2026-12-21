# Jolt Physics adapter

This adapter builds a `WheeledVehicleController` car (JoltPhysics.js
1.1.2, MIT) stepped at 240 Hz with one collision step and ray-cast wheels on
a flat static ground. Measured values are used as they are: mass and
inertia (including products of inertia), wheel positions, toe (as each
wheel's forward direction), rolling radius, steering gains (rear gains
included: they stand in for roll and compliance steer), gear ratios, the
shape of the torque curve. The suspension is laid out so the car rests at
its measured height under its measured loads, whatever the spring rate.

Tuned (`src/params.mjs`): spring frequency and damping ratio
per axle, anti-roll bars, the height of the point where tyre forces act
(Jolt's stand-in for roll and pitch centres), longitudinal and lateral
friction curves per axle (peak, slip at the peak, shape, sliding value),
wheel inertia and spin damping, brake scales, steering scales, engine
torque scale, inertia and damping, clutch strength, shift speeds and times,
the limited-slip ratio, and two forces Jolt does not have, applied to the
body: rolling resistance and aerodynamic drag.

Jolt combines a tyre's friction with the ground's as `sqrt(tyre ×
ground)`; the ground has friction 1 and the adapter writes the squares of
its friction values, so the tuned numbers are the effective ones.

## Limits of Jolt's wheel model

Two properties of `WheeledVehicleController` (as of JoltPhysics.js 1.1.2)
bound how close any tuning can get, and the fit runs into both:

- **No load sensitivity.** A tyre's grip limit is its friction value times
  its load, exactly. Real tyres (and Chrono's TMeasy tyres) lose grip
  per newton as load rises, which is how roll stiffness front and rear
  shifts a car's balance. In Jolt, moving roll stiffness between the axles
  leaves each axle's total grip unchanged, so the anti-roll bars cannot
  tune understeer.
- **No combined slip.** The longitudinal and lateral friction limits are
  applied separately (no friction circle or ellipse): a wheel can brake
  with full grip and corner with full grip at once. Braking or lifting off
  in a turn is where this shows (the `combined` stage).

Two more show in the drivetrain:

- **No torque converter.** Jolt couples engine and gearbox through a
  clutch. Reference vehicles with a torque-converter automatic (Chrono's
  shaft-based gearboxes, such as `nissan_patrol`) keep their engine speed
  nearly constant while the converter slips, which a clutch does not do.
- **Losses grow with speed only.** Jolt's engine and wheel losses are
  damping proportional to spin speed. The adapter adds a constant rolling
  resistance and a drag force on the body, but the fit still tends to lean
  on the damping, and coasting from a higher speed than it was fitted on
  then loses too much speed.

Jolt has a hook for the tyre limits (`WheeledVehicleControllerCallbacksJS`,
`OnTireMaxImpulseCallback`, which sets each wheel's friction limits every
step). A Jolt car with its own tyre limits would be a different engine to
the bench, so it would get its own folder (for example
`engines/jolt-tyre/`), and stock Jolt stays as it is here.
