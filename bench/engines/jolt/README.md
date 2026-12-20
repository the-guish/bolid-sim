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
