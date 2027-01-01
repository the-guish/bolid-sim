//! bolid-sim: a deterministic car physics engine for games, whose vehicle
//! model features can each be switched off (`features`).
//!
//! A fixed-step rigid body world (boxes, spheres, cylinders, planes, triangle
//! meshes; contacts with friction) with ray-cast cars: suspension with anti-roll bars and
//! roll-centre / anti-pitch geometry, TMeasy-style tyres with load
//! sensitivity and combined slip, wheels that spin and lock, and an engine,
//! torque converter, automatic gearbox and differentials.
//!
//! Units are SI, axes ISO 8855 (x forward, y left, z up). From JavaScript,
//! the crate builds to WebAssembly with a plain C interface (`ffi`).

// Physics code indexes several parallel arrays by wheel or axis.
#![allow(clippy::needless_range_loop)]

pub mod boat;
pub mod body;
pub mod car;
pub mod collide;
pub mod config;
pub(crate) mod convex;
pub mod drivetrain;
pub mod features;
pub mod ffi;
pub mod math;
pub mod mesh;
pub mod shape;
pub mod solver;
pub mod tyre;
pub mod water;
pub mod world;

pub use boat::{Boat, BoatConfig, BoatInputs};
pub use body::Body;
pub use car::{Car, CarConfig, CarState, Inputs, WheelConfig, WheelState};
pub use features::Features;
pub use math::{Mat3, Quat, Vec3};
pub use shape::{Pose, Shape};
pub use water::{Floater, Water};
pub use world::{StaticCollider, World};
