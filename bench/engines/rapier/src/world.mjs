// Rapier setup. Each car gets its own world: a flat static ground whose top
// face is z = 0, ISO axes (z up), gravity 9.81 m/s². A world per car keeps
// every replay independent of what ran before it in the same process.
import RAPIER from '@dimforge/rapier3d-deterministic-compat';

let ready = null;

export function initRapier() {
  ready ??= RAPIER.init().then(() => RAPIER);
  return ready;
}

export function createWorld(R, dt) {
  const world = new R.World({ x: 0, y: 0, z: -9.81 });
  world.timestep = dt;
  // The ray-cast vehicle ignores the ground's friction: the wheels' own
  // friction settings set the grip.
  world.createCollider(R.ColliderDesc.cuboid(5000, 5000, 1).setTranslation(0, 0, -1));
  return world;
}
