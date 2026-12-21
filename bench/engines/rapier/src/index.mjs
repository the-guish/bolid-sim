// Rapier adapter for the bolid-sim bench (contract: bench/README.md).
import { readFileSync } from 'node:fs';
import { createRapierCar } from './car.mjs';
import { parameterSpace } from './params.mjs';
import { initRapier } from './world.mjs';

// The package does not export its package.json; our own pins the exact version.
const own = JSON.parse(readFileSync(new URL('../package.json', import.meta.url), 'utf8'));
const rapierVersion = own.dependencies['@dimforge/rapier3d-deterministic-compat'];

export default {
  name: 'rapier',
  description: `Rapier ray-cast vehicle (rapier3d ${rapierVersion}, deterministic WebAssembly build) with a bench-side drivetrain`,
  version: rapierVersion,
  init: async () => { await initRapier(); },
  parameterSpace,
  createCar: createRapierCar,
};
