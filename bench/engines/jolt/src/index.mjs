// Jolt Physics adapter for the bolid-sim bench (contract: bench/README.md).
import { createRequire } from 'node:module';
import { createJoltCar } from './car.mjs';
import { parameterSpace } from './params.mjs';
import { getWorld } from './world.mjs';

const require = createRequire(import.meta.url);
const joltVersion = require('jolt-physics/package.json').version;

export default {
  name: 'jolt',
  description: `Jolt Physics wheeled vehicle (JoltPhysics.js ${joltVersion}, WebAssembly build)`,
  version: joltVersion,
  init: async () => { await getWorld(); },
  parameterSpace,
  createCar: createJoltCar,
};
