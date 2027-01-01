// bolid-sim-lite adapter for the bolid-sim bench (contract: bench/README.md).
import { readFileSync } from 'node:fs';
import { createLiteCar } from './car.mjs';
import { configEntries, parameterSpace } from './params.mjs';
import { loadEngine } from './wasm.mjs';

const crate = readFileSync(new URL('../../../../crates/bolid-sim-lite/Cargo.toml', import.meta.url), 'utf8');
const version = /^version\s*=\s*"([^"]+)"/m.exec(crate)?.[1] ?? 'unknown';

export default {
  name: 'bolid-sim-lite',
  description: `bolid-sim-lite ${version} (crates/bolid-sim-lite, WebAssembly build)`,
  version,
  init: async () => { await loadEngine(); },
  parameterSpace,
  configEntries,
  createCar: createLiteCar,
};
