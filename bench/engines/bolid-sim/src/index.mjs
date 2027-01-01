// bolid-sim adapter for the bolid-sim bench (contract: bench/README.md).
import { readFileSync } from 'node:fs';
import { createSimCar } from './car.mjs';
import { FEATURES, features, variantName } from './features.mjs';
import { configEntries, parameterSpace } from './params.mjs';
import { loadEngine } from './wasm.mjs';

const crate = readFileSync(new URL('../../../../crates/bolid-sim/Cargo.toml', import.meta.url), 'utf8');
const version = /^version\s*=\s*"([^"]+)"/m.exec(crate)?.[1] ?? 'unknown';
const on = FEATURES.filter((f) => features[f]);

export default {
  name: variantName(),
  description: `bolid-sim ${version} (crates/bolid-sim, WebAssembly build), features: ${on.length ? on.join(', ') : 'none'}`,
  version,
  features,
  init: async () => { await loadEngine(); },
  parameterSpace,
  configEntries,
  createCar: createSimCar,
};
