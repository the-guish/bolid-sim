// Loads the bolid-sim WebAssembly module (built by `npm run build` in
// this folder, from crates/bolid-sim) through the engines' JavaScript
// interface (js/bolid.mjs).
import { existsSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { loadEngine as load } from '../../../../js/bolid.mjs';

const FILE = new URL('../../../../target/wasm32-unknown-unknown/release/bolid_sim.wasm', import.meta.url);
export const WASM_PATH = fileURLToPath(FILE);

let engine = null;

export function loadEngine() {
  engine ??= (async () => {
    if (!existsSync(WASM_PATH)) {
      throw new Error(`${WASM_PATH} not found: run \`npm run build\` in bench/engines/bolid-sim`);
    }
    return load(FILE);
  })();
  return engine;
}
