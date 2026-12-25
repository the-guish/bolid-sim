// Loads the bolid-sim-lite WebAssembly module (built by `npm run build` in
// this folder, from crates/bolid-sim-lite) and wraps its C interface.
import { existsSync, readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

export const WASM_PATH = fileURLToPath(new URL(
  '../../../../target/wasm32-unknown-unknown/release/bolid_sim_lite.wasm', import.meta.url));

let modulePromise = null;

export function loadEngine() {
  modulePromise ??= (async () => {
    if (!existsSync(WASM_PATH)) {
      throw new Error(`${WASM_PATH} not found: run \`npm run build\` in bench/engines/bolid-sim-lite`);
    }
    const { instance } = await WebAssembly.instantiate(readFileSync(WASM_PATH), {});
    return new Engine(instance.exports);
  })();
  return modulePromise;
}

export const BODY_STATE = 13;
export const WHEEL_SAMPLE = 12;

class Engine {
  constructor(x) {
    this.x = x;
    this.keys = new Map(); // name -> [ptr, len], encoded once
    this.encoder = new TextEncoder();
  }

  /** A Float64Array view of `n` values at `ptr` (views go stale when memory grows). */
  f64(ptr, n) {
    return new Float64Array(this.x.memory.buffer, ptr, n);
  }

  alloc(n) {
    return this.x.bolid_alloc(8 * n);
  }

  key(name) {
    let k = this.keys.get(name);
    if (!k) {
      const bytes = this.encoder.encode(name);
      const ptr = this.x.bolid_alloc(bytes.length);
      new Uint8Array(this.x.memory.buffer, ptr, bytes.length).set(bytes);
      k = [ptr, bytes.length];
      this.keys.set(name, k);
    }
    return k;
  }

  /** Build a config from [name, index, value] entries. Throws on an unknown name. */
  config(entries) {
    const c = this.x.bolid_config_new();
    for (const [name, index, value] of entries) {
      const [ptr, len] = this.key(name);
      const r = this.x.bolid_config_set(c, ptr, len, index, value);
      if (r !== 0) throw new Error(`bolid-sim-lite config ${name}[${index}]: ${r === -1 ? 'unknown name' : 'bad index'}`);
    }
    return c;
  }
}
