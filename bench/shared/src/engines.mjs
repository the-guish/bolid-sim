// Engine adapters are the workspace packages under bench/engines/<name>,
// published as @bolid-bench/<name> (see bench/README.md for the contract).
import { readdirSync, existsSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { join } from 'node:path';

const ENGINES_DIR = fileURLToPath(new URL('../../engines/', import.meta.url));

export function engineNames() {
  return readdirSync(ENGINES_DIR).filter((d) => existsSync(join(ENGINES_DIR, d, 'package.json'))).sort();
}

/** Load an engine by name, or from a module URL (tests use a toy engine this way). */
export async function loadEngine(name) {
  let mod;
  if (name.startsWith('file:')) mod = await import(name);
  else if (engineNames().includes(name)) mod = await import(`@bolid-bench/${name}`);
  else throw new Error(`unknown engine "${name}" (have: ${engineNames().join(', ')})`);
  const engine = mod.default;
  for (const k of ['name', 'version', 'init', 'parameterSpace', 'createCar']) {
    if (!(k in engine)) throw new Error(`engine "${name}" does not export ${k}`);
  }
  await engine.init();
  return engine;
}
