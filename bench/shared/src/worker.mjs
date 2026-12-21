// Worker thread: loads the runs it is told about once, then evaluates
// parameter sets on request.
import { parentPort, workerData } from 'node:worker_threads';
import { loadRun } from './dataset.mjs';
import { loadEngine } from './engines.mjs';
import { Evaluator } from './evaluate.mjs';

const { engineName, runInfos, desc, windows, scales, stepHz, compareEvery } = workerData;
const engine = await loadEngine(engineName);
const runs = {};
for (const info of runInfos) runs[info.meta.run_id] = loadRun(info);
const evaluator = new Evaluator({ engine, desc, runs, windows, scales, stepHz, compareEvery });

parentPort.on('message', async ({ id, values, indices, details }) => {
  try {
    const result = await evaluator.run(values, indices, { details });
    parentPort.postMessage({ id, result });
  } catch (e) {
    parentPort.postMessage({ id, error: String(e?.stack ?? e) });
  }
});
parentPort.postMessage({ ready: true });
