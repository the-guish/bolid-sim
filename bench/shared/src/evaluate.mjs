// Evaluates one set of engine parameters on a list of windows, in this
// thread (worker.mjs runs it in worker threads, pool.mjs spreads the work).
import { windowErrors } from './loss.mjs';
import { summarise } from './metrics.mjs';
import { replayWindow } from './replay.mjs';
import { withUnknowns } from './unknowns.mjs';

export class Evaluator {
  /**
   * windows: [{ runId, t0, t1, stage, scenario, channels, summary }]
   * runs: { runId: loaded run }
   * scales: { scenario: { channel: scale } } (loss.windowScales)
   */
  constructor({ engine, desc, runs, windows, scales, stepHz, compareEvery }) {
    Object.assign(this, { engine, desc, runs, windows, scales });
    this.dt = 1 / stepHz;
    this.compareEvery = compareEvery;
  }

  /** Errors of the given windows. details: also the summaries (and the series, if asked). */
  async run(values, indices, { details = false, series = false } = {}) {
    const desc = withUnknowns(this.desc, values);
    const car = await this.engine.createCar(desc, values, { dt: this.dt });
    const out = [];
    try {
      for (const i of indices) {
        const w = this.windows[i];
        const win = { ...w, run: this.runs[w.runId] };
        const rep = replayWindow(car, desc, win, w.channels, { dt: this.dt, compareEvery: this.compareEvery });
        const err = windowErrors(rep, this.scales[w.scenario], this.desc.minSpeed);
        const item = { index: i, loss: err.loss, n: err.n, finite: rep.finite };
        if (details) {
          item.channels = err.channels;
          item.summary = w.summary ? summarise(w.summary, rep) : null;
        }
        if (series) item.series = rep;
        out.push(item);
      }
    } finally {
      car.dispose();
    }
    return out;
  }
}
