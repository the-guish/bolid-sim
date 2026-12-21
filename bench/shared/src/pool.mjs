// A fixed set of worker threads that evaluate parameter sets.
import { Worker } from 'node:worker_threads';

export class Pool {
  static async create(size, workerData) {
    const pool = new Pool();
    pool.workers = [];
    pool.pending = new Map();
    pool.nextId = 0;
    const url = new URL('./worker.mjs', import.meta.url);
    await Promise.all(Array.from({ length: size }, () => new Promise((resolve, reject) => {
      const w = new Worker(url, { workerData });
      w.on('error', reject);
      w.on('message', (msg) => {
        if (msg.ready) { pool.workers.push(w); resolve(); return; }
        const p = pool.pending.get(msg.id);
        pool.pending.delete(msg.id);
        if (msg.error) p.reject(new Error(msg.error));
        else p.resolve(msg.result);
      });
    })));
    pool.idle = pool.workers.slice();
    pool.queue = [];
    return pool;
  }

  /** Evaluate values on the window indices; resolves to the per-window results. */
  run(values, indices, details = false) {
    return new Promise((resolve, reject) => {
      this.queue.push({ values, indices, details, resolve, reject });
      this.#pump();
    });
  }

  #pump() {
    while (this.idle.length && this.queue.length) {
      const w = this.idle.pop();
      const job = this.queue.shift();
      const id = this.nextId++;
      this.pending.set(id, {
        resolve: (r) => { this.idle.push(w); this.#pump(); job.resolve(r); },
        reject: (e) => { this.idle.push(w); this.#pump(); job.reject(e); },
      });
      w.postMessage({ id, values: job.values, indices: job.indices, details: job.details });
    }
  }

  /** One parameter set on many windows, split across the workers. */
  async runSplit(values, indices, details = false) {
    const n = this.workers.length;
    const chunks = Array.from({ length: n }, (_, k) => indices.filter((_, i) => i % n === k)).filter((c) => c.length);
    const parts = await Promise.all(chunks.map((c) => this.run(values, c, details)));
    return parts.flat().sort((a, b) => a.index - b.index);
  }

  async close() {
    await Promise.all(this.workers.map((w) => w.terminate()));
  }
}
