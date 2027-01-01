// What the engines are known to get wrong, as tests that fail until it is
// solved (npm run known-issues). They are not in npm test, so that a failure
// there is always something new. Each issue is described in ../README.md,
// "Known issues".

import assert from 'node:assert/strict';
import { test } from 'node:test';
import { loadEngine } from '../../js/bolid.mjs';
import { ENGINES, wasm } from '../baseline.mjs';
import { defaults, SCENARIOS } from '../src/scenarios.mjs';
import { Stage } from '../src/stage.mjs';

const ISSUES = {
  'Piles of blocks slide': [
    ['tower', { blocks: '3', share: '0.8' }, { seconds: 40 }],
    ['tower', { blocks: '3', share: '0.9' }, { seconds: 40 }],
    ['tower', { blocks: '3', share: '0.97' }, { seconds: 40 }],
    ['tower', { blocks: '5', share: '0' }, { seconds: 40 }],
    ['tower', { blocks: '5', share: '0.8' }, { seconds: 40 }],
    ['tower', { blocks: '5', share: '0.9' }, { seconds: 40 }],
    ['tower', { blocks: '5', share: '0.97' }, { seconds: 40 }],
  ],
  'Collisions close together are lost': [
    ['pi', { ratio: '10000' }],
    ['cannon', { gap: '0.001' }],
  ],
  'Long tumbling drifts': [['flip', {}]],
  'Brakes are weak': [['brakes', {}]],
  'A stopped car creeps': [['stop', { grip: '0.8', speed: '25' }, { rate: 60 }]],
};

for (const name of ENGINES) {
  const engine = await loadEngine(wasm(name));
  for (const [issue, cases] of Object.entries(ISSUES)) {
    for (const [id, options, { rate = 240, seconds } = {}] of cases) {
      const scenario = SCENARIOS.find((s) => s.id === id);
      const chosen = Object.entries(options).map(([key, value]) => `${scenario.options[key].label.toLowerCase()} ${scenario.options[key].choices.find(([v]) => v === value)[1]}`);
      test(`${name}: ${issue}: ${[scenario.title, ...chosen, `${rate} steps/s`].join(', ')}`, () => {
        const stage = new Stage(engine, 1 / rate);
        const run = scenario.build(stage, { ...defaults(scenario), ...options });
        for (let i = Math.round((seconds ?? scenario.seconds) * rate); i > 0; i--) {
          stage.step();
          run.after?.();
        }
        const { what, expected, got, ok } = run.reading();
        stage.free();
        // (the two values are for github-summary.mjs)
        if (!ok) throw new assert.AssertionError({ message: `Known issue, to solve (viewer/README.md): ${what}: ${got}, not ${expected}`, actual: String(got), expected: String(expected) });
      });
    }
  }
}
