// A reporter for node --test that writes what GitHub shows on a run's page:
// a line that says how it went, then a table with a row for each test that
// failed and a column for each engine. KNOWN_ISSUES=1 words it for
// known-issues.mjs, whose tests are there to fail until they are solved.

const ENGINES = ['bolid-sim', 'bolid-sim-lite'];
const cell = (text) => String(text).replaceAll('|', '\\|').replaceAll('\n', ' ');

export default async function* summary(events) {
  const rows = new Map(); // a test's name without its engine: { engine: { ok, got, expected } }
  for await (const { type, data } of events) {
    if (type !== 'test:pass' && type !== 'test:fail') continue;
    if (data.details?.type === 'suite') continue;
    const engine = ENGINES.find((e) => data.name.startsWith(`${e}: `)) ?? 'both';
    const name = engine === 'both' ? data.name : data.name.slice(engine.length + 2);
    const error = data.details?.error?.cause ?? data.details?.error;
    if (!rows.has(name)) rows.set(name, {});
    rows.get(name)[engine] = { ok: type === 'test:pass', got: error?.actual, expected: error?.expected, message: String(error?.message ?? '').split('\n')[0] };
  }
  const results = [...rows.values()].flatMap((r) => Object.values(r));
  const failed = results.filter((r) => !r.ok).length;
  yield process.env.KNOWN_ISSUES ? known(rows, results.length, failed) : normal(rows, results.length, failed);
}

const shown = (r, text) => (!r ? '' : r.ok ? '✅' : `❌ ${cell(text(r))}`);

function known(rows, total, failed) {
  const open = [...rows.values()].filter((r) => Object.values(r).some((x) => !x.ok)).length;
  const lines = [
    failed ? `## 🔧 Known issues: ${open} of ${rows.size} cases still to solve` : '## ✅ Every known issue is solved',
    '',
    failed ? 'These fail until the engines are fixed. **They were failing before this change**: look at "Engine checks" for what it did.' : `All ${total} pass: make them normal tests.`,
    '',
    '| Issue | Case | Should be | bolid-sim | bolid-sim-lite |',
    '|---|---|---|---|---|',
  ];
  let last = '';
  for (const [name, results] of rows) {
    const [issue, ...rest] = name.split(': ');
    const expected = Object.values(results).find((r) => !r.ok)?.expected ?? '';
    lines.push(`| ${issue === last ? '' : `**${cell(issue)}**`} | ${cell(rest.join(': '))} | ${cell(expected)} | ${ENGINES.map((e) => shown(results[e], (r) => r.got)).join(' | ')} |`);
    last = issue;
  }
  return `${lines.join('\n')}\n`;
}

function normal(rows, total, failed) {
  const lines = [failed ? `## ❌ Engine checks: ${failed} of ${total} failed` : `## ✅ Engine checks: all ${total} passed`, ''];
  if (failed) {
    lines.push('| Test | bolid-sim | bolid-sim-lite | both |', '|---|---|---|---|');
    for (const [name, results] of rows) {
      if (Object.values(results).some((r) => !r.ok)) lines.push(`| ${cell(name)} | ${[...ENGINES, 'both'].map((e) => shown(results[e], (r) => r.message)).join(' | ')} |`);
    }
    lines.push('');
  }
  lines.push('<details><summary>What passes</summary>', '', ...[...rows].filter(([, r]) => Object.values(r).every((x) => x.ok)).map(([name]) => `- ${name}`), '', '</details>');
  return `${lines.join('\n')}\n`;
}
