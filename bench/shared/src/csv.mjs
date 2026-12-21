// Reads the refgen CSV files (gzip or plain) into columns.
import { readFileSync } from 'node:fs';
import { gunzipSync } from 'node:zlib';

// Columns that hold text rather than numbers.
const TEXT_COLUMNS = new Set(['phase']);

/**
 * Parse a refgen CSV file.
 * @returns {{ names: string[], n: number, col: Record<string, Float64Array>, text: Record<string, string[]> }}
 */
export function readCsv(path) {
  let buf = readFileSync(path);
  if (path.endsWith('.gz')) buf = gunzipSync(buf);
  return parseCsv(buf.toString('latin1'));
}

export function parseCsv(src) {
  let end = src.indexOf('\n');
  const names = src.slice(0, end).trim().split(',');
  const lines = [];
  let pos = end + 1;
  while (pos < src.length) {
    end = src.indexOf('\n', pos);
    if (end < 0) end = src.length;
    if (end > pos) lines.push([pos, end]);
    pos = end + 1;
  }
  const n = lines.length;
  const col = {};
  const text = {};
  for (const name of names) {
    if (TEXT_COLUMNS.has(name)) text[name] = new Array(n);
    else col[name] = new Float64Array(n);
  }
  const targets = names.map((name) => (TEXT_COLUMNS.has(name) ? text[name] : col[name]));
  const isText = names.map((name) => TEXT_COLUMNS.has(name));
  for (let r = 0; r < n; r++) {
    const [a, b] = lines[r];
    let start = a;
    for (let c = 0; c < names.length; c++) {
      let stop = src.indexOf(',', start);
      if (stop < 0 || stop > b) stop = b;
      const field = src.slice(start, stop);
      targets[c][r] = isText[c] ? field.trim() : Number(field);
      start = stop + 1;
    }
  }
  return { names, n, col, text };
}
