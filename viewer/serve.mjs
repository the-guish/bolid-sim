// Serves the viewer to this computer's browser: its page, the baselines,
// the track car, js/bolid.mjs and the two engines' .wasm files, and nothing else of the
// repository.

import { readFile } from 'node:fs/promises';
import { createServer } from 'node:http';
import { extname } from 'node:path';

const ROOT = new URL('../', import.meta.url);
const SERVED = /^\/(viewer\/(index\.html|src\/[\w-]+\.mjs|cars\/track-car\.json|baselines\/(track-car\/)?bolid-sim(-lite)?\.json)|js\/bolid\.mjs|target\/wasm32-unknown-unknown\/release\/bolid_sim(_lite)?\.wasm)$/;
const TYPES = { '.html': 'text/html; charset=utf-8', '.mjs': 'text/javascript; charset=utf-8', '.wasm': 'application/wasm', '.json': 'application/json' };

export const server = createServer(async (request, response) => {
  const path = request.url.replace(/\?.*$/, '');
  if (path === '/' || path === '/viewer/') return response.writeHead(302, { location: '/viewer/index.html' }).end();
  if (!SERVED.test(path)) return response.writeHead(404).end('Not here');
  try {
    const body = await readFile(new URL(`.${path}`, ROOT));
    return response.writeHead(200, { 'content-type': TYPES[extname(path)], 'cache-control': 'no-store' }).end(body);
  } catch {
    return response.writeHead(404).end('Not built yet: npm start builds the engines');
  }
});

if (process.argv[1] && import.meta.filename === process.argv[1]) {
  const port = Number(process.env.PORT ?? 8123);
  // To this computer only, unless HOST says otherwise (the Dockerfile's does).
  server.listen(port, process.env.HOST ?? '127.0.0.1', () => console.log(`http://localhost:${port}/`));
}
