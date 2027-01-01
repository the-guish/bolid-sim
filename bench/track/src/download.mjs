// Downloads the recordings from the Stanford Digital Repository, and checks
// them against the sizes and hashes it publishes. What is already there and
// whole is kept.
import { createHash } from 'node:crypto';
import { createReadStream, createWriteStream, existsSync, mkdirSync, renameSync, statSync } from 'node:fs';
import { join } from 'node:path';
import { Transform } from 'node:stream';
import { pipeline } from 'node:stream/promises';

// The repository's own names for its files: date_session_outing_driver_vehicle.
const address = (file) => `https://stacks.stanford.edu/file/hd122pw0365/${file}_03_250lm.csv`;
export const recordingFile = (dir, { id }) => join(dir, `${id}.csv`);

async function sha1(path) {
  const hash = createHash('sha1');
  await pipeline(createReadStream(path), hash);
  return hash.digest('hex');
}

export async function download(recordings, dir, log = () => {}) {
  mkdirSync(dir, { recursive: true });
  await Promise.all(recordings.map(async (recording) => {
    const { id, file, bytes } = recording;
    const path = recordingFile(dir, recording);
    if (existsSync(path) && statSync(path).size === bytes && (await sha1(path)) === recording.sha1) return log(`${id}: already downloaded`);
    log(`${id}: downloading ${Math.round(bytes / 1e6)} MB`);
    const response = await fetch(address(file));
    if (!response.ok) throw new Error(`${address(file)}: ${response.status}`);
    const hash = createHash('sha1');
    const hashed = new Transform({
      transform(chunk, _, done) {
        hash.update(chunk);
        done(null, chunk);
      },
    });
    await pipeline(response.body, hashed, createWriteStream(`${path}.part`));
    const got = hash.digest('hex');
    if (got !== recording.sha1) throw new Error(`${id}: its hash is ${got}, not the published ${recording.sha1}`);
    renameSync(`${path}.part`, path);
    return log(`${id}: downloaded, hash as published`);
  }));
}
