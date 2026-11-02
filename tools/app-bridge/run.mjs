// Vitro Studio's own CricutLink (src/machine/cricutLink.ts, loaded unmodified
// from the app checkout) talking to this firmware's core running against the
// plant model in real time (build/simport), over a pipe standing in for Web
// Serial. Run from the repo root:  make bridge   (APP=/path/to/app overrides)
import { spawn } from 'node:child_process';
import { fileURLToPath, pathToFileURL } from 'node:url';
import assert from 'node:assert/strict';
import path from 'node:path';

// The app this folder sits in (plotter-app/cricut-firmware), unless APP says otherwise.
const APP = process.env.APP ?? fileURLToPath(new URL('../../../', import.meta.url));
const SIM = path.resolve(process.env.SIM ?? 'build/simport');
const { CricutLink, CancelledError } = await import(pathToFileURL(path.join(APP, 'src/machine/cricutLink.ts')).href);
const { cricutFiles, DEFAULT_CRICUT } = await import(pathToFileURL(path.join(APP, 'src/plot/cricut.ts')).href).catch(() => ({}));

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

/** A Web Serial port whose far end is the simulated Cricut. */
function simPort() {
  let child = null;
  const port = {
    readable: null,
    writable: null,
    getInfo: () => ({ usbVendorId: 0x04d8, usbProductId: 0x000a }),
    async open() {
      child = spawn(SIM, [], { stdio: ['pipe', 'pipe', 'inherit'] });
      port.readable = new ReadableStream({
        start(c) {
          child.stdout.on('data', (d) => { try { c.enqueue(new Uint8Array(d)); } catch { /* closed */ } });
          child.stdout.on('end', () => { try { c.close(); } catch { /* closed */ } });
        },
      });
      port.writable = new WritableStream({
        write: (chunk) => new Promise((res, rej) => child.stdin.write(Buffer.from(chunk), (e) => (e ? rej(e) : res()))),
      });
    },
    async close() { child?.stdin.end(); port.readable = null; port.writable = null; },
  };
  return port;
}

/** A square and a circle, as the Cricut writer lays them out: holder A, homed, pen down, back to the top. */
function job() {
  const g = ['G21', 'G90', 'T0', '$H'];
  const sq = [[50, 50], [100, 50], [100, 100], [50, 100], [50, 50]];
  g.push(`G01X${sq[0][0].toFixed(3)}F2552`, `G01Y${sq[0][1].toFixed(3)}F2552`, 'G01Z-8.500F1500');
  for (const [x, y] of sq.slice(1)) g.push(`G01X${x.toFixed(3)}Y${y.toFixed(3)}F2552`);
  g.push('G01Z-6.500F1500');
  const n = 72;
  g.push('G01X190.000F2552', 'G01Y75.000F2552', 'G01Z-8.500F1500');
  for (let i = 1; i <= n; i++) {
    const a = (2 * Math.PI * i) / n;
    g.push(`G01X${(150 + 40 * Math.cos(a)).toFixed(3)}Y${(75 + 40 * Math.sin(a)).toFixed(3)}F2552`);
  }
  g.push('G01Z0F1500', 'G01Y0F2552');
  return g.join('\n') + '\n';
}

const results = [];
let T0 = Date.now();
const check = async (name, fn) => {
  const t0 = Date.now();
  if (process.env.BRIDGE_TIMES) console.error(`bridge: ${((t0 - T0) / 1000).toFixed(2)} s start: ${name}`);
  try { await fn(); results.push([name, 'ok', Date.now() - t0]); }
  catch (e) { results.push([name, `FAIL ${e.message}`, Date.now() - t0]); }
};

const link = new CricutLink(simPort(), { pollMs: 0 });

await check('connect: status answered, Idle', async () => {
  await link.open();
  assert.equal(link.status.state, 'idle');
});

await check('home (T0, mat to the page top, $H)', async () => {
  await link.home();
  assert.equal(link.status.homed, true);
  assert.equal(link.status.state, 'idle');
});

await check('run a job: square and 72-point circle, pen down', async () => {
  await link.run('square and circle', job());
  assert.equal(link.status.state, 'idle');
  assert.ok(!link.log.some((l) => /refused|doesn.t add up|No planner count|Alarm/.test(l.text)), 'a refusal or a planner count complaint');
});

await check('pause mid-job, resume, finish', async () => {
  const run = link.run('pause test', job());
  await sleep(4000);
  link.pause();
  for (let i = 0; i < 200 && !link.status.job?.paused; i++) await sleep(50);
  assert.equal(link.status.job?.paused, true, 'paused');
  assert.equal(link.status.z, 0, 'tool lifted while paused');
  link.resume();
  await run;
  assert.equal(link.status.state, 'idle');
});

await check('stop mid-job: tool lifted, mat back at the page top', async () => {
  const run = link.run('stop test', job());
  await sleep(5000);
  await link.stop();
  try { await run; assert.fail('the job should have been stopped'); }
  catch (e) { assert.ok(e instanceof CancelledError, `expected CancelledError, got ${e.message}`); }
  assert.equal(link.status.z, 0);
  assert.equal(link.status.mat, 0);
});

await check('jog, then Set page top here (homes where the mat is)', async () => {
  await link.jog(0, 20);
  await link.setTop();
  assert.equal(link.status.mat, 0);
  assert.equal(link.status.state, 'idle');
});

await check('console: $$ answered, $I answered', async () => {
  await link.send('$I');
  await link.send('$$');
  assert.ok(link.log.some((l) => l.dir === 'in' && l.text.startsWith('[VER:')));
  assert.ok(link.log.some((l) => l.dir === 'in' && l.text.startsWith('$100=')));
});

await link.close();

let width = Math.max(...results.map((r) => r[0].length));
for (const [name, res, ms] of results) console.log(`${res === 'ok' ? 'ok  ' : 'FAIL'} ${name.padEnd(width)}  ${(ms / 1000).toFixed(1)} s${res === 'ok' ? '' : '\n     ' + res}`);
const writeFailures = link.log.filter((l) => /Couldn.t write|Reconnecting|unresponsive|isn.t answering/.test(l.text));
console.log(`\nlink log: ${link.log.length} lines kept; write failures or reconnects: ${writeFailures.length}; learnt pace ${link.pace.toFixed(2)}`);
for (const l of link.log.filter((l) => l.dir === 'note').slice(-12)) console.log(`  note: ${l.text}`);
process.exit(results.every((r) => r[1] === 'ok') && writeFailures.length === 0 ? 0 : 1);
