// Vitro Studio's Stickers tab, its machine side, against this firmware on the
// simulated Cricut (build/simport): moves and jogs past the carriage's travel
// are refused before anything is sent, a jog stops at the end, where() reads
// the encoders, four marks found on a sheet laid out of square give a
// projective fit that puts every cut where the print is, and the cut runs to
// the end without an alarm, as does a check cross cut on a mark. Run from the
// repo root:  make bridge-stickers
import { spawn } from 'node:child_process';
import { fileURLToPath, pathToFileURL } from 'node:url';
import path from 'node:path';

const APP = process.env.APP ?? fileURLToPath(new URL('../../../', import.meta.url));
const SIM = path.resolve(process.env.SIM ?? 'build/simport');
const { CricutLink, X_TRAVEL, clampToReach } = await import(pathToFileURL(path.join(APP, 'src/machine/cricutLink.ts')).href);
const st = await import(pathToFileURL(path.join(APP, 'src/plot/stickers.ts')).href);
const sensor = await import(pathToFileURL(path.join(APP, 'src/machine/sensor.ts')).href);
const rt = await import(pathToFileURL(path.join(APP, 'src/plot/registrationTest.ts')).href);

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

let failed = 0;
const ok = (c, m) => { console.log(`${c ? '  ✓' : '  ✗'} ${m}`); if (!c) failed++; };
const refused = async (p) => { try { await p; return null; } catch (e) { return String(e.message); } };

const link = new CricutLink(simPort(), { pollMs: 0 });
await link.open();
ok(link.servo, `firmware answers as vitro-servo (${link.status.firmware})`);
await link.home();
await link.tool(1, 0);

// Travel: nothing past either end, or off the mat, is sent.
let e = await refused(link.moveTo(-353, 120));
ok(e && /past the carriage/.test(e), `a move to X -353 is refused: ${e}`);
e = await refused(link.moveTo(X_TRAVEL + 5, 120));
ok(e && /past the carriage/.test(e), `a move to X ${X_TRAVEL + 5} is refused`);
await link.moveTo(3, 20);
await link.jog(-5, 0);
let w = await link.where();
ok(link.xMin === -0.5 && Math.abs(w.x - link.xMin) < 0.05, `a 5 mm jog left from X 3 stops at the end, half the pull-off left of X0: X ${w.x.toFixed(3)}`);
e = await refused(link.jog(-5, 0));
ok(e && /left end/.test(e), `the next jog left is refused: ${e}`);

// where() reads the encoders.
await link.moveTo(100, 50);
w = await link.where();
ok(Math.abs(w.x - 100) < 0.05 && Math.abs(w.y - 50) < 0.05, `moveTo(100, 50), then where(): ${w.x.toFixed(3)}, ${w.y.toFixed(3)}`);

// A sheet of discs, printed and laid on the mat turned, stretched across and out of square.
const MM = 0.1, W = 900, H = 900;
const a = new Uint8Array(W * H);
for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) if (Math.hypot((x + 0.5) * MM - 45, (y + 0.5) * MM - 45) <= 40) a[y * W + x] = 255;
const outline = st.stickerOutline(a, W, H, MM, { margin: 2 });
const sheet = st.layoutSheet(outline, { width: 90, height: 90 }, { edge: 3.175, gap: 3, turn: 'auto' });
const cuts = st.sheetCuts(outline, 90, sheet);
const want = sheet.marks;
ok(want && want.length === 4, `four marks placed: ${want.map((p) => `(${p.x.toFixed(1)}, ${p.y.toFixed(1)})`).join(' ')}`);
const t = (0.4 * Math.PI) / 180, k = (0.2 * Math.PI) / 180;
const truth = (p) => { const x = 1.003 * (p.x + Math.tan(k) * p.y), y = p.y; return { x: 12 + Math.cos(t) * x - Math.sin(t) * y, y: 3 + Math.sin(t) * x + Math.cos(t) * y }; };
const found = [];
for (const m of want) { const q = truth(m); await link.moveTo(q.x, q.y); found.push(await link.where()); }
const fit = st.fitMarks(want, found);
ok(fit.kind === 'projective' && Math.abs(fit.turnDeg - 0.4) < 0.02 && Math.abs(fit.scaleX - 1.003) < 0.0005 && Math.abs(Math.abs(fit.skewDeg) - 0.2) < 0.02,
  `fit from ${fit.used} marks (${fit.kind}): turned ${fit.turnDeg.toFixed(3)}°, ${fit.scaleX.toFixed(5)} across, ${fit.scaleY.toFixed(5)} down, ${fit.skewDeg.toFixed(3)}° out of square`);
let worst = 0;
for (const loop of cuts) for (const p of loop) { const q = fit.map(p), r = truth(p); worst = Math.max(worst, Math.hypot(q.x - r.x, q.y - r.y)); }
ok(worst < 0.1, `every cut point within ${worst.toFixed(3)} mm of where the print puts it`);

// Check: a small cross cut on the top-left mark where it was recorded, then back over it.
const settings = { kissDepth: 2.5, firmware: 'vitro-servo', axisTravel: false, feed: 3000 };
await link.tool(1, 0);
await link.run('Check: top-left mark', st.markCheckJob(found[0], settings, 'kiss'));
ok(link.status.state === 'idle' && !link.log.some((l) => /alarm/i.test(l.text)), 'a check cross cut on the top-left mark, without an alarm');
await link.moveTo(found[0].x, found[0].y);
w = await link.where();
ok(Math.hypot(w.x - found[0].x, w.y - found[0].y) < 0.05, `back over the mark after the check: ${w.x.toFixed(3)}, ${w.y.toFixed(3)}`);

// A cut that reaches just left of X0 (the author's sheet: X -0.226) runs, and one that reaches
// past the end is cut along it, without an alarm.
await link.tool(1, 0);
await link.run('Left edge', 'G21\nG90\nT1\nG01X5Y30F3000\nG01X-0.226Y30F3000\nG01X5Y31F3000');
w = await link.where();
ok(link.status.state === 'idle' && Math.abs(w.x - 5) < 0.05, 'a job reaching X -0.226 runs');
const past = clampToReach('G21\nG90\nT1\nG01X5Y30F3000\nG01X-2.5Y30F3000\nG01X5Y31F3000', link.xMin);
await link.run('Past the left end', past.gcode);
ok(past.lines === 1 && link.status.state === 'idle' && !link.log.some((l) => /alarm/i.test(l.text)), `one reaching X -2.5 is cut along the end (X ${link.xMin}), no alarm`);

const gcode = st.stickerJob(cuts, fit, settings, 'kiss');
await link.tool(1, 0);
const t0 = Date.now();
await link.run(`Stickers (${cuts.length})`, gcode);
ok(link.status.state === 'idle', `cut ${cuts.length} outlines (${gcode.split('\n').length} lines) in ${((Date.now() - t0) / 1000).toFixed(1)} s`);
ok(!link.log.some((l) => /alarm/i.test(l.text)), 'no alarms');
// The carriage's sensor (simport's: the registration test's four squares, the page's corner at
// blade X -3.4, Y -3.6, the sensor 24.8 across and 0.6 down from the blade): Studio's scan finds
// each square to a few hundredths, the first from a guess 3 mm off, and the test cuts.
ok(link.hasSensor, `the firmware has the sensor's commands (vitro-servo ${link.version?.join('.')})`);
const test = rt.registrationTest({ width: 215.9, height: 279.4 });
const sensorAt = { x: 24.8, y: 0.6 };
const blade = (p) => ({ x: p.x - 3.4, y: p.y - 3.6 });
const got = [];
let worstMark = 0;
const t1 = Date.now();
for (let k = 0; k < 4; k++) {
  const w = test.marks[k];
  const b = k === 0 ? { x: blade(w).x + 3, y: blade(w).y - 2 } : { x: got[0].x + w.x - test.marks[0].x, y: got[0].y + w.y - test.marks[0].y };
  const r = await sensor.scanMark(link.sense.bind(link), { x: b.x + sensorAt.x, y: b.y + sensorAt.y }, k === 0 ? 12 : 3);
  got.push({ x: r.at.x - sensorAt.x, y: r.at.y - sensorAt.y });
  worstMark = Math.max(worstMark, Math.hypot(got[k].x - blade(w).x, got[k].y - blade(w).y));
}
await link.light(false);
ok(worstMark < 0.05, `four squares scanned in ${((Date.now() - t1) / 1000).toFixed(0)} s, each within ${worstMark.toFixed(3)} mm of where it is`);
const tfit = st.fitMarks(test.marks, got);
const tjob = st.stickerJob(test.cuts, tfit, settings, 'kiss');
await link.tool(1, 0);
await link.run('Registration test', tjob);
ok(link.status.state === 'idle' && !link.log.some((l) => /alarm/i.test(l.text)), `the registration test cut: ${test.cuts.length} ticks, no alarm`);

await link.close();
console.log(failed ? `${failed} failed` : 'all passed');
process.exit(failed ? 1 : 0);
