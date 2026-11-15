#!/usr/bin/env python3
"""
Reads the firmware's recordings of its control loop ($TR, see core/scope.h) out of the
bridge's out.log (or anything holding the [TR:...] lines) and says what each motor did:
how much it was moving, resting in its deadband or let go, its following error and drive,
and the strongest tones in its drive and error (a buzz shows up there as a peak).

    python3 scope.py [out.log] [--all] [--csv FILE] [--plot FILE.png] [--from SECONDS]

The most recent recording by default, every one with --all. Needs numpy; matplotlib for --plot.
"""
import argparse
import re
import sys

import numpy as np

NAMES = ["X", "Y", "holder A", "holder B"]
STATES = ["Idle", "Run", "Hold", "Home", "Alarm", "Load", "Stop", "OpenLoop", "Frozen", "Off"]
HEAD = re.compile(r"\[TR:mask=(\d+),every=(\d+),hz=(\d+),n=(\d+),words=(\d+),cpm=([0-9./]+)\]")


def recordings(text):
    """Every complete recording in the text, oldest first."""
    out = []
    for m in HEAD.finditer(text):
        mask, every, hz, n, words = (int(m.group(i)) for i in range(1, 6))
        cpm = [float(c) for c in m.group(6).split("/")]
        end = text.find("[TR:end,sum=", m.end())
        if end < 0:
            continue
        body = text[m.end():end]
        hexes = "".join(re.findall(r"\[TRD:([0-9A-F]*)\]", body))
        w = np.array([int(hexes[i:i + 4], 16) for i in range(0, len(hexes), 4)], dtype=np.uint16)
        want = int(text[end + 12:end + 16], 16)
        ok = len(w) == words and (int(w.sum(dtype=np.uint64)) & 0xFFFF) == want
        # the time the header was logged, if the bridge put one in front of it
        line0 = text.rfind("\n", 0, m.start()) + 1
        t = re.match(r"(\d\d:\d\d:\d\d\.\d+)", text[line0:m.start()])
        out.append(dict(mask=mask, every=every, hz=hz, n=n, cpm=cpm, words=w, ok=ok,
                        when=t.group(1) if t else "?"))
    return out


def decode(r):
    motors = [m for m in range(4) if (r["mask"] >> m) & 1]
    per = 1 + 2 * len(motors)
    w = r["words"][: (len(r["words"]) // per) * per].reshape(-1, per)
    flags = w[:, 0].astype(np.int64)
    dt = r["every"] / r["hz"]
    t = np.arange(len(w)) * dt
    ch = {}
    for i, m in enumerate(motors):
        e = w[:, 1 + 2 * i].view(np.int16).astype(float) / 16.0 / r["cpm"][i]      # mm
        u = w[:, 2 + 2 * i].view(np.int16).astype(float) * 100.0 / 32767.0          # %
        ch[m] = dict(e=e, u=u, moving=(flags >> m) & 1, db=(flags >> (4 + m)) & 1,
                     let=(flags >> (8 + m)) & 1, cpm=r["cpm"][i])
    return t, flags >> 12, ch, dt


def tones(x, dt, lo=8.0, top=3):
    """The strongest tones in x (its mean taken off), above lo Hz: [(Hz, amplitude)]."""
    if len(x) < 32:
        return []
    x = x - x.mean()
    win = np.hanning(len(x))
    spec = np.abs(np.fft.rfft(x * win)) * 2 / win.sum()
    f = np.fft.rfftfreq(len(x), dt)
    spec[f < lo] = 0
    peaks = []
    for i in np.argsort(spec)[::-1]:
        if spec[i] <= 0 or len(peaks) >= top:
            break
        if all(abs(f[i] - p[0]) > 3 * (f[1] - f[0]) + 2 for p in peaks):
            peaks.append((float(f[i]), float(spec[i])))
    return peaks


def runs(b):
    """How many times a 0/1 series turns on."""
    b = np.asarray(b, dtype=np.int64)
    return int(((b[1:] == 1) & (b[:-1] == 0)).sum()) if len(b) > 1 else 0


def report(r, args):
    t, state, ch, dt = decode(r)
    if args.start:
        keep = t >= args.start
        t, state = t[keep], state[keep]
        for c in ch.values():
            for k in ("e", "u", "moving", "db", "let"):
                c[k] = c[k][keep]
    dur = len(t) * dt
    sts = ", ".join(f"{STATES[s] if s < len(STATES) else s} {100 * (state == s).mean():.0f} %"
                    for s in np.unique(state))
    print(f"Recording at {r['when']}: {len(t)} samples, {dur:.3f} s at {1 / dt:.0f} Hz"
          f"{'' if r['ok'] else '  (INCOMPLETE OR DAMAGED: words or sum do not match)'}; {sts}")
    for m, c in ch.items():
        e, u = c["e"], c["u"]
        um = 1000 * e
        print(f"  {NAMES[m]}: moving {100 * c['moving'].mean():.0f} %, in deadband {100 * c['db'].mean():.0f} %"
              f" (entered {runs(c['db'])} times), let go {100 * c['let'].mean():.0f} % (let go {runs(c['let'])} times)")
        print(f"    error   mean {um.mean():+8.1f} um  rms {np.sqrt((um ** 2).mean()):7.1f}  "
              f"min {um.min():+8.1f}  max {um.max():+8.1f}   ({1000 / c['cpm']:.1f} um a count)")
        ac = u - u.mean()
        print(f"    drive   mean {u.mean():+7.2f} %   rms of the swing {np.sqrt((ac ** 2).mean()):5.2f}  "
              f"min {u.min():+7.2f}  max {u.max():+7.2f}   sign changes {int((np.diff(np.sign(u)) != 0).sum())}")
        tu = tones(u, dt)
        te = tones(um, dt)
        if tu:
            print("    tones in the drive: " + ", ".join(f"{fz:.1f} Hz ({a:.2f} %)" for fz, a in tu))
        if te:
            print("    tones in the error: " + ", ".join(f"{fz:.1f} Hz ({a:.2f} um)" for fz, a in te))
    if args.csv:
        cols = ["t", "state"] + [f"{NAMES[m]} {k}" for m in ch for k in ("err_um", "drive_pct", "moving", "deadband", "letgo")]
        data = [t, state] + [v for m in ch for v in (1000 * ch[m]["e"], ch[m]["u"], ch[m]["moving"], ch[m]["db"], ch[m]["let"])]
        np.savetxt(args.csv, np.column_stack(data), delimiter=",", header=",".join(cols), comments="", fmt="%.6g")
        print(f"  written: {args.csv}")
    if args.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(len(ch), 2, figsize=(14, 3.2 * len(ch)), squeeze=False)
        for row, (m, c) in enumerate(ch.items()):
            a, b = axs[row]
            a.plot(t, 1000 * c["e"], lw=0.7, color="#1f5fa8")
            a.set_ylabel(f"{NAMES[m]} error, um", color="#1f5fa8")
            a2 = a.twinx()
            a2.plot(t, c["u"], lw=0.7, color="#c0392b")
            a2.set_ylabel("drive, %", color="#c0392b")
            a.set_xlabel("s")
            for k, col in (("db", "#2ecc71"), ("let", "#f39c12")):
                on = c[k] > 0
                if on.any():
                    a.fill_between(t, 0, 1, where=on, transform=a.get_xaxis_transform(), color=col, alpha=0.15, lw=0)
            x = c["u"] - c["u"].mean()
            win = np.hanning(len(x))
            spec = np.abs(np.fft.rfft(x * win)) * 2 / win.sum()
            f = np.fft.rfftfreq(len(x), dt)
            b.semilogy(f[1:], spec[1:] + 1e-4, lw=0.7, color="#c0392b")
            b.set_xlabel("Hz")
            b.set_ylabel(f"{NAMES[m]} drive swing, %")
            b.set_xlim(0, min(500, f[-1]))
        fig.tight_layout()
        fig.savefig(args.plot, dpi=110)
        print(f"  written: {args.plot}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", nargs="?", default="out.log")
    ap.add_argument("--all", action="store_true", help="every recording, not just the last")
    ap.add_argument("--csv", help="write the (last) recording's samples here")
    ap.add_argument("--plot", help="draw the (last) recording here (needs matplotlib)")
    ap.add_argument("--from", dest="start", type=float, default=0.0, help="skip the first SECONDS")
    args = ap.parse_args()
    text = open(args.log, encoding="utf-8", errors="replace").read()
    recs = recordings(text)
    if not recs:
        sys.exit("no complete recording ([TR:mask=...] through [TR:end...]) in " + args.log)
    for i, r in enumerate(recs if args.all else recs[-1:]):
        last = i == len(recs) - 1 or not args.all
        a = argparse.Namespace(**vars(args))
        if not last:
            a.csv = a.plot = None
        report(r, a)


if __name__ == "__main__":
    main()
