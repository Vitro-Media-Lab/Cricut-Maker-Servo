#!/usr/bin/env python3
"""
Reads the firmware's sensor recordings ($SR, see core/sensrec.h) out of the bridge's out.log:
each sample's time, the carriage's X and Y (mm), and the three values read (green, red, blue
for the ISL29125 at 0x44 read from register 09).

    python3 sensor.py [out.log] [--csv FILE] [--all]

Prints a summary (and the samples with --csv). Needs numpy.
"""
import argparse
import re
import sys

import numpy as np

HEAD = re.compile(r"\[SR:n=(\d+),every=(\d+),words=(\d+)\]")


def recordings(text):
    out = []
    for m in HEAD.finditer(text):
        n, every, words = (int(m.group(i)) for i in range(1, 4))
        end = text.find("[SR:end,sum=", m.end())
        if end < 0:
            continue
        hexes = "".join(re.findall(r"\[SRD:([0-9A-F]*)\]", text[m.end():end]))
        w = np.array([int(hexes[i:i + 4], 16) for i in range(0, len(hexes), 4)], dtype=np.uint16)
        tail = re.match(r"\[SR:end,sum=([0-9A-F]{4}),misses=(\d+)\]", text[end:])
        ok = len(w) == words and tail and (int(w.sum(dtype=np.uint64)) & 0xFFFF) == int(tail.group(1), 16)
        w = w[: (len(w) // 8) * 8].reshape(-1, 8).astype(np.int64)
        x = (w[:, 1] | (w[:, 2] << 16)).astype(np.uint32).view(np.int32) / 1000.0
        y = (w[:, 3] | (w[:, 4] << 16)).astype(np.uint32).view(np.int32) / 1000.0
        out.append(dict(t=w[:, 0], x=x, y=y, v=w[:, 5:8], ok=ok, misses=int(tail.group(2)) if tail else -1, every=every))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", nargs="?", default="out.log")
    ap.add_argument("--csv")
    ap.add_argument("--all", action="store_true")
    a = ap.parse_args()
    recs = recordings(open(a.log, encoding="utf-8", errors="replace").read())
    if not recs:
        sys.exit("no complete sensor recording in " + a.log)
    for r in recs if a.all else recs[-1:]:
        v = r["v"]
        good = (v != 0xFFFF).all(axis=1)
        print(f"{len(v)} samples over {r['t'][-1] / 1000:.2f} s, every {r['every']} ms, {r['misses']} failed reads"
              f"{'' if r['ok'] else ' (INCOMPLETE OR DAMAGED)'}; X {r['x'].min():.3f} to {r['x'].max():.3f}, Y {r['y'].min():.3f} to {r['y'].max():.3f} mm")
        for i, name in enumerate(("green", "red", "blue")):
            c = v[good, i]
            if len(c):
                print(f"  {name:5s} min {c.min():6d}  max {c.max():6d}  mean {c.mean():9.1f}")
    if a.csv:
        r = recs[-1]
        np.savetxt(a.csv, np.column_stack([r["t"], r["x"], r["y"], r["v"]]), delimiter=",", header="ms,x_mm,y_mm,green,red,blue", comments="", fmt="%.6g")
        print("written:", a.csv)


if __name__ == "__main__":
    main()
