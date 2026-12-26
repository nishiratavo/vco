#!/usr/bin/env python3
"""What KiCad's rule check does not look at: is the layout good for the circuit?
   python3 hardware/scripts/check_pcb.py
Prints track lengths of the sensitive nets, how near switching signals come to them, and how far each supply capacitor is from its chip."""
import contextlib, io, math, os, sys
import pcbnew
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, here)
sys.dont_write_bytecode = True
with contextlib.redirect_stdout(io.StringIO()):
    import build_pcb as B

b = pcbnew.LoadBoard(os.path.join(B.MOD, "vco.kicad_pcb"))
fp = {f.GetReference(): f for f in b.GetFootprints()}
pad = lambda ref, n: next(p for p in fp[ref].Pads() if p.GetNumber() == n)
net = lambda ref, n: pad(ref, n).GetNetname()
xy = lambda v: (v.x / 1e6 - B.OX, v.y / 1e6 - B.OY)
tracks = {}
for t in b.GetTracks():
    tracks.setdefault(t.GetNetname(), []).append(t)

def points(n):
    """copper of a net as points every 0.2 mm: (x, y, layers, half width)"""
    out = []
    for t in tracks.get(n, []):
        a, e = xy(t.GetStart()), xy(t.GetEnd())
        via = t.Type() == pcbnew.PCB_VIA_T
        k = max(1, int(math.dist(a, e) / 0.2))
        out += [(a[0] + (e[0] - a[0]) * i / k, a[1] + (e[1] - a[1]) * i / k, {0, 31} if via else {t.GetLayer()}, t.GetWidth() / 2e6) for i in range(k + 1)]
    return out

sens = {}
for k, o in (("5", 1), ("6", 2)):
    u = f"U{k}01"
    sens[f"OSC{o} integrator sum"] = net(u, "6")
    sens[f"OSC{o} ramp"] = net(u, "7")
    for p in ("2", "9", "13"):
        sens[f"OSC{o} {u}.{p}"] = net(u, p)
for u, p in (("U701", "2"), ("U701", "6"), ("U701", "9"), ("U401", "2"), ("U401", "6"), ("U401", "9"), ("U401", "13"), ("U402", "9"), ("U402", "13")):
    sens[f"{u}.{p}"] = net(u, p)
sens = {k: n for k, n in sens.items() if n not in ("GND", "")}
noisy = sorted({n for n in tracks if any(w in n for w in ("PULSE", "SCL", "SDA", "MUX_S", "LDAC", "RESET", "SYNC", "CHARGE", "PD0", "PD1", "SWCLK", "SWDIO"))} - set(sens.values()))
pts = {n: points(n) for n in set(noisy) | set(sens.values())}
bad = 0
print("sensitive nets: track length, vias, nearest switching signal on the same side (length within 0.5 mm)")
for k, n in sens.items():
    L = sum(t.GetLength() for t in tracks.get(n, []) if t.Type() != pcbnew.PCB_VIA_T) / 1e6
    v = sum(t.Type() == pcbnew.PCB_VIA_T for t in tracks.get(n, []))
    near = []
    for m in noisy:
        d = [min((math.dist(p[:2], q[:2]) - p[3] - q[3] for q in pts[m] if p[2] & q[2]), default=99) for p in pts[n]]
        if d:
            near.append((min(d), m, 0.2 * sum(x < 0.5 for x in d)))
    d, m, run = min(near, default=(99, "-", 0))
    print(f"  {k:22} {n:24} {L:5.1f} mm {v} vias  {d:5.2f} mm to {m}" + (f"; beside: " + ", ".join(f"{a[1]} {a[2]:.1f} mm" for a in near if a[2] >= 1) if any(a[2] >= 1 for a in near) else ""))
print("supply capacitors: distance to the chip pin")
for c, pin in B.NEAR.items():
    u, p = pin.split(".")
    d = min(math.dist(xy(q.GetPosition()), xy(pad(u, p).GetPosition())) for q in fp[c].Pads() if q.GetNetname() == net(u, p))
    flag = "" if d < 6 else "   <-- far"
    bad += d >= 6
    print(f"  {c} - {pin} ({net(u, p)}): {d:.1f} mm{flag}")
print(bad, "capacitors too far")
