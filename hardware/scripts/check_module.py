"""check_module.py - exports the netlist with kicad-cli and compares every net
with the connections gen_module.py asked for."""
import os, re, subprocess, sys, runpy, collections
here = os.path.dirname(os.path.abspath(__file__))
ns = runpy.run_path(os.path.join(here, "gen_module.py"))
P = ns["P"]
from kisch import pins as libpins

want = collections.defaultdict(set)
for sh in P.sheets:
    for p in sh.parts:
        if p.ref.startswith("#"):
            continue
        for pin in p.pins:
            key = pin.num if pin.num in p.nets else pin.name if pin.name in p.nets else None
            net = p.nets.get(key) if key else None
            if isinstance(net, tuple):
                net = net[0]
            if net:
                want[net].add((p.ref, pin.num))

mod = os.path.join(here, "..", "vco")
net_file = os.path.join(mod, "vco.net")
subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadsexpr", "-o", net_file,
                os.path.join(mod, "vco.kicad_sch")], check=True, capture_output=True)
txt = open(net_file).read()
got = {}
for blk in re.split(r'\(net \(code', txt[txt.find("(nets"):])[1:]:
    name = re.search(r'\(name "([^"]*)"', blk).group(1)
    nodes = {(r, p) for r, p in re.findall(r'\(node \(ref "([^"]+)"\) \(pin "([^"]+)"', blk) if not r.startswith("#")}
    if nodes:
        got[name] = nodes
os.remove(net_file)

bad = 0
by_nodes = {frozenset(v): k for k, v in got.items()}
for net, nodes in sorted(want.items()):
    if frozenset(nodes) not in by_nodes:
        bad += 1
        best = max(got.items(), key=lambda kv: len(kv[1] & nodes))
        print(f"MISMATCH {net}: want {sorted(nodes)}\n   closest {best[0]}: {sorted(best[1])}")
extra = [k for k, v in got.items() if frozenset(v) not in {frozenset(n) for n in want.values()} and not k.startswith("unconnected")]
for k in extra:
    print("UNEXPECTED net", k, sorted(got[k]))
# every symbol pin needs a pad with its number, and every numbered pad a pin
for ref, fp in sorted(P.footprints.items()):
    lib, name = fp.split(":")
    base = os.path.join(mod, "vco.pretty") if lib == "vco" else f"/usr/share/kicad/footprints/{lib}.pretty"
    pads = set(re.findall(r'\(pad "([^"]+)"', open(os.path.join(base, name + ".kicad_mod")).read()))
    sym = {pin.num for sh in P.sheets for p in sh.parts if p.ref == ref for pin in libpins(p.lib_id)}
    if pads != sym:
        bad += 1
        print(f"FOOTPRINT {ref} {fp}: pads {sorted(pads - sym)} have no pin, pins {sorted(sym - pads)} no pad")
n_pins = sum(len(v) for v in want.values())
print(f"{len(want)} nets, {n_pins} pin connections checked, {bad} mismatches, {len(extra)} unexpected, {len(P.footprints)} footprints")
sys.exit(1 if bad or extra else 0)
