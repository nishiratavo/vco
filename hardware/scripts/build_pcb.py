#!/usr/bin/env python3
"""build_pcb.py - lays out the board from the schematic: place, route, pour ground, run KiCad's checks.

    python3 hardware/scripts/build_pcb.py            (PLACE=30 SECS=60 seconds by default)
    STAGE=place python3 hardware/scripts/build_pcb.py    placement only
    STAGE=finish python3 hardware/scripts/build_pcb.py   route what the saved layout.json still misses
    STAGE=draw python3 hardware/scripts/build_pcb.py     draw the saved layout.json again (labels, pours, rules)

Writes hardware/vco/vco.kicad_pcb: one board, controls on the front, everything else on the back. Once the
board is edited in KiCad, stop using this: it overwrites the edits. Coordinates are mm seen from the front,
from the board's top left corner, which is at (0.13, 12) on the panel. Based on the mixer project's build_pcb.py.
"""
import contextlib, io, json, math, os, re, runpy, subprocess, sys, tempfile
import pcbnew

here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, here)
from kisch import parse
import paper_panel as panel

MOD = os.path.join(here, "..", "vco")
LIB = "/usr/share/kicad/footprints"
W, H = 60.4, 99.5
PX, PY = (panel.W - W) / 2, 12.0             # board corner on the panel
OX, OY = 40.0, 40.0                          # where the board sits on the drawing sheet
RULES = {                       # JLCPCB's limit for 2 layers, 1 oz (same table as in the mixer project)
    "min_track_width": 0.2,     # 0.10
    "min_clearance": 0.15,      # 0.10; the mixer has 0.2, too wide between the pins of the MCU and the DAC
    "min_via_diameter": 0.7,    # 0.25
    "min_through_hole_diameter": 0.3,   # 0.15
    "min_via_annular_width": 0.2,       # 0.18, 0.25 recommended
    "min_hole_to_hole": 0.5,    # 0.45
    "min_hole_clearance": 0.35,         # 0.28, 0.35 recommended
    "min_copper_edge_clearance": 0.4,   # 0.20
    "min_silk_clearance": 0.15,         # 0.15
    "min_text_height": 1.0,     # 1.0
    "min_text_thickness": 0.15,         # 0.15
    "min_resolved_spokes": 1,   # ground pads also have a track
}
VIA, VIA_HOLE, TRACK = 0.7, 0.3, 0.2
mm = pcbnew.FromMM

def find(node, key):
    return [x for x in node if isinstance(x, list) and x and x[0] == key]

def load():
    with tempfile.TemporaryDirectory() as tmp:
        f = os.path.join(tmp, "net")
        subprocess.run(["kicad-cli", "sch", "export", "netlist", "-o", f, os.path.join(MOD, "vco.kicad_sch")], check=True, capture_output=True)
        t = parse(open(f).read())
    if t and t[0] != "export":
        t = t[0]
    comps, paths, pins = {}, {}, {}
    for c in find(find(t, "components")[0], "comp"):
        ref = str(find(c, "ref")[0][1])
        comps[ref] = (str(find(c, "value")[0][1]), str(find(c, "footprint")[0][1]))
        paths[ref] = str(find(find(c, "sheetpath")[0], "tstamps")[0][1]) + str(find(c, "tstamps")[0][1])
    for n in find(find(t, "nets")[0], "net"):
        for x in find(n, "node"):
            pins[str(find(x, "ref")[0][1]), str(find(x, "pin")[0][1])] = str(find(n, "name")[0][1])
    return comps, pins, paths

SENSITIVE = {"U501": ("2", "6", "7", "9", "13"), "U601": ("2", "6", "7", "9", "13"), "U701": ("2", "6", "9"),
             "U401": ("2", "6", "9", "13"), "U402": ("9", "13")}         # summing nodes and ramps
SWITCHING = ("PULSE", "SCL", "SDA", "MUX_S", "LDAC", "RESET", "SYNC", "CHARGE", "NRST")

class Board:
    def __init__(self):
        self.comps, self.pins, self.paths = load()
        self.path = os.path.join(MOD, "vco.kicad_pcb")
        self.b = pcbnew.CreateEmptyBoard()
        self.fp, self.nets, self.label = {}, {}, {}
        for ref in self.comps:
            self.add(ref)
        wide = {self.pins[r, p] for r, p in (("J101", "1"), ("J101", "9"), ("D101", "1"), ("D102", "2"))}
        self.width = {**{n: 0.5 for n in wide | {"+12V", "-12V", "+5V"}}, "+3.3VA": 0.3}     # GND and +3V3 must fit between the DAC's pins; ground is poured as well

    def net(self, name):
        if name not in self.nets:
            self.nets[name] = pcbnew.NETINFO_ITEM(self.b, name)
            self.b.Add(self.nets[name])
        return self.nets[name]

    def add(self, ref):
        value, fp = self.comps[ref]
        lib, item = fp.split(":")
        f = pcbnew.FootprintLoad(os.path.join(MOD, "vco.pretty") if lib == "vco" else f"{LIB}/{lib}.pretty", item)
        f.SetReference(ref)
        f.SetValue(value)
        f.SetFPID(pcbnew.LIB_ID(lib, item))
        f.SetPath(pcbnew.KIID_PATH(self.paths[ref]))     # lets KiCad match it with its symbol
        self.b.Add(f)
        for p in f.Pads():
            net = self.pins.get((ref, p.GetNumber()))
            if net:
                p.SetNet(self.net(net))
        self.fp[ref] = f

    def put(self, ref, x, y, rot=0, at=None, back=False):
        """Put the footprint's point 'at' (default: the middle of its pads) at x, y."""
        f = self.fp[ref]
        f.SetPosition(pcbnew.VECTOR2I(0, 0))
        f.SetOrientationDegrees(0)
        if back != f.IsFlipped():
            f.Flip(pcbnew.VECTOR2I(0, 0), True)
            f.SetOrientationDegrees(0)
        if at is None:
            ps = [p.GetPosition() for p in f.Pads()]
            at = ((min(p.x for p in ps) + max(p.x for p in ps)) / 2e6, (min(p.y for p in ps) + max(p.y for p in ps)) / 2e6)
        a = math.radians(rot)
        ax, ay = at[0] * math.cos(a) + at[1] * math.sin(a), -at[0] * math.sin(a) + at[1] * math.cos(a)
        f.SetOrientationDegrees(f.GetOrientationDegrees() + rot)
        f.SetPosition(pcbnew.VECTOR2I(mm(OX + x - ax), mm(OY + y - ay)))

    def pad_xy(self, ref, n):
        p = self.fp[ref].FindPadByNumber(n).GetPosition()
        return p.x / 1e6 - OX, p.y / 1e6 - OY

    def text(self, s, x, y, size=1.0, back=False, rot=0):
        t = pcbnew.PCB_TEXT(self.b)
        t.SetText(s)
        t.SetPosition(pcbnew.VECTOR2I(mm(OX + x), mm(OY + y)))
        t.SetTextSize(pcbnew.VECTOR2I(mm(size), mm(size)))
        t.SetTextThickness(mm(max(0.15, size * 0.15)))
        t.SetTextAngleDegrees(rot)
        t.SetLayer(pcbnew.B_SilkS if back else pcbnew.F_SilkS)
        t.SetMirrored(back)
        self.b.Add(t)

    def ref_at(self, ref, x, y, rot=0):
        t = self.fp[ref].Reference()
        t.SetPosition(pcbnew.VECTOR2I(mm(OX + x), mm(OY + y)))
        t.SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(1)))
        t.SetTextThickness(mm(0.15))
        t.SetTextAngleDegrees(rot)
        t.SetKeepUpright(True)

    def keepouts(self):
        """Circles in the jack footprints where the plug may touch the board: no copper there."""
        for f in self.fp.values():
            for z in f.Zones():
                b = z.GetBoundingBox()
                c = b.GetCenter()
                yield c.x / 1e6 - OX, c.y / 1e6 - OY, b.GetWidth() / 2e6

    # ---- routing
    def kinds(self):
        """nets that pick up noise, and nets that make it"""
        sens = {self.pins[u, p] for u, ps in SENSITIVE.items() for p in ps} - {"GND"}
        noisy = {n for n in self.nets if any(w in n for w in SWITCHING)} | {self.pins["U201", p] for p in ("5", "6", "30", "31", "34", "37")}
        return sens, noisy - sens

    def route_input(self):
        ids = {n: i for i, n in enumerate(sorted(self.nets))}
        names = {i: n for n, i in ids.items()}
        out = [f"board {W} {H}", f"rule {RULES['min_clearance']} {RULES['min_copper_edge_clearance']} {VIA / 2} {VIA_HOLE / 2} {RULES['min_hole_to_hole']}"]
        out += [f"net {i} {self.width.get(n, TRACK) / 2}" for n, i in ids.items()]
        sens, noisy = self.kinds()
        out += [f"kind {ids[n]} {1 if n in sens else 2}" for n in sorted(sens | noisy)]
        for f in self.fp.values():
            for p in f.Pads():
                c, s = p.GetPosition(), p.GetSize()
                hole = max(p.GetDrillSize().x, p.GetDrillSize().y) / 2e6
                x, y = c.x / 1e6 - OX, c.y / 1e6 - OY
                if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                    out.append(f"pad -1 3 c {x} {y} 0 0 0 {hole}")
                    continue
                layers = (1 if p.IsOnLayer(pcbnew.F_Cu) else 0) | (2 if p.IsOnLayer(pcbnew.B_Cu) else 0)
                if not layers:          # paste-only parts of a tab
                    continue
                kind = {pcbnew.PAD_SHAPE_CIRCLE: "c", pcbnew.PAD_SHAPE_OVAL: "o"}.get(p.GetShape(), "r")
                out.append(f"pad {ids.get(p.GetNetname(), -1)} {layers} {kind} {x} {y} {s.x / 2e6} {s.y / 2e6} {p.GetOrientation().AsRadians()} {hole}")
        out += [f"pad -1 3 c {x} {y} 0 0 0 {r}" for x, y, r in self.keepouts()]
        return "\n".join(out)

    def draw(self, lines):
        """add the router's tracks and vias; returns the nets it could not finish"""
        names = dict(enumerate(sorted(self.nets)))
        failed = []
        for line in lines:
            k, *v = line.split()
            net = names[int(v[0])]
            if k == "failed":
                failed.append(net)
                continue
            if k == "via":
                t = pcbnew.PCB_VIA(self.b)
                t.SetDrill(mm(VIA_HOLE))
                t.SetWidth(mm(VIA))
                t.SetPosition(pcbnew.VECTOR2I(mm(OX + float(v[1])), mm(OY + float(v[2]))))
            else:
                t = pcbnew.PCB_TRACK(self.b)
                t.SetWidth(mm(self.width.get(net, TRACK)))
                t.SetLayer(pcbnew.B_Cu if v[1] == "1" else pcbnew.F_Cu)
                a = [mm(o + float(z)) for o, z in zip((OX, OY, OX, OY), v[2:])]
                t.SetStart(pcbnew.VECTOR2I(a[0], a[1]))
                t.SetEnd(pcbnew.VECTOR2I(a[2], a[3]))
            t.SetNet(self.nets[net])
            self.b.Add(t)
        return failed

    def pour(self):
        for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
            z = pcbnew.ZONE(self.b)
            z.SetLayer(layer)
            z.SetNet(self.nets["GND"])
            o = z.Outline()
            o.NewOutline()
            for x, y in ((0.5, 0.5), (W - 0.5, 0.5), (W - 0.5, H - 0.5), (0.5, H - 0.5)):
                o.Append(mm(OX + x), mm(OY + y))
            z.SetLocalClearance(mm(0.25))
            z.SetMinThickness(mm(0.25))
            z.SetThermalReliefGap(mm(0.3))
            z.SetThermalReliefSpokeWidth(mm(0.5))
            z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
            self.b.Add(z)

    def write(self, text, x, y):
        t = pcbnew.PCB_TEXT(self.b)
        t.SetText(text); t.SetLayer(pcbnew.B_SilkS); t.SetMirrored(True)
        t.SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(1))); t.SetTextThickness(mm(0.15))
        t.SetPosition(pcbnew.VECTOR2I(mm(OX + x), mm(OY + y)))
        self.b.Add(t)

    def loose(self):
        """middles of the ground pads that neither tracks nor pours connect to the rest"""
        b = pcbnew.LoadBoard(self.path)
        g, it = b.FindNet("GND").GetNetCode(), []
        for z in b.Zones():
            fill = z.GetFilledPolysList(z.GetLayer())
            it += [(None, {z.GetLayer()}, pcbnew.SHAPE_POLY_SET(fill.Outline(i))) for i in range(fill.OutlineCount())]
        for f in b.GetFootprints():
            for p in f.Pads():
                layers = {l for l in (pcbnew.F_Cu, pcbnew.B_Cu) if p.IsOnLayer(l)}
                if p.GetNetCode() == g and layers:
                    q = pcbnew.SHAPE_POLY_SET()
                    p.TransformShapeToPolygon(q, min(layers), 0, 5000)
                    it.append(((p.GetPosition().x / 1e6 - OX, p.GetPosition().y / 1e6 - OY), layers, q))
        for t in b.GetTracks():
            if t.GetNetCode() == g:
                q = pcbnew.SHAPE_POLY_SET()
                q.NewOutline()
                a, e, w = t.GetStart(), t.GetEnd(), t.GetWidth() / 2
                d = math.atan2(e.y - a.y, e.x - a.x)
                for c, o in ((e, -1), (a, 1)):
                    for k in range(9):
                        u = d + o * math.pi / 2 + k * math.pi / 8
                        q.Append(int(c.x + w * math.cos(u)), int(c.y + w * math.sin(u)))
                it.append((None, {pcbnew.F_Cu, pcbnew.B_Cu} if t.Type() == pcbnew.PCB_VIA_T else {t.GetLayer()}, q))
        box, up = [q.BBox() for _, _, q in it], list(range(len(it)))
        def root(i):
            while up[i] != i:
                up[i] = up[up[i]]
                i = up[i]
            return i
        for i in range(len(it)):
            for j in range(i):
                if root(i) != root(j) and it[i][1] & it[j][1] and box[i].Intersects(box[j]):
                    q = pcbnew.SHAPE_POLY_SET(it[i][2])
                    q.BooleanIntersection(it[j][2], pcbnew.SHAPE_POLY_SET.PM_FAST)
                    if q.Area() > 0:
                        up[root(i)] = root(j)
        groups = {}
        for i in range(len(it)):
            groups.setdefault(root(i), []).append(i)
        main = max(groups.values(), key=len)
        return [it[i][0] for v in groups.values() if v is not main for i in v if it[i][0]]

    def save(self):
        s = pcbnew.PCB_SHAPE(self.b, pcbnew.SHAPE_T_RECT)
        s.SetStart(pcbnew.VECTOR2I(mm(OX), mm(OY)))
        s.SetEnd(pcbnew.VECTOR2I(mm(OX + W), mm(OY + H)))
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(mm(0.1))
        self.b.Add(s)
        path = os.path.join(MOD, "vco.kicad_pro")
        cls = {"name": "Default", "clearance": RULES["min_clearance"], "track_width": TRACK, "via_diameter": VIA, "via_drill": VIA_HOLE,
               "wire_width": 6, "bus_width": 12, "line_style": 0, "microvia_diameter": 0.3, "microvia_drill": 0.1,
               "diff_pair_gap": 0.25, "diff_pair_via_gap": 0.25, "diff_pair_width": 0.2,
               "pcb_color": "rgba(0, 0, 0, 0.000)", "schematic_color": "rgba(0, 0, 0, 0.000)"}
        pro = {**json.load(open(path)),
               "board": {"design_settings": {"rules": RULES, "rule_severities": {
                   "courtyards_overlap": "warning", "lib_footprint_issues": "ignore", "lib_footprint_mismatch": "ignore"}}},
               "net_settings": {"meta": {"version": 3}, "classes": [cls]}}
        dump = lambda: open(path, "w").write(json.dumps(pro, indent=2) + "\n")
        dump()
        pcbnew.SaveBoard(self.path, self.b)
        b = pcbnew.LoadBoard(self.path)         # filling a board that was never saved crashes KiCad 8
        pcbnew.ZONE_FILLER(b).Fill(b.Zones())
        n = self.stitch(b)
        pcbnew.ZONE_FILLER(b).Fill(b.Zones())
        pcbnew.SaveBoard(self.path, b)
        print(f"{n} extra ground vias between the pours")
        dump()                                  # KiCad writes its own project file next to the board

    @staticmethod
    def stitch(b):
        """tie the ground pours of both sides together: a via for every pair of pieces that lie over each other, and every 7 mm"""
        gnd = b.FindNet("GND").GetNetCode()
        def raster(layer, shrink):
            """(ix, iy) -> piece of the pour, on a 0.25 mm grid; shrink keeps that far from every edge"""
            out = {}
            for z in b.Zones():
                if z.GetLayer() != layer:
                    continue
                fill = z.GetFilledPolysList(layer)
                for i in range(fill.OutlineCount()):
                    one = pcbnew.SHAPE_POLY_SET(fill.Outline(i))
                    if shrink:
                        one.Deflate(mm(shrink), pcbnew.CORNER_STRATEGY_ROUND_ALL_CORNERS, mm(0.005))
                    rows = {}
                    for k in range(one.OutlineCount()):
                        for ring in [one.Outline(k)] + [one.Hole(k, h) for h in range(one.HoleCount(k))]:
                            pts = [(ring.CPoint(q).x / 1e6 - OX, ring.CPoint(q).y / 1e6 - OY) for q in range(ring.PointCount())]
                            for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1]):
                                if y0 > y1:
                                    x0, y0, x1, y1 = x1, y1, x0, y0
                                for iy in range(math.ceil(y0 * 4), math.ceil(y1 * 4)):
                                    rows.setdefault(iy, []).append(x0 + (iy / 4 - y0) * (x1 - x0) / (y1 - y0))
                    for iy, xs in rows.items():
                        xs.sort()
                        for a, c in zip(xs[::2], xs[1::2]):
                            for ix in range(math.ceil(a * 4), math.floor(c * 4) + 1):
                                out[ix, iy] = i
            return out
        front, back = (raster(l, VIA / 2 + 0.02) for l in (pcbnew.F_Cu, pcbnew.B_Cu))     # a via there lies wholly in the copper
        whole = [raster(l, 0) for l in (pcbnew.F_Cu, pcbnew.B_Cu)]
        holes, tied, ground = [], set(), []
        for f in b.GetFootprints():
            for p in f.Pads():
                if p.GetDrillSize().x:
                    holes.append((p.GetPosition().x / 1e6, p.GetPosition().y / 1e6, max(p.GetDrillSize().x, p.GetDrillSize().y) / 2e6))
        for t in b.GetTracks():
            if t.Type() == pcbnew.PCB_VIA_T:
                x, y = t.GetPosition().x / 1e6, t.GetPosition().y / 1e6
                holes.append((x, y, VIA_HOLE / 2))
                if t.GetNetCode() == gnd:
                    ground.append((x, y))
                    k = round((x - OX) * 4), round((y - OY) * 4)
                    tied.add((whole[0].get(k), whole[1].get(k)))
        spots = [(OX + k[0] / 4, OY + k[1] / 4, front[k], back[k]) for k in sorted(front.keys() & back.keys())]
        n = 0
        for every in (0, 7):
            for x, y, f, k in spots:
                if (f, k) in tied if not every else any(math.hypot(x - a, y - c) < every for a, c in ground):
                    continue
                if any(math.hypot(x - a, y - c) < r + VIA_HOLE / 2 + 0.52 for a, c, r in holes):
                    continue
                v = pcbnew.PCB_VIA(b)
                v.SetPosition(pcbnew.VECTOR2I(mm(x), mm(y))); v.SetDrill(mm(VIA_HOLE)); v.SetWidth(mm(VIA)); v.SetNetCode(gnd)
                b.Add(v)
                holes.append((x, y, VIA_HOLE / 2)); ground.append((x, y)); tied.add((f, k)); n += 1
        return n

    def drc(self):
        with tempfile.TemporaryDirectory() as tmp:
            rep = os.path.join(tmp, "drc.json")
            subprocess.run(["kicad-cli", "pcb", "drc", "--format", "json", "--severity-all", "--schematic-parity", "-o", rep, self.path],
                           check=True, capture_output=True)
            d = json.load(open(rep))
        kinds = {}
        for v in d["violations"]:
            kinds.setdefault((v["severity"], v["type"]), []).append(v)
        where = lambda v: " / ".join(f"{i['description'][:60]} @{i['pos']['x'] - OX:.1f},{i['pos']['y'] - OY:.1f}" for i in v["items"][:2])
        for (sev, k), vs in sorted(kinds.items()):
            print(f"  {sev} {k}: {len(vs)}")
            for v in vs[:int(os.environ.get("LIST", 3))]:
                print("      ", where(v))
        print(f"  {len(d['unconnected_items'])} unconnected, {len(d['schematic_parity'])} differences from the schematic")
        for v in d["unconnected_items"][:8] + d["schematic_parity"][:8]:
            print("      ", where(v))

# =========================================================================== placement
with contextlib.redirect_stdout(io.StringIO()):
    SCH = runpy.run_path(os.path.join(here, "gen_module.py"))["P"]
FRONT = {}          # panel label -> reference
for sh in SCH.sheets:
    for p in sh.parts:
        if p.ref[:2] == "RV":
            FRONT["knob", p.desc] = p.ref
        elif p.lib_id.startswith("Connector_Audio"):
            FRONT["jack", p.value] = p.ref
FRONT["switch", "SYNC 1>2"], FRONT["led", ""] = "SW301", "D201"

# connectors on the back, in the gaps between the jack columns: their pins come out where no body sits
GAPS = [W / 2 - 14.2, W / 2, W / 2 + 14.2]
BACK_THT = {"J101": (GAPS[1], 55.0), "J201": (GAPS[0], 85.0), "J202": (GAPS[2], 85.0)}
BODY = {"J101": (4.8, 10.7), "J201": (2.0, 7.1), "J202": (2.0, 4.6)}

def place_fixed(bd):
    for kind, x, y, label in panel.PANELS[1][1]:         # layout B
        ref = FRONT["jack" if kind == "out" else kind, label]
        x, y = x - PX, y - PY
        if kind == "knob":
            bd.put(ref, x, y, 0, (7.5, 2.5))
            bd.ref_at(ref, x, y)
        elif kind == "led":
            bd.put(ref, x, y, 90)
            bd.ref_at(ref, x + 3.4, y, 90)
        elif kind == "switch":
            bd.put(ref, x, y, 0, (0, 0))
            bd.ref_at(ref, x + 3.6, y, 90)
        else:
            bd.put(ref, x, y, 0, (0, 6.48))
            bd.ref_at(ref, x + 5.7, y + (-1.5 if ref == "J406" else 2.5), 90)      # clear of the pins of J101
    for ref, (x, y) in BACK_THT.items():
        bd.put(ref, x, y, 0, back=True)
        bd.fp[ref].Reference().SetVisible(False)

# supply capacitor -> chip pin it must sit next to
NEAR = {"C105": "U101.1", "C106": "U101.3", "C107": "U102.1", "C108": "U102.5", "C109": "FB101.2", "C110": "FB101.2",
        "C201": "U201.24", "C202": "U201.36", "C203": "U201.48", "C204": "U201.1", "C205": "U201.48", "C206": "U201.9", "C207": "U201.9",
        "C301": "U301.1", "C302": "U301.1", "C311": "U302.16", "C405": "U401.4", "C408": "U402.4",
        "C502": "U501.4", "C503": "U501.11", "C602": "U601.4", "C603": "U601.11", "C701": "U701.4", "C702": "U701.11"}

def place_back(bd, placer, seconds):
    smd = [r for r in bd.comps if r not in BACK_THT and r not in FRONT.values()]
    ids = {n: i for i, n in enumerate(sorted(bd.nets))}
    extra, weights = {}, {ids["GND"]: 0}
    for n in ("+12V", "-12V", "+3V3", "+3.3VA", "+5V"):
        weights[ids[n]] = 0.15
    for cap, pin in NEAR.items():
        chip, num = pin.split(".")
        rail = bd.pins[chip, num]
        n = extra.setdefault((chip, num), len(ids) + len(extra))
        extra[cap, next(p for p in "12" if bd.pins[cap, p] == rail)] = n
        weights[n] = 7
    node = lambda ref, pin: ids[bd.pins[ref, pin]]
    for n in ("5", "6"):                    # summing node of the integrator: as short as possible
        weights[node(f"U{n}01", "6")] = 8
        weights[node(f"U{n}01", "7")] = 3       # RAMP
        weights[node(f"U{n}01", "9")] = weights[node(f"U{n}01", "13")] = weights[node(f"U{n}01", "2")] = 3
    for p in ("5", "6"):                    # crystal
        weights[node("U201", p)] = 7
    for u in ("U401", "U402"):
        for p in ("9", "13"):
            weights[node(u, p)] = 3
    weights[node("U401", "2")] = weights[node("U401", "6")] = weights[node("U701", "9")] = 3
    weights[node("U701", "2")] = weights[node("U701", "6")] = 3      # the output mixers

    out = [f"board {W} {H}"] + [f"weight {n} {w}" for n, w in weights.items()]
    for ref, f in bd.fp.items():
        if ref in smd:
            continue
        for p in f.Pads():
            c, s = p.GetPosition(), p.GetSize()
            x, y = c.x / 1e6 - OX, c.y / 1e6 - OY
            dx, dy = s.x / 2e6 + 0.4, s.y / 2e6 + 0.4
            if round(p.GetOrientation().AsDegrees()) % 180:
                dx, dy = dy, dx
            out.append(f"rect {x - dx} {y - dy} {x + dx} {y + dy}")
            if p.GetNetname():
                out.append(f"pin {ids[p.GetNetname()]} {x} {y}")
    for ref, (dx, dy) in BODY.items():
        x, y = BACK_THT[ref]
        out.append(f"rect {x - dx} {y - dy} {x + dx} {y + dy}")
    out += [f"rect {x - r} {y - r} {x + r} {y + r}" for x, y, r in bd.keepouts()]
    out += [f"rect {a} {b} {c} {d}" for a, b, c, d in RESERVED]
    label = {}
    for ref in smd:
        big = ref[0] == "U"
        rows = []
        for rot in range(0, 360, 90):
            bd.put(ref, 0, 0, rot, back=True)
            f = bd.fp[ref]
            bbs = [d.GetBoundingBox() for d in f.GraphicalItems() if d.GetLayer() == pcbnew.B_CrtYd]
            x0, y0 = min(b.GetLeft() for b in bbs) / 1e6 - OX, min(b.GetTop() for b in bbs) / 1e6 - OY
            x1, y1 = max(b.GetRight() for b in bbs) / 1e6 - OX, max(b.GetBottom() for b in bbs) / 1e6 - OY
            hard = (x0 + 0.05, y0 + 0.05, x1 - 0.05, y1 - 0.05)
            if ref[0] == "Q" or ref in ("U102", "U301"):       # their pin 1 mark sticks out
                y0, x0 = y0 - 0.3, x0 - 0.3
            if big and ref not in ("U102", "U301"):
                label[ref, rot] = ((x0 + x1) / 2, (y0 + y1) / 2, 90 if rot % 180 == 0 else 0)
            elif rot % 180 == 0:                    # the name goes above, or to the left when upright
                label[ref, rot] = ((x0 + x1) / 2, y0 - 0.7, 0)
                y0 -= 1.35
            else:
                label[ref, rot] = (x0 - 0.7, (y0 + y1) / 2, 90)
                x0 -= 1.35
            m = 1.8 if ref == "U201" else 0.5 if big else 0.1
            pads = [(p.GetPosition().x / 1e6 - OX, p.GetPosition().y / 1e6 - OY) for p in f.Pads() if p.GetNumber()]
            rows.append(" ".join(f"{v:.3f}" for v in (x0 - m, y0 - m, x1 + m, y1 + m, *hard, *(c for p in pads for c in p))))
        nums = [p.GetNumber() for p in bd.fp[ref].Pads() if p.GetNumber()]
        nets = " ".join(str(extra.get((ref, n), ids.get(bd.pins.get((ref, n)), -1))) for n in nums)
        out += [f"item {ref} 0 {len(nums)}", *rows, nets]
    with tempfile.TemporaryDirectory() as tmp:
        src = os.path.join(tmp, "in")
        open(src, "w").write("\n".join(out) + "\n")
        if os.environ.get("KEEP_PLACE"):
            open(os.environ["KEEP_PLACE"], "w").write("\n".join(out) + "\n")
        env = dict(os.environ)
        if env.get("FROM"):                     # improve the placement of a saved layout
            open(os.path.join(tmp, "start"), "w").write("\n".join(json.load(open(env["FROM"]))["placement"]) + "\n")
            env["START"] = os.path.join(tmp, "start")
        jobs = [subprocess.Popen([placer, str(s), str(seconds)], stdin=open(src), stdout=subprocess.PIPE, text=True, env=env) for s in range(SEED, SEED + 6)]
        results = [p.communicate()[0].splitlines() for p in jobs]
    totals = [tuple(map(float, r[0].split()[1:])) for r in results]
    print("placements (mm of connections, crowding, parts touching):", [(round(a), round(b, 1), round(c, 2)) for a, b, c in totals])
    return [(t, r[1:]) for t, r in zip(totals, results)], label

def apply(bd, lines, label):
    for line in lines:
        ref, x, y, rot = line.split()
        x, y, rot = float(x), float(y), int(rot)
        bd.put(ref, x, y, rot, back=True)
        lx, ly, la = label[ref, rot]
        bd.ref_at(ref, x + lx, y + ly, la)
        if ref == "U101":                       # its middle is the big tab: the name goes between tab and pins
            c, t = bd.fp[ref].Pads()[0].GetPosition(), max(bd.fp[ref].Pads(), key=lambda p: p.GetSize().x).GetPosition()
            dx, dy = (0, 1.85) if abs(c.y - t.y) > abs(c.x - t.x) and c.y > t.y else (0, -1.85) if abs(c.y - t.y) > abs(c.x - t.x) else (1.85, 0) if c.x > t.x else (-1.85, 0)
            bd.ref_at(ref, x + dx, y + dy, 0 if dy else 90)

LAYOUT = os.path.join(MOD, "layout.json")      # the result: placement and tracks
SEED = int(os.environ.get("SEED0", 1))
def texts(bd):
    """what is written on the back besides part names: (text, x, y)"""
    x, y = BACK_THT["J101"]
    out = [("-12V", x, y + 11.5), ("+12V", x, y - 11.5)]
    x, y = BACK_THT["J201"]                 # SWD: 3V, IO, CK, R, G
    out += [("3V", x, y + 7.85), ("G", x, y - 7.85)]
    x, y = BACK_THT["J202"]                 # UART: TX, RX, G
    return out + [("TX", x, y + 5.35), ("G", x, y - 5.35)]
RESERVED = [(GAPS[1] - 2, 65.7, GAPS[1] + 2, 67.3), (GAPS[1] - 2, 42.7, GAPS[1] + 2, 44.3),
*((GAPS[k] - 1, 85 + e * d - 0.7, GAPS[k] + 1, 85 + e * d + 0.7) for k, d in ((0, 7.85), (2, 5.35)) for e in (-1, 1))]

def build(d):
    """the board from a saved layout"""
    bd = Board()
    place_fixed(bd)
    apply(bd, d["placement"], {(k[0], k[1]): k[2:] for k in d["labels"]})
    for t in texts(bd):
        bd.write(*t)
    bd.failed = bd.draw(d["tracks"])
    print("cannot route:", bd.failed or "nothing")
    bd.pour()
    bd.save()
    return bd

def finish(d, router):
    """route what a saved layout still misses: nets, and ground pads the pours do not reach; the rest moves only where it must"""
    best_d, best_n = None, 999
    for attempt in range(7):
        bd = build(d)
        loose = bd.loose()
        n = 2 * len(bd.failed) + len(loose)
        if n < best_n:
            best_n, best_d = n, d
        elif n > best_n + 3:                    # got worse: back to the best one
            d = best_d
            bd = build(d)
            loose = bd.loose()
        if attempt == 6:
            break
        print("loose ground pads:", [f"{x:.1f},{y:.1f}" for x, y in loose])
        if not loose and not bd.failed:
            break
        with tempfile.TemporaryDirectory() as tmp:
            open(f"{tmp}/in", "w").write(bd.route_input())
            open(f"{tmp}/old", "w").write("\n".join(d["tracks"]) + "\n")
            jobs = [subprocess.Popen([router], stdin=open(f"{tmp}/in"), stdout=open(f"{tmp}/{k}", "w"), stderr=open(f"{tmp}/{k}.log", "w"),
                                     env={**os.environ, "WARM": f"{tmp}/old", "LOOSE": " ".join(f"{x} {y}" for x, y in loose),
                                          "SECS": os.environ.get("SECS", "60"), "ITER": "9000", "SEED": str(attempt * 10 + k + 1)}) for k in range(6)]
            got = []
            for k, p in enumerate(jobs):
                p.wait()
                lines, log = open(f"{tmp}/{k}").read().splitlines(), open(f"{tmp}/{k}.log").read().splitlines()
                left = next((int(x.split()[0]) for x in log if "nets left" in x), 999)
                got.append((sum(x.startswith("failed") for x in lines), left, sum(x.startswith("via") for x in lines), k, lines))
        print("  unfinished nets, conflicts, vias:", [g[:3] for g in got])
        best = min(got)
        d = {**d, "left": [best[0], best[2]], "tracks": best[4]}
    if best_d is not d:
        bd = build(best_d)
    json.dump(best_d, open(LAYOUT, "w"), indent=0)
    return bd

def main():
    tools = {}
    for name in ("placer", "router"):
        tools[name] = os.path.join(tempfile.gettempdir(), "vco_" + name)
        subprocess.run(["g++", "-Ofast", "-march=native", "-std=c++17", "-o", tools[name], os.path.join(here, name + ".cpp")], check=True)
    bd = Board()
    place_fixed(bd)
    if os.environ.get("STAGE") == "draw":
        build(json.load(open(LAYOUT))).drc()
        return
    if os.environ.get("STAGE") == "route":       # route the saved placement again from nothing, with other seeds
        d = json.load(open(LAYOUT))
        src = build({**d, "tracks": []}).route_input()
        with tempfile.TemporaryDirectory() as tmp:
            open(f"{tmp}/in", "w").write(src)
            jobs = [subprocess.Popen([tools["router"]], stdin=open(f"{tmp}/in"), stdout=open(f"{tmp}/{k}", "w"), stderr=open(f"{tmp}/{k}.log", "w"),
                                     env={**os.environ, "SECS": os.environ.get("SECS", "60"), "ITER": "9000", "SEED": str(SEED + k)}) for k in range(6)]
            got = []
            for k, p in enumerate(jobs):
                p.wait()
                lines, log = open(f"{tmp}/{k}").read().splitlines(), open(f"{tmp}/{k}.log").read().splitlines()
                got.append((sum(x.startswith("failed") for x in lines), next((int(x.split()[0]) for x in log if "nets left" in x), 999), k, lines))
        print("  unfinished nets, conflicts:", [g[:2] for g in got])
        best = min(got)
        json.dump({**d, "left": list(best[:2]), "tracks": best[3]}, open(LAYOUT, "w"), indent=0)
        return
    if os.environ.get("STAGE") == "finish":
        finish(json.load(open(LAYOUT)), tools["router"]).drc()
        return
    places, label = place_back(bd, tools["placer"], float(os.environ.get("PLACE", 45)))
    if os.environ.get("STAGE") == "place":
        apply(bd, min(places, key=lambda p: p[0][0] + 30 * p[0][1])[1], label)
    else:                                   # route every placement, keep the one that comes out best
        jobs = []
        with tempfile.TemporaryDirectory() as tmp:
            for k, (total, lines) in enumerate(places):
                apply(bd, lines, label)
                open(f"{tmp}/{k}.in", "w").write(bd.route_input())
                if os.environ.get("KEEP"):
                    open(f"{os.environ['KEEP']}{k}.in", "w").write(bd.route_input())
                    json.dump({"placement": lines, "labels": [[*a, *b] for a, b in label.items()]}, open(f"{os.environ['KEEP']}{k}.json", "w"))
                jobs.append(subprocess.Popen([tools["router"]], stdin=open(f"{tmp}/{k}.in"), stdout=open(f"{tmp}/{k}", "w"), stderr=open(f"{tmp}/{k}.log", "w"),
                                             env={**os.environ, "SECS": os.environ.get("SECS", "60"), "ITER": "9000", "SEED": str(k + 1)}))
            routed = []
            for k, p in enumerate(jobs):
                p.wait()
                lines = open(f"{tmp}/{k}").read().splitlines()
                routed.append((p.returncode, sum(x.startswith("failed") for x in lines), sum(x.startswith("via") for x in lines), k, lines))
                print(f"  placement {k}: {places[k][0]}, exit {p.returncode}, {routed[-1][1]} nets left, {routed[-1][2]} vias |", " | ".join(open(f"{tmp}/{k}.log").read().splitlines()[-2:]))
        best = min(routed, key=lambda r: (places[r[3]][0][2] > 0, *r))      # parts must not touch
        old = json.load(open(LAYOUT))["left"] if os.path.exists(LAYOUT) else [999, 0]
        if os.environ.get("KEEP_BETTER") and old <= list(best[1:3]):
            print("the saved layout is better:", old)
            return
        layout = {"left": best[1:3], "placement": places[best[3]][1], "labels": [[*k, *v] for k, v in label.items()], "tracks": best[4]}
        json.dump(layout, open(LAYOUT, "w"), indent=0)
        bd = build(layout)
        bd.drc()
        return
    bd.save()
    bd.drc()

if __name__ == "__main__":
    main()
