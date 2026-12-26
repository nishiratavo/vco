"""kisch.py - tiny KiCad 8 schematic writer: symbols from the system libraries,
every pin connected by a short wire stub ending in a label or power symbol."""
import re, uuid, os, hashlib

LIBDIR = "/usr/share/kicad/symbols"

# ---------------------------------------------------------------- s-expressions
def parse(text):
    tok = re.compile(r'\(|\)|"(?:[^"\\]|\\.)*"|[^\s()"]+')
    stack = [[]]
    for m in tok.finditer(text):
        t = m.group(0)
        if t == '(':
            stack.append([])
        elif t == ')':
            x = stack.pop(); stack[-1].append(x)
        else:
            stack[-1].append(Str(t[1:-1].replace('\\"', '"').replace('\\\\', '\\')) if t[0] == '"' else t)
    return stack[0]

class Str(str):
    pass

def dump(x):
    if isinstance(x, list):
        return '(' + ' '.join(dump(i) for i in x) + ')'
    if isinstance(x, Str):
        return '"' + x.replace('\\', '\\\\').replace('"', '\\"').replace('\n', '\\n') + '"'
    return str(x)

def q(s):
    return dump(Str(s))

def find(node, key):
    return [c for c in node if isinstance(c, list) and c and c[0] == key]

# ---------------------------------------------------------------- libraries
_libs = {}
def _lib(name):
    if name not in _libs:
        tree = parse(open(f"{LIBDIR}/{name}.kicad_sym").read())[0]
        _libs[name] = {c[1]: c for c in find(tree, 'symbol')}
    return _libs[name]

def _rename(node, old, new):
    out = []
    for c in node:
        if isinstance(c, list):
            if c and c[0] == 'symbol' and isinstance(c[1], Str) and c[1].startswith(old + '_'):
                c = ['symbol', Str(new + c[1][len(old):])] + c[2:]
            out.append(_rename(c, old, new))
        else:
            out.append(c)
    return out

def lib_symbol(lib_id):
    """Flattened copy of a library symbol, named lib_id, as stored in a schematic."""
    lib, name = lib_id.split(':')
    syms = _lib(lib)
    s = syms[name]
    ext = find(s, 'extends')
    if ext:
        base = lib_symbol(f"{lib}:{ext[0][1]}")
        props = {p[1]: p for p in find(s, 'property')}
        body = []
        for c in base[2:]:
            if isinstance(c, list) and c[0] == 'property' and c[1] in props:
                c = props.pop(c[1])
            body.append(c)
        body += list(props.values())
        flat = ['symbol', Str(lib_id)] + body
        return _rename(flat, ext[0][1], name)
    return ['symbol', Str(lib_id)] + s[2:]

class Pin:
    def __init__(self, num, name, x, y, ang, unit, etype):
        self.num, self.name, self.x, self.y, self.ang, self.unit, self.etype = num, name, x, y, ang, unit, etype
    def __repr__(self):
        return f"{self.num}:{self.name}@({self.x},{self.y},{self.ang})u{self.unit}"

def pins(lib_id):
    s = lib_symbol(lib_id)
    name = lib_id.split(':')[1]
    out = []
    for sub in find(s, 'symbol'):
        m = re.match(re.escape(name) + r'_(\d+)_(\d+)$', sub[1])
        unit = int(m.group(1))
        for p in find(sub, 'pin'):
            at = find(p, 'at')[0]
            nm = find(p, 'name')[0][1]; nb = find(p, 'number')[0][1]
            out.append(Pin(str(nb), str(nm), float(at[1]), float(at[2]), float(at[3]) if len(at) > 3 else 0, unit, p[1]))
    return out

def units(lib_id):
    return max([p.unit for p in pins(lib_id)] + [1])

# ---------------------------------------------------------------- writer
NS = uuid.UUID("6f1c3e8a-7f0b-4f43-9a55-0b5f3f8d2a10")
def uid(*parts):
    return str(uuid.uuid5(NS, "/".join(str(p) for p in parts)))

POWER = {"GND": "power:GND", "+12V": "power:+12V", "-12V": "power:-12V",
         "+3V3": "power:+3V3", "+3.3VA": "power:+3.3VA", "+5V": "power:+5V"}
STUB = 2.54
FONT = "(effects (font (size 1.27 1.27))"

def g(v):
    """round to the 0.01 mm the file uses"""
    return f"{round(v, 3):g}"

class Part:
    def __init__(self, sheet, lib_id, ref, value, x, y, unit, nets, dnp, desc, fields, stub, rot=0, mirror=False):
        self.mirror = mirror     # flipped top to bottom, before the rotation
        self.sheet, self.lib_id, self.ref, self.value = sheet, lib_id, ref, value
        self.x, self.y, self.unit, self.nets, self.dnp = x, y, unit, nets, dnp
        self.desc, self.fields, self.stub, self.rot = desc, fields, stub, rot
        assert rot in (0, 90, 180, 270)
        self.pins = [p for p in pins(lib_id) if p.unit in (0, unit)]

    def pin_xy(self, p):
        # KiCad rotates symbols counter-clockwise; library y points up
        lx, ly = p.x, -p.y if self.mirror else p.y
        px, py = {0: (lx, ly), 90: (-ly, lx), 180: (-lx, -ly), 270: (ly, -lx)}[self.rot]
        return self.x + px, self.y - py

    def at(self, name):
        """screen position of a pin, by number or name"""
        for p in self.pins:
            if p.num == str(name) or p.name == str(name):
                return self.pin_xy(p)
        raise KeyError(f"{self.ref} has no pin {name}")

    def pin_ang(self, p):
        return ((-p.ang if self.mirror else p.ang) + self.rot) % 360

class Sheet:
    def __init__(self, project, name, file, title, paper="A3", outs=()):
        self.outs = set(outs)     # shared nets this sheet drives (the others are inputs)
        self.project, self.name, self.file, self.title, self.paper = project, name, file, title, paper
        self.parts, self.items, self.connections = [], [], []   # connections: (net, x, y, direction)
        self.wires, self.junctions, self.texts = [], [], []
        project.sheets.append(self)

    def part(self, lib_id, ref, value, x, y, nets=None, unit=1, dnp=False, desc="", fields=None, stub=None, rot=0, mirror=False):
        """nets: {pin number or name: net, or None for no-connect}. Each pin gets a
        stub (length stub[pin] or STUB) ending in a label/power symbol."""
        p = Part(self, lib_id, ref, value, x, y, unit, nets or {}, dnp, desc, fields or {}, stub or {}, rot, mirror)
        self.parts.append(p)
        return p

    def wire(self, *pts):
        for a, b in zip(pts, pts[1:]):
            self.wires.append((a, b))

    def junction(self, x, y):
        self.junctions.append((x, y))

    def text(self, x, y, s, size=1.27, bold=False):
        self.texts.append([x, y, s, size, bold])

    def shift(self, dx, dy=0):
        """move everything drawn so far (call before Project.write)"""
        for p in self.parts:
            p.x += dx; p.y += dy
            for k in ("at", "val_at"):
                if k in p.fields:
                    p.fields[k] = (p.fields[k][0] + dx, p.fields[k][1] + dy)
        mv = lambda pt: (pt[0] + dx, pt[1] + dy)
        self.wires = [(mv(a), mv(b)) for a, b in self.wires]
        self.junctions = [mv(j) for j in self.junctions]
        self.connections = [(n, x + dx, y + dy, d) for n, x, y, d in self.connections]
        for t in self.texts:
            t[0] += dx; t[1] += dy

    def net_label(self, net, x, y, d):
        """label or power symbol at a free wire end; d = direction the wire left the pin"""
        self.connections.append((net, x, y, d))

class Project:
    def __init__(self, name, title, date, rev):
        self.name, self.title, self.date, self.rev = name, title, date, rev
        self.sheets = []
        self.flat = False    # True: every sheet is a standalone file, labels are boxed pin names
        self.root_uuid = uid(name, "root")
        self.pwr = 0
        self.footprints = {}    # reference -> library:footprint

    # ---- resolve every pin: stub + label/power/no-connect
    def _resolve(self):
        for sh in self.sheets:
            for p in sh.parts:
                for pin in p.pins:
                    key = pin.num if pin.num in p.nets else pin.name if pin.name in p.nets else None
                    if key is None:
                        if pin.etype in ("no_connect",) or pin.num in [k for k in p.nets]:
                            continue
                        raise SystemExit(f"{sh.file}: {p.ref} pin {pin.num} ({pin.name}) not assigned")
                    net = p.nets[key]
                    px, py = p.pin_xy(pin)
                    if net is None:
                        sh.items.insert(0, f'(no_connect (at {g(px)} {g(py)}) (uuid "{uid(sh.file, p.ref, p.unit, pin.num, "nc")}"))')
                        continue
                    if isinstance(net, tuple):   # wired by hand
                        continue
                    import math
                    a = math.radians(p.pin_ang(pin))
                    dx, dy = -round(math.cos(a)), round(math.sin(a))   # outward, screen coords
                    L = p.stub.get(key, STUB)
                    ex, ey = px + dx * L, py + dy * L
                    sh.wires.append(((px, py), (ex, ey)))
                    d = {(1, 0): "r", (-1, 0): "l", (0, -1): "u", (0, 1): "d"}[(dx, dy)]
                    if net in POWER:
                        want = "d" if net in ("GND", "-12V") else "u"
                        if d in ("l", "r"):      # sideways pin: turn, so the symbol stays upright
                            ty = ey + (STUB if want == "d" else -STUB)
                            sh.wires.append(((ex, ey), (ex, ty)))
                            ey, d = ty, want
                        elif d != want:
                            raise SystemExit(f"{sh.file}: {p.ref} pin {pin.num}: {net} would hang upside down, wire it by hand")
                    sh.net_label(net, ex, ey, d)

    def write(self, outdir):
        self._resolve()
        sheets_of = {}
        for sh in self.sheets:
            for net, *_ in sh.connections:
                sheets_of.setdefault(net, set()).add(sh.file)
        self.global_nets = {n for n, s in sheets_of.items() if len(s) > 1 and n not in POWER and not self.flat}
        for i, sh in enumerate(self.sheets):
            self._write_sheet(sh, outdir, i)
        if not self.flat:
            self._write_root(outdir)
            self._write_pro(outdir)

    def _path(self, sh):
        if self.flat:
            return f"/{uid(self.name, 'sheet', sh.file)}"
        return f"/{self.root_uuid}/{uid(self.name, 'sheet', sh.file)}"

    def _symbol(self, sh, lib_id, ref, value, x, y, unit, in_bom, dnp, pins_, desc, ref_at, val_at, hide_ref, extra, rot=0, val_just="left", hide_val=False, mirror=False):
        out = [f'(symbol (lib_id {q(lib_id)}) (at {g(x)} {g(y)} {rot}){" (mirror x)" if mirror else ""} (unit {unit}) (exclude_from_sim no) (in_bom {"yes" if in_bom else "no"}) (on_board yes) (dnp {"yes" if dnp else "no"}) (uuid "{uid(sh.file, ref, unit, x, y)}")']
        flip = {"left": "right", "right": "left"} if rot in (90, 180) else {}   # KiCad turns it with the symbol
        val_just = flip.get(val_just, val_just)
        just = f"(justify {val_just})" if val_just else ""
        fa = 90 if rot in (90, 270) else 0   # KiCad adds the symbol rotation: keep the text level
        out.append(f'(property "Reference" {q(ref)} (at {g(ref_at[0])} {g(ref_at[1])} {fa}) {FONT}{" (hide yes)" if hide_ref else ""} {just if not hide_ref else ""}))')
        vj = f"(justify {val_just})" if val_just else ""
        out.append(f'(property "Value" {q(value)} (at {g(val_at[0])} {g(val_at[1])} {fa}) {FONT}{" (hide yes)" if hide_val else ""} {vj}))')
        for k, v in (("Footprint", self.footprints.get(ref, "")), ("Datasheet", "")):
            out.append(f'(property "{k}" {q(v)} (at {g(x)} {g(y)} 0) {FONT} (hide yes)))')
        out.append(f'(property "Description" {q(desc)} (at {g(x)} {g(y)} 0) {FONT} (hide yes)))')
        for i, (k, v) in enumerate(extra.items()):
            out.append(f'(property {q(k)} {q(v)} (at {g(val_at[0])} {g(val_at[1] + 2.54 * (i + 1))} 0) {FONT} {just}))')
        for pn in pins_:
            out.append(f'(pin {q(pn)} (uuid "{uid(sh.file, ref, unit, "pin", pn)}"))')
        path = self._path(sh)
        out.append(f'(instances (project {q(self.name)} (path {q(path)} (reference {q(ref)}) (unit {unit}))))')
        return "\n".join(out) + ")"

    def _write_sheet(self, sh, outdir, index):
        used = {p.lib_id for p in sh.parts}
        body = []
        for p in sh.parts:
            xs = [p.pin_xy(pp)[0] for pp in p.pins]; ys = [p.pin_xy(pp)[1] for pp in p.pins]
            top_pins = any(pp.ang == 270 for pp in p.pins)
            two_pin = len(pins(p.lib_id)) <= 3 and all(pp.ang in (90, 270) for pp in p.pins)
            if p.fields.get("at"):
                rx, ry = p.fields["at"]
                ref_at, val_at = (rx, ry), p.fields.get("val_at", (rx, ry + 2.54))
            elif two_pin or top_pins:
                rx = max(xs + [p.x]) + 2.54 if not p.fields.get("left") else p.x - 12
                ref_at, val_at = (rx, p.y - 1.27), (rx, p.y + 1.27)
            else:
                ref_at, val_at = (min(xs) + 3.81, min(ys) - 7.62), (min(xs) + 3.81, min(ys) - 5.33)
            extra = {k: v for k, v in p.fields.items() if k not in ("at", "left", "val_at", "just")}
            body.append(self._symbol(sh, p.lib_id, p.ref, p.value, p.x, p.y, p.unit, not p.ref.startswith("#"), p.dnp,
                                     [pp.num for pp in p.pins], p.desc, ref_at, val_at, p.ref.startswith("#"), extra, rot=p.rot,
                                     mirror=p.mirror, val_just=p.fields.get("just", "left")))
        # labels and power symbols
        conns = sh.connections
        for net, x, y, d in conns:
            if net in POWER or net == "PWR_FLAG":
                lib = POWER.get(net, "power:PWR_FLAG")
                used.add(lib)
                self.pwr += 1
                ref = f"#PWR{self.pwr:03d}" if net != "PWR_FLAG" else f"#FLG{self.pwr:03d}"
                down = net in ("GND", "-12V")
                rot = ({"d": 0, "l": 270, "u": 180, "r": 90} if down else {"u": 0, "l": 90, "d": 180, "r": 270})[d]
                if net == "-12V":
                    rot = (rot + 180) % 360   # this library symbol points up
                vec = {"r": (1, 0), "l": (-1, 0), "u": (0, -1), "d": (0, 1)}[d]
                vx, vy = x + vec[0] * 3.8, y + vec[1] * 3.8
                vj = {"r": "left", "l": "right", "u": "", "d": ""}[d]
                body.append(self._symbol(sh, lib, ref, net, x, y, 1, False, False, ["1"], "", (x, y), (vx, vy), True, {},
                                         rot=rot, val_just=vj, hide_val=(net == "GND")))
            else:
                ang, just = {"r": (0, "left"), "l": (180, "right"), "u": (0, "left"), "d": (0, "left")}[d]
                if net in self.global_nets:
                    shape = "output" if net in sh.outs else "input"
                    body.append(f'(hierarchical_label {q(net)} (shape {shape}) (at {g(x)} {g(y)} {ang}) {FONT} (justify {just})) (uuid "{uid(sh.file, "hl", net, x, y)}"))')
                elif self.flat:
                    body.append(f'(global_label {q(net)} (shape passive) (at {g(x)} {g(y)} {ang}) {FONT} (justify {just})) (uuid "{uid(sh.file, "gl", net, x, y)}"))')
                else:
                    body.append(f'(label {q(net)} (at {g(x)} {g(y)} {ang}) {FONT} (justify {just} bottom)) (uuid "{uid(sh.file, "lb", net, x, y)}"))')
        self._junctions(sh)
        for (a, b) in sh.wires:
            body.append(f'(wire (pts (xy {g(a[0])} {g(a[1])}) (xy {g(b[0])} {g(b[1])})) (stroke (width 0) (type default)) (uuid "{uid(sh.file, "w", a, b)}"))')
        for (x, y) in sh.junctions:
            body.append(f'(junction (at {g(x)} {g(y)}) (diameter 0) (color 0 0 0 0) (uuid "{uid(sh.file, "j", x, y)}"))')
        body += sh.items
        for x, y, s_, size, bold in sh.texts:
            body.append(f'(text {q(s_)} (exclude_from_sim no) (at {g(x)} {g(y)} 0) (effects (font (size {size} {size}){" bold" if bold else ""}) (justify left top)) (uuid "{uid(sh.file, "text", x, y, s_)}"))')
        libs = "\n".join(dump(lib_symbol(l)) for l in sorted(used))
        tb = f'(title_block (title {q(sh.title)}) (date {q(self.date)}) (rev {q(self.rev)}) (comment 1 {q(self.title)}))'
        txt = f'(kicad_sch (version 20231120) (generator "eeschema") (generator_version "8.0") (uuid "{uid(self.name, "sheet", sh.file)}") (paper "{sh.paper}")\n{tb}\n(lib_symbols {libs})\n' + "\n".join(body) + ('\n(sheet_instances (path "/" (page "1")))' if self.flat else "") + "\n)\n"
        open(os.path.join(outdir, sh.file), "w").write(txt)

    def _junctions(self, sh):
        """Split every wire where another wire ends or a pin sits on it, then put a
        dot wherever three or more connections meet."""
        r = lambda pt: (round(pt[0], 3), round(pt[1], 3))
        pins_at = [r(p.pin_xy(pp)) for p in sh.parts for pp in p.pins]
        wires = [(r(a), r(b)) for a, b in sh.wires if r(a) != r(b)]
        while True:
            ends = {pt for w in wires for pt in w} | set(pins_at)
            out, changed = [], False
            for a, b in wires:
                cut = None
                for pt in ends:
                    if pt in (a, b):
                        continue
                    if a[0] == b[0] == pt[0] and min(a[1], b[1]) < pt[1] < max(a[1], b[1]) or \
                       a[1] == b[1] == pt[1] and min(a[0], b[0]) < pt[0] < max(a[0], b[0]):
                        cut = pt
                        break
                if cut:
                    out += [(a, cut), (cut, b)]
                    changed = True
                else:
                    out.append((a, b))
            wires = out
            if not changed:
                break
        sh.wires = wires
        deg = {}
        for w in wires:
            for pt in w:
                deg[pt] = deg.get(pt, 0) + 1
        for pt in pins_at:
            if pt in deg:
                deg[pt] += 1
        dots = {r(j) for j in sh.junctions} | {pt for pt, d in deg.items() if d >= 3}
        sh.junctions = sorted(dots)

    def _write_root(self, outdir):
        """Every sheet as a box; its pins end in labels, equal names are connected."""
        out = []
        for i, sh in enumerate(self.sheets):
            nets = list(dict.fromkeys(n for n, *_ in sh.connections if n in self.global_nets))
            left = [n for n in nets if n not in sh.outs]
            right = [n for n in nets if n in sh.outs]
            x, y = (round(v * 2.54, 3) for v in self.root_pos[sh.name])
            w, h = 50.8, round((max(len(left), len(right), 3) + 1) * 2.54, 3)
            pins_ = ""
            for side, names in (("l", left), ("r", right)):
                for k, n in enumerate(names):
                    px, py = (x if side == "l" else x + w), y + (k + 1) * 2.54
                    ex = px + (-5.08 if side == "l" else 5.08)
                    ang, just, lj = (180, "left", "right") if side == "l" else (0, "right", "left")
                    pins_ += (f'(pin {q(n)} {"input" if side == "l" else "output"} (at {g(px)} {g(py)} {ang}) {FONT} (justify {just})) '
                              f'(uuid "{uid(self.name, "pin", sh.file, n)}"))')
                    out.append(f'(wire (pts (xy {g(px)} {g(py)}) (xy {g(ex)} {g(py)})) (stroke (width 0) (type default)) (uuid "{uid("rw", sh.file, n)}"))')
                    out.append(f'(label {q(n)} (at {g(ex)} {g(py)} {ang}) {FONT} (justify {lj} bottom)) (uuid "{uid("rl", sh.file, n)}"))')
            out.append(f'(sheet (at {g(x)} {g(y)}) (size {w} {h}) (fields_autoplaced yes) (stroke (width 0.1524) (type solid)) (fill (color 0 0 0 0.0)) (uuid "{uid(self.name, "sheet", sh.file)}")'
                       f'(property "Sheetname" {q(sh.name)} (at {g(x)} {g(y - 0.762)} 0) (effects (font (size 1.27 1.27)) (justify left bottom)))'
                       f'(property "Sheetfile" {q(sh.file)} (at {g(x)} {g(y + h + 0.762)} 0) (effects (font (size 1.27 1.27)) (justify left top)))'
                       + pins_ +
                       f'(instances (project {q(self.name)} (path "/{self.root_uuid}" (page "{i + 2}")))))')
        for t in getattr(self, "root_text", []):
            out.append(t)
        tb = f'(title_block (title {q(self.title)}) (date {q(self.date)}) (rev {q(self.rev)}))'
        txt = (f'(kicad_sch (version 20231120) (generator "eeschema") (generator_version "8.0") (uuid "{self.root_uuid}") (paper "A3")\n{tb}\n(lib_symbols)\n'
               + "\n".join(out) + '\n(sheet_instances (path "/" (page "1")))\n)\n')
        open(os.path.join(outdir, self.name + ".kicad_sch"), "w").write(txt)

    def _write_pro(self, outdir):
        import json
        pro = {"meta": {"filename": self.name + ".kicad_pro", "version": 1},
               "schematic": {"meta": {"version": 1}},
               "sheets": [[self.root_uuid, "Root"]] + [[uid(self.name, "sheet", s.file), s.name] for s in self.sheets]}
        path = os.path.join(outdir, self.name + ".kicad_pro")
        if os.path.exists(path):          # keep the board's rules (build_pcb.py)
            pro = {**{k: v for k, v in json.load(open(path)).items() if k in ("board", "net_settings")}, **pro}
        open(path, "w").write(json.dumps(pro, indent=2) + "\n")
