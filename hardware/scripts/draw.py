"""draw.py - circuit drawing helpers shared by gen_module.py and gen_breadboard.py.

Coordinates are in grid units of 2.54 mm; see gen_module.py for the drawing rules.
"""

def G(n):        # grid units -> mm
    return round(n * 2.54, 3)

TL074, MCP6004 = "Amplifier_Operational:TL074", "Amplifier_Operational:MCP6004"
OPAMP_PINS = {1: (3, 2, 1), 2: (5, 6, 7), 3: (10, 9, 8), 4: (12, 13, 14)}   # unit: (+, -, out)
JACK = "Connector_Audio:AudioJack2_SwitchT"
JACK_DESC = "Thonkiconn PJ398SM 3.5 mm jack; TN is the switched normal (tip touches it when unplugged)"

# =========================================================================== drawing helpers
def Hn(net):
    return (net, "hand")

def W(sh, *pts):
    sh.wire(*[(G(x), G(y)) for x, y in pts])

def L(sh, net, x, y, d):
    """label at a wire end; d = direction the wire was going (l/r)"""
    sh.net_label(net, G(x), G(y), d)

def PW(sh, net, *path):
    """wire along path, upright power symbol at its end"""
    W(sh, *path)
    L(sh, net, *path[-1], "d" if net in ("GND", "-12V") else "u")

def T(sh, x, y, s, size=1.27, bold=False):
    sh.text(G(x), G(y), s, size, bold)

def at(x, y, dy=1.0, **kw):
    """reference at (x, y), value one line below"""
    return {"at": (G(x), G(y)), "val_at": (G(x), G(y + dy)), **kw}

def R(sh, ref, val, x, y, top, bot, lib="Device:R", **kw):
    """vertical part, pins at y-1.5 and y+1.5"""
    return sh.part(lib, ref, val, G(x), G(y), {"1": top, "2": bot}, **kw)

def C(sh, ref, val, x, y, top, bot, pol=False, **kw):
    return R(sh, ref, val, x, y, top, bot, lib="Device:C_Polarized" if pol else "Device:C", **kw)

def Rh(sh, ref, val, x, y, left, right, lib="Device:R", rot=90, **kw):
    """horizontal part, pins at x-1.5 and x+1.5; rot=270 puts pin 1 on the right"""
    n = {"1": left, "2": right} if rot == 90 else {"1": right, "2": left}
    up = 1.75 if lib == "Device:R" else 2.1
    return sh.part(lib, ref, val, G(x), G(y), n, rot=rot, fields=at(x, y - up, 0.8, just=""), **kw)

def Ch(sh, ref, val, x, y, left, right, **kw):
    return Rh(sh, ref, val, x, y, left, right, lib="Device:C", **kw)

def opamp(sh, lib, ref, unit, x, y, plus, minus, out, minus_top):
    p, m, o = OPAMP_PINS[unit]
    return sh.part(lib, ref, lib.split(":")[1], G(x), G(y), {str(p): plus, str(m): minus, str(o): out}, unit=unit,
                   mirror=minus_top, fields=at(x + 0.3, y + 2) if minus_top else at(x + 0.3, y - 3))

def supply(sh, lib, ref, x, y, vp, vn, caps):
    """op-amp supply pins with their 100 nF: one capacitor to GND, or one per rail"""
    sh.part(lib, ref, lib.split(":")[1], G(x), G(y), {"4": vp, "11": vn}, unit=5, fields=at(x + 1, y - 0.5))
    if vn == "GND":
        C(sh, caps[0], "100n", x + 7, y, vp, "GND")
        return
    C(sh, caps[0], "100n", x + 8, y - 2.5, vp, Hn("GND"))
    C(sh, caps[1], "100n", x + 8, y + 2.5, Hn("GND"), vn)
    W(sh, (x + 8, y - 1), (x + 8, y), (x + 8, y + 1))
    PW(sh, "GND", (x + 8, y), (x + 6, y), (x + 6, y + 0.5))

def cap_bank(sh, caps, x, y, step, net):
    """capacitors in parallel between a supply and GND on two short rails"""
    for i, (ref, val) in enumerate(caps):
        C(sh, ref, val, x + i * step, y, Hn(net), Hn("GND"))
        W(sh, (x + i * step, y - 1.5), (x + i * step, y - 2))
        W(sh, (x + i * step, y + 1.5), (x + i * step, y + 2))
        if i:
            for yy in (y - 2, y + 2):
                W(sh, (x + (i - 1) * step, yy), (x + i * step, yy))
    PW(sh, net, (x, y - 2), (x, y - 3))
    PW(sh, "GND", (x, y + 2), (x, y + 2.5))

def inverter(sh, lib, uref, unit, X, Y, rin, rf, inp, sum_, out, plus=None, cf=None, up=True):
    """Inverting stage, op-amp at (X, Y). up: - input on top and feedback above it,
    otherwise upside down. With s = -1 (up) or +1: the input enters at (X-9.5, Y+s), the
    summing node is (X-5, Y+s), the output node is (X+4, Y)."""
    s = -1 if up else 1
    opamp(sh, lib, uref, unit, X, Y, Hn(plus or "GND"), Hn(sum_), Hn(out), up)
    Rh(sh, *rin, X - 8, Y + s, Hn(inp), Hn(sum_))
    W(sh, (X - 6.5, Y + s), (X - 5, Y + s), (X - 3, Y + s))
    W(sh, (X + 3, Y), (X + 4, Y))
    prev = (Y + s, Y)
    for (ref, val), dist, f in [(rf, 4, Rh)] + ([(cf, 7.5, Ch)] if cf else []):
        y = Y + s * dist
        f(sh, ref, val, X, y, Hn(sum_), Hn(out))
        W(sh, (X - 5, prev[0]), (X - 5, y), (X - 1.5, y))
        W(sh, (X + 1.5, y), (X + 4, y), (X + 4, prev[1]))
        prev = (y, y)
    if not plus:
        PW(sh, "GND", (X - 3, Y - s), (X - 3, Y - s + 0.5))

def follower(sh, lib, uref, unit, X, Y, plus, out):
    """+ input at (X-3, Y-1), output node at (X+4, Y)"""
    opamp(sh, lib, uref, unit, X, Y, Hn(plus), Hn(out), Hn(out), False)
    W(sh, (X - 3, Y + 1), (X - 4, Y + 1), (X - 4, Y + 3), (X + 4, Y + 3), (X + 4, Y), (X + 3, Y))
    if plus == "GND":
        PW(sh, "GND", (X - 3, Y - 1), (X - 5.5, Y - 1), (X - 5.5, Y - 0.5))

def jack_in(sh, ref, name, x, y, tip, normal="GND"):
    """input jack, tip at (x+2, y)"""
    sh.part(JACK, ref, name, G(x), G(y), {"S": Hn("GND"), "T": Hn(tip), "TN": normal},
            fields=at(x - 2, y - 5.2), desc=JACK_DESC)
    PW(sh, "GND", (x + 2, y - 1), (x + 3, y - 1), (x + 3, y - 3), (x + 5, y - 3), (x + 5, y - 2))
