"""gen_module.py - writes the full VCO module schematic to hardware/vco/.

    python3 hardware/scripts/gen_module.py

The schematic is generated: edit this file, not the .kicad_sch files
(running it again overwrites them). check_module.py verifies the result.

Drawing rules (same style as the mixer project): signals run left to right on
real wires, feedback sits above the op-amp with the - input on top, grounds and
supplies always hang upright. Labels are only for signals that leave the sheet.
Coordinates are in grid units of 2.54 mm. A net given as Hn("NAME") is wired
by hand with W(); a plain name gets a short stub ending in a label/power symbol.
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from kisch import Project, Sheet, q, uid

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vco")
P = Project("vco", "Dual Juno-style VCO, Eurorack module", "2026-12-24", "draft 2")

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

# =========================================================================== power
pw = Sheet(P, "Power", "power.kicad_sch", "Power: Eurorack in, +5 V, +3.3 V, +3.3 VA")
T(pw, 6, 6, "EURORACK POWER IN", 1.5, True)
T(pw, 6, 7.5, "10-pin shrouded header, red stripe = pin 1 = -12 V. 1N5819 in each rail: a reversed cable cannot reach the circuit.\n"
              "10 R + 47 uF filter each rail (as in the Moritz VCO).")
pw.part("Connector_Generic:Conn_02x05_Odd_Even", "J101", "Eurorack power", G(14), G(24),
        {"1": Hn("-12V_IN"), "2": Hn("-12V_IN"), "9": Hn("+12V_IN"), "10": Hn("+12V_IN"),
         **{str(i): Hn("GND") for i in range(3, 9)}}, mirror=True, fields=at(11, 15))
# GND pins: left column down on the left, right column out to the right
for y in (23, 24, 25):
    W(pw, (12, y), (10, y))
    W(pw, (17, y), (19, y))
W(pw, (10, 23), (10, 25)); PW(pw, "GND", (10, 25), (10, 29))
W(pw, (19, 23), (19, 25)); PW(pw, "GND", (19, 24), (22, 24), (22, 25))
# +12 V: pins 9 and 10 joined over the top
W(pw, (12, 22), (11, 22), (11, 19), (18, 19), (18, 22), (17, 22))
W(pw, (18, 19), (28.5, 19))
pw.part("Diode:1N5819", "D101", "1N5819", G(30), G(19), {"A": Hn("+12V_IN"), "K": Hn("+12V_D")}, rot=180, fields=at(30, 17, 0.8, just=""))
Rh(pw, "R101", "10", 37, 19, Hn("+12V_D"), Hn("+12V"))
W(pw, (31.5, 19), (35.5, 19)); PW(pw, "+12V", (38.5, 19), (64, 19), (64, 18))
C(pw, "C101", "47u 25V", 44, 21.5, Hn("+12V"), "GND", pol=True)
C(pw, "C103", "100n", 52, 21.5, Hn("+12V"), "GND")
W(pw, (44, 19), (44, 20)); W(pw, (52, 19), (52, 20))
# -12 V: pins 1 and 2 joined underneath
W(pw, (12, 26), (11, 26), (11, 34), (18, 34), (18, 26), (17, 26))
W(pw, (18, 34), (28.5, 34))
pw.part("Diode:1N5819", "D102", "1N5819", G(30), G(34), {"K": Hn("-12V_IN"), "A": Hn("-12V_D")}, fields=at(30, 32, 0.8, just=""))
Rh(pw, "R102", "10", 37, 34, Hn("-12V_D"), Hn("-12V"))
W(pw, (31.5, 34), (35.5, 34)); PW(pw, "-12V", (38.5, 34), (64, 34), (64, 35))
C(pw, "C102", "47u 25V", 44, 31.5, Hn("GND"), Hn("-12V"), pol=True)
C(pw, "C104", "100n", 52, 31.5, Hn("GND"), Hn("-12V"))
W(pw, (44, 33), (44, 34)); W(pw, (52, 33), (52, 34))
W(pw, (44, 30), (44, 29), (52, 29), (52, 30)); PW(pw, "GND", (52, 29), (57, 29), (57, 30))

def flag(ref, x, y, net):
    pw.part("power:PWR_FLAG", ref, "PWR_FLAG", G(x), G(y), {"1": Hn(net)}, fields=at(x, y - 1.6, 0, just=""))
flag("#FLG101", 60, 19, "+12V")
flag("#FLG102", 60, 34, "-12V")
flag("#FLG103", 70, 29, "GND"); PW(pw, "GND", (70, 29), (70, 30))

T(pw, 6, 43, "LOGIC SUPPLY: +12 V -> 5 V -> 3.3 V", 1.5, True)
T(pw, 6, 44.5, "Two steps keep the 3.3 V regulator cool. Only the 3.3 V regulator uses +5 V.")
PW(pw, "+12V", (20.0, 51), (8, 51), (8, 50))
C(pw, "C105", "330n", 12, 53.5, Hn("+12V"), "GND"); W(pw, (12, 51), (12, 52))
pw.part("Regulator_Linear:L7805", "U101", "L7805", G(23), G(51), {"IN": Hn("+12V"), "GND": "GND", "OUT": Hn("+5V")}, fields=at(21, 47.6))
W(pw, (26, 51), (45, 51)); PW(pw, "+5V", (30, 51), (30, 50))
C(pw, "C106", "100n", 34, 53.5, Hn("+5V"), "GND"); W(pw, (34, 51), (34, 52))
C(pw, "C107", "10u", 40, 53.5, Hn("+5V"), "GND"); W(pw, (40, 51), (40, 52))
pw.part("Regulator_Linear:AMS1117-3.3", "U102", "AMS1117-3.3", G(48), G(51), {"VI": Hn("+5V"), "GND": "GND", "VO": Hn("+3V3")}, fields=at(46, 47.6))
PW(pw, "+3V3", (51, 51), (62, 51), (62, 50))
C(pw, "C108", "22u", 57, 53.5, Hn("+3V3"), "GND"); W(pw, (57, 51), (57, 52))

T(pw, 6, 63, "ANALOG 3.3 V: ferrite + capacitors for VDDA, the CV op-amps and the pots", 1.5, True)
T(pw, 6, 64.5, "The ADC uses VDDA as its reference, so the pitch inputs and their offsets are built from +3.3VA too: supply drift partly cancels.")
PW(pw, "+3V3", (13, 71), (8, 71), (8, 70))
pw.part("Device:FerriteBead_Small", "FB101", "600R@100MHz", G(14), G(71), {"1": Hn("+3V3"), "2": Hn("+3.3VA")}, rot=90, fields=at(14, 69, 0.8, just=""))
PW(pw, "+3.3VA", (15, 71), (38, 71), (38, 70))
C(pw, "C109", "10u", 21, 73.5, Hn("+3.3VA"), "GND"); W(pw, (21, 71), (21, 72))
C(pw, "C110", "100n", 27, 73.5, Hn("+3.3VA"), "GND"); W(pw, (27, 71), (27, 72))
flag("#FLG104", 33, 71, "+3.3VA")

# =========================================================================== MCU
mc = Sheet(P, "MCU", "mcu.kicad_sch", "MCU: STM32F103CBT6, clock, reset, SWD, UART",
           outs=("RESET1", "RESET2", "PULSE1", "PULSE2", "SUB1", "SUB2", "SCL", "SDA", "LDAC"))
T(mc, 6, 6, "STM32F103CBT6 (LQFP-48)", 1.5, True)
T(mc, 6, 7.5, "Pin use matches vco/inc/config.h. 72 MHz from an 8 MHz crystal.\nPA11/PA12 are not used for USB: PA11 is OSC1 sub.")
X, Y = 60, 40
mc.part("MCU_ST_STM32F1:STM32F103CBTx", "U201", "STM32F103CBT6", G(X), G(Y), {
    "PA0": "PITCH1_ADC", "PA1": "PITCH2_ADC", "PA2": "TUNE1", "PA3": "TUNE2",
    "PA4": "PW_KNOB1", "PA5": "PW_KNOB2", "PA6": "PWCV1_ADC", "PA7": "PWCV2_ADC",
    "PB0": "SAW1_ADC", "PB1": "SAW2_ADC", "PA8": "RESET1", "PB15": "PULSE1", "PA11": "SUB1",
    "PB6": "RESET2", "PB7": "PULSE2", "PB8": "SUB2", "PB10": "SCL", "PB11": "SDA", "PB12": "LDAC",
    "PA15": "SYNC_IN", "PB13": "SYNC_SW",
    "PA9": Hn("UART_TX"), "PA10": Hn("UART_RX"), "PA13": Hn("SWDIO"), "PA14": Hn("SWCLK"), "PC13": Hn("LED"),
    "PD0": Hn("OSC_IN"), "PD1": Hn("OSC_OUT"), "NRST": Hn("NRST"), "BOOT0": Hn("BOOT0"), "PB2": Hn("BOOT1"),
    "PC14": None, "PC15": None, "PA12": None, "PB3": None, "PB4": None, "PB5": None, "PB9": None, "PB14": None,
    "1": Hn("+3V3"), "24": Hn("+3V3"), "36": Hn("+3V3"), "48": Hn("+3V3"), "9": Hn("+3.3VA"),
    "23": Hn("GND"), "35": Hn("GND"), "47": Hn("GND"), "8": Hn("GND")}, fields=at(X + 3, Y + 17.5))
# supplies: VBAT + 3 x VDD together, VDDA on its own
for dx in (-2, -1, 0, 1):
    W(mc, (X + dx, Y - 16), (X + dx, Y - 17))
W(mc, (X - 2, Y - 17), (X + 1, Y - 17)); PW(mc, "+3V3", (X - 2, Y - 17), (X - 2, Y - 18))
PW(mc, "+3.3VA", (X + 2, Y - 16), (X + 2, Y - 17), (X + 5, Y - 17), (X + 5, Y - 18))
W(mc, (X + 1, Y + 16), (X + 1, Y + 17), (X, Y + 17)); PW(mc, "GND", (X, Y + 16), (X, Y + 18))
# reset
W(mc, (X - 7, Y - 13), (X - 9, Y - 13), (X - 9, Y - 16), (X - 19, Y - 16)); L(mc, "NRST", X - 19, Y - 16, "l")
C(mc, "C210", "100n", X - 16, Y - 14.5, Hn("NRST"), "GND")
# boot straps
Rh(mc, "R201", "10k", X - 11, Y - 11, "GND", Hn("BOOT0"), rot=270); W(mc, (X - 9.5, Y - 11), (X - 7, Y - 11))
Rh(mc, "R202", "10k", X - 17, Y, "GND", Hn("BOOT1"), rot=270); W(mc, (X - 15.5, Y), (X - 7, Y))
# crystal
cx = X - 24
mc.part("Device:Crystal", "Y201", "8MHz", G(cx), G(Y - 7.5), {"1": Hn("OSC_IN"), "2": Hn("OSC_OUT")}, rot=270, fields=at(cx - 1, Y - 11.2, 0.9))
W(mc, (X - 7, Y - 9), (cx, Y - 9), (cx - 9, Y - 9))
W(mc, (X - 7, Y - 8), (cx + 2.5, Y - 8), (cx + 2.5, Y - 6), (cx, Y - 6), (cx - 4, Y - 6))
C(mc, "C208", "20p", cx - 9, Y - 7.5, Hn("OSC_IN"), "GND")
C(mc, "C209", "20p", cx - 4, Y - 4.5, Hn("OSC_OUT"), "GND")
T(mc, cx - 13, Y - 13.5, "Load caps: 2 x (CL - 3 pF);\n20 pF suits a 12-13 pF crystal.")
# status LED
W(mc, (X - 7, Y - 6), (X - 8.5, Y - 6), (X - 8.5, Y - 3), (X - 14.5, Y - 3))
mc.part("Device:LED", "D201", "LED", G(X - 16), G(Y - 3), {"A": Hn("LED_A"), "K": Hn("LED")}, rot=180, fields=at(X - 16, Y - 4.8, 0.8, just=""))
Rh(mc, "R203", "1k", X - 20.5, Y - 3, "+3V3", Hn("LED_A")); W(mc, (X - 19, Y - 3), (X - 17.5, Y - 3))
# headers
T(mc, X + 21, Y - 9, "UART: status and calibration", 1.27, True)
mc.part("Connector_Generic:Conn_01x03", "J202", "UART 3.3V", G(X + 26), G(Y - 3),
        {"1": Hn("UART_TX"), "2": Hn("UART_RX"), "3": "GND"}, fields=at(X + 28, Y - 3.5))
W(mc, (X + 7, Y - 4), (X + 24, Y - 4)); W(mc, (X + 7, Y - 3), (X + 24, Y - 3))
T(mc, X + 21, Y + 1.2, "SWD: ST-Link", 1.27, True)
mc.part("Connector_Generic:Conn_01x05", "J201", "SWD", G(X + 26), G(Y + 7),
        {"1": "+3V3", "2": Hn("SWDIO"), "3": Hn("SWCLK"), "4": Hn("NRST"), "5": "GND"}, fields=at(X + 28, Y + 6.5))
W(mc, (X + 7, Y), (X + 17, Y), (X + 17, Y + 6), (X + 24, Y + 6))
W(mc, (X + 7, Y + 1), (X + 15, Y + 1), (X + 15, Y + 7), (X + 24, Y + 7))
W(mc, (X + 24, Y + 8), (X + 20, Y + 8)); L(mc, "NRST", X + 20, Y + 8, "l")
# decoupling
T(mc, 100, 14, "Decoupling: one 100 nF at each VDD pin", 1.27, True)
cap_bank(mc, [("C201", "100n"), ("C202", "100n"), ("C203", "100n"), ("C204", "100n"), ("C205", "4.7u")], 102, 22, 6, "+3V3")
T(mc, 136, 14, "VDDA", 1.27, True)
cap_bank(mc, [("C206", "100n"), ("C207", "1u")], 138, 22, 6, "+3.3VA")

# =========================================================================== controls and inputs
ci = Sheet(P, "Controls and inputs", "controls_inputs.kicad_sch", "Controls and inputs",
           outs=("PITCH1_ADC", "PITCH2_ADC", "PWCV1_ADC", "PWCV2_ADC", "TUNE1", "TUNE2", "PW_KNOB1", "PW_KNOB2",
                 "SAW1_ADC", "SAW2_ADC", "SYNC_IN", "SYNC_SW", "CHARGE1", "CHARGE2", "FINE1", "FINE2"))

def cv_pair(YA, units, jacks, tips, adcs, rins, rfs, cfs, rf_v, ref, rtop, rbot, cref, volts, normalled):
    """two inverting inputs back to back, sharing the reference divider between them"""
    X, YB = 32, YA + 18
    for Y, up, i in ((YA, True, 0), (YB, False, 1)):
        ty = Y - 1 if up else Y + 1
        jack_in(ci, *jacks[i], 8, ty, tips[i], Hn(tips[0]) if normalled and i else "GND")
        W(ci, (10, ty), (X - 9.5, ty))
        inverter(ci, MCP6004, "U401", units[i], X, Y, (rins[i], "100k"), (rfs[i], rf_v), tips[i], tips[i] + "_SUM", adcs[i],
                 plus=ref, cf=(cfs[i], "2.2n"), up=up)
        W(ci, (X + 4, Y), (X + 8, Y)); L(ci, adcs[i], X + 8, Y, "r")
    if normalled:
        W(ci, (15, YA - 1), (15, YB + 3), (10, YB + 3), (10, YB + 2))
    m = YA + 9
    W(ci, (X - 3, YA + 1), (X - 4, YA + 1), (X - 4, m), (X - 4, YB - 1), (X - 3, YB - 1))
    R(ci, *rtop, 18, m - 2.5, "+3.3VA", Hn(ref))
    R(ci, *rbot, 18, m + 2.5, Hn(ref), "GND")
    W(ci, (18, m - 1), (18, m), (18, m + 1))
    C(ci, cref, "100n", 23, m + 2.5, Hn(ref), "GND")
    W(ci, (18, m), (X - 4, m)); W(ci, (23, m), (23, m + 1))
    T(ci, 21.5, m - 1.3, volts)

T(ci, 6, 5, "PITCH 1 AND 2 (1 V/oct): gain -0.39 around 2.06 V. -1..+7 V -> 3.26..0.14 V, 2.87 V at 0 V.", 1.27, True)
T(ci, 6, 6.2, "Op-amps on 3.3 V: the ADC is safe from +-12 V. PITCH 2 unplugged follows PITCH 1.")
cv_pair(18, (1, 2), (("J401", "PITCH 1"), ("J402", "PITCH 2")), ("PITCH1_IN", "PITCH2_IN"), ("PITCH1_ADC", "PITCH2_ADC"),
        ("R401", "R403"), ("R402", "R404"), ("C401", "C402"), "39k", "PITCH_REF", ("R409", "12k"), ("R410", "20k"), "C406", "2.06 V", True)
T(ci, 6, 49, "PULSE WIDTH CV 1 AND 2: gain -0.33 around 1.24 V. -5..+5 V -> 3.3..0 V, 1.65 V at 0 V.", 1.27, True)
cv_pair(61, (3, 4), (("J403", "PW CV 1"), ("J404", "PW CV 2")), ("PWCV1_IN", "PWCV2_IN"), ("PWCV1_ADC", "PWCV2_ADC"),
        ("R405", "R407"), ("R406", "R408"), ("C403", "C404"), "33k", "PW_REF", ("R411", "20k"), ("R412", "12k"), "C407", "1.24 V", False)

# ---- charge DAC
MX, MY = 70, 18
T(ci, 54, 5, "CHARGE DAC: sets the ramp slope of each oscillator", 1.27, True)
T(ci, 54, 6.2, "Internal 2.048 V reference, gain x1. C/D = optional fine ranges.")
ci.part("Analog_DAC:MCP4728", "U301", "MCP4728", G(MX), G(MY + 1),
        {"1": "+3V3", "10": "GND", "2": Hn("SCL"), "3": Hn("SDA"), "4": Hn("LDAC"), "5": None,
         "6": Hn("CHARGE1"), "7": Hn("CHARGE2"), "8": Hn("FINE1"), "9": Hn("FINE2")}, fields=at(MX + 1.5, MY - 3))
for net, dy in (("SCL", 0), ("SDA", 1), ("LDAC", 2)):
    W(ci, (MX - 6, MY + dy), (MX - 15, MY + dy)); L(ci, net, MX - 15, MY + dy, "l")
R(ci, "R301", "4.7k", MX - 13, MY - 4, "+3V3", Hn("SCL")); W(ci, (MX - 13, MY - 2.5), (MX - 13, MY))
R(ci, "R302", "4.7k", MX - 9, MY - 4, "+3V3", Hn("SDA")); W(ci, (MX - 9, MY - 2.5), (MX - 9, MY + 1))
for net, dy in (("CHARGE1", 0), ("CHARGE2", 1), ("FINE1", 2), ("FINE2", 3)):
    W(ci, (MX + 6, MY + dy), (MX + 9, MY + dy)); L(ci, net, MX + 9, MY + dy, "r")
cap_bank(ci, [("C301", "100n"), ("C302", "10u")], MX + 20, MY + 1, 6, "+3V3")

# ---- panel pots
T(ci, 54, 31, "PANEL POTS: linear (B), straight into the ADC", 1.27, True)
for i, (ref, net, name) in enumerate((("RV301", "TUNE1", "TUNE 1"), ("RV302", "TUNE2", "TUNE 2"),
                                      ("RV303", "PW_KNOB1", "PW 1"), ("RV304", "PW_KNOB2", "PW 2"))):
    x, y = 58 + 15 * i, 38
    ci.part("Device:R_Potentiometer", ref, "10k B", G(x), G(y), {"1": "+3.3VA", "2": Hn(net), "3": "GND"},
            fields=at(x - 4, y - 0.5), desc=name)
    T(ci, x + 1.5, y - 2, name, 1.27, True)
    C(ci, f"C{303 + i}", "100n", x + 3, y + 2.5, Hn(net), "GND")
    W(ci, (x + 1.5, y), (x + 3, y), (x + 5, y)); W(ci, (x + 3, y), (x + 3, y + 1))
    L(ci, net, x + 5, y, "r")

# ---- saw feedback
T(ci, 54, 49, "SAW FEEDBACK: the MCU measures the ramp height (Phase 4 calibration)", 1.27, True)
T(ci, 54, 50.2, "RAMP is 0..5.2 V (dips to about -0.3 V at reset): x0.6 -> 0..3.1 V.")
for u, rt, rb, y in ((1, "R413", "R414", 58), (2, "R415", "R416", 74)):
    x, d = 64, f"SAW{u}_DIV"
    W(ci, (56, y - 3), (x, y - 3), (x, y - 2)); L(ci, f"RAMP{u}", 56, y - 3, "l")
    R(ci, rt, "22k", x, y - 0.5, Hn(f"RAMP{u}"), Hn(d))
    W(ci, (x, y + 1), (x, y + 2), (x, y + 3))
    R(ci, rb, "33k", x, y + 4.5, Hn(d), "GND")
    follower(ci, MCP6004, "U402", u, x + 13, y + 3, d, f"SAW{u}_ADC")
    W(ci, (x, y + 2), (x + 10, y + 2))
    W(ci, (x + 17, y + 3), (x + 21, y + 3)); L(ci, f"SAW{u}_ADC", x + 21, y + 3, "r")

# ---- sync
SX, SY = 126, 20
T(ci, SX - 4, 5, "SYNC INPUT: rising edge at the jack -> falling edge at PA15", 1.27, True)
T(ci, SX - 4, 6.2, "Switches at about 2 V. The diode and the 47k protect\nthe base: +-12 V is safe.")
jack_in(ci, "J405", "SYNC IN", SX, SY, "SYNC_JACK")
Rh(ci, "R417", "100k", SX + 8, SY, Hn("SYNC_JACK"), Hn("SYNC_B"))
W(ci, (SX + 2, SY), (SX + 6.5, SY)); W(ci, (SX + 9.5, SY), (SX + 21, SY))
R(ci, "R418", "47k", SX + 11, SY + 3.5, Hn("SYNC_B"), "GND"); W(ci, (SX + 11, SY), (SX + 11, SY + 2))
ci.part("Diode:1N4148", "D401", "1N4148", G(SX + 15), G(SY + 3.5), {"K": Hn("SYNC_B"), "A": "GND"}, rot=270, fields=at(SX + 16, SY + 3))
W(ci, (SX + 15, SY), (SX + 15, SY + 2))
ci.part("Transistor_BJT:2N3904", "Q401", "2N3904", G(SX + 23), G(SY), {"B": Hn("SYNC_B"), "E": "GND", "C": Hn("SYNC_IN")}, fields=at(SX + 25, SY - 0.5))
R(ci, "R419", "10k", SX + 24, SY - 6.5, "+3V3", Hn("SYNC_IN"))
W(ci, (SX + 24, SY - 2), (SX + 24, SY - 5)); W(ci, (SX + 24, SY - 3.5), (SX + 27, SY - 3.5)); L(ci, "SYNC_IN", SX + 27, SY - 3.5, "r")

T(ci, SX - 4, 31, "SYNC SWITCH: on = OSC2 hard-synced to OSC1", 1.27, True)
T(ci, SX - 4, 32.2, "PB13, internal pull-up. The firmware does not read it yet.")
ci.part("Switch:SW_SPST", "SW301", "SYNC 1>2", G(SX + 4), G(38), {"1": Hn("GND"), "2": Hn("SYNC_SW")}, fields=at(SX + 4, 35.5, 0.9, just=""))
PW(ci, "GND", (SX + 2, 38), (SX, 38), (SX, 39)); W(ci, (SX + 6, 38), (SX + 9, 38)); L(ci, "SYNC_SW", SX + 9, 38, "r")

# ---- supplies, spare halves
T(ci, SX - 4, 49, "OP-AMP SUPPLIES", 1.27, True)
supply(ci, MCP6004, "U401", SX, 57, "+3.3VA", "GND", ("C405",))
supply(ci, MCP6004, "U402", SX + 16, 57, "+3.3VA", "GND", ("C408",))
T(ci, SX - 4, 67, "UNUSED HALVES", 1.27, True)
for k, u in enumerate((3, 4)):
    follower(ci, MCP6004, "U402", u, SX + 4 + 16 * k, 74, "GND", f"U402{'CD'[k]}_OUT")

ci.shift(0, G(2))

# =========================================================================== oscillators
def osc(n):
    b = 500 + 100 * (n - 1)      # reference block: 5xx / 6xx
    s = Sheet(P, f"OSC{n}", f"osc{n}.kicad_sch", f"OSC{n}: ramp core and outputs", outs=(f"RAMP{n}",))
    r = lambda i: f"R{b + i}"
    u = f"U{b + 1}"
    vc, isum, ramp, base = f"VC{n}", f"INT{n}_SUM", f"RAMP{n}", f"RST{n}_B"
    T(s, 6, 5, "RAMP CORE: charge voltage -> inverter x-2 -> integrator, reset by the MCU pulse -> saw output", 1.27, True)
    T(s, 6, 6.2, "Use a genuine TL074/TL084: the integrator must fall about 5 V within the 1.5 us reset.")

    # inverter: its output (y = 23) runs straight into the integrator's input resistor
    inverter(s, TL074, u, 1, 22, 23, (r(1), "10k"), (r(3), "20k"), f"CHARGE{n}", f"INV{n}_SUM", vc)
    W(s, (12.5, 22), (11, 22)); L(s, f"CHARGE{n}", 11, 22, "l")
    Rh(s, r(2), "160k", 14, 26, Hn(f"FINE{n}"), Hn(f"INV{n}_SUM"), dnp=True)
    W(s, (12.5, 26), (11, 26)); L(s, f"FINE{n}", 11, 26, "l")
    W(s, (15.5, 26), (17, 26), (17, 22))
    T(s, 7, 28, f"{r(2)}: optional 16x finer low range,\nnot fitted.", 1.0)

    # integrator: capacitor above the op-amp, reset transistor above the capacitor
    X, Y = 44, 24
    opamp(s, TL074, u, 2, X, Y, Hn("GND"), Hn(isum), Hn(ramp), True)
    PW(s, "GND", (X - 3, Y + 1), (X - 3, Y + 1.5))
    Rh(s, r(4), "18k", X - 9, Y - 1, Hn(vc), Hn(isum))
    W(s, (26, Y - 1), (X - 10.5, Y - 1)); W(s, (X - 7.5, Y - 1), (X - 5, Y - 1), (X - 3, Y - 1))
    Ch(s, f"C{b + 1}", "2.2n C0G", X, Y - 5, Hn(isum), Hn(ramp), desc="C0G/NP0 or film: X7R changes with voltage and bends the ramp")
    W(s, (X - 5, Y - 1), (X - 5, Y - 5), (X - 1.5, Y - 5)); W(s, (X + 1.5, Y - 5), (X + 5, Y - 5), (X + 5, Y))
    s.part("Transistor_BJT:2N3904", f"Q{b + 1}", "2N3904", G(X), G(Y - 10), {"E": Hn(isum), "C": Hn(ramp), "B": Hn(base)},
           rot=270, fields=at(X + 1.7, Y - 11.4, 0.9))
    W(s, (X - 5, Y - 5), (X - 5, Y - 9), (X - 2, Y - 9)); W(s, (X + 2, Y - 9), (X + 5, Y - 9), (X + 5, Y - 5))
    Rh(s, r(5), "1k", X - 5, Y - 13, Hn(f"RESET{n}"), Hn(base))
    W(s, (X - 6.5, Y - 13), (X - 9, Y - 13)); L(s, f"RESET{n}", X - 9, Y - 13, "l")
    W(s, (X - 3.5, Y - 13), (X, Y - 13), (X + 8, Y - 13)); W(s, (X, Y - 13), (X, Y - 12))
    R(s, r(6), "10k", X + 8, Y - 11.5, Hn(base), "GND")
    T(s, X - 6, Y + 5, f"The emitter of Q{b + 1} sits at the virtual ground,\nso a 3.3 V pin can switch it.", 1.0)
    # ramp: straight on to the saw stage, and out to the feedback buffer
    W(s, (X + 3, Y), (X + 5, Y), (59.5, Y))
    W(s, (X + 7, Y), (X + 7, Y - 3), (X + 8, Y - 3)); L(s, ramp, X + 8, Y - 3, "r")

    def out_stage(Y, unit, uref, k, inp, jref, name, rf, roff, title):
        X, key = 69, name.replace(" ", "")
        T(s, 57, Y - 9, title, 1.27, True)
        inverter(s, TL074, uref, unit, X, Y, (r(k), "10k"), (r(k + 1), rf), inp, key + "_SUM", key + "_AMP")
        Rh(s, r(k + 2), roff, X - 8, Y + 3, "-12V", Hn(key + "_SUM"))
        W(s, (X - 6.5, Y + 3), (X - 5, Y + 3), (X - 5, Y - 1))
        Rh(s, r(k + 3), "1k", X + 8, Y, Hn(key + "_AMP"), Hn(key + "_OUT"))
        W(s, (X + 4, Y), (X + 6.5, Y)); W(s, (X + 9.5, Y), (X + 12, Y))
        s.part(JACK, jref, name, G(X + 14), G(Y), {"S": "GND", "T": Hn(key + "_OUT"), "TN": None}, rot=180,
               fields=at(X + 17, Y - 0.5), desc=JACK_DESC)
        if inp != ramp:
            W(s, (X - 9.5, Y - 1), (X - 12, Y - 1)); L(s, inp, X - 12, Y - 1, "l")

    out_stage(25, 3, u, 7, ramp, f"J{b + 1}", f"SAW {n}", "20k", "47k", "SAW: 5.1 V - 2 x RAMP (falling, 10 Vpp)")
    out_stage(45, 4, u, 11, f"PULSE{n}", f"J{b + 2}", f"PULSE {n}", "30k", "75k", "PULSE: 0 / 3.3 V -> +4.8 / -5.1 V (inverted)")
    out_stage(65, n, "U701", 15, f"SUB{n}", f"J{b + 3}", f"SUB {n}", "30k", "75k", "SUB: one octave down, same stage (U701 is shared by both oscillators)")

    T(s, 100, 16, "OP-AMP SUPPLIES", 1.27, True)
    supply(s, TL074, u, 104, 25, "+12V", "-12V", (f"C{b + 2}", f"C{b + 3}"))
    if n == 1:
        supply(s, TL074, "U701", 122, 25, "+12V", "-12V", ("C701", "C702"))
        T(s, 100, 38, "UNUSED HALVES OF U701 (room for a mix output)", 1.27, True)
        for k in (0, 1):
            follower(s, TL074, "U701", 3 + k, 108 + 18 * k, 45, "GND", f"U701{'CD'[k]}_OUT")
    s.shift(0, G(2))

osc(1)
osc(2)

# =========================================================================== root page
P.root_pos = {"Controls and inputs": (24, 22), "MCU": (68, 22), "OSC1": (112, 22), "OSC2": (112, 36), "Power": (24, 50)}
P.root_text = [f'(text {q(t)} (exclude_from_sim no) (at {G(x)} {G(y)} 0) (effects (font (size {sz} {sz})) (justify left top)) (uuid "{uid("root", t[:20])}"))'
               for x, y, sz, t in [
    (12, 8, 2.5, "Dual Juno-style DCO, Eurorack module (draft)"),
    (12, 11, 1.27, "Labels with the same name are connected. Supplies are connected on every sheet.\n"
                   "Generated by hardware/scripts/gen_module.py: edit the script, not these files.\n"
                   "Firmware pin map: vco/inc/config.h. Footprints are not assigned yet (SMD or THT is a PCB-phase decision)."),
    (68, 56, 1.27, "Panel: jacks PITCH 1, PITCH 2 (normalled to 1), PW CV 1, PW CV 2, SYNC IN, SAW 1, PULSE 1, SUB 1, SAW 2, PULSE 2, SUB 2.\n"
                   "Pots TUNE 1, TUNE 2, PW 1, PW 2. Switch SYNC 1>2.\n\n"
                   "Rails: +-12 V (ramp cores, outputs), +5 V (only feeds the 3.3 V regulator),\n"
                   "+3V3 (MCU, DAC, sync pull-up), +3.3VA (VDDA, CV op-amps, pots, references).\n\n"
                   "Not drawn yet: jack protection beyond the inverting inputs, glide / mix output (Phase 6)."),
]]
P.write(OUT)
print("written to", os.path.abspath(OUT))
