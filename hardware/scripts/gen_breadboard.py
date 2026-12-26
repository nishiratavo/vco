"""gen_breadboard.py - writes hardware/breadboard_tests.pdf: one page per breadboard
step, the circuit on top and what to do underneath.

    python3 hardware/scripts/gen_breadboard.py

Part numbers are the module's. Every page is checked twice: the drawn wires against
the intended connections, and those connections and values against gen_module.py.
"""
import collections, contextlib, io, os, re, runpy, subprocess, sys, tempfile, textwrap
from concurrent.futures import ThreadPoolExecutor
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, here)
from kisch import Project, Sheet
from draw import *
import draw

def T(sh, x, y, t, size=1.27, bold=False):
    draw.T(sh, x, y, re.sub(r"(?<=\d )us\b|(?<=V/)us\b|(?<=of several )us\b|(?<=_ )us\b", "µs", t.replace("+-", "±")), size, bold)

P = Project("breadboard", "VCO breadboard tests", "2026-12-26", "2")
P.flat = True
OUT_PDF = os.path.join(here, "..", "breadboard_tests.pdf")
SIZE, PITCH = 1.95, 1.36          # text height in mm, line pitch in grid units
NOW, WAIT = "you can do this now", "needs the genuine TL074"
TOTAL = 15

def page(n, title, when, firmware):
    sh = Sheet(P, f"step{n:02d}", f"step{n:02d}.kicad_sch", title, paper="A4")
    T(sh, 5, 3.5, f"STEP {n}: {title}" if n else title, 2.8, True)
    if n:
        T(sh, 5, 5.6, f"{when}    |    Firmware {firmware}    |    step {n} of {TOTAL}", 1.6)
    return sh

def column(sh, x, y, *blocks, width=78):
    """blocks: (heading, [lines]); a line starting with '*' gets a tick box"""
    for head, lines in blocks:
        T(sh, x, y, head, 2.1, True)
        y += PITCH * 1.3
        for ln in lines:
            box = ln.startswith("*")
            for i, part in enumerate(textwrap.wrap(ln.lstrip("* "), width - 4 * box) or [""]):
                if box and i == 0:
                    T(sh, x, y, "[  ]", SIZE)
                T(sh, x + (2.9 if box else 0), y, part, SIZE)
                y += PITCH
        y += PITCH * 0.6
    if y > 82:
        raise SystemExit(f"{sh.file}: text runs off the page (y = {y:.1f})")
    return y

def table(sh, x, y, widths, rows):
    for r_, row in enumerate(rows):
        cx = x
        for w, cell in zip(widths, row):
            T(sh, cx, y, cell, SIZE, r_ == 0)
            cx += w
        y += PITCH * 1.15
    return y

def pot(sh, ref, x, y, net, title):
    sh.part("Device:R_Potentiometer", ref, "10k B", G(x), G(y), {"3": "+3V3", "2": Hn(net), "1": "GND"}, mirror=True, fields=at(x - 4, y - 0.5))
    T(sh, x - 4, y - 6, title, 1.4, True)
    W(sh, (x + 1.5, y), (x + 4, y)); L(sh, net, x + 4, y, "r")

# =========================================================================== overview
s = page(0, "VCO: breadboard rebuild and tests", "", "")
column(s, 5, 7,
    ("How to use this", [
        "One page per step: build the circuit at the top, then tick off the tests below it. Do the steps in order "
        "and leave the earlier circuits in place unless the page says otherwise.",
        "Boxed names such as PA8 are the pins printed on the Blue Pill. Two boxes with the same name are the same wire. "
        "Part numbers (R401, U501...) are the ones in hardware/vco/vco.kicad_pro."]),
    ("Safety rules", [
        "* Never put more than 3.3 V, or a negative voltage, straight on a Blue Pill pin.",
        "* Join all the grounds: Blue Pill, +-12 V supply, scope, UART adapter.",
        "* MCP6004: supply from 3.3 V only, never +-12 V.   TL074: supply from +-12 V.",
        "* Switch the +-12 V off before moving a wire. Steps 1 to 6 do not use it at all.",
        "* TL074 and MCP6004 have the same pinout, so label them. In the wrong socket the MCP6004 dies at once."]),
    ("Order", [
        "Now:  1 base and pitch,  2 pulse width,  3 sync,  4 DAC,  5 pitch inputs,  6 pulse width CV inputs.",
        "When the genuine TL074s arrive:  7 test every chip,  8 ramp core,  9 saw output,  10 oscillator 2,  "
        "11 pulse and sub outputs,  12 saw feedback,  15 mix.",
        "With a 74HC4051 (DIP-16), any time after step 4:  13 knobs,  14 FM inputs. They need no TL074."]),
    ("Firmware", [
        "A = pots, no DAC.   B = A with the DAC.   C = B with the MCP6004 inputs.   D = B with the 74HC4051 and FM.   "
        "E = C with both: the finished module.",
        "Ask me to flash the right one when a page needs a new letter. The calibration stays in flash from A to B. "
        "C and E need a new calibration (step 5)."]),
    ("Serial monitor", [
        "picocom -b 115200 /dev/ttyUSB0      (Ctrl-A then Ctrl-X to leave)",
        "Keys: c calibrate, i show calibration, s sync OSC2 to OSC1, x external sync, p pause the status line, h help.",
        "Status line, for each oscillator: oct = octave (2 = C2), f = frequency, dac = DAC code, pw = pulse width in %."]))
y = 8.5
T(s, 63, 7, "Parts for all the steps", 1.8, True)
y = table(s, 63, y, (17, 9, 28), [
    ("Part", "Quantity", "Used for"),
    ("MCP6004", "2", "steps 5, 6 (U401) and 12, 14 (U402)"),
    ("74HC4051, DIP-16", "1", "steps 13 and 14 (U302)"),
    ("TL074, genuine", "3", "steps 7 to 11, 15 (U501, U601, U701)"),
    ("MCP4728 board", "1", "step 4"),
    ("2N3904", "3", "sync, reset 1, reset 2"),
    ("1N4148", "1", "sync"),
    ("Potentiometer 10k", "7", "steps 1 and 2 (fewer: see step 2)"),
    ("2.2 nF C0G or film", "2", "ramp cores: must not be X7R"),
    ("Capacitor 2.2 nF, any", "6", "input filters"),
    ("Capacitor 100 nF", "16", "supply pins, references, knobs"),
    ("Capacitor 10 uF", "4", "3.3 V, DAC (or 1 uF), +12 V, -12 V"),
    ("Resistor 1k", "10", ""), ("Resistor 4.7k", "2", "if the DAC board has no pull-ups"),
    ("Resistor 10k", "13", "plus 2 for each missing CV pot"), ("Resistor 12k", "3", ""), ("Resistor 18k", "2", "15k to 22k also works"),
    ("Resistor 20k", "7", "or two 10k in series"), ("Resistor 22k", "2", ""), ("Resistor 30k", "4", ""),
    ("Resistor 33k", "6", ""), ("Resistor 39k", "2", ""), ("Resistor 47k", "4", ""),
    ("Resistor 75k", "4", ""), ("Resistor 100k", "9", "")])
T(s, 63, y + 1.5, "Pinouts", 1.8, True)
for i, t in enumerate(("TL074 and MCP6004, notch at the top, pin 1 at the top left:",
                       "   1 OUT A    2 -A    3 +A    4 V+    5 +B    6 -B    7 OUT B",
                       "   8 OUT C    9 -C   10 +C   11 V-   12 +D   13 -D   14 OUT D",
                       "2N3904, flat side towards you, legs down:  E  B  C",
                       "1N4148: the black band is the cathode (the bar of the symbol).")):
    T(s, 63, y + 3 + i * PITCH, t, SIZE)

# =========================================================================== 1 base and pitch
s = page(1, "Blue Pill, serial, pitch and tune", NOW, "A")
s.part("Connector_Generic:Conn_01x04", "J1", "ST-Link", G(24), G(16), {"1": "+3V3", "2": Hn("SWDIO"), "3": Hn("SWCLK"), "4": "GND"}, fields=at(26, 15.5))
T(s, 8, 9.5, "Programmer: 4-pin header at the end of the board", 1.4, True)
for i, net in enumerate(("SWDIO", "SWCLK")):
    W(s, (22, 16 + i), (18, 16 + i)); L(s, net, 18, 16 + i, "l")
s.part("Connector_Generic:Conn_01x03", "J2", "UART adapter", G(24), G(29), {"1": Hn("PA9"), "2": Hn("PA10"), "3": "GND"}, fields=at(29, 28.5))
T(s, 8, 24.5, "Serial adapter, set to 3.3 V", 1.4, True)
for i, (net, t) in enumerate((("PA9", "RX"), ("PA10", "TX"), (None, "GND"))):
    if net:
        W(s, (22, 28 + i), (18, 28 + i)); L(s, net, 18, 28 + i, "l")
    T(s, 25.7, 27.7 + i, t, 1.2)
pot(s, "RV901", 50, 17, "PA0", "PITCH (stands in for the 1 V/oct input)")
pot(s, "RV301", 50, 31, "PA2", "TUNE 1")
pot(s, "RV304", 72, 31, "PA3", "TUNE 2")
C(s, "C902", "10u", 94, 17, "+3V3", "GND")
T(s, 90, 11, "On the 3.3 V rail", 1.4, True)
column(s, 5, 39,
    ("Build", [
        "* Take the 3.3 V rail from the 3V3 pin and join the grounds.",
        "* If USB powers the Blue Pill, leave the ST-Link's 3.3 V wire off.",
        "* Adapter RX goes to PA9 and adapter TX to PA10 (crossed).",
        "* Set both TUNE pots to the middle, then ask me to flash firmware A."]),
    ("Test the start-up", [
        "* The boot message says 'vco phase 4' or later, 'firmware A' and 'calibration loaded from flash'.",
        "* The status line updates and the LED changes once a second.",
        "* 'pp' stays below about 60 with the pots still.",
        "PA4 to PA7 are still open, so the pw values wander. That is normal until step 2."]),
    ("Test the pitch", [
        "* Turn PITCH over its range: oct 1 and oct 2 move together, smoothly.",
        "* TUNE 1 moves only OSC1 and TUNE 2 only OSC2, two octaves each way."]))
y = 39
T(s, 63, y, "Pitch with both TUNE pots in the middle (approximate)", 1.8, True)
y = table(s, 63, y + 1.5, (13, 10, 16), [("PA0 voltage", "oct", "frequency"), ("0 V", "2.0", "65 Hz"), ("0.41 V", "3.0", "131 Hz"),
                                      ("0.83 V", "4.0", "262 Hz"), ("1.65 V", "6.0", "1047 Hz"), ("2.48 V", "8.0", "4186 Hz")])
column(s, 63, y + 1,
    ("Test the outputs with the scope (all 0 to 3.3 V)", [
        "* PA8 and PB6: a 1.5 us pulse at the start of every period (OSC1 and OSC2).",
        "* PB15 and PB7: the pulse waves, same frequency as PA8 and PB6.",
        "* PA11 and PB8: square waves at half that frequency (the subs).",
        "* No missing or extra pulses while you sweep the pitch slowly."]),
    ("If it fails", ["No text: swap RX and TX, check 115200 baud.",
                     "Pitch jumps: check the ground and 3.3 V ends of the PITCH pot."]), width=70)

# =========================================================================== 2 pulse width
s = page(2, "pulse width knobs and CV", NOW, "A")
for ref, x, yy, net, t in (("RV305", 14, 17, "PA4", "PW 1 knob"), ("RV308", 14, 31, "PA5", "PW 2 knob"),
                           ("RV902", 46, 17, "PA6", "PW CV 1 (stands in for the jack)"), ("RV903", 46, 31, "PA7", "PW CV 2 (stands in for the jack)")):
    pot(s, ref, x, yy, net, t)
T(s, 76, 12.4, "Not enough pots?", 1.4, True)
R(s, "R901", "10k", 80, 20, "+3V3", Hn("PA6")); R(s, "R902", "10k", 80, 26, Hn("PA6"), "GND")
W(s, (80, 21.5), (80, 23), (80, 24.5)); W(s, (80, 23), (84, 23)); L(s, "PA6", 84, 23, "r")
T(s, 86, 27.5, "Two 10k instead of a CV pot = 0 V of CV.\nThe same for PA7. A knob pin (PA4, PA5)\nmay go straight to GND = 50 %.", 1.4)
column(s, 5, 39,
    ("Build", [
        "* Four 10k pots as drawn, or fewer with the replacement on the right. Leave none of PA4 to PA7 open.",
        "* Set the CV pots to the middle: 1.65 V on PA6 and PA7. That means 'no CV'."]),
    ("Test the knobs", [
        "* PW 1 fully down: pw 50 %. Fully up: pw 95 %. Only OSC1 changes.",
        "* The same for PW 2 and OSC2.",
        "* Scope PB15 (OSC1) and PB7 (OSC2): the high time follows the pw number."]))
column(s, 63, 39,
    ("Test the CV", [
        "* Knob down, CV pot from the middle towards 3.3 V: pw rises to 95 % and stops there.",
        "* Knob down, CV pot towards 0 V: pw falls to 5 % and stops there.",
        "* Knob up (95 %), CV pot towards 0 V: pw falls to about 45 %."]),
    ("Test for glitches", [
        "* Turn a knob quickly: the edge slides with no flicker, and PA8 and PB6 do not move.",
        "* Repeat at a low note (oct 3) and a high one (oct 8)."]), width=70)

# =========================================================================== 3 sync
s = page(3, "sync", NOW, "A")
T(s, 6, 9.5, "Test 2 only: one jumper", 1.4, True)
T(s, 6, 11.5, "a wire from PB8 straight to PA15", 1.4)
T(s, 6, 15.5, "Test 3: remove the jumper, then build this", 1.4, True)
x, y = 24, 28
W(s, (x - 12, y), (x - 1.5, y)); L(s, "PB8", x - 12, y, "l")
T(s, 6, 30, "PB8 stands in for the\nSYNC IN jack", 1.3)
Rh(s, "R417", "100k", x, y, Hn("PB8"), Hn("SYNC_B")); W(s, (x + 1.5, y), (x + 16, y))
R(s, "R418", "47k", x + 5, y + 3.5, Hn("SYNC_B"), "GND"); W(s, (x + 5, y), (x + 5, y + 2))
s.part("Diode:1N4148", "D401", "1N4148", G(x + 10), G(y + 3.5), {"K": Hn("SYNC_B"), "A": "GND"}, rot=270, fields=at(x + 11, y + 3))
W(s, (x + 10, y), (x + 10, y + 2))
s.part("Transistor_BJT:2N3904", "Q401", "2N3904", G(x + 18), G(y), {"B": Hn("SYNC_B"), "E": "GND", "C": Hn("PA15")}, fields=at(x + 20, y - 0.5))
R(s, "R419", "10k", x + 19, y - 6.5, "+3V3", Hn("PA15"))
W(s, (x + 19, y - 2), (x + 19, y - 5)); W(s, (x + 19, y - 3.5), (x + 24, y - 3.5)); L(s, "PA15", x + 24, y - 3.5, "r")
column(s, 5, 39,
    ("Test 1: OSC2 synced to OSC1 (no new wiring)", [
        "* Scope CH1 on PA8 (trigger), CH2 on PB6. Turn TUNE 2 up so OSC2 is higher than OSC1.",
        "* Without sync the PB6 pulses drift past PA8.",
        "* Press s. The status line shows 'sync 1>2'. PB6 now stands still, and one of its pulses starts with every PA8 pulse.",
        "* Sweep TUNE 2: the PB6 pattern changes but stays locked to PA8.",
        "* PB7 (pulse 2) restarts with every PA8 pulse too.",
        "* Press s again: the drift comes back."]),
    ("Test 2: external sync, direct", [
        "* Leave s off. Turn TUNE 1 up so OSC1 is higher than the PB8 square wave.",
        "* Jumper PB8 to PA15, then press x. The status line shows 'ext'.",
        "* CH1 on PB8 (trigger, falling edge), CH2 on PA8: PA8 restarts at every falling edge of PB8."]))
column(s, 63, 39,
    ("Test 3: the sync input circuit", [
        "* Press x (external sync off), remove the jumper and build the circuit.",
        "* CH1 on PB8, CH2 on PA15: PA15 is PB8 upside down, 0 to 3.3 V.",
        "* Press x: PA8 now restarts at every rising edge of PB8 (the transistor inverts).",
        "* Press s as well: OSC2 follows OSC1, so all the outputs lock to PB8."]),
    ("If it fails", [
        "PA15 stays high: check the 2N3904 legs (E B C) and that the base reaches about 0.6 V.",
        "PA15 stays low: is the collector shorted, or is the jumper still there?",
        "s and x are off again after every reset."]), width=70)

# =========================================================================== 4 DAC
s = page(4, "MCP4728 DAC", NOW, "B")
X, Y = 46, 21
s.part("Analog_DAC:MCP4728", "U301", "MCP4728", G(X), G(Y + 1),
       {"1": "+3V3", "10": "GND", "2": Hn("PB10"), "3": Hn("PB11"), "4": Hn("PB12"), "5": None,
        "6": Hn("VOUTA"), "7": Hn("VOUTB"), "8": None, "9": None}, fields=at(X + 1.5, Y - 3))
for i, net in enumerate(("PB10", "PB11", "PB12")):
    W(s, (X - 6, Y + i), (X - 18, Y + i)); L(s, net, X - 18, Y + i, "l")
R(s, "R301", "4.7k", X - 15, Y - 4, "+3V3", Hn("PB10")); W(s, (X - 15, Y - 2.5), (X - 15, Y))
R(s, "R302", "4.7k", X - 10, Y - 4, "+3V3", Hn("PB11")); W(s, (X - 10, Y - 2.5), (X - 10, Y + 1))
T(s, 6, 29, "Leave R301 and R302 out if the DAC board already has pull-ups:\nmeasure VDD to SCL without power. 10k or less means it has them.", 1.4)
for i, net in enumerate(("VOUTA", "VOUTB")):
    W(s, (X + 6, Y + i), (X + 12, Y + i)); L(s, net, X + 12, Y + i, "r")
T(s, X + 17, Y - 0.5, "OSC1 charge voltage: measure here", 1.4); T(s, X + 17, Y + 0.9, "OSC2 charge voltage: measure here", 1.4)
C(s, "C301", "100n", 88, 14, "+3V3", "GND"); C(s, "C302", "1u", 96, 14, "+3V3", "GND")
column(s, 5, 39,
    ("Build", [
        "* SCL to PB10, SDA to PB11, LDAC to PB12, VDD to 3.3 V.",
        "* Check the SCL wire twice: it was the fault last time.",
        "* Then ask me to flash firmware B."]),
    ("Test the connection", [
        "* The boot message does NOT say 'MCP4728 not responding'.",
        "* 'i2c err' stays at 0 for a minute, also while you turn the pots.",
        "* With the pots still, PB10 and PB11 rest near 3.3 V between messages."]),
    ("Test the voltages (meter on DC volts)", [
        "* VOUTA in mV is about half the osc1 'dac' number.",
        "* VOUTB in mV is about half the osc2 'dac' number. VOUTB has never been tested.",
        "* Turn TUNE 2: only VOUTB moves."]))
T(s, 63, 39, "Expected voltages, and room for yours", 1.8, True)
y = table(s, 63, 40.5, (7, 10, 13, 11, 11), [("oct", "dac", "ideal", "VOUTA", "VOUTB"), ("6.0", "215", "108 mV", "______", "______"),
                                       ("7.0", "430", "215 mV", "______", "______"), ("8.0", "861", "431 mV", "______", "______"),
                                       ("9.0", "1722", "861 mV", "______", "______")])
column(s, 63, y + 1,
    ("Notes", [
        "Last time VOUTA read about 22 mV high at every note. The same again is fine; write down whether VOUTB has a "
        "similar offset. It makes the ramp too tall in the low octaves until Phase 4 corrects it."]),
    ("If it fails", [
        "'Not responding': check SCL and SDA for a swap, for the pull-ups, and that neither wire sits at 0 V."]), width=70)

# =========================================================================== 5, 6 CV inputs
def cv_page(n, title, fw, u, names, adcs, rins, rfs, cfs, rf_v, ref, rtop, rbot, cref, volts, src, uref="U401", cap="C405", when=NOW):
    s = page(n, title, when, fw)
    X, YA, YB = 42, 17, 31
    for Y, up, i in ((YA, True, 0), (YB, False, 1)):
        ty = Y - 1 if up else Y + 1
        inverter(s, MCP6004, uref, u[i], X, Y, (rins[i], "100k"), (rfs[i], rf_v), names[i], names[i] + "_SUM", adcs[i],
                 plus=ref, cf=(cfs[i], "2.2n"), up=up)
        W(s, (X - 9.5, ty), (X - 14, ty)); L(s, names[i], X - 14, ty, "l")
        W(s, (X + 4, Y), (X + 9, Y)); L(s, adcs[i], X + 9, Y, "r")
    m = 24
    W(s, (X - 3, YA + 1), (X - 4, YA + 1), (X - 4, m), (X - 4, YB - 1), (X - 3, YB - 1))
    R(s, *rtop, X - 16, m - 2.5, "+3V3", Hn(ref)); R(s, *rbot, X - 16, m + 2.5, Hn(ref), "GND")
    W(s, (X - 16, m - 1), (X - 16, m), (X - 16, m + 1)); W(s, (X - 16, m), (X - 4, m))
    C(s, cref, "100n", X - 10, m + 2.5, Hn(ref), "GND"); W(s, (X - 10, m), (X - 10, m + 1))
    T(s, X - 9.5, m - 1.3, volts, 1.4)
    pot(s, "RV904", 10, 24, src, "Test voltage")
    supply(s, MCP6004, uref, 68, 18, "+3V3", "GND", (cap,))
    return s

s = cv_page(5, "pitch inputs (MCP6004 on 3.3 V)", "C", (1, 2), ("PITCH1_IN", "PITCH2_IN"), ("PA0", "PA1"), ("R401", "R403"), ("R402", "R404"),
            ("C401", "C402"), "39k", "PITCH_REF", ("R409", "12k"), ("R410", "20k"), "C406", "2.06 V", "PITCH1_IN")
T(s, 84, 11, "Other two op-amps, until step 6:", 1.4, True)
T(s, 84, 12.8, "pin 10 and pin 12 to GND,\npin 9 to pin 8,\npin 13 to pin 14.", 1.4)
T(s, 5, 30, "Also wire the test voltage\nto PITCH2_IN for now.", 1.4)
column(s, 5, 42,
    ("Build", [
        "* Remove the PITCH pot from PA0: the op-amp drives that pin now.",
        "* Supply U401 from 3.3 V (pin 4) and GND (pin 11), with C405 next to it.",
        "* Connect the test voltage to both inputs. Leave PA0 and PA1 open at first."]),
    ("Test with the meter, before connecting PA0 and PA1", [
        "* Pins 3 and 5 are at about 2.06 V.",
        "* Pins 1 and 7 follow the table on the right, within about 0.1 V.",
        "* Connect pin 1 to PA0 and pin 7 to PA1, and ask me to flash firmware C.",
        "* The boot message says 'no stored calibration, using defaults'. That is expected."]),
    ("Calibrate: this sets the tuning, so use the meter", [
        "* TUNE pots in the middle. Press c, set exactly 1.000 V at the test pot, Enter.",
        "* Set exactly 3.000 V, Enter. It must say 'saved to flash'."]))
T(s, 63, 42, "Input and output", 1.8, True)
y = table(s, 63, 43.5, (12, 17, 12, 12), [("Input", "pin 1, pin 7", "mine: 1", "mine: 7"), ("0 V", "2.87 V", "______", "______"),
                                    ("1 V", "2.48 V", "______", "______"), ("2 V", "2.09 V", "______", "______"), ("3 V", "1.70 V", "______", "______")])
column(s, 63, y + 1,
    ("Test the tracking", [
        "* 0 V gives oct 2, 1 V gives oct 3, 2 V gives oct 4, 3 V gives oct 5, all within 0.01.",
        "* 'pp' stays below about 60.",
        "* Give the inputs separate voltages: PITCH1_IN moves only OSC1 and PITCH2_IN only OSC2. OSC2's own input has never been tested.",
        "* Optional: play a sequencer into PITCH1_IN (ground joined). The 100k makes Eurorack levels safe here."]),
    ("If it fails", [
        "'Not plausible': the 1 V and 3 V steps were swapped, or one input is not connected."]), width=70)

s = cv_page(6, "pulse width CV inputs (same MCP6004)", "C", (3, 4), ("PWCV1_IN", "PWCV2_IN"), ("PA6", "PA7"), ("R405", "R407"), ("R406", "R408"),
            ("C403", "C404"), "33k", "PW_REF", ("R411", "20k"), ("R412", "12k"), "C407", "1.24 V", "PWCV1_IN")
T(s, 84, 11, "The supply is already there from step 5", 1.4, True)
T(s, 5, 30, "Then move it to PWCV2_IN.\nWire an unused input to GND.", 1.4)
column(s, 5, 42,
    ("Build", [
        "* Remove the temporary links on pins 8, 9, 10, 12, 13 and 14 of U401.",
        "* Remove the two CV pots (or the 10k pairs) from PA6 and PA7.",
        "* Wire both inputs to GND first. An open input is not 0 V here."]),
    ("Test with the meter, before connecting PA6 and PA7", [
        "* Pins 10 and 12 are at about 1.24 V.",
        "* Pins 8 and 14 follow the table on the right.",
        "* Then connect pin 8 to PA6 and pin 14 to PA7. The firmware stays the same."]))
T(s, 63, 42, "Input and output", 1.8, True)
y = table(s, 63, 43.5, (12, 17, 20), [("Input", "pin 8, pin 14", "pw, knob down"), ("0 V", "1.65 V", "50 %"), ("1 V", "1.32 V", "60 %"),
                                ("2 V", "0.99 V", "70 %"), ("3 V", "0.66 V", "80 %")])
column(s, 63, y + 1,
    ("Test the pulse width", [
        "* With 0 V in, the knobs still give 50 to 95 %.",
        "* Knob down: pw follows the table within about 2 %. A higher voltage widens the pulse.",
        "* PWCV1_IN moves only OSC1 and PWCV2_IN only OSC2.",
        "* Optional: an LFO of up to +-5 V gives smooth movement on PB15 and PB7."]), width=70)

# =========================================================================== 7 chip test
s = page(7, "test every TL074 before using it", WAIT, "any")
X, Y = 42, 20
W(s, (18, Y - 1), (26.5, Y - 1)); L(s, "PA8", 18, Y - 1, "l")
Rh(s, "R903", "1k", 28, Y - 1, Hn("PA8"), Hn("PLUS")); W(s, (29.5, Y - 1), (X - 3, Y - 1))
follower(s, TL074, "U9", 4, X, Y, "PLUS", "OUT"); W(s, (X + 4, Y), (X + 10, Y)); L(s, "SCOPE", X + 10, Y, "r")
supply(s, TL074, "U9", 78, 20, "+12V", "-12V", ("C903", "C904"))
T(s, 6, 30, "U9 = the chip being tested. Leave its other pins open for this short test.", 1.4)
column(s, 5, 39,
    ("Build", [
        "* +-12 V supply off. Add 10 uF on each 12 V rail and 100 nF at pins 4 and 11.",
        "* Before inserting the chip, switch on and measure: pin 4 is +12 V, pin 11 is -12 V. Switch off.",
        "* Insert the chip with the notch the right way round. Join the supply ground to the Blue Pill ground."]),
    ("Test each chip", [
        "* Scope CH1 on PA8 (trigger), CH2 on pin 14, 1 V and 0.5 us per division.",
        "* Good: a clean 3.3 V pulse, 1.5 us wide, with edges of about 0.4 us or less.",
        "* Bad: a small triangle of about 1 V. That is what the fake chips did. Do not use it.",
        "* The chip stays cool.",
        "* Mark each good chip."]))
column(s, 63, 39,
    ("Why this matters", [
        "The ramp has to fall about 5 V during the 1.5 us reset pulse, so the op-amp needs at least 5 V/us. "
        "A genuine TL074 typically does 13 V/us. The old ones did 0.66 V/us, so the ramp never got back to zero and hit the + rail."]),
    ("Results", ["Chip 1: edge time ________ us      good / bad", "Chip 2: edge time ________ us      good / bad",
                 "Chip 3: edge time ________ us      good / bad", "Chip 4: edge time ________ us      good / bad"]),
    ("Rule from here on", ["Switch the +-12 V off before you move any wire."]), width=70)

# =========================================================================== ramp core
def core(s, n, Y, x0=0):
    """charge voltage -> RAMP; the RAMP node ends at (x0 + 49, Y)"""
    b = 500 + 100 * (n - 1)
    r = lambda i: f"R{b + i}"
    u, vout, reset = f"U{b + 1}", "VOUTA" if n == 1 else "VOUTB", "PA8" if n == 1 else "PB6"
    X = x0 + 20
    inverter(s, TL074, u, 1, X, Y - 1, (r(1), "10k"), (r(3), "20k"), vout, "INV_SUM", "VC")
    W(s, (X - 9.5, Y - 2), (X - 11, Y - 2)); L(s, vout, X - 11, Y - 2, "l")
    X = x0 + 42
    opamp(s, TL074, u, 2, X, Y, Hn("GND"), Hn("INT_SUM"), Hn("RAMP"), True)
    PW(s, "GND", (X - 3, Y + 1), (X - 3, Y + 1.5))
    Rh(s, r(4), "18k", X - 10, Y - 1, Hn("VC"), Hn("INT_SUM"))
    W(s, (x0 + 24, Y - 1), (X - 11.5, Y - 1)); W(s, (X - 8.5, Y - 1), (X - 5, Y - 1), (X - 3, Y - 1))
    Ch(s, f"C{b + 1}", "2.2n C0G", X, Y - 5, Hn("INT_SUM"), Hn("RAMP"))
    W(s, (X - 5, Y - 1), (X - 5, Y - 5), (X - 1.5, Y - 5)); W(s, (X + 1.5, Y - 5), (X + 5, Y - 5), (X + 5, Y))
    s.part("Transistor_BJT:2N3904", f"Q{b + 1}", "2N3904", G(X), G(Y - 10), {"E": Hn("INT_SUM"), "C": Hn("RAMP"), "B": Hn("BASE")},
           rot=270, fields=at(X + 1.7, Y - 11.4, 0.9))
    W(s, (X - 5, Y - 5), (X - 5, Y - 9), (X - 2, Y - 9)); W(s, (X + 2, Y - 9), (X + 5, Y - 9), (X + 5, Y - 5))
    Rh(s, r(5), "1k", X - 5, Y - 13, Hn(reset), Hn("BASE"))
    W(s, (X - 6.5, Y - 13), (X - 9, Y - 13)); L(s, reset, X - 9, Y - 13, "l")
    W(s, (X - 3.5, Y - 13), (X, Y - 13), (X + 8, Y - 13)); W(s, (X, Y - 13), (X, Y - 12))
    R(s, r(6), "10k", X + 8, Y - 11.5, Hn("BASE"), "GND")
    W(s, (X + 3, Y), (X + 5, Y), (X + 7, Y))
    return u

def out(s, X, Y, unit, uref, k, inp, rf, roff, name):
    """inverting output stage with offset; the input enters at (X-9.5, Y-1)"""
    inverter(s, TL074, uref, unit, X, Y, (f"R{k}", "10k"), (f"R{k + 1}", rf), inp, name + "_SUM", name + "_AMP")
    Rh(s, f"R{k + 2}", roff, X - 8, Y + 3, "-12V", Hn(name + "_SUM"))
    W(s, (X - 6.5, Y + 3), (X - 5, Y + 3), (X - 5, Y - 1))
    Rh(s, f"R{k + 3}", "1k", X + 7.5, Y, Hn(name + "_AMP"), Hn(name))
    W(s, (X + 4, Y), (X + 6, Y)); W(s, (X + 9, Y), (X + 11, Y)); L(s, name, X + 11, Y, "r")

s = page(8, "ramp core, oscillator 1", WAIT, "B to E")
u = core(s, 1, 25, 2)
L(s, "RAMP", 51, 25, "r")
supply(s, TL074, u, 72, 22, "+12V", "-12V", ("C502", "C503"))
T(s, 88, 14, "Op-amps C and D, until steps 9 and 11:", 1.4, True)
T(s, 88, 15.8, "pin 10 and pin 12 to GND,\npin 9 to pin 8,\npin 13 to pin 14.", 1.4)
T(s, 88, 22, "Q501: the EMITTER goes to pin 6,\nthe COLLECTOR to pin 7.\nC501 must be C0G or film, not X7R.", 1.4)
column(s, 5, 34,
    ("Build", [
        "* +-12 V off. Use a chip that passed step 7. VOUTA comes from the DAC (step 4).",
        "* Leave the PA8 end of R505 unconnected at first.",
        "* Never connect RAMP to a Blue Pill pin."]),
    ("Test the inverter (meter)", [
        "* +-12 V on. Pin 1 reads -2 x VOUTA. At oct 8 that is about -0.9 V."]),
    ("Test the ramp", [
        "* Without PA8, pin 7 sits near the + rail. That is normal: nothing resets it.",
        "* +-12 V off, connect R505 to PA8, +-12 V on again.",
        "* CH1 on PA8 (trigger), CH2 on pin 7 (RAMP), oct 8.",
        "* RAMP is a straight line from about 0 V to about 5.4 V, and falls back at every PA8 pulse.",
        "* It has a short flat bottom close to 0 V, then the next ramp starts.",
        "* Sweep the pitch from oct 7 to oct 10: the height stays roughly the same."]))
T(s, 63, 34, "Height at each octave: please send me this table", 1.8, True)
y = table(s, 63, 35.5, (8, 14, 14, 14), [("oct", "VOUTA", "top of RAMP", "bottom")] + [(f"{o}.0", "________", "________", "________") for o in range(4, 11)])
column(s, 63, y + 1,
    ("What to expect", [
        "The ideal height is 5.2 V. The DAC's +22 mV offset makes it about 5.4 V at oct 8, about 6.3 V at oct 6 and near the "
        "+ rail at oct 4. The table is what Phase 4 needs to correct that."]),
    ("If it fails", [
        "Stuck near +11 V: Q501 turned round, no pulse on its base (about 0.7 V high), or a slow TL074 (step 7).",
        "Stuck near -11 V: pin 1 should be negative. Check R501 and R503.",
        "Curved ramp: C501 is probably X7R.",
        "Does not reach 0 V at the top octave: change R505 to 680 ohm."]), width=70)

s = page(9, "saw output, oscillator 1", WAIT, "B to E")
W(s, (18, 20), (30.5, 20)); L(s, "RAMP", 18, 20, "l")
T(s, 8, 22, "From U501 pin 7 (step 8)", 1.4)
out(s, 40, 21, 3, "U501", 507, "RAMP", "20k", "47k", "SAW_OUT")
column(s, 5, 34,
    ("Build", [
        "* +-12 V off. Remove the links on pins 8, 9 and 10. Pin 10 goes to GND again as drawn.",
        "* The supply and its capacitors are already there from step 8."]),
    ("Test", [
        "* CH1 on RAMP, CH2 on SAW_OUT, oct 8.",
        "* SAW_OUT is the ramp upside down and twice as tall: from about +5 V down to about -5.5 V, then a fast jump up.",
        "* It is centred on 0 V, within about 0.5 V.",
        "* The line is straight, with no flat top or bottom from oct 7 to oct 10.",
        "* Optional: listen to it through the mixer, volume down first."]))
column(s, 63, 34,
    ("How the numbers come out", [
        "SAW_OUT = 5.1 V - 2 x RAMP.  The 5.1 V comes from -12 V x 20k / 47k.",
        "In the low octaves the ramp is too tall (step 8), so the saw may flatten near -11 V. Phase 4 fixes that."]),
    ("If it fails", [
        "Only negative, from 0 V to -10 V: R509 is missing or not on -12 V.",
        "Stuck at a rail: pins 9 and 10 swapped, or the old link is still on pin 8."]), width=70)

s = page(10, "oscillator 2: ramp core and saw", WAIT, "B to E")
u = core(s, 2, 25, 2)
W(s, (51, 25), (65.5, 25)); W(s, (54, 25), (54, 22), (55, 22)); L(s, "RAMP", 55, 22, "r")
out(s, 75, 26, 3, u, 607, "RAMP", "20k", "47k", "SAW_OUT")
supply(s, TL074, u, 98, 14, "+12V", "-12V", ("C602", "C603"))
T(s, 66, 10, "Op-amp D (pins 12 to 14), until step 11:\npin 12 to GND, pin 13 to pin 14.", 1.4)
column(s, 5, 36,
    ("Build", [
        "* +-12 V off. This is steps 8 and 9 again on a second tested TL074.",
        "* Only two connections differ: VOUTB instead of VOUTA, and PB6 instead of PA8."]),
    ("Test", [
        "* Pin 1 reads -2 x VOUTB.",
        "* CH1 on PB6 (trigger), CH2 on pin 7: the same ramp as oscillator 1.",
        "* SAW_OUT is the same falling saw, about +5 V to -5.5 V at oct 8.",
        "* Turn TUNE 2: only this oscillator moves. OSC1's saw does not change."]))
T(s, 63, 36, "Height at each octave: please send me this table too", 1.8, True)
y = table(s, 63, 37.5, (8, 14, 14, 14), [("oct", "VOUTB", "top of RAMP", "bottom")] + [(f"{o}.0", "________", "________", "________") for o in range(4, 11)])
column(s, 63, y + 1,
    ("Test the sync you can hear", [
        "* TUNE 2 up, press s: OSC2's ramp restarts early with every OSC1 pulse, so its shape changes.",
        "* Sweep TUNE 2 slowly: the classic hard sync sound, with OSC2's pitch following OSC1."]), width=70)

# =========================================================================== 11 pulse and sub
s = page(11, "pulse and sub outputs", WAIT, "any")
for x, t, unit, uref, k, inp, name in ((28, "Pulse 1", 4, "U501", 511, "PB15", "PULSE_OUT"), (84, "Sub 1", 1, "U701", 515, "PA11", "SUB_OUT")):
    T(s, x - 20, 9.5, t, 1.4, True)
    W(s, (x - 9.5, 19), (x - 13, 19)); L(s, inp, x - 13, 19, "l")
    out(s, x, 20, unit, uref, k, inp, "30k", "75k", name)
supply(s, TL074, "U701", 48, 27, "+12V", "-12V", ("C701", "C702"))
T(s, 66, 28.5, "U701 is a third tested TL074. Until they are used, wire each spare\nop-amp's + pin to GND and its - pin to its own output.", 1.4)
column(s, 5, 37,
    ("Build", [
        "* +-12 V off. Remove the link between pins 13 and 14 of U501.",
        "* Build both circuits. These need no DAC, only a TL074 that passed step 7."]),
    ("Test pulse 1", [
        "* CH1 on PB15, CH2 on PULSE_OUT: about +4.8 V when PB15 is low and about -5.1 V when it is high.",
        "* The PW 1 knob changes the width at the output.",
        "* The edges take about 1 us or less."]),
    ("Test sub 1", [
        "* CH1 on PA11, CH2 on SUB_OUT: the same levels, a square wave one octave below PULSE_OUT."]))
T(s, 63, 37, "The same for oscillator 2", 1.8, True)
y = table(s, 63, 38.5, (15, 9, 13, 14), [("Output", "From", "Op-amp", "Resistors"), ("Pulse 2", "PB7", "U601 D", "R611 to R614"), ("Sub 2", "PB8", "U701 B", "R615 to R618")])
T(s, 63, y, "Same values and order: 10k in, 30k feedback, 75k to -12 V, 1k out.", SIZE)
column(s, 63, y + 2,
    ("Notes", [
        "Both outputs are upside down compared with the Blue Pill pin. It does not change the sound, and the firmware can flip it later."]),
    ("If it fails", [
        "Swings from 0 V to -10 V: the 75k is missing or not on -12 V.",
        "Slanted edges of several us: a slow TL074 (step 7)."]), width=70)

# =========================================================================== 12 saw feedback
s = page(12, "saw feedback to the ADC", WAIT, "B to E, phase 4 or later")
for x, uu, rt, rb, ramp, pin in ((22, 1, "R413", "R414", "RAMP1", "PB0"), (66, 2, "R415", "R416", "RAMP2", "PB1")):
    y = 14
    W(s, (x - 8, y - 3), (x, y - 3), (x, y - 2)); L(s, ramp, x - 8, y - 3, "l")
    R(s, rt, "22k", x, y - 0.5, Hn(ramp), Hn(f"DIV{uu}")); W(s, (x, y + 1), (x, y + 2), (x, y + 3))
    R(s, rb, "33k", x, y + 4.5, Hn(f"DIV{uu}"), "GND")
    follower(s, MCP6004, "U402", uu, x + 13, y + 3, f"DIV{uu}", pin); W(s, (x, y + 2), (x + 10, y + 2))
    W(s, (x + 17, y + 3), (x + 22, y + 3)); L(s, pin, x + 22, y + 3, "r")
supply(s, MCP6004, "U402", 101, 26, "+3V3", "GND", ("C408",))
T(s, 6, 25, "RAMP1 = U501 pin 7, RAMP2 = U601 pin 7.\nOther two op-amps: pins 10 and 12 to GND, pin 9 to pin 8, pin 13 to pin 14.", 1.4)
column(s, 5, 34,
    ("Build", [
        "* Everything off. U402 is an MCP6004 on 3.3 V. It is the only link from RAMP to the Blue Pill.",
        "* Leave PB0 and PB1 unconnected at first."]),
    ("Test before connecting PB0 and PB1", [
        "* 3.3 V on first, then +-12 V. CH1 on RAMP1, CH2 on U402 pin 1, oct 9.",
        "* Pin 1 shows the same ramp at 0.6 times the height: about 3.2 V when RAMP is 5.3 V.",
        "* It never goes above 3.3 V or below 0 V, even in the low octaves.",
        "* The same for RAMP2 and pin 7.",
        "* Then connect pin 1 to PB0 and pin 7 to PB1. The pitch and the ramps must not change."]))
column(s, 63, 34,
    ("Test the ramp calibration", [
        "* The boot message says 'vco phase 4' or later. If not, ask me to flash it.",
        "* Press r: the status line shows 'ramp' for each oscillator, within about 0.2 V of the scope at oct 9.",
        "* Press a and wait about 15 s. Every line should say about 5.000 V, and the end 'saved to flash'.",
        "* On the scope, RAMP stays at about 5 V from oct 3 to oct 10, for both oscillators.",
        "* Glide with the PITCH pot: no jumps in the height."]),
    ("If it fails", [
        "'No ramp on the feedback pin': check U402 and the wire to PB0 or PB1.",
        "'Too tall even with the DAC at 0', oct 2 to 4 only: op-amp or ground offset. Send me the numbers.",
        "'Ramp' stops at 5.5 V: the buffer is at 3.3 V, its limit, which protects the pin."]), width=70)

# =========================================================================== 13 knobs
s = page(13, "knobs through the 74HC4051", "you can do this once you have a 74HC4051", "D")
KX, KY = 92, 22
mux = {"16": "+3V3", "8": Hn("GND"), "7": Hn("GND"), "6": Hn("GND"), "3": Hn("PA2"), "11": Hn("PB3"), "10": Hn("PB4"), "9": Hn("PB5"),
       **{f"A{c}": Hn("GND") for c in range(4)}}
for ref, cap, x, ch, name in (("RV301", "C303", 12, 7, "TUNE 1"), ("RV302", "C304", 32, 6, "FINE 1"), ("RV304", "C306", 66, 4, "TUNE 2")):
    net, y, lane = name.replace(" ", "_"), 15, KY - 3 + ch
    mux[f"A{ch}"] = Hn(net)
    s.part("Device:R_Potentiometer", ref, "10k B", G(x), G(y), {"3": "+3V3", "2": Hn(net), "1": "GND"}, mirror=True, fields=at(x - 4, y - 0.5))
    T(s, x - 4, y - 6, name, 1.4, True)
    C(s, cap, "100n", x + 4, y + 2.5, Hn(net), "GND")
    W(s, (x + 1.5, y), (x + 4, y), (x + 10, y), (x + 10, lane), (KX - 4, lane)); W(s, (x + 4, y), (x + 4, y + 1))
mux["A5"] = Hn("FINE_2")
R(s, "R904", "10k", 50, 13, "+3V3", Hn("FINE_2")); R(s, "R905", "10k", 50, 18, Hn("FINE_2"), "GND")
W(s, (50, 14.5), (50, 15.5), (50, 16.5)); W(s, (50, 15.5), (56, 15.5), (56, KY + 2), (KX - 4, KY + 2))
T(s, 44, 21.5, "FINE 2: fixed\nat the middle", 1.4, True)
s.part("74xx:74HC4051", "U302", "74HC4051", G(KX), G(KY), mux, rot=180, mirror=True, fields=at(KX + 1, KY - 6.5))
for c in range(4):
    W(s, (KX - 4, KY - 3 + c), (KX - 6, KY - 3 + c))
W(s, (KX - 6, KY), (KX - 6, KY - 3)); PW(s, "GND", (KX - 6, KY - 3), (KX - 9, KY - 3), (KX - 9, KY - 2.5))
for net, dy in (("PA2", -3), ("PB3", -1), ("PB4", 0), ("PB5", 1)):
    W(s, (KX + 3, KY + dy), (KX + 7, KY + dy)); L(s, net, KX + 7, KY + dy, "r")
PW(s, "GND", (KX + 3, KY + 3), (KX + 4, KY + 3), (KX + 4, KY + 7))
W(s, (KX, KY + 6), (KX, KY + 6.5), (KX - 1, KY + 6.5), (KX - 1, KY + 6)); PW(s, "GND", (KX, KY + 6.5), (KX, KY + 7))
C(s, "C311", "100n", 105, 13, "+3V3", "GND")
T(s, 6, 29, "Pins 13, 14, 15 and 12 to GND: both PW knobs and both FM knobs all the way down.\n100k pots also work, with the 100 nF.", 1.4)
column(s, 5, 36,
    ("Build", [
        "* Power off. Take the old wires off PA2, PA3, PA4 and PA5. PA3 to PA5 stay open for now.",
        "* Pin 16 to 3.3 V. Pins 6, 7 and 8 to GND. C311 next to the chip.",
        "* Pin 3 to PA2, pin 11 to PB3, pin 10 to PB4, pin 9 to PB5.",
        "* Every pot you connect needs its 100 nF. Leave none of the eight inputs open.",
        "* PITCH pot on PA0, PA6 and PA7 at 1.65 V (step 2), as before.",
        "* Ask me to flash firmware D."]),
    ("Test the knobs", [
        "* Press k: the status line now shows every knob in %, and the voltages at the FM inputs.",
        "* tune1, fine1 and tune2 go from 0 to 100 % with their own pot, and nothing else moves by more than 0.2.",
        "* fine2 is about 50, the PW and FM knobs 0."]))
column(s, 63, 36,
    ("Test the other inputs", [
        "* Try the FINE 1 pot on pins 5, 12, 13, 14 and 15, one at a time. First take that pin off GND (pin 5: off the "
        "two 10k), or the pot can short 3.3 V to GND. Pin 2 may stay open meanwhile.",
        "* Put each pin back afterwards. The knob that moves is:"]), width=70)
y = table(s, 66, 45, (9.5,) * 5, [("pin 5", "pin 12", "pin 13", "pin 14", "pin 15"), ("fine2", "pw1", "pw2", "fm2", "fm1")])
column(s, 63, y + 1,
    ("Test the pitch (press k again)", [
        "* TUNE 1: two octaves each way, OSC1 only. TUNE 2 the same for OSC2.",
        "* FINE 1: about 0.167 octave (2 semitones) each way, OSC1 only.",
        "* Pots still: 'oct' moves by no more than about 0.002."]),
    ("If it fails", [
        "All knobs show the same: PB3, PB4 and PB5 do not reach the chip, or pin 6 is not at GND.",
        "Two knobs swapped, or one shows twice: two of the PB3 to PB5 wires are swapped, or one is loose.",
        "One knob follows another a little: its 100 nF is missing."]), width=70)

# =========================================================================== 14 FM
s = cv_page(14, "FM inputs (second MCP6004)", "D", (3, 4), ("FM1_IN", "FM2_IN"), ("PA3", "PA4"), ("R420", "R422"), ("R421", "R423"),
            ("C409", "C410"), "33k", "FM_REF", ("R424", "20k"), ("R425", "12k"), "C411", "1.24 V", "FM1_IN", "U402", "C408", "after step 13")
T(s, 84, 11, "The other two op-amps, if step 12 is not built:", 1.4, True)
T(s, 84, 12.8, "pin 3 and pin 5 to GND,\npin 2 to pin 1,\npin 6 to pin 7.", 1.4)
T(s, 5, 30, "Then move it to FM2_IN.\nWire an unused input to GND.", 1.4)
column(s, 5, 42,
    ("Build", [
        "* Step 13 must work. U402 runs on 3.3 V, never on +-12 V.",
        "* Wire both inputs to GND first. Leave PA3 and PA4 open."]),
    ("Test with the meter, before connecting PA3 and PA4", [
        "* Pins 10 and 12 are at about 1.24 V.",
        "* Pins 8 and 14 follow the table on the right.",
        "* Then connect pin 8 to PA3 and pin 14 to PA4."]),
    ("Store the zero", [
        "* Both inputs at GND. Press z, then Enter. It must say 'saved to flash'.",
        "* Press k: 'fm in' shows 0.00 V for both, within 0.01.",
        "* With 1 V on FM1_IN it shows 1.00 V, within about 0.03."]))
T(s, 63, 42, "Input and output", 1.8, True)
y = table(s, 63, 43.5, (12, 17, 20), [("Input", "pin 8, pin 14", "pitch, FM knob up"), ("0 V", "1.65 V", "no change"), ("1 V", "1.32 V", "+1 octave"),
                                ("2 V", "0.99 V", "+2 octaves")])
column(s, 63, y + 1,
    ("Test the FM", [
        "* FM knobs down (pins 15 and 14 of the 74HC4051 at GND): the voltage does not change the pitch at all.",
        "* Take pin 15 off GND, then wire it to 3.3 V, which is FM 1 fully up: OSC1 follows the table. OSC2 does not move.",
        "* The same for FM2_IN, pin 14 and OSC2.",
        "* Input at GND, pin 15 from GND to 3.3 V: 'oct' stays within 0.005.",
        "* Optional: the FINE 1 pot on pin 15 and an LFO in: vibrato, deeper as you turn up. Half way gives a quarter of the full depth."]),
    ("Note", ["On the module FM 2 follows FM 1 when nothing is plugged in. That is done by the jack, so it is not tested here."]), width=70)

# =========================================================================== 15 mix
s = page(15, "mix output", WAIT, "B to E")
X, Y = 46, 19
inverter(s, TL074, "U701", 3, X, Y, ("R701", "100k"), ("R703", "47k"), "SAW1", "MIX_SUM", "MIX_AMP")
W(s, (X - 9.5, Y - 1), (X - 13, Y - 1)); L(s, "SAW1", X - 13, Y - 1, "l")
Rh(s, "R702", "100k", X - 8, Y + 3, Hn("SAW2"), Hn("MIX_SUM")); W(s, (X - 9.5, Y + 3), (X - 13, Y + 3)); L(s, "SAW2", X - 13, Y + 3, "l")
W(s, (X - 6.5, Y + 3), (X - 5, Y + 3), (X - 5, Y - 1))
Rh(s, "R704", "1k", X + 7.5, Y, Hn("MIX_AMP"), Hn("MIX_OUT")); W(s, (X + 4, Y), (X + 6, Y)); W(s, (X + 9, Y), (X + 12, Y)); L(s, "MIX_OUT", X + 12, Y, "r")
T(s, 6, 27, "SAW1 = U501 pin 8, SAW2 = U601 pin 8: the op-amp side of the 1k resistors.\nU701 already has its supply from step 11. Its last op-amp: pin 12 to GND, pin 13 to pin 14.", 1.4)
column(s, 5, 36,
    ("Build", [
        "* Steps 9, 10 and 11 must work.",
        "* +-12 V off. Remove the link between pins 8 and 9 of U701. Pin 10 stays at GND.",
        "* Leave the SAW2 end of R702 unconnected at first."]),
    ("Test", [
        "* CH1 on SAW1, CH2 on MIX_OUT, oct 8: SAW1 upside down (now rising) and about half as tall, 5 V from top to bottom.",
        "* Connect SAW2: both saws are there, added together.",
        "* It never goes beyond about +-5.5 V, and no top or bottom is cut off.",
        "* The SAW 1 and SAW 2 outputs themselves have not changed.",
        "* Tune both to almost the same note: the height swells and fades slowly. In the mixer you hear the beating."]))
column(s, 63, 36,
    ("How the numbers come out", [
        "MIX = -0.47 x (SAW1 + SAW2).  Two saws of 10 V each give at most 9.4 V, a normal Eurorack level."]),
    ("If it fails", [
        "Only one saw: R701 or R702 is not connected to pin 9.",
        "Stuck near a rail: pins 9 and 10 swapped, or R703 missing.",
        "Flat tops: a saw is too tall. Do the ramp calibration first (step 12, key a)."]), width=70)

# =========================================================================== checks and export
def intended(sheet):
    want = collections.defaultdict(set)
    for p in sheet.parts:
        for pin in p.pins:
            net = p.nets.get(pin.num, p.nets.get(pin.name))
            net = net[0] if isinstance(net, tuple) else net
            if net and not p.ref.startswith("#"):
                want[net].add((p.ref, pin.num))
    return want

def drawn(sch, tmp):
    f = sch + ".net"
    subprocess.run(["kicad-cli", "sch", "export", "netlist", "-o", f, sch], check=True, capture_output=True)
    txt = open(f).read()
    out = set()
    for blk in re.split(r'\(net \(code', txt[txt.find("(nets"):])[1:]:
        if '(name "unconnected' not in blk:
            out.add(frozenset(re.findall(r'\(node \(ref "([^"]+)"\) \(pin "([^"]+)"', blk)))
    return out - {frozenset()}

with contextlib.redirect_stdout(io.StringIO()):
    module = runpy.run_path(os.path.join(here, "gen_module.py"))["P"]
mod_net, mod_val = {}, {}
for sh in module.sheets:
    for p in sh.parts:
        # the module uses the SMD versions, with other pin numbers on the transistors
        mod_val[p.ref] = {"MMBT3904": "2N3904", "1N4148W": "1N4148"}.get(p.value, p.value)
    for net, nodes in intended(sh).items():
        for node in nodes:
            if node[0][0] == "Q":
                node = (node[0], {"1": "2", "2": "1"}.get(node[1], node[1]))
            mod_net[node] = {"+3.3VA": "+3V3"}.get(net, net)

with tempfile.TemporaryDirectory(dir=os.path.expanduser("~")) as tmp:
    P.write(tmp)
    def work(sh):
        sch = os.path.join(tmp, sh.file)
        pdf = sch + ".pdf"
        subprocess.run(["kicad-cli", "sch", "export", "pdf", "-e", "-n", "--exclude-pdf-property-popups", "-o", pdf, sch], check=True, capture_output=True)
        return pdf, drawn(sch, tmp)
    with ThreadPoolExecutor(4) as ex:
        done = list(ex.map(work, P.sheets))
    bad = pins_ = 0
    for sh, (_pdf, got) in zip(P.sheets, done):
        want = intended(sh)
        pins_ += sum(map(len, want.values()))
        if {frozenset(v) for v in want.values()} != got:
            bad += 1
            print(f"{sh.file}: drawn wires differ:", {frozenset(v) for v in want.values()} ^ got)
        for p in sh.parts:
            if p.ref in mod_val and p.value != mod_val[p.ref]:
                bad += 1
                print(f"{sh.file}: {p.ref} is {p.value}, module has {mod_val[p.ref]}")
        for net, nodes in want.items():
            there = {mod_net[n] for n in nodes if n in mod_net}
            if net == "GND":     # a 74HC4051 input at GND = that knob fully down
                there -= {k for k in there if re.fullmatch(r"(PW|FM)_KNOB[12]", k)}
            if len(there) > 1 or (net in ("GND", "+3V3", "+12V", "-12V") and there - {net}):
                bad += 1
                print(f"{sh.file}: {net} joins module nets {there}")
    print(f"{len(P.sheets)} pages, {pins_} pin connections, {bad} problems")
    if bad:
        sys.exit(1)
    subprocess.run(["pdfunite", *[pdf for pdf, _ in done], OUT_PDF], check=True)
print("written to", os.path.abspath(OUT_PDF))
