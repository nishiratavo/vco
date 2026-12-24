"""gen_module.py - writes the full VCO module schematic to hardware/module/.

    python3 hardware/scripts/gen_module.py

The schematic is generated: edit this file, not the .kicad_sch files
(running it again overwrites them). Every pin ends in a label or a power
symbol; nets with the same name are connected (across sheets too).
"""
import os, sys
sys.path.insert(0, os.path.dirname(__file__))
from kisch import Project, Sheet

OUT = os.path.join(os.path.dirname(__file__), "..", "module")
P = Project("vco_module", "Dual Juno-style VCO, Eurorack module", "2026-12-24", "draft 1")

U = 2.54
def G(n):        # grid units -> mm
    return round(n * U, 3)

TL074, MCP6004 = "Amplifier_Operational:TL074", "Amplifier_Operational:MCP6004"
JACK = "Connector_Audio:AudioJack2_SwitchT"
OPAMP_PINS = {1: (3, 2, 1), 2: (5, 6, 7), 3: (10, 9, 8), 4: (12, 13, 14)}   # unit: (+, -, out)

def R(sh, ref, val, x, y, top, bot, **kw):
    return sh.part("Device:R", ref, val, G(x), G(y), {"1": top, "2": bot}, **kw)

def C(sh, ref, val, x, y, top, bot, pol=False, **kw):
    return sh.part("Device:C_Polarized" if pol else "Device:C", ref, val, G(x), G(y), {"1": top, "2": bot}, **kw)

def opamp(sh, lib, ref, unit, x, y, plus, minus, out):
    p, m, o = OPAMP_PINS[unit]
    return sh.part(lib, ref, "TL074" if lib == TL074 else "MCP6004", G(x), G(y),
                   {str(p): plus, str(m): minus, str(o): out}, unit=unit)

def opamp_power(sh, lib, ref, x, y, vp, vn):
    return sh.part(lib, ref, "TL074" if lib == TL074 else "MCP6004", G(x), G(y), {"4": vp, "11": vn}, unit=5)

def jack(sh, ref, name, x, y, tip, normal="GND"):
    return sh.part(JACK, ref, name, G(x), G(y), {"S": "GND", "T": tip, "TN": normal},
                   desc="Thonkiconn PJ398SM 3.5 mm jack; TN is the switched normal (tip touches it when unplugged)")

# =========================================================================== power
pw = Sheet(P, "Power", "power.kicad_sch", "Power: Eurorack in, protection, +5 V, +3.3 V, +3.3 VA")
pw.text(G(8), G(8), "Eurorack power in", 2, True)
pw.text(G(8), G(10), "10-pin shrouded header, red stripe = pin 1 = -12 V.\n1N5819 in each rail: a reversed cable cannot reach the circuit.\n10 R + 47 uF filter each rail (as in the Moritz VCO).", 1.27)
pw.part("Connector_Generic:Conn_02x05_Odd_Even", "J101", "Eurorack power", G(14), G(26),
        {"1": "-12V_IN", "2": "-12V_IN", "3": "GND", "4": "GND", "5": "GND", "6": "GND",
         "7": "GND", "8": "GND", "9": "+12V_IN", "10": "+12V_IN"}, fields={"at": (G(10), G(19))})
pw.part("Diode:1N5819", "D101", "1N5819", G(36), G(22), {"A": "+12V_IN", "K": "+12V_D"}, fields={"at": (G(34), G(19.5))}, rot=180)
R(pw, "R101", "10", 46, 22, "+12V_D", "+12V")
C(pw, "C101", "47u 25V", 56, 22, "+12V", "GND", pol=True)
C(pw, "C103", "100n", 64, 22, "+12V", "GND")
pw.part("Diode:1N5819", "D102", "1N5819", G(36), G(34), {"K": "-12V_IN", "A": "-12V_D"}, fields={"at": (G(34), G(31.5))})
R(pw, "R102", "10", 46, 34, "-12V_D", "-12V")
C(pw, "C102", "47u 25V", 56, 34, "GND", "-12V", pol=True)
C(pw, "C104", "100n", 64, 34, "GND", "-12V")
pw.part("power:PWR_FLAG", "#FLG101", "PWR_FLAG", G(72), G(19), {"1": "+12V"})
pw.part("power:PWR_FLAG", "#FLG102", "PWR_FLAG", G(78), G(19), {"1": "-12V"})
pw.part("power:PWR_FLAG", "#FLG103", "PWR_FLAG", G(84), G(19), {"1": "GND"})

pw.text(G(8), G(46), "Logic supply: +12 V -> 5 V -> 3.3 V", 2, True)
pw.text(G(8), G(48), "Two steps keep the 3.3 V regulator cool. Only the 3.3 V regulator uses +5 V.", 1.27)
C(pw, "C105", "330n", 12, 60, "+12V", "GND")
pw.part("Regulator_Linear:L7805", "U101", "L7805", G(22), G(58), {"IN": "+12V", "GND": "GND", "OUT": "+5V"})
C(pw, "C106", "100n", 32, 60, "+5V", "GND")
C(pw, "C107", "10u", 40, 60, "+5V", "GND")
pw.part("Regulator_Linear:AMS1117-3.3", "U102", "AMS1117-3.3", G(50), G(58), {"VI": "+5V", "GND": "GND", "VO": "+3V3"})
C(pw, "C108", "22u", 60, 60, "+3V3", "GND")
pw.text(G(8), G(70), "Analog 3.3 V: ferrite + LC filter for VDDA, the CV op-amps and the pots", 2, True)
pw.text(G(8), G(72), "The ADC uses VDDA as its reference, so the pitch inputs and their offsets\nare built from +3.3VA too: supply drift partly cancels.", 1.27)
pw.part("Device:FerriteBead_Small", "FB101", "600R@100MHz", G(20), G(84), {"1": "+3V3", "2": "+3.3VA"})
C(pw, "C109", "10u", 30, 84, "+3.3VA", "GND")
C(pw, "C110", "100n", 38, 84, "+3.3VA", "GND")
pw.part("power:PWR_FLAG", "#FLG104", "PWR_FLAG", G(46), G(80), {"1": "+3.3VA"})

# =========================================================================== MCU
mc = Sheet(P, "MCU", "mcu.kicad_sch", "MCU: STM32F103CBT6, clock, reset, SWD, UART")
mc.text(G(8), G(8), "STM32F103CBT6 (LQFP-48)", 2, True)
mc.text(G(8), G(10), "Pin use matches vco/inc/config.h. 72 MHz from an 8 MHz crystal.\nPA11/PA12 (USB) are not used for USB: PA11 is OSC1 sub.", 1.27)
X, Y = 60, 40
mcu_nets = {
    "PA0": "PITCH1_ADC", "PA1": "PITCH2_ADC", "PA2": "TUNE1", "PA3": "TUNE2",
    "PA4": "PW_KNOB1", "PA5": "PW_KNOB2", "PA6": "PWCV1_ADC", "PA7": "PWCV2_ADC",
    "PB0": "SAW1_ADC", "PB1": "SAW2_ADC",
    "PA8": "RESET1", "PB15": "PULSE1", "PA11": "SUB1",
    "PB6": "RESET2", "PB7": "PULSE2", "PB8": "SUB2",
    "PB10": "SCL", "PB11": "SDA", "PB12": "LDAC",
    "PA9": "UART_TX", "PA10": "UART_RX", "PA13": "SWDIO", "PA14": "SWCLK",
    "PA15": "SYNC_IN", "PB13": "SYNC_SW", "PC13": "LED",
    "PD0": "OSC_IN", "PD1": "OSC_OUT", "NRST": "NRST", "BOOT0": "BOOT0", "PB2": "BOOT1",
    "PC14": None, "PC15": None, "PA12": None, "PB3": None, "PB4": None, "PB5": None,
    "PB9": None, "PB14": None,
    "1": ("+3V3", "hand"), "24": ("+3V3", "hand"), "36": ("+3V3", "hand"), "48": ("+3V3", "hand"),
    "9": ("+3.3VA", "hand"),
    "23": "GND", "35": ("GND", "hand"), "47": ("GND", "hand"), "8": "GND",
}
mc.part("MCU_ST_STM32F1:STM32F103CBTx", "U201", "STM32F103CBT6", G(X), G(Y), mcu_nets,
        fields={"at": (G(X) + 20.5, G(Y) + 38)}, stub={"8": 2.54})
# VBAT + 3 x VDD joined on top, VDDA on its own to +3.3VA
x0, top = G(X), G(Y) - 40.64
yb = top - 5.08
for dx in (-5.08, -2.54, 0, 2.54):
    mc.wire((x0 + dx, top), (x0 + dx, yb))
mc.wire((x0 - 5.08, yb), (x0 - 2.54, yb), (x0, yb), (x0 + 2.54, yb))
for dx in (-2.54, 0):
    mc.junction(x0 + dx, yb)
mc.wire((x0 - 5.08, yb), (x0 - 7.62, yb))
mc.net_label("+3V3", x0 - 7.62, yb, "l")
mc.wire((x0 + 5.08, top), (x0 + 5.08, yb - 2.54), (x0 + 10.16, yb - 2.54))
mc.net_label("+3.3VA", x0 + 10.16, yb - 2.54, "r")

mc.text(G(90), G(8), "Decoupling (one 100 nF at each VDD pin)", 1.5, True)
for i, ref in enumerate(("C201", "C202", "C203", "C204")):
    C(mc, ref, "100n", 92 + 7 * i, 16, "+3V3", "GND")
C(mc, "C205", "4.7u", 120, 16, "+3V3", "GND")
C(mc, "C206", "100n", 130, 16, "+3.3VA", "GND")
C(mc, "C207", "1u", 137, 16, "+3.3VA", "GND")
mc.text(G(126), G(10), "VDDA", 1.27)

mc.text(G(90), G(28), "8 MHz crystal (HSE)", 1.5, True)
mc.part("Device:Crystal", "Y201", "8MHz", G(100), G(34), {"1": "OSC_IN", "2": "OSC_OUT"}, fields={"at": (G(98), G(31))})
C(mc, "C208", "20p", 94, 40, "OSC_IN", "GND")
C(mc, "C209", "20p", 106, 40, "OSC_OUT", "GND")
mc.text(G(90), G(46), "Load caps: 2 x (CL - 3 pF); 20 pF suits a 12-13 pF crystal.", 1.27)

mc.text(G(120), G(28), "Reset and boot", 1.5, True)
C(mc, "C210", "100n", 122, 36, "NRST", "GND")
R(mc, "R201", "10k", 130, 36, "BOOT0", "GND")
R(mc, "R202", "10k", 138, 36, "BOOT1", "GND")

mc.text(G(90), G(56), "SWD (ST-Link) and UART (status, calibration)", 1.5, True)
mc.part("Connector_Generic:Conn_01x05", "J201", "SWD", G(104), G(66),
        {"1": "+3V3", "2": "SWDIO", "3": "SWCLK", "4": "NRST", "5": "GND"}, fields={"at": (G(102), G(61))})
mc.part("Connector_Generic:Conn_01x03", "J202", "UART 3.3V", G(128), G(66),
        {"1": "UART_TX", "2": "UART_RX", "3": "GND"}, fields={"at": (G(126), G(62))})

mc.text(G(90), G(78), "Status LED (blinks while the control loop runs)", 1.5, True)
R(mc, "R203", "1k", 96, 86, "+3V3", "LED_A")
mc.part("Device:LED", "D201", "LED", G(108), G(86), {"A": "LED_A", "K": "LED"}, fields={"at": (G(106), G(83))})

# =========================================================================== controls
ct = Sheet(P, "Controls", "controls.kicad_sch", "Charge DAC, panel pots and sync switch")
ct.text(G(8), G(8), "MCP4728: ramp charge voltages", 2, True)
ct.text(G(8), G(10), "Internal 2.048 V reference, gain x1. A/B = OSC1/OSC2 charge,\nC/D = optional fine ranges (R502/R602, not fitted).", 1.27)
ct.part("Analog_DAC:MCP4728", "U301", "MCP4728", G(30), G(26),
        {"1": "+3V3", "10": "GND", "2": "SCL", "3": "SDA", "4": "LDAC", "5": None,
         "6": "CHARGE1", "7": "CHARGE2", "8": "FINE1", "9": "FINE2"}, fields={"at": (G(36), G(20))})
R(ct, "R301", "4.7k", 8, 36, "+3V3", "SCL")
R(ct, "R302", "4.7k", 15, 36, "+3V3", "SDA")
C(ct, "C301", "100n", 42, 36, "+3V3", "GND")
C(ct, "C302", "10u", 49, 36, "+3V3", "GND")

ct.text(G(64), G(8), "Panel pots (linear, B taper)", 2, True)
ct.text(G(64), G(10), "Straight into the ADC: 10k is best (100k works with the 100 nF).", 1.27)
for i, (ref, net, name) in enumerate((("RV301", "TUNE1", "TUNE 1"), ("RV302", "TUNE2", "TUNE 2"),
                                      ("RV303", "PW_KNOB1", "PW 1"), ("RV304", "PW_KNOB2", "PW 2"))):
    x = 66 + 16 * i
    ct.part("Device:R_Potentiometer", ref, "10k B", G(x), G(22), {"1": "+3.3VA", "2": net, "3": "GND"},
            fields={"at": (G(x) - 13, G(21)), "Panel": name}, desc=name)
    C(ct, f"C{303 + i}", "100n", x + 6, 32, net, "GND")

ct.text(G(64), G(42), "Sync switch", 2, True)
ct.text(G(64), G(44), "On = OSC2 hard-synced to OSC1 (PB13, internal pull-up).\nFirmware reads it in a later phase; until then use the 's' key.", 1.27)
ct.part("Switch:SW_SPST", "SW301", "SYNC 1>2", G(70), G(54), {"1": "SYNC_SW", "2": "GND"}, fields={"at": (G(66), G(50))})

# =========================================================================== inputs
ip = Sheet(P, "Inputs", "inputs.kicad_sch", "CV inputs (MCP6004 on +3.3VA), saw feedback, sync input")
ip.text(G(8), G(6), "Inverting front-ends: the op-amp output can't leave 0..3.3 V, so the ADC is safe from +-12 V at the jack.", 1.5, True)
ip.text(G(8), G(8.5), "Pitch: 100k/39k, gain -0.39, Vref 2.06 V -> -1 V..+7 V maps to 3.26..0.14 V (2.87 V at 0 V). Two-point calibration absorbs the tolerances.\n"
        "PW CV: 100k/33k, gain -0.33, Vref 1.24 V -> -5..+5 V maps to 3.3..0 V (1.65 V at 0 V).  2.2 nF: about 1.8 kHz low-pass.", 1.27)

def inv_stage(row, unit, jref, jname, jtip, jnormal, rin, rf, cf, rin_v, rf_v, sum_net, ref_net, adc, title):
    y = 22 + row * 24
    ip.text(G(8), G(y - 7), title, 1.5, True)
    jack(ip, jref, jname, 10, y, jtip, jnormal)
    R(ip, rin, rin_v, 26, y, jtip, sum_net)
    opamp(ip, MCP6004, "U401", unit, 44, y, ref_net, sum_net, adc)
    R(ip, rf, rf_v, 58, y, sum_net, adc)
    C(ip, cf, "2.2n", 66, y, sum_net, adc)

inv_stage(0, 1, "J401", "PITCH 1 (1V/oct)", "PITCH1_IN", "GND", "R401", "R402", "C401", "100k", "39k", "P1_SUM", "PITCH_REF", "PITCH1_ADC", "Pitch 1 (OSC1)")
inv_stage(1, 2, "J402", "PITCH 2 (1V/oct)", "PITCH2_IN", "PITCH1_IN", "R403", "R404", "C402", "100k", "39k", "P2_SUM", "PITCH_REF", "PITCH2_ADC", "Pitch 2 (OSC2): unplugged, it follows PITCH 1")
inv_stage(2, 3, "J403", "PW CV 1", "PWCV1_IN", "GND", "R405", "R406", "C403", "100k", "33k", "W1_SUM", "PW_REF", "PWCV1_ADC", "Pulse width CV 1")
inv_stage(3, 4, "J404", "PW CV 2", "PWCV2_IN", "GND", "R407", "R408", "C404", "100k", "33k", "W2_SUM", "PW_REF", "PWCV2_ADC", "Pulse width CV 2")
opamp_power(ip, MCP6004, "U401", 86, 22, "+3.3VA", "GND")
C(ip, "C405", "100n", 94, 22, "+3.3VA", "GND")

ip.text(G(84), G(36), "References (from +3.3VA)", 1.5, True)
R(ip, "R409", "12k", 86, 44, "+3.3VA", "PITCH_REF")
R(ip, "R410", "20k", 86, 54, "PITCH_REF", "GND")
C(ip, "C406", "100n", 94, 54, "PITCH_REF", "GND")
R(ip, "R411", "20k", 104, 44, "+3.3VA", "PW_REF")
R(ip, "R412", "12k", 104, 54, "PW_REF", "GND")
C(ip, "C407", "100n", 112, 54, "PW_REF", "GND")
ip.text(G(84), G(60), "PITCH_REF = 3.3 x 20/32 = 2.06 V\nPW_REF = 3.3 x 12/32 = 1.24 V", 1.27)

ip.text(G(124), G(15), "Saw feedback to the ADC (Phase 4 amplitude calibration)", 1.5, True)
ip.text(G(124), G(17), "RAMP is 0..5.2 V (dips to about -0.3 V at reset): x0.6 -> 0..3.1 V.", 1.27)
for i, (u, rt, rb, ramp, div, adc) in enumerate(((1, "R413", "R414", "RAMP1", "SAW1_DIV", "SAW1_ADC"),
                                                  (2, "R415", "R416", "RAMP2", "SAW2_DIV", "SAW2_ADC"))):
    y = 30 + 22 * i
    R(ip, rt, "22k", 128, y - 4, ramp, div)
    R(ip, rb, "33k", 128, y + 6, div, "GND")
    opamp(ip, MCP6004, "U402", u, 146, y, div, adc, adc)
for u in (3, 4):
    opamp(ip, MCP6004, "U402", u, 146, 74 + 14 * (u - 3), "GND", f"U402{'CD'[u - 3]}_OUT", f"U402{'CD'[u - 3]}_OUT")
ip.text(G(138), G(68), "Spare halves: wired as followers to GND", 1.27)
opamp_power(ip, MCP6004, "U402", 104, 22, "+3.3VA", "GND")
C(ip, "C408", "100n", 112, 22, "+3.3VA", "GND")

ip.text(G(84), G(72), "Sync input (rising edge at the jack -> falling edge at PA15)", 1.5, True)
ip.text(G(84), G(74), "Switches at about 2 V. Base clamped by the 1N4148 and the 47k: +-12 V is safe.", 1.27)
jack(ip, "J405", "SYNC IN", 86, 84, "SYNC_JACK")
R(ip, "R417", "100k", 100, 84, "SYNC_JACK", "SYNC_B")
R(ip, "R418", "47k", 108, 90, "SYNC_B", "GND")
ip.part("Diode:1N4148", "D401", "1N4148", G(116), G(92), {"K": "SYNC_B", "A": "GND"}, fields={"at": (G(114), G(89))})
ip.part("Transistor_BJT:2N3904", "Q401", "2N3904", G(126), G(86), {"B": "SYNC_B", "E": "GND", "C": "SYNC_IN"})
R(ip, "R419", "10k", 134, 80, "+3V3", "SYNC_IN")

# =========================================================================== oscillators
def osc(n):
    b = 500 + 100 * (n - 1)      # reference block: 5xx / 6xx
    s = Sheet(P, f"OSC{n}", f"osc{n}.kicad_sch", f"OSC{n}: ramp core and outputs (TL074 on +-12 V)")
    r = lambda i: f"R{b + i}"
    u = f"U{b + 1}"
    s.text(G(8), G(6), f"OSC{n} ramp core: charge DAC -> inverter x-2 -> integrator with reset -> saw output", 1.5, True)
    s.text(G(8), G(8.5), "Use a genuine TL074/TL084: the integrator must slew about 5 V within the 1.5 us reset (>= 5 V/us).", 1.27)

    y = 22
    s.text(G(8), G(y - 6), "Inverter, gain -2: Vc = -2 x charge", 1.27, True)
    R(s, r(1), "10k", 12, y, f"CHARGE{n}", f"INV{n}_SUM")
    R(s, r(2), "160k", 20, y, f"FINE{n}", f"INV{n}_SUM", dnp=True)
    opamp(s, TL074, u, 1, 38, y, "GND", f"INV{n}_SUM", f"VC{n}")
    R(s, r(3), "20k", 52, y, f"INV{n}_SUM", f"VC{n}")
    s.text(G(8), G(y + 8), f"{r(2)}: optional 16x finer low range from DAC {'CD'[n - 1]} (not fitted).", 1.0)

    s.text(G(66), G(y - 6), "Integrator: ramp from 0 to about 5.2 V, reset by the MCU pulse", 1.27, True)
    R(s, r(4), "18k", 70, y, f"VC{n}", f"INT{n}_SUM")
    opamp(s, TL074, u, 2, 88, y, "GND", f"INT{n}_SUM", f"RAMP{n}")
    s.part("Device:C", f"C{b + 1}", "2.2n C0G", G(102), G(y), {"1": f"RAMP{n}", "2": f"INT{n}_SUM"},
           desc="C0G/NP0 or film: X7R changes with voltage and bends the ramp")
    s.part("Transistor_BJT:2N3904", f"Q{b + 1}", "2N3904", G(112), G(y), {"C": f"RAMP{n}", "E": f"INT{n}_SUM", "B": f"RST{n}_B"})
    R(s, r(5), "1k", 122, y - 4, f"RESET{n}", f"RST{n}_B")
    R(s, r(6), "10k", 122, y + 6, f"RST{n}_B", "GND")
    s.text(G(66), G(y + 12), f"Q{b + 1}: emitter at the virtual ground, so a 3.3 V pin can switch it.", 1.0)

    def out_stage(y, unit, uref, base, inp, sum_, amp, outn, jref, jname, rin, rf, roff, title, note):
        s.text(G(8), G(y - 7), title, 1.27, True)
        R(s, f"R{base}", rin, 12, y, inp, sum_)
        R(s, f"R{base + 2}", roff, 20, y, "-12V", sum_)
        opamp(s, TL074, uref, unit, 38, y, "GND", sum_, amp)
        R(s, f"R{base + 1}", rf, 52, y, sum_, amp)
        R(s, f"R{base + 3}", "1k", 60, y, amp, outn)
        jack(s, jref, jname, 70, y, outn, None)
        s.text(G(8), G(y + 8), note, 1.0)

    out_stage(48, 3, u, b + 7, f"RAMP{n}", f"SAW{n}_SUM", f"SAW{n}_AMP", f"SAW{n}_OUT", f"J{b + 1}", f"SAW {n}",
              "10k", "20k", "47k", "Saw output: 5.1 V - 2 x RAMP (falling saw, 10 Vpp)",
              "-12 V x 20k/47k = +5.1 V offset.")
    out_stage(72, 4, u, b + 11, f"PULSE{n}", f"PUL{n}_SUM", f"PUL{n}_AMP", f"PULSE{n}_OUT", f"J{b + 2}", f"PULSE {n}",
              "10k", "30k", "75k", "Pulse output: 0 / 3.3 V logic -> +4.8 / -5.1 V",
              "Inverted: the firmware can flip the timer polarity if needed.")
    out_stage(96, n, "U701", b + 15, f"SUB{n}", f"SUB{n}_SUM", f"SUB{n}_AMP", f"SUB{n}_OUT", f"J{b + 3}", f"SUB {n}",
              "10k", "30k", "75k", "Sub output (square, one octave down): same stage, in U701 (shared)",
              "U701: A = SUB 1, B = SUB 2, C/D spare.")

    s.text(G(96), G(44), "Supply decoupling, at the chip", 1.27, True)
    opamp_power(s, TL074, u, 100, 54, "+12V", "-12V")
    C(s, f"C{b + 2}", "100n", 108, 50, "+12V", "GND")
    C(s, f"C{b + 3}", "100n", 108, 60, "GND", "-12V")
    if n == 1:
        opamp_power(s, TL074, "U701", 122, 54, "+12V", "-12V")
        C(s, "C701", "100n", 130, 50, "+12V", "GND")
        C(s, "C702", "100n", 130, 60, "GND", "-12V")
        for k, unit in enumerate((3, 4)):
            opamp(s, TL074, "U701", unit, 108, 80 + 12 * k, "GND", f"U701{'CD'[k]}_OUT", f"U701{'CD'[k]}_OUT")
        s.text(G(98), G(72), "U701 spare halves: followers to GND\n(room for a mix output later)", 1.0)
    s.text(G(96), G(110), f"RAMP{n} also goes to the saw feedback buffer (Inputs sheet).", 1.0)

osc(1)
osc(2)

from kisch import q, uid
ROOT_NOTES = [
    (30.48, 22.86, 2.5, "Dual Juno-style DCO, Eurorack module (draft)"),
    (30.48, 30.48, 1.27,
     "Generated by hardware/scripts/gen_module.py: edit the script, not these files.\n"
     "Firmware pin map: vco/inc/config.h. Breadboard version of the ramp core: hardware/vco/.\n"
     "Footprints are not assigned yet (SMD or THT is a PCB-phase decision)."),
    (30.48, 120.65, 1.27,
     "Panel: jacks PITCH 1, PITCH 2 (normalled to 1), PW CV 1, PW CV 2, SYNC IN,\n"
     "SAW 1, PULSE 1, SUB 1, SAW 2, PULSE 2, SUB 2. Pots TUNE 1, TUNE 2, PW 1, PW 2. Switch SYNC 1>2.\n\n"
     "Rails: +-12 V (ramp cores, outputs), +5 V (only feeds the 3.3 V regulator),\n"
     "+3V3 (MCU, DAC, sync pull-up), +3.3VA (VDDA, CV op-amps, pots, references).\n\n"
     "Not drawn yet: jack protection beyond the inverting front-ends, glide / mix output (Phase 6)."),
]
P.root_text = [f'(text {q(s)} (exclude_from_sim no) (at {x} {y} 0) (effects (font (size {sz} {sz}){" bold" if sz > 2 else ""}) (justify left top)) (uuid "{uid("root", s[:20])}"))'
               for x, y, sz, s in ROOT_NOTES]
P.write(OUT)
print("written to", os.path.abspath(OUT))
