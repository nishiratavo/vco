"""parts_list.py - writes hardware/PARTS.md: the parts of gen_module.py, counted, with
LCSC numbers and spares for ordering.

    python3 hardware/scripts/parts_list.py
"""
import collections, contextlib, io, os, re, runpy, sys
here = os.path.dirname(os.path.abspath(__file__))
with contextlib.redirect_stdout(io.StringIO()):
    P = runpy.run_path(os.path.join(here, "gen_module.py"))["P"]

CHIPS, SEMI, CAPS, RES, PANEL = "Chips", "Other semiconductors, crystal, ferrite", "Capacitors", "Resistors, 1 %", "Panel and connectors"
# value: (section, description, LCSC number, price each, stock seen, note), looked up 2026-12-26
KNOWN = {
    "STM32F103CBT6": (CHIPS, "STM32F103CBT6 or STM32F103C8T6, LQFP-48", "C8734", 1.53, 115954, "The number is the C8T6: the firmware fits it (it needs less than 64 KB). The CBT6 (C8304) was nearly sold out"),
    "MCP4728": (CHIPS, "MCP4728T-E/UN, MSOP-10", "C478093", 2.64, 7881, "The bare chip, not the breakout board"),
    "MCP6004": (CHIPS, "MCP6004T-I/SL, SOIC-14", "C7378", 0.49, 36339, "The DIP ones on hand do not fit the PCB"),
    "TL074": (CHIPS, "TL074HIDR, SOIC-14, Texas Instruments", "C2878713", 0.26, 9429, "Must be genuine (guide step 7). Same part as in the mixer"),
    "74HC4051": (CHIPS, "74HC4051D, SOIC-16, Nexperia", "C9386", 0.22, 52128, "For the breadboard buy one in DIP-16 as well"),
    "L7805": (CHIPS, "L7805CDT-TR, TO-252 (DPAK), ST", "C310413", 0.38, 88953, ""),
    "LP5907MFX-3.3": (CHIPS, "LP5907MFX-3.3, SOT-23-5, Texas Instruments", "", 0, 0, "Already bought. Otherwise LCSC C80670"),
    "MMBT3904": (SEMI, "MMBT3904, SOT-23", "C20526", 0.012, 3096630, "Breadboard: 2N3904"),
    "SS14": (SEMI, "SS14 Schottky diode, SMA", "C2480", 0.019, 2652398, ""),
    "1N4148W": (SEMI, "1N4148W, SOD-123", "C81598", 0.012, 2704688, "Breadboard: 1N4148"),
    "8MHz": (SEMI, "Crystal 8 MHz, 20 pF, HC-49S-SMD", "C12674", 0.10, 219972, "C208 and C209 are chosen for 20 pF"),
    "600R@100MHz": (SEMI, "Ferrite bead GZ2012D601TF, 600 ohm, 0805", "C1017", 0.02, 391438, ""),
    "LED": (SEMI, "3 mm LED", "", 0, 0, "Any colour"),
    "47u 25V": (CAPS, "47 uF 25 V electrolytic, SMD 6.3 x 5.4 mm", "C7469965", 0.04, 11878, ""),
    "2.2n C0G": (CAPS, "2.2 nF C0G 5 %, 50 V, 0805", "C28260", 0.036, 89069, "Ramp capacitors: never X7R"),
    "2.2n": (CAPS, "2.2 nF X7R, 50 V, 0805", "C107146", 0.008, 447495, "C0G is fine too"),
    "33p": (CAPS, "33 pF C0G, 50 V, 0805", "C107115", 0.007, 815612, ""),
    "100n": (CAPS, "100 nF X7R, 50 V, 0805", "C49678", 0.019, 13011351, ""),
    "330n": (CAPS, "330 nF X7R, 50 V, 0805", "C107132", 0.029, 373461, ""),
    "1u": (CAPS, "1 uF X7R, 50 V, 0805", "C28323", 0.051, 4180373, "The 3.3 V rail may not have more than 10 uF in total"),
    "4.7u": (CAPS, "4.7 uF X5R, 25 V, 0805", "C1779", 0.035, 2481965, ""),
    "10u": (CAPS, "10 uF X5R, 25 V, 0805", "C15850", 0.069, 9495996, ""),
    "10k B": (PANEL, "RK097N vertical pot, B10K", "", 0, 0, "On hand: check that there are enough, the mixer uses the same ones"),
    "SYNC 1>2": (PANEL, "Sub-miniature toggle, 3 pins (SPDT, ON-ON), pins 2.54 mm apart", "", 0, 0, "To find. Candidate: LCSC C1788487, body 8.3 x 5.2 mm; check its pin spacing and lever height first"),
    "Eurorack power": (PANEL, "2x5 shrouded header, 2.54 mm", "", 0, 0, ""),
    "UART 3.3V": (PANEL, "1x3 pin header, 2.54 mm", "", 0, 0, ""),
    "SWD": (PANEL, "1x5 pin header, 2.54 mm", "", 0, 0, ""),
}

def ohms(v):
    m = re.match(r"([\d.]+)([kM]?)$", v)
    return float(m.group(1)) * {"": 1, "k": 1e3, "M": 1e6}[m.group(2)]

parts = {p.ref: p for sh in P.sheets for p in sh.parts if not p.ref.startswith("#")}
rows = collections.defaultdict(list)
for ref, p in parts.items():
    if ref[0] == "R" and ref[1].isdigit():
        key = (RES, f"{p.value}, {'1206' if '1206' in P.footprints[ref] else '0805'}", "", 0, 0, "")
    elif p.lib_id.startswith("Connector_Audio"):
        key = (PANEL, "PJ398SM mono jack (Thonkiconn)", "", 0, 0, "On hand: check that there are enough")
    elif p.value in KNOWN:
        key = KNOWN[p.value]
    else:
        sys.exit(f"not in the list: {ref} {p.value}")
    rows[key].append(ref)

order = lambda r: (re.match(r"\D+", r).group(), int(re.search(r"\d+", r).group()))
out = ["# Parts", "", "Written by `scripts/parts_list.py` from the schematic; do not edit. Enough for one module.",
       "Prices and stock come from a copy of LCSC's catalogue on 2026-12-26: check them in the cart. Prices exclude shipping and",
       "import tax. \"Buy\" includes spares. LCSC sells small parts in fixed multiples, often 10, 50 or 100.", "",
       "**Do not order the PCB before steps 7 to 15 of `breadboard_tests.pdf` pass.** A change there can still change values here."]
total = 0
for s in (CHIPS, SEMI, CAPS, RES, PANEL):
    out += ["", f"## {s}", "", "| Part | Used | Buy | LCSC | Price | Note | Where |", "|---|---|---|---|---|---|---|"]
    keys = [k for k in KNOWN.values() if k in rows and k[0] == s] + [k for k in rows if k not in KNOWN.values() and k[0] == s]
    if s == RES:
        keys.sort(key=lambda k: ohms(k[1].split(",")[0]))
    for k in keys:
        n = len(rows[k])
        spare = 0 if s == PANEL else 1 if s == CHIPS else max(2, round(n * 0.2))
        link = f"[{k[2]}](https://www.lcsc.com/product-detail/{k[2]}.html)" if k[2] else "any" if s in (RES, PANEL) else "-"
        out.append(f"| {k[1]} | {n} | {n + spare} | {link} | {f'${k[3]:g}' if k[3] else ''} | {k[5]} | {', '.join(sorted(rows[k], key=order))} |")
        total += k[3] * (n + spare)
out += ["", f"The \"Buy\" quantities of the parts with a price add up to about ${total:.0f}.", "Not listed: PCB, panel, knobs, screws, power cable."]
with open(os.path.join(here, "..", "PARTS.md"), "w") as f:
    f.write("\n".join(out) + "\n")
print(len(parts), "parts,", sum(map(len, rows.values())), "listed")
