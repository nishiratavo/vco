"""gen_footprints.py - writes the footprints KiCad does not have to hardware/vco/vco.pretty.

    python3 hardware/scripts/gen_footprints.py

Seen from the front of the panel, y down. Check against the real part before ordering boards.
"""
import os
MOD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vco")
OUT = os.path.join(MOD, "vco.pretty")
os.makedirs(OUT, exist_ok=True)

def pad(n, x, y):
    return f'  (pad "{n}" thru_hole circle (at {x} {y}) (size 1.9 1.9) (drill 1.2) (layers "*.Cu" "*.Mask"))'

def rect(w, h, layer, lw):
    return f'  (fp_rect (start {-w / 2} {-h / 2}) (end {w / 2} {h / 2}) (stroke (width {lw}) (type solid)) (fill none) (layer "{layer}"))'

# Dailywell / SMTS sub-miniature toggle, pins 2.54 mm apart along the lever. A toggle joins the middle
# pin with the end pin opposite to the lever, so lever up = middle + bottom. The top pin is not used.
name = "Toggle_SubMini_SPDT"
prop = lambda k, v, y, layer: f'  (property "{k}" "{v}" (at 0 {y} 0) (layer "{layer}") (effects (font (size 1 1) (thickness 0.15))))'
with open(os.path.join(OUT, name + ".kicad_mod"), "w") as f:
    f.write("\n".join([
        f'(footprint "{name}" (version 20240108) (generator "gen_footprints") (layer "F.Cu")',
        '  (descr "Sub-miniature 3-pin toggle (Dailywell, SMTS-102 type), pins 2.54 mm apart; lever up = on")', "  (attr through_hole)",
        prop("Reference", "REF**", -5.2, "F.SilkS"), prop("Value", name, 5.2, "F.Fab"),
        pad(1, 0, 2.54), pad(2, 0, 0), pad("", 0, -2.54),
        rect(5.4, 8.6, "F.SilkS", 0.15), rect(5.0, 8.2, "F.Fab", 0.1), rect(5.9, 9.1, "F.CrtYd", 0.05), ")"]) + "\n")
with open(os.path.join(MOD, "fp-lib-table"), "w") as f:
    f.write('(fp_lib_table\n  (version 7)\n  (lib (name "vco")(type "KiCad")(uri "${KIPRJMOD}/vco.pretty")(options "")(descr "VCO: own footprints"))\n)\n')
