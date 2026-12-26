#!/usr/bin/env python3
"""Full-size paper panels for the VCO (PDF, print at 100 %), two layouts to compare.

    python3 hardware/scripts/paper_panel.py      (from the repo root)

Solid = hole, dashed = space the part or its knob takes, grey = output jack.
mm from the top left corner. Stops if two parts overlap, reach the case rails
or need a board taller than 100 mm. Drawing code from the mixer project.
"""
import os

HP, H = 12, 128.5
W = HP * 5.08 - 0.3
RAIL = 8.25                  # the rails reach this far in from the top and bottom edges
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'panel', 'paper_panel.pdf')
# kind: (hole diameter, body width, body height); same parts as the mixer
KIND = {'knob': (7.0, 12, 12), 'jack': (6.4, 9, 11), 'out': (6.4, 9, 11), 'switch': (5.0, 9.2, 9.2), 'led': (3.2, 4, 4)}
MM = 72 / 25.4
X = [W / 2 + d for d in (-21.3, -7.1, 7.1, 21.3)]

KNOBS = [['TUNE 1', 'FINE 1', 'FINE 2', 'TUNE 2'], ['PW 1', 'FM 1', 'FM 2', 'PW 2']]
JACKS = [[('jack', 'PITCH 1'), ('jack', 'FM 1'), ('jack', 'FM 2'), ('jack', 'PITCH 2')],
         [('jack', 'PWM 1'), ('jack', 'SYNC IN'), ('switch', 'SYNC 1>2'), ('jack', 'PWM 2')],
         [('out', 'SAW 1'), ('out', 'PULSE 1'), ('out', 'PULSE 2'), ('out', 'SAW 2')],
         [('out', 'SUB 1'), ('led', ''), ('out', 'MIX'), ('out', 'SUB 2')]]


def layout(knob_y, inner, jack_y):
    parts = [('knob', x, y + (inner if i in (1, 2) else 0), n)
             for y, row in zip(knob_y, KNOBS) for i, (x, n) in enumerate(zip(X, row))]
    return parts + [(k, x, y, n) for y, row in zip(jack_y, JACKS) for x, (k, n) in zip(X, row)]


PANELS = [('A: straight rows', layout((20, 37.5), 0, (56, 72, 88, 104))),
          ('B: middle knobs lower', layout((19, 36.5), 6.5, (59.5, 74.5, 89.5, 104.5)))]


def body(p):
    w, h = KIND[p[0]][1:]
    return p[1] - w / 2, p[2] - h / 2, p[1] + w / 2, p[2] + h / 2


def check(name, parts):
    boxes = [(p, body(p)) for p in parts]
    for i, (p, a) in enumerate(boxes):
        assert a[0] >= 0 and a[2] <= W and a[1] >= RAIL and a[3] <= H - RAIL, f'{p} is outside'
        for q, b in boxes[i + 1:]:
            assert a[2] <= b[0] or b[2] <= a[0] or a[3] <= b[1] or b[3] <= a[1], f'{p} overlaps {q}'
    tall = max(b[3] for _, b in boxes) - min(b[1] for _, b in boxes)
    assert tall <= 99, f'{name}: needs a {tall:.1f} mm board'
    k = [p for p in parts if p[0] == 'knob']
    near = min(((p[1] - q[1]) ** 2 + (p[2] - q[2]) ** 2) ** 0.5 for p in k for q in k if p is not q)
    print(f'{name}: {W:.1f} mm wide, parts span {tall:.1f} mm, knob centres at least {near:.1f} mm apart')


class Page:
    def __init__(self, ox, oy):
        self.ox, self.oy, self.c = ox, oy, []

    def pt(self, x, y):
        return (self.ox + x) * MM, (297 - self.oy - y) * MM

    def style(self, dash):
        self.c.append('[2 2] 0 d 0.3 w' if dash else '[] 0 d 0.6 w')

    def line(self, *pts, dash=False, paint='S'):
        self.style(dash)
        self.c.append(' '.join(f'{a:.2f} {b:.2f} {"l" if i else "m"}' for i, (a, b) in
                               enumerate(self.pt(*p) for p in pts)) + ' ' + paint)

    def rect(self, x0, y0, x1, y1, dash=False, grey=False):
        if grey:
            self.c.append('0.85 g')
        self.line((x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0), dash=dash, paint='B' if grey else 'S')
        self.c.append('0 g')

    def circle(self, x, y, d, dash=False, white=False):
        (cx, cy), r = self.pt(x, y), d / 2 * MM
        k = 0.5523 * r
        self.style(dash)
        self.c.append(('1 g ' if white else '') +
                      f'{cx + r:.2f} {cy:.2f} m {cx + r:.2f} {cy + k:.2f} {cx + k:.2f} {cy + r:.2f} {cx:.2f} {cy + r:.2f} c '
                      f'{cx - k:.2f} {cy + r:.2f} {cx - r:.2f} {cy + k:.2f} {cx - r:.2f} {cy:.2f} c '
                      f'{cx - r:.2f} {cy - k:.2f} {cx - k:.2f} {cy - r:.2f} {cx:.2f} {cy - r:.2f} c '
                      f'{cx + k:.2f} {cy - r:.2f} {cx + r:.2f} {cy - k:.2f} {cx + r:.2f} {cy:.2f} c '
                      + ('B 0 g' if white else 'S'))

    def text(self, s, x, y, size=6.5, centre=True):
        a, b = self.pt(x, y)
        a -= 0.3 * size * len(s) if centre else 0
        self.c.append(f'BT /F1 {size} Tf {a:.2f} {b:.2f} Td ({s}) Tj ET')


def panel(ox, name, parts):
    check(name, parts)
    p = Page(ox, 40)
    p.text(name, 0, -3, 9, False)
    p.rect(0, 0, W, H)
    for y in (RAIL, H - RAIL):
        p.line((0, y), (W, y), dash=True)
    for x in (7.5, W - 7.5):
        for y in (3, H - 3):
            p.circle(x, y, 3.2)
    for part in parts:
        kind, x, y, label = part
        x0, y0, x1, y1 = body(part)
        if kind == 'knob':
            p.circle(x, y, KIND[kind][1], True)
        elif kind != 'led':
            p.rect(x0, y0, x1, y1, True, kind == 'out')
        p.circle(x, y, KIND[kind][0], white=True)
        p.text(label, x, y0 - 0.7)
    return p.c


def main():
    gap = 25
    x = (210 - gap - 2 * W) / 2
    head = Page(x, 40)
    head.text('VCO paper panels, 12 HP. Print at 100 %, no scaling.', 0, -23, 10, False)
    head.text('Solid = hole to cut, dashed = body or 12 mm knob, grey = output, dashed lines = case rails.', 0, -17, 8, False)
    head.text('SYNC 1>2: up = OSC 2 follows OSC 1. Small hole at the bottom = LED.', 0, -12, 8, False)
    head.line((0, H + 15), (100, H + 15))
    for t in range(0, 101, 10):
        head.line((t, H + 13), (t, H + 17))
    head.text('This line must measure exactly 100 mm', 0, H + 22, 8, False)
    c = head.c
    for name, parts in PANELS:
        c = c + panel(x, name, parts)
        x += W + gap
    c = '\n'.join(c)
    objs = ['<< /Type /Catalog /Pages 2 0 R >>', '<< /Type /Pages /Kids [4 0 R] /Count 1 >>',
            '<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>',
            f'<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {210 * MM:.2f} {297 * MM:.2f}] '
            '/Resources << /Font << /F1 3 0 R >> >> /Contents 5 0 R >>',
            f'<< /Length {len(c)} >>\nstream\n{c}\nendstream']
    pdf, offs = '%PDF-1.4\n', []
    for i, o in enumerate(objs):
        offs.append(len(pdf))
        pdf += f'{i + 1} 0 obj\n{o}\nendobj\n'
    at = len(pdf)
    pdf += f'xref\n0 {len(objs) + 1}\n0000000000 65535 f \n' + ''.join(f'{o:010d} 00000 n \n' for o in offs)
    pdf += f'trailer << /Size {len(objs) + 1} /Root 1 0 R >>\nstartxref\n{at}\n%%EOF\n'
    with open(OUT, 'w', newline='') as f:
        f.write(pdf)


if __name__ == '__main__':
    main()
