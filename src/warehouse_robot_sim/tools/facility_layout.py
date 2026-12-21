"""World coordinates in metres. Openings are measured between finished jambs."""
from math import ceil, pi

from materials import SurfaceAsset
from warehouse_details import bay_number
from warehouse_mesh import Asset
from warehouse_assets import LENGTHS

ROWS = [(-8.85, 1.40, 0), (-6.30, 1.52, 1), (-3.75, 1.35, 0),
        (-1.20, 1.64, 2), (1.35, 1.43, 1), (3.90, 1.35, 0)]
DOCKS = (3.05, 7.60)
CHARGERS = (-9.53, -7.46)
STOCK = [(0.10, -6.87), (.10, -5.73), (5.31, -6.82), (5.31, -5.68),
         (10.12, -6.70), (10.12, -5.52), (10.12, -2.36), (7.00, 2.02)]
# Axis, fixed coordinate, limits, and opening centres.
DIVIDERS = [
    ('x', -1.36, -11, -.74, (-8.4, -3.30)),
    ('y', -5.8, -8, -1.42, (-4.40,)),
    ('y', -.8, -8, -1.42, (-4.40,)),
    ('x', 1.36, 6.04, 11, (8.40,)),
    ('y', 6.1, 1.42, 8, (3.00, 6.35)),
    ('x', 4.60, 6.16, 11, (8.40,)),
]
OPENING = 1.50


def panel(a, axis, fixed, start, end, height):
    length = end-start

    def band(color, along, z, span, depth, h, solid=False):
        add = a.solid if solid else a.box
        if axis == 'x':
            add(color, along, fixed, z, span, depth, h)
        else:
            add(color, fixed, along, z, depth, span, h)

    mid = (start+end)/2
    band('wall', mid, height/2, length, .12, height, True)
    accent = 'teal' if fixed < 0 and height < 3 else 'steel'
    for z, h, depth, tone in ((.115, .23, .14, 'iron'), (1.03, .16, .13, accent),
                               (1.16, .05, .13, 'edge'), (height-.04, .09, .15, 'navy')):
        band(tone, mid, z, length, depth, h)
    count = ceil(length/1.23)
    for i in range(1, count):
        band('joint', start+length*i/count, height/2, .016, .124, height-.1)


def opening(a, axis, fixed, mid):
    def frame(color, t, z, span, depth, h, solid=False):
        add = a.solid if solid else a.box
        if axis == 'x':
            add(color, t, fixed, z, span, depth, h)
        else:
            add(color, fixed, t, z, depth, span, h)

    for side in (-1, 1):
        t = mid+side*(OPENING/2+.05)
        # Solid post with separate paint bands, avoiding coincident surfaces.
        if axis == 'x':
            a.collisions.append((t, fixed, 1.34, .10, .198, 2.68))
        else:
            a.collisions.append((fixed, t, 1.34, .198, .10, 2.68))
        for j in range(8):
            frame('yellow' if j % 2 else 'navy', t, .055+j*.11, .1, .198, .11)
        frame('navy', t, 1.78, .1, .198, 1.80)
    frame('steel', mid, 2.49, OPENING, .18, .38, True)
    frame('teal' if fixed < 0 else 'navy', mid, 2.47, OPENING, .202, .26)
    frame('mint', mid, 2.46, .62, .208, .053)


def structure():
    a = SurfaceAsset('hub_shell')
    a.solid('concrete', 0, 0, -.05, 22.24, 16.24, .10)
    for sign in (-1, 1):
        panel(a, 'x', sign*8.06, -11.12, 11.12, 3.65)
        panel(a, 'y', sign*11.06, -8, 8, 3.65)
        for x in (-10.85, -5.8, -.8, 5.32, 10.85):
            a.solid('steel', x, sign*7.9, 1.87, .243, .20, 3.74)
            a.box('edge', x, sign*7.793, 1.87, .164, .016, 3.74)
        for y in (-4.98, -1.1, 1.12, 4.6):
            a.solid('steel', sign*10.91, y, 1.87, .18, .213, 3.74)
            a.box('edge', sign*10.816, y, 1.87, .012, .146, 3.74)
    for axis, fixed, start, end, doors in DIVIDERS:
        margin = OPENING/2+.10
        for door in doors:
            panel(a, axis, fixed, start, door-margin, 2.68)
            opening(a, axis, fixed, door)
            start = door+margin
        panel(a, axis, fixed, start, end, 2.68)
    for i, (x, start, kind) in enumerate(ROWS, 1):
        for side in (-1, 1):
            y = start if side < 0 else start+LENGTHS[kind]
            bay_number(a, x, y+.018*side, 2.99, i, side)
    for i, x in enumerate(DOCKS, 1):
        bay_number(a, x, -7.738, 2.39, i, 1)
        a.box('iron', x, -7.902, 2.69, 2.81, .19, .32)
        a.box('edge', x, -7.8, 2.69, 2.58, .02, .185)
    a.write()


def markings():
    a = Asset('hub_markings')

    def paint(x, y, w, d, color='yellow', yaw=0, z=.003):
        a.box(color, x, y, z, w, d, .0005, yaw)

    def border(x, y, w, d, color):
        for side in (-1, 1):
            paint(x+side*w/2, y, .052, d+.052, color)
            paint(x, y+side*d/2, w-.052, .052, color)

    for i in range(-3, 4):
        paint(3*i+.22, 0, .011, 16, 'joint', z=.0007)
    for i in range(-2, 3):
        paint(0, i*3+.32, 22, .011, 'joint', z=.0007)
    for side in (-1, 1):
        paint(0, side*7.93, 22, .14, 'shade', z=.001)
        paint(side*10.93, 0, .14, 15.72, 'shade', z=.001)
        paint(0, side*1.12, 20.64, .067)
        for x in (-9.25, -5.9, -1.65, 2.15, 5.78, 9.65):
            y = -.55*side
            paint(x, y, .62, .098, 'paper')
            for k in (-1, 1):
                paint(x+.185*side, y+k*.105, .35, .09, 'paper', -side*k*.74)
    for j in range(-10, 11):
        paint(j, 0, .44, .043, 'paper')
    for x, start, kind in ROWS:
        length = LENGTHS[kind]
        y = start+length/2
        paint(x, y, 1.12, length+.11, 'shade', z=.0015)
        border(x, y, 1.20, length+.20, 'paper')
    for x in DOCKS:
        border(x, -5.43, 2.30, 3.73, 'yellow')
        for j in range(-5, 6):
            paint(x+.194*j, -6.91, .095, .58, yaw=-.57)
    for x, y in STOCK:
        border(x, y, 1.30, 1.024, 'paper')
        paint(x, y, 1.20, .95, 'shade', z=.0015)
    for x in CHARGERS:
        paint(x, -6.29, 1.62, 2.26, 'teal', z=.0015)
        border(x, -6.29, 1.62, 2.26, 'paper')
        for sign in (-1, 1):
            paint(x-.044*sign, -6.29+sign*.215, .15, .54, 'paper', -.58)
        paint(x, -6.29, .42, .115, 'paper', z=.004)
    for i in range(8):
        paint(5.29, -3.28+i*.262, 1.36, .125, 'paper')
        paint(-4.03+i*.21, -6.58, .085, .53, yaw=-.56)
    for y in (3, 6.35):
        border(9.38, y, 1.10, 1.58, 'teal')
    a.write()

