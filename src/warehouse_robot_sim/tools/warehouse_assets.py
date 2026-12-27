"""Three-bay selective pallet racks, dispatch stock and specialised benches."""
from math import pi

from warehouse_details import carton
from materials import SurfaceAsset
from warehouse_mesh import Asset

LENGTHS = (4.75, 4.20, 3.70)


def rack(index):
    length = LENGTHS[index]
    a = SurfaceAsset(f'hub_row_{index}')
    a.solid('navy', 0, 0, .22, length, 1, .44)
    pitch = (length-.08)/3
    for side in (-1, 1):
        for j in range(4):
            x = (j-1.5)*pitch
            a.solid('steel', x, side*.46, 1.75, .08, .08, 2.62)
            a.box('yellow', x, side*.46, .56, .086, .086, .24)
            a.box('edge', x, side*.502, 1.84, .017, .005, 2.32)
            a.box('iron', x, side*.5, .22, .09, .01, .42)
        for level in range(3):
            z = .49+.92*level
            a.box('orange', 0, side*.446, z, length-.155, .085, .112)
            for j in (-1, 0, 1):
                a.box('paper', pitch*j, side*.49, z, .24, .004, .062)
                a.box('iron', pitch*j+.05, side*.493, z, .095, .003, .043)
            for slope in (-1, 1):
                a.box('edge', side*(length/2-.04), 0, z+.42,
                      1.18, .034, .035, pi/2, slope*.70)
        a.box('steel', side*(length/2-.04), 0, 2.99, .08, .99, .13)
    for level in range(3):
        z = .49+.92*level
        a.solid('edge', 0, 0, z, length-.08, .84, .09)
        for j in range(3):
            if (index+j+level*2) % 7 == 5 or (index == 2 and level == 2):
                continue
            count = 2 + ((index+j+level) % 2)
            width = (pitch-.18)/count
            for k in range(count):
                x = (j-1)*pitch + (k-(count-1)/2)*width
                h = (.42, .63, .52, .68)[(index+j+k+level) % 4]
                carton(a, x, 0, z+.045, width-.014, .806, h,
                       ('kraft', 'sand')[(index+level+j) % 2])
                a.collisions.append((x, 0, z+.045+h/2, width-.014, .806, h))
    a.write()


def stock(loaded):
    a = SurfaceAsset('hub_cargo' if loaded else 'hub_skids')
    # Stack three empty pallets so the wood remains visible to the scan.
    for level in range(1 if loaded else 3):
        z = level*.154
        for x in (-.49, 0, .49):
            a.box('wood', x, 0, z+.067, .14, .88, .134)
        for j in range(7):
            a.box('pine', 0, (j-3)*.13, z+.144, 1.12, .11, .02)
    if loaded:
        carton(a, 0, 0, .154, 1.12, .89, .39, 'kraft')
        for x in (-.275, .275):
            for y in (-.217, .217):
                carton(a, x, y, .546, .536, .424, .48, 'sand')
            a.box('navy', x, 0, 1.031, .029, .864, .005)
            for side in (-1, 1):
                a.box('navy', x, side*.431, .786, .029, .004, .48)
        a.collisions.append((0, 0, .516, 1.12, .89, 1.032))
    else:
        a.box('wood', 0, 0, .362, 1.12, .886, .094)
        a.collisions.append((0, 0, .231, 1.12, .89, .462))
    a.write()


def workstation(service):
    a = Asset('hub_service' if service else 'hub_metrology')
    a.solid('navy', 0, 0, .44, 2.28, .82, .88)
    a.solid('silver', 0, 0, .914, 2.31, .85, .068)
    for i in range(3):
        x = (i-1)*.75
        for j in range(4):
            a.box('teal' if service else 'wall', x, -.416, .204+j*.19, .72, .012, .17)
            a.box('iron', x, -.436, .244+j*.19, .46, .031, .023)
    for x in (-1.09, 1.09):
        a.box('steel', x, .36, 1.48, .082, .08, 1.07)
    a.box('iron', 0, .25, 2.04, 2.26, .31, .08)
    a.box('paper', 0, .205, 1.99, 2.16, .20, .021)
    if service:
        a.box('edge', 0, .358, 1.464, 2.1, .07, .99)
        for i in range(9):
            x = -.9+i*.128
            a.box('navy', x, .285, 1.45, .044, .05, .36+i*.031)
            a.box('yellow', x, .285, 1.27-i*.015, .073, .072, .164)
        for x in (.46, .85):
            for j in range(3):
                a.box('steel', x, .206, 1.32+j*.21, .34, .23, .17)
                a.box('paper', x, .088, 1.32+j*.21, .13, .009, .049)
        for i in range(2):
            a.cylinder('rubber', -.64, -.09, 1.008+.12*i, .188, .12)
        a.cylinder('silver', -.64, -.09, 1.19, .116, .02)
        a.box('orange', .45, -.12, 1.026, .53, .33, .15)
        a.box('iron', .45, -.12, 1.11, .54, .34, .04)
    else:
        # Optical inspection gantry, sample tray and dual instrument displays.
        a.box('iron', -.5, -.03, .985, .88, .60, .074)
        for x in (-.9, -.1):
            a.box('silver', x, 0, 1.28, .055, .10, .56)
        a.box('wall', -.5, 0, 1.57, .87, .16, .13)
        a.cylinder('navy', -.5, 0, 1.42, .085, .18)
        a.cylinder('blue', -.5, 0, 1.08, .159, .118)
        for x in (.37, .84):
            a.box('iron', x, .19, 1.17, .055, .05, .45)
            a.box('iron', x, .124, 1.48, .46, .085, .352)
            a.box('steel', x, .076, 1.48, .414, .015, .309)
            for j in range(6):
                a.box('mint', x-.15+j*.053, .065, 1.451, .034, .009, .052+.03*(j%4))
        a.box('iron', .54, -.16, .962, .51, .16, .028)
    a.write()

