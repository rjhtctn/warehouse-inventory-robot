"""Regenerate the original, local assets with python3 tools/generate_stage2a.py."""
from math import ceil, pi
from xml.etree import ElementTree as ET

from warehouse_details import bay_number, carton
from warehouse_mesh import Asset, ROOT, element, numbers, save


def rack(short):
    a = Asset('short_rack' if short else 'industrial_rack')
    length = 2.36 if short else 2.86
    # Continuous steel toe guard at scan height, flush with all uprights.
    a.solid('navy', 0, 0, .22, length, 1, .44)
    for side in (-1, 1):
        for x in (-length/2+.04, 0, length/2-.04):
            a.solid('steel', x, side*.46, 1.34, .08, .08, 1.80)
            a.box('yellow', x, side*.461, .545, .085, .09, .21)
        for z in (.46, 1.15, 1.84):
            a.box('orange', 0, side*.44, z+.03, length-.162, .08, .09)
            for x in (-.29, .29):
                a.box('paper', x, side*.482, z+.03, .16, .004, .046)
        for level in (0, 1):
            for slope in (-1, 1):
                a.box('edge', side*(length/2-.04), 0, .88+level*.69,
                      1, .03, .032, pi/2, slope*.59)
    for level, z in enumerate((.465, 1.155, 1.845)):
        a.box('edge', 0, 0, z+.01, length-.08, .86, .07)
        a.collisions.append((0, 0, z+.01, length-.08, .96, .07))
        for bay in (-1, 1):
            if level == 2 and (short or bay < 0):
                continue
            count = 2 if short else 3
            step = (length/2-.17)/count
            for k in range(count):
                x = bay*length/4+(k-(count-1)/2)*step
                height = (.36, .49, .53)[(k+bay+level) % 3] if level < 2 else .30
                a.collisions.append((x, 0, z+.045+height/2, step-.018, .78, height))
                carton(a, x, 0, z+.045, step-.018, .78, height,
                       ('sand', 'kraft')[(k+level+short) % 2])
    # Tie the uprights together and retain the last shelf at each end.
    for side in (-1, 1):
        a.box('steel', side*(length/2-.04), 0, 1.86, .081, .99, .12)
    a.write()


def pallet():
    a = Asset('loaded_pallet')
    for x in (-.49, 0, .49):
        a.box('wood', x, 0, .067, .14, .88, .134)
    for j in range(7):
        a.box('pine', 0, (j-3)*.13, .144, 1.12, .11, .02)
    # Bottom tier is a single case spanning the full pallet footprint.
    carton(a, 0, 0, .154, 1.12, .89, .39, 'kraft')
    a.collisions.append((0, 0, .272, 1.12, .89, .544))
    for x in (-.275, .275):
        for y in (-.217, .217):
            carton(a, x, y, .546, .536, .424, .35, 'sand')
        a.box('teal', x+.07, 0, .90, .029, .864, .004)
        for side in (-1, 1):
            a.box('teal', x+.07, side*.431, .721, .029, .004, .35)
    a.collisions.append((0, 0, .723, 1.09, .87, .358))
    a.write()


def workbench():
    a = Asset('packing_workbench')
    a.solid('steel', 0, 0, .435, 1.96, .78, .87)
    a.solid('pine', 0, 0, .90, 1.96, .78, .06)
    for x in (-.72, -.24, .24, .72):
        for z in (.55, .75):
            a.box('silver', x, -.395, z, .455, .01, .18)
            a.box('iron', x, -.411, z+.04, .18, .022, .026)
    a.solid('navy', 0, .348, 1.30, 1.95, .055, .74)
    for z in (1.07, 1.24, 1.41, 1.58):
        a.box('steel', 0, .314, z, 1.9, .012, .02)
    for x in (-.76, -.51, -.26):
        a.box('blue', x, .225, 1.445, .225, .17, .135)
        a.box('paper', x, .137, 1.445, .08, .005, .035)
    carton(a, -.47, -.06, .93, .61, .44, .36, 'sand')
    a.box('iron', .48, .105, 1.10, .055, .055, .34)
    a.box('iron', .48, .075, 1.35, .52, .05, .32)
    a.box('teal', .48, .047, 1.35, .47, .007, .27)
    for i in range(3):
        a.box('mint', .41, .042, 1.42-.065*i, .22-.05*i, .003, .018)
    a.box('navy', .48, -.18, .946, .44, .16, .032)
    a.write()


def equipment():
    a = Asset('safety_bollard')
    a.collisions.append((0, 0, .45, .091, .90))
    for z, h, color in ((0, .08, 'iron'), (.08, .48, 'yellow'), (.56, .09, 'rubber'),
                        (.65, .08, 'yellow'), (.73, .09, 'rubber'), (.82, .08, 'yellow')):
        a.cylinder(color, 0, 0, z+h/2, .091, h)
    a.write()

    a = Asset('safety_barrier')
    a.solid('yellow', 0, 0, .255, 1.8, .14, .51)
    for x in (-.81, .81):
        a.solid('iron', x, 0, .66, .12, .13, .30)
    a.solid('yellow', 0, 0, .85, 1.77, .12, .08)
    for side in (-1, 1):
        for i in range(-4, 5):
            a.box('rubber', .177*i, side*.071, .255, .087, .002, .48, pitch=.44)
    a.write()

    a = Asset('charging_station')
    a.solid('navy', 0, 0, .575, 1.10, .46, 1.15)
    a.solid('silver', 0, 0, 1.19, 1.1, .46, .08)
    a.box('teal', 0, .234, .855, 1.04, .008, .53)
    a.box('rubber', 0, .246, .88, .48, .018, .23)
    for i in range(5):
        a.box('mint', .075*(i-2), .257, .88, .056, .006, .13)
    for x in (-.33, .33):
        a.box('orange', x, .231, .18, .12, .002, .14)
    a.write()

    a = Asset('industrial_cabinet')
    a.solid('steel', 0, 0, .925, 1.24, .52, 1.85)
    for x in (-.303, .303):
        a.box('silver', x, -.263, .95, .59, .006, 1.71)
        a.box('iron', x/4, -.283, .95, .038, .03, .19)
        for j in range(5):
            a.box('navy', x, -.269, 1.46+.043*j, .35, .006, .016)
    a.write()


def dock():
    a = Asset('loading_door')
    a.solid('edge', 0, 0, 1.22, 2.58, .14, 2.44)
    for j in range(11):
        a.box('silver', 0, .073, .13+.205*j, 2.36, .006, .19)
    for x in (-1.24, 1.24):
        a.solid('navy', x, .101, 1.22, .10, .062, 2.44)
    for x in (-.73, 0, .73):
        a.box('iron', x, .082, 1.36, .57, .012, .26)
        a.box('steel', x, .090, 1.36, .51, .006, .20)
    a.solid('teal', 0, .09, 2.39, 2.35, .08, .22)
    for side in (-1, 1):
        a.box('iron', side*1.24, .148, 1.25, .095, .032, .30)
        for i, color in enumerate(('mint', 'red')):
            a.box(color, side*1.24, .168, 1.18+.14*i, .058, .01, .078)
    a.box('rubber', 0, .08, .05, 2.35, .02, .10)
    a.write()

# All coordinates are in Gazebo world metres. A rack's long axis is local X.
RACKS = [(-5.15, 1.38, False), (-2.55, 1.26, True),
         (.05, 1.25, False), (2.45, 1.50, True)]
DOCKS = (1.56, 4.96)
LOADS = [(-1.26, -5.08), (-1.26, -3.92), (-1.26, -1.89),
         (6.44, -2.0), (.37, -2.12)]
# Wall centre lines, including the four 1.40 m openings.
PARTITIONS = [(4.45, 1.26, 4.45, 2.30), (4.45, 3.70, 4.45, 5.80),
              (4.39, 1.20, 5.08, 1.20), (6.48, 1.20, 7.2, 1.20),
              (-7.2, -1.34, -5.60, -1.34), (-4.20, -1.34, -2.64, -1.34),
              (-2.70, -2.35, -2.70, -1.40), (-2.70, -5.80, -2.70, -3.75)]


def wall(a, x1, y1, x2, y2, height):
    x, y = (x1+x2)/2, (y1+y2)/2
    w, d = abs(x1-x2) or .12, abs(y1-y2) or .12
    a.solid('wall', x, y, height/2, w, d, height)
    for z, h, color in ((.098, .196, 'navy'), (.82, .115, 'teal'),
                        (.91, .035, 'orange'), (height-.026, .068, 'steel')):
        a.box(color, x, y, z, w+.006, d+.006, h)
    for i in range(1, ceil(max(w, d)/1.15)):
        ratio = i/ceil(max(w, d)/1.15)
        a.box('joint', x1+(x2-x1)*ratio, y1+(y2-y1)*ratio, height/2,
              .013 if x1 != x2 else .122, .013 if y1 != y2 else .122, height-.08)



def structure():
    a = Asset('facility_shell')
    a.solid('concrete', 0, 0, -.05, 14.64, 11.84, .10)
    for side in (-1, 1):
        wall(a, side*7.26, -5.8, side*7.26, 5.8, 1.80)
        wall(a, -7.32, side*5.86, 7.32, side*5.86, 1.80)
    for segment in PARTITIONS:
        wall(a, *segment, height=1.38)
    # Reinforced end frames on the outer walls, outside the traffic lanes.
    for side in (-1, 1):
        for x in (-7.08, -2.12, 7.08):
            a.solid('steel', x, side*5.70, 1.05, .20, .20, 2.1)
            a.box('edge', x, side*5.595, 1.05, .15, .012, 2.1)
        for y in (-.85, 1.14):
            a.solid('steel', side*7.12, y, 1.05, .16, .17, 2.10)
    for i, (x, y, _) in enumerate(RACKS, 1):
        bay_number(a, x, y-.018, 1.86, i, -1)
    for i, x in enumerate(DOCKS, 1):
        bay_number(a, x, -5.572, 2.39, i, 1)
    a.write()


def markings():
    a = Asset('floor_markings_final')

    def paint(x, y, w, d, color='yellow', yaw=0, z=.003):
        a.box(color, x, y, z, w, d, .0005, yaw)

    def border(x, y, w, d, color):
        for side in (-1, 1):
            paint(x+side*w/2, y, .052, d+.052, color)
            paint(x, y+side*d/2, w-.052, .052, color)

    # Saw cuts and perimeter shading are purely visual.
    for j in range(-3, 4):
        paint(2*j, 0, .009, 11.6, 'joint', z=.0007)
    for j in range(-2, 3):
        paint(0, 2*j+.45, 14.4, .009, 'joint', z=.0007)
    for side in (-1, 1):
        paint(0, side*5.74, 14.4, .12, 'shade', z=.001)
        paint(side*7.14, 0, .12, 11.36, 'shade', z=.001)
        paint(0, side*1.04, 13.42, .065)
        for x in (-5.55, -1.85, 1.85, 5.55):
            y = -.52*side
            paint(x, y, .56, .096, 'paper')
            for k in (-1, 1):
                paint(x+.181*side, y+k*.099, .315, .09, 'paper', -side*k*.74)
    for i in range(-6, 7):
        paint(i, 0, .42, .04, 'paper')
    for x, y, short in RACKS:
        length = 2.36 if short else 2.86
        paint(x, y+length/2, 1.105, length+.105, 'shade', z=.0015)
        for side in (-1, 1):
            paint(x+.59*side, y+length/2, .034, length+.15, 'paper')
    for x in DOCKS:
        border(x, -4.1, 2.14, 2.52, 'yellow')
        for j in range(-5, 6):
            paint(x+.175*j, -5.12, .076, .36, yaw=-.57)
    for x, y in LOADS:
        border(x, y, 1.30, 1.02, 'paper')
        paint(x, y, 1.20, .95, 'shade', z=.0015)
    # Charging bay, lightning symbol and equipment keep-clear hatching.
    paint(-4.9, -4.32, 1.76, 1.96, 'teal', z=.0015)
    border(-4.9, -4.32, 1.76, 1.96, 'paper')
    for sign in (-1, 1):
        paint(-4.90, -4.32+sign*.215, .15, .54, 'paper', -.58)
    paint(-4.90, -4.32, .42, .115, 'paper', z=.004)
    for j in range(7):
        paint(-6.19, -2.48-j*.20, .64, .075, yaw=.5)
    for j in range(9):
        paint(2.55+.183*j, -1.68, .075, .36, yaw=-.55)
    border(5.8, 4.04, 1.75, 1.40, 'teal')
    a.write()


def world():
    # Reuse only the midterm simulation settings, including the bridge's world name.
    doc = ET.parse(ROOT/'worlds'/'warehouse.sdf')
    scene = doc.find('world')
    element(scene.find('scene'), 'grid', 'false')
    element(scene.find('scene'), 'origin_visual', 'false')
    element(scene.find('light'), 'visualize', 'false')
    scene.find('scene/background').text = '0.105 0.147 0.185 1'
    for old in scene.findall('model'):
        scene.remove(old)

    def place(kind, name, x=0, y=0, yaw=0):
        obj = element(scene, 'include')
        element(obj, 'uri', 'model://'+kind)
        element(obj, 'name', name)
        element(obj, 'pose', numbers([x, y, 0, 0, 0, yaw]))

    place('facility_shell', 'building')
    place('floor_markings_final', 'traffic_paint')
    for i, (x, y, short) in enumerate(RACKS, 1):
        place('short_rack' if short else 'industrial_rack', f'rack_{i}', x,
              y+(1.18 if short else 1.43), pi/2)
    for i, x in enumerate(DOCKS, 1):
        place('loading_door', f'dock_{i}', x, -5.72)
        for side in (-1, 1):
            place('safety_bollard', f'guard_{i}_{side+1}', x+side*1.255, -5.27)
    for i, (x, y) in enumerate(LOADS, 1):
        place('loaded_pallet', f'freight_{i}', x, y)
    place('safety_barrier', 'dock_guard', 3.30, -1.32)
    place('charging_station', 'charger', -4.9, -5.54)
    place('industrial_cabinet', 'power_panel', -6.89, -3.10, pi/2)
    place('industrial_cabinet', 'parts_locker', -3.48, -5.50, pi)
    place('packing_workbench', 'inspection_desk', 5.78, 5.36)
    place('industrial_cabinet', 'packing_supplies', 6.89, 2.54, -pi/2)
    save(doc.getroot(), ROOT/'worlds'/'warehouse_stage2a.sdf')


if __name__ == '__main__':
    rack(False)
    rack(True)
    pallet()
    workbench()
    equipment()
    dock()
    structure()
    markings()
    world()

