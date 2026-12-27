"""Check the installed design against the SDF and optional stationary scan samples.

Run python3 tools/validate_warehouse.py [samples.jsonl ...] from the source tree.
No occupancy grid or navigation model is constructed.
"""
import json
import math
import sys
from xml.etree import ElementTree as ET

import numpy as np
import yaml

from warehouse_mesh import ROOT

# Radius of the furthest rear bumper corner about base_footprint.
TURN_RADIUS = math.hypot(.2875, .155)
BEAM_HEIGHT = .345
ROBOT_TOP = .365


def vector(node):
    return tuple(map(float, node.split()))


def boundaries():
    """Return XY half-extents at robot height (zero depth denotes a cylinder)."""
    world = ET.parse(ROOT/'worlds/warehouse_final.sdf')
    for obj in world.findall('.//include'):
        folder = ROOT/'models'/obj.findtext('uri').split('/')[-1]
        model = ET.parse(folder/'model.sdf')
        assert model.findtext('.//static') == 'true'
        for uri in model.findall('.//uri'):
            assert (folder/uri.text).is_file()
        x, y, z, roll, pitch, yaw = vector(obj.findtext('pose'))
        c, s = round(math.cos(yaw)), round(math.sin(yaw))
        assert roll == pitch == z == 0 and abs(yaw-round(yaw/(math.pi/2))*math.pi/2) < 1e-5
        for part in model.findall('.//collision'):
            u, v, w, *rotation = vector(part.findtext('pose'))
            assert not any(rotation)
            box = part.findtext('geometry/box/size')
            if box:
                a, b, height = vector(box)
                width, depth = abs(c*a-s*b)/2, abs(s*a+c*b)/2
            else:
                width = float(part.findtext('geometry/cylinder/radius'))
                depth = 0
                height = float(part.findtext('geometry/cylinder/length'))
            if w-height/2 < ROBOT_TOP and w+height/2 > .001:
                # In this scene each navigation obstacle reaches the beam.
                assert w-height/2 < BEAM_HEIGHT < w+height/2, obj.findtext('name')
                yield x+c*u-s*v, y+s*u+c*v, width, depth, obj.findtext('name')


def clearance(parts, start, end=None):
    """Exact swept centre clearance for an axis-aligned straight or a turn."""
    x, y = start
    u, v = end or start
    assert x == u or y == v
    distances = []
    for a, b, w, d, name in parts:
        dx = max(min(x, u)-a, a-max(x, u), 0)
        dy = max(min(y, v)-b, b-max(y, v), 0)
        gap = math.hypot(max(dx-w, 0), max(dy-d, 0)) if d else math.hypot(dx, dy)-w
        distances.append((gap, name))
    return min(distances)


def validate_routes(parts):
    config = yaml.safe_load((ROOT/'config/warehouse_final_poses.yaml').read_text())
    assert config['frame'] == 'world'
    for name, pose in dict(config['destinations'], spawn=config['spawn']).items():
        radius, nearest = clearance(parts, (pose['x'], pose['y']))
        assert radius > TURN_RADIUS and abs(pose['yaw']) <= math.pi
        print(name, 'turn radius available', round(radius, 3), nearest)
    reserve = config['future_obstacle']
    radius, _ = clearance(parts, (reserve['x'], reserve['y']))
    assert radius > math.hypot(reserve['width'], reserve['depth'])/2
    print('reserved centre clearance', round(radius, 3))
    routes = {
        'spine': [(-10.17, 0), (10, 0)],
        'rear': [(-10.17, 7.03), (5.2, 7.03)],
        'east_loop': [(5.2, 3), (9.38, 3), (8.4, 3), (8.4, 6.35),
                      (9.38, 6.35), (5.2, 6.35)],
        'packing_exit': [(8.4, 3), (8.4, 0)],
        'service_loop': [(-8.4, 0), (-8.4, -4.4), (3.05, -4.4), (3.05, 0)],
        'service': [(-3.3, 0), (-3.3, -5.99)],
        'charge': [(-9.53, -6.29), (-9.53, -4.4), (-7.46, -4.4), (-7.46, -6.29)],
        'dispatch': [(3.05, -5.43), (3.05, -3), (7.6, -3), (7.6, -5.43)],
    }
    for x in (-10.17, -7.575, -5.025, -2.475, .075, 2.625, 5.2):
        routes[f'aisle_{x}'] = [(x, 0), (x, 7.03)]
    for label, path in routes.items():
        gap, nearest = min(clearance(parts, a, b) for a, b in zip(path, path[1:]))
        print(label, 'minimum turn margin', round(gap-TURN_RADIUS, 3), nearest)
        assert gap > TURN_RADIUS


def compare(parts, sample):
    x, y, yaw = sample['pose']
    x += .04*math.cos(yaw)
    y += .04*math.sin(yaw)
    theta = yaw+sample['angle']+np.arange(720)*sample['step']
    dx, dy = np.cos(theta), np.sin(theta)
    expected = np.full(720, 8.)
    for a, b, w, d, _ in parts:
        if d:
            # Slab intersection along each beam. The ray begins in free space.
            tx, ty = (a-x)/dx, (b-y)/dy
            wx, wy = w/abs(dx), d/abs(dy)
            lo = np.maximum(tx-wx, ty-wy)
            hi = np.minimum(tx+wx, ty+wy)
            hit = np.where((lo > 0) & (lo < hi), lo, 8)
        else:
            t = dx*(a-x)+dy*(b-y)
            disc = w*w-((a-x)**2+(b-y)**2-t*t)
            hit = np.where((t > 0) & (disc > 0), t-np.sqrt(np.maximum(disc, 0)), 8)
        expected = np.minimum(expected, hit)
    actual = np.minimum(8, sample['ranges'])
    assert actual.shape == (720,) and np.all(actual >= .1)
    error = abs(expected-actual)
    # Separate potential silhouette changes from persistent distance offsets.
    adjacent = np.minimum(abs(np.roll(expected, 1)-actual), abs(np.roll(expected, -1)-actual))
    print(sample['name'], 'median/p95 cm', np.round(np.percentile(error, [50, 95])*100, 2),
          'within 5cm', np.sum(error < .05), 'of 720')
    return error, adjacent


if __name__ == '__main__':
    parts = list(boundaries())
    print(len(parts), 'primitives at scan height, turn radius', round(TURN_RADIUS, 4))
    validate_routes(parts)
    for path in sys.argv[1:]:
        with open(path) as samples:
            results = [compare(parts, json.loads(line)) for line in samples]
        errors, neighbors = np.array(results).transpose(1, 0, 2)
        print('total beams', errors.size, 'within 5cm', np.sum(errors < .05),
              'p50/95/99 cm', np.round(np.percentile(errors, [50, 95, 99])*100, 3),
              'outside 5cm even with one adjacent beam', np.sum(np.minimum(errors, neighbors) >= .05))

