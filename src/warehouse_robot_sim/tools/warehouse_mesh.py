"""Small Z-up COLLADA writer. One indexed mesh per static Gazebo asset."""
from collections import defaultdict
from math import cos, sin, pi, sqrt
from pathlib import Path
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
PALETTE = {
    'navy': '102439', 'steel': '1d4268', 'edge': '7893a1', 'iron': '233039',
    'silver': 'acbcc1', 'paper': 'edece1', 'wall': 'cbd2d4', 'joint': '889497',
    'concrete': '7d878b', 'rubber': '18242b', 'shade': '424c51',
    'orange': 'fa490b', 'yellow': 'ffb20b', 'teal': '05646b', 'mint': '52e1bd',
    'wood': 'bb8554', 'pine': 'd5a66e', 'kraft': 'af6936', 'sand': 'd59550',
    'tape': 'e3bd87', 'red': 'c34030', 'blue': '357aa4',
}


def numbers(values):
    return ' '.join(f'{v:.6g}' if abs(v) > 1e-8 else '0' for v in values)


def element(parent, tag, text=None, **attrs):
    child = ET.SubElement(parent, tag, attrs)
    child.text = text
    return child


def save(root, path):
    ET.indent(root, space='  ')
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)


class Asset:
    def __init__(self, name):
        self.name = name
        self.vertices = {}
        self.normals = {}
        self.faces = defaultdict(list)
        self.collisions = []

    def face(self, color, points):
        # Counter-clockwise polygon, viewed from the outside.
        a, b, c = points[:3]
        u, v = ([p[i] - a[i] for i in range(3)] for p in (b, c))
        n = [u[i-2]*v[i-1] - v[i-2]*u[i-1] for i in range(3)]
        length = sqrt(sum(t*t for t in n))
        normal = tuple(round(t/length, 6) for t in n)
        ni = self.normals.setdefault(normal, len(self.normals))
        ids = [self.vertices.setdefault(p, len(self.vertices)) for p in points]
        for j in range(1, len(ids)-1):
            self.faces[color].extend((ids[0], ni, ids[j], ni, ids[j+1], ni))

    def box(self, color, x, y, z, w, d, h, yaw=0, pitch=0):
        points = []
        for i in range(8):
            a, b, c = (size/2 if i & bit else -size/2 for size, bit in ((w, 1), (d, 2), (h, 4)))
            a, c = a*cos(pitch)+c*sin(pitch), c*cos(pitch)-a*sin(pitch)
            points.append((x+a*cos(yaw)-b*sin(yaw), y+a*sin(yaw)+b*cos(yaw), z+c))
        for face in ((0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4),
                     (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)):
            self.face(color, [points[i] for i in face])

    def cylinder(self, color, x, y, z, radius, height):
        rim = [(x+radius*cos(i*pi/8), y+radius*sin(i*pi/8)) for i in range(16)]
        top = [(a, b, z+height/2) for a, b in rim]
        base = [(a, b, z-height/2) for a, b in rim]
        for i in range(16):
            self.face(color, [base[i-1], base[i], top[i], top[i-1]])
        self.face(color, top)
        self.face(color, base[::-1])

    def mesh(self):
        doc = ET.Element('COLLADA', xmlns='http://www.collada.org/2005/11/COLLADASchema', version='1.4.1')
        asset = element(doc, 'asset')
        element(asset, 'unit', name='meter', meter='1')
        element(asset, 'up_axis', 'Z_UP')
        effects = element(doc, 'library_effects')
        materials = element(doc, 'library_materials')
        geom = element(element(doc, 'library_geometries'), 'geometry', id='geometry', name=self.name)
        mesh = element(geom, 'mesh')
        for key, data in [('positions', self.vertices), ('normals', self.normals)]:
            src = element(mesh, 'source', id=key)
            values = numbers(v for point in data for v in point)
            element(src, 'float_array', values, id=key+'-array', count=str(3*len(data)))
            access = element(element(src, 'technique_common'), 'accessor',
                             source='#'+key+'-array', count=str(len(data)), stride='3')
            for axis in 'XYZ':
                element(access, 'param', name=axis, type='float')
        element(element(mesh, 'vertices', id='vertices'), 'input', semantic='POSITION', source='#positions')
        scene = element(element(doc, 'library_visual_scenes'), 'visual_scene', id='scene')
        inst = element(element(scene, 'node', id=self.name), 'instance_geometry', url='#geometry')
        bindings = element(element(inst, 'bind_material'), 'technique_common')
        for color, indices in self.faces.items():
            rgb = numbers(v/255 for v in bytes.fromhex(PALETTE[color]))+' 1'
            profile = element(element(effects, 'effect', id=color+'-fx'), 'profile_COMMON')
            shader = element(element(profile, 'technique', sid='common'), 'lambert')
            for channel in ('ambient', 'diffuse'):
                element(element(shader, channel), 'color', rgb)
            element(element(materials, 'material', id=color), 'instance_effect', url='#'+color+'-fx')
            element(bindings, 'instance_material', symbol=color, target='#'+color)
            tris = element(mesh, 'triangles', count=str(len(indices)//6), material=color)
            element(tris, 'input', semantic='VERTEX', source='#vertices', offset='0')
            element(tris, 'input', semantic='NORMAL', source='#normals', offset='1')
            element(tris, 'p', ' '.join(map(str, indices)))
        element(element(doc, 'scene'), 'instance_visual_scene', url='#scene')
        return doc

    def solid(self, color, x, y, z, w, d, h):
        self.box(color, x, y, z, w, d, h)
        self.collisions.append((x, y, z, w, d, h))

    def write(self):
        folder = ROOT/'models'/self.name
        folder.mkdir(parents=True, exist_ok=True)
        config = ET.Element('model')
        element(config, 'name', self.name)
        element(config, 'version', '1.0')
        element(config, 'sdf', 'model.sdf', version='1.12')
        save(config, folder/'model.config')
        doc = ET.Element('sdf', version='1.12')
        model = element(doc, 'model', name=self.name)
        element(model, 'static', 'true')
        link = element(model, 'link', name='body')
        for i, (x, y, z, *dims) in enumerate(self.collisions):
            collision = element(link, 'collision', name=f'boundary_{i}')
            element(collision, 'pose', numbers([x, y, z, 0, 0, 0]))
            geometry = element(collision, 'geometry')
            if len(dims) == 3:
                element(element(geometry, 'box'), 'size', numbers(dims))
            else:
                cyl = element(geometry, 'cylinder')
                element(cyl, 'radius', str(dims[0]))
                element(cyl, 'length', str(dims[1]))
        visual = element(link, 'visual', name=self.name+'_visual')
        mesh = element(element(visual, 'geometry'), 'mesh')
        element(mesh, 'uri', self.name+'.dae')
        save(doc, folder/'model.sdf')
        save(self.mesh(), folder/(self.name+'.dae'))

