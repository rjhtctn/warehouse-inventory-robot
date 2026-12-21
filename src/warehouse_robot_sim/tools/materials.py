"""Local, repeatable material maps with world-scale planar projection per face."""
from warehouse_mesh import Asset, element, numbers

# Colour, physical tile size in metres and grain direction.
SURFACES = {
    'concrete': ('939b9e', 4.0),
    'pine': ('d1a26e', 1.1),
    'wood': ('ac794d', 1.1),
    'kraft': ('ab6837', .6),
    'sand': ('d69a59', .6),
}


def create_maps(folder):
    import cv2
    import numpy as np

    folder.mkdir(exist_ok=True, parents=True)
    rng = np.random.default_rng(247)
    for name, (color, _) in SURFACES.items():
        base = np.array(list(bytes.fromhex(color))[::-1])
        noise = rng.normal(0, 3, (512, 512))
        if name == 'concrete':
            for size in (8, 32, 128):
                noise += cv2.resize(rng.normal(0, 3, (size, size)), (512, 512),
                                    interpolation=cv2.INTER_CUBIC)
            noise[noise < -16] -= 14
        elif name in ('pine', 'wood'):
            noise += cv2.resize(rng.normal(0, 10, (224, 6)), (512, 512))
        else:
            noise += rng.normal(0, 2, (1, 512))
        pixels = np.clip(base + noise[:, :, None], 0, 255).astype(np.uint8)
        assert cv2.imwrite(str(folder/(name+'.png')), pixels)


def attach_map(images, profile, name):
    image_id = name+'-map'
    image = element(images, 'image', id=image_id)
    element(image, 'init_from', '../hub_shell/'+name+'.png')
    surface = element(element(profile, 'newparam', sid=name+'-surface'), 'surface', type='2D')
    element(surface, 'init_from', image_id)
    sampler = element(element(profile, 'newparam', sid=name+'-sampler'), 'sampler2D')
    element(sampler, 'source', name+'-surface')
    technique = profile.find('technique')
    profile.remove(technique)
    profile.append(technique)
    diffuse = technique.find('lambert/diffuse')
    diffuse.clear()
    element(diffuse, 'texture', texture=name+'-sampler', texcoord='UV0')


class SurfaceAsset(Asset):
    """Keep the untextured writer and previous stage output unchanged."""
    def mesh(self):
        doc = super().mesh()
        images = element(doc, 'library_images')
        doc.remove(images)
        doc.insert(1, images)
        vertices, normals = list(self.vertices), list(self.normals)
        mesh = doc.find('.//mesh')
        uv = {}
        for name, indices in self.faces.items():
            if name not in SURFACES:
                continue
            profile = doc.find(f".//effect[@id='{name}-fx']/profile_COMMON")
            attach_map(images, profile, name)
            binding = doc.find(f".//instance_material[@symbol='{name}']")
            element(binding, 'bind_vertex_input', semantic='UV0',
                    input_semantic='TEXCOORD', input_set='0')
            faces = mesh.find(f"triangles[@material='{name}']")
            faces.remove(faces.find('p'))
            element(faces, 'input', semantic='TEXCOORD', source='#uv', offset='2', set='0')
            stream = []
            for vi, ni in zip(indices[::2], indices[1::2]):
                # Drop the dominant normal axis to avoid stretching vertical faces.
                axis = max(range(3), key=lambda k: abs(normals[ni][k]))
                point = tuple(v/SURFACES[name][1] for j, v in enumerate(vertices[vi]) if j != axis)
                stream.extend((vi, ni, uv.setdefault(point, len(uv))))
            element(faces, 'p', ' '.join(map(str, stream)))
        source = element(mesh, 'source', id='uv')
        mesh.remove(source)
        mesh.insert(2, source)
        element(source, 'float_array', numbers(v for p in uv for v in p),
                id='uv-array', count=str(2*len(uv)))
        access = element(element(source, 'technique_common'), 'accessor',
                         source='#uv-array', count=str(len(uv)), stride='2')
        for axis in 'ST':
            element(access, 'param', name=axis, type='float')
        return doc

