"""Rebuild the final world, without overwriting Stage 2A models."""
from math import pi
from xml.etree import ElementTree as ET

from warehouse_mesh import ROOT, element, numbers, save
from materials import create_maps
from warehouse_assets import LENGTHS, rack, stock, workstation
from facility_layout import CHARGERS, DOCKS, ROWS, STOCK, markings, structure


def world():
    # Reuse only the midterm simulation settings, including the bridge's world name.
    doc = ET.parse(ROOT/'worlds'/'warehouse.sdf')
    scene = doc.find('world')
    element(scene.find('scene'), 'grid', 'false')
    element(scene.find('scene'), 'origin_visual', 'false')
    element(scene.find('light'), 'visualize', 'false')
    scene.find('scene/background').text = '0.072 0.098 0.134 1'
    for old in scene.findall('model'):
        scene.remove(old)

    def place(kind, name, x=0, y=0, yaw=0):
        obj = element(scene, 'include')
        element(obj, 'uri', 'model://'+kind)
        element(obj, 'name', name)
        element(obj, 'pose', numbers([x, y, 0, 0, 0, yaw]))

    scene.find('scene/ambient').text = '0.55 0.58 0.63 1'
    scene.find('light/diffuse').text = '0.97 0.91 0.81 1'
    scene.find('light/direction').text = '0.36 -0.29 -1'
    place('hub_shell', 'building')
    place('hub_markings', 'traffic_paint')
    for i, (x, start, kind) in enumerate(ROWS, 1):
        place(f'hub_row_{kind}', f'rack_{i}', x, start+LENGTHS[kind]/2, pi/2)
    for i, x in enumerate(DOCKS, 1):
        place('loading_door', f'dock_{i}', x, -7.91)
        for side in (-1, 1):
            place('safety_bollard', f'guard_{i}_{side+1}', x+side*1.255, -7.36)
    for i, (x, y) in enumerate(STOCK):
        place('hub_skids' if i in (2, 5) else 'hub_cargo', f'freight_{i}', x, y)
    for i, x in enumerate(CHARGERS):
        place('charging_station', f'charger_{i}', x, -7.72)
    place('safety_barrier', 'west_guard', 1.26, -1.48)
    place('safety_barrier', 'east_guard', 6.67, -1.48)
    place('industrial_cabinet', 'power_panel', -10.64, -2.68, pi/2)
    place('industrial_cabinet', 'parts_locker', -1.64, -7.63, pi)
    place('industrial_cabinet', 'instruments', 7.11, 7.64)
    place('hub_service', 'tool_bench', -3.65, -7.49, pi)
    place('packing_workbench', 'packing_desk', 10.53, 3, -pi/2)
    place('hub_metrology', 'optical_bench', 10.50, 6.35, -pi/2)
    save(doc.getroot(), ROOT/'worlds'/'warehouse_final.sdf')
    scene.find('scene/shadows').text = 'true'
    scene.find('light/cast_shadows').text = 'true'
    save(doc.getroot(), ROOT/'worlds'/'warehouse_final_studio.sdf')


if __name__ == '__main__':
    create_maps(ROOT/'models'/'hub_shell')
    for index in range(len(LENGTHS)):
        rack(index)
    for loaded in (True, False):
        stock(loaded)
    for service in (True, False):
        workstation(service)
    structure()
    markings()
    world()

