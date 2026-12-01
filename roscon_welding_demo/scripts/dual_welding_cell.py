"""Create a two-arm cell from the existing robot, fixture and taught weld path."""
import copy
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


def build_cell(description, package, scenario, directory):
    if scenario not in ('simple', 'complex'):
        raise ValueError('Expected simple or complex scenario')
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    source = ET.parse(Path(description) / 'urdf/irb1300_welding.urdf').getroot()
    scene = yaml.safe_load((Path(package) / 'config/environment.yaml').read_text())
    # Complex: opposite sides of one table, welding its two parallel seams.
    mounts = [(0., 0., 0.), (0., 1.6, 0.) if scenario == 'simple' else (2., .9, math.pi)]
    cell = ET.Element('robot', name='dual_welding_cell')
    ET.SubElement(cell, 'link', name='world')
    for arm, (x, y, yaw) in enumerate(mounts, 1):
        prefix = f'robot_{arm}_'
        for original in source:
            item = copy.deepcopy(original)
            if item.tag not in ('link', 'joint', 'material'):
                continue
            item.set('name', prefix + item.get('name'))
            for material in item.findall('.//material'):
                if material.get('name'):
                    material.set('name', prefix + material.get('name'))
            if item.tag == 'joint':
                for tag in ('parent', 'child'):
                    item.find(tag).set('link', prefix + item.find(tag).get('link'))
            cell.append(item)
        joint = ET.SubElement(cell, 'joint', name=prefix + 'mount', type='fixed')
        ET.SubElement(joint, 'parent', link='world')
        ET.SubElement(joint, 'child', link=prefix + 'base_link')
        ET.SubElement(joint, 'origin', xyz=f'{x} {y} 0', rpy=f'0 0 {yaw}')
    world = copy.deepcopy(scene)
    world['disabled_self_collisions'] = [
        [f'robot_{arm}_{a}', f'robot_{arm}_{b}']
        for arm in (1, 2) for a, b in scene['disabled_self_collisions']]
    if scenario == 'simple':
        world['objects'] = []
        for arm, (x, y, _) in enumerate(mounts, 1):
            for original in scene['objects']:
                obj = copy.deepcopy(original)
                obj['name'] = f'robot_{arm}_' + obj['name']
                obj['position'][0] += x
                obj['position'][1] += y
                world['objects'].append(obj)
    else:
        world['objects'] += [
            dict(name='front_fixture_post', type='box', size=[.12, .12, 1.65], position=[1., -.13, .825]),
            dict(name='rear_fixture_post', type='box', size=[.12, .12, 1.65], position=[1., 1.03, .825]),
            dict(name='fixture_crossbar', type='box', size=[.12, 1.28, .12], position=[1., .45, 1.65]),
        ]
    ET.ElementTree(cell).write(directory / 'cell.urdf', encoding='unicode')
    (directory / 'environment.yaml').write_text(yaml.safe_dump(world))
    (directory / 'mounts.yaml').write_text(yaml.safe_dump({'mounts': mounts, 'scenario': scenario}))
    return directory
