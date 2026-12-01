"""Create a two-arm cell from the existing robot and fixtures."""
import copy
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml
from weld_joints import build_joints


def build_cell(description, package, directory):
    directory = Path(directory).resolve()
    directory.mkdir(parents=True, exist_ok=True)
    source = ET.parse(Path(description) / 'urdf/irb1300_welding.urdf').getroot()
    scene = yaml.safe_load((Path(package) / 'config/environment.yaml').read_text())
    # Both arms face inward across the same table.
    mounts = [(0., 0., 0.), (2., .9, math.pi)]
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
            # Keep the torch visible and its TCP available, but omit it from all collision backends.
            if item.tag == 'link' and original.get('name') == 'torch':
                for collision in item.findall('collision'):
                    item.remove(collision)
            if item.tag == 'link' and original.get('name') not in ('torch', 'tcp'):
                for visual in item.findall('visual'):
                    old = visual.find('material')
                    if old is not None:
                        visual.remove(old)
                    material = ET.SubElement(visual, 'material', name=prefix + 'industrial_yellow')
                    ET.SubElement(material, 'color', rgba='0.95 0.65 0.04 1')
            cell.append(item)
        joint = ET.SubElement(cell, 'joint', name=prefix + 'mount', type='fixed')
        ET.SubElement(joint, 'parent', link='world')
        ET.SubElement(joint, 'child', link=prefix + 'base_link')
        ET.SubElement(joint, 'origin', xyz=f'{x} {y} 0', rpy=f'0 0 {yaw}')
    world = copy.deepcopy(scene)
    world['disabled_self_collisions'] = [
        [f'robot_{arm}_{a}', f'robot_{arm}_{b}']
        for arm in (1, 2) for a, b in scene['disabled_self_collisions']]
    parts, welds = build_joints(
        yaml.safe_load((Path(package) / 'config/dual_welds.yaml').read_text()), mounts, directory)
    world['objects'].extend(parts)
    (directory / 'welds.yaml').write_text(yaml.safe_dump(welds))
    ET.ElementTree(cell).write(directory / 'cell.urdf', encoding='unicode')
    (directory / 'environment.yaml').write_text(yaml.safe_dump(world))
    (directory / 'mounts.yaml').write_text(yaml.safe_dump({'mounts': mounts}))
    return directory
