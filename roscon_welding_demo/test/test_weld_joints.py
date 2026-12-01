"""Check that every seam lies on a modeled plate edge supported by a beam."""
from pathlib import Path
import sys
import tempfile
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from weld_joints import build_joints


class JointGeometryTest(unittest.TestCase):
    def test_seams_match_part_boundaries(self):
        config = yaml.safe_load((ROOT / 'config/dual_welds.yaml').read_text())
        scene = yaml.safe_load((ROOT / 'config/environment.yaml').read_text())
        beam = next(p for p in scene['objects'] if p['name'] == 'left_longitudinal_beam_top')
        self.assertAlmostEqual(beam['position'][2] + beam['size'][2] / 2, config['beam_top'])
        with tempfile.TemporaryDirectory() as folder:
            parts, welds = build_joints(config, [(0, 0, 0), (2, .9, 3.141592653589793)], folder)
            self.assertEqual(len(parts), 6)
            for row in welds['rounds']:
                part = next(p for p in parts if p['name'] == row['parts'][0][0])
                if part['type'] == 'mesh':
                    vertices = [tuple(map(float, line.split()[1:]))
                                for line in Path(part['resource']).read_text().splitlines()
                                if line.startswith('vertex ')]
                for joint, tcp in zip(row['joint_points'], row['waypoints']):
                    self.assertAlmostEqual(tcp[2] - joint[2], config['torch_standoff'])
                    if part['type'] == 'mesh':
                        self.assertLess(min(sum((a-b)**2 for a,b in zip(joint,v))**.5
                                            for v in vertices), 2e-6)
                    else:
                        distance = min(abs(abs(joint[i] - part['position'][i]) - part['size'][i]/2)
                                       for i in (0, 1))
                        self.assertLess(distance, 1e-8)
                    for i in (0, 1):
                        self.assertLessEqual(abs(joint[i] - beam['position'][i]), beam['size'][i]/2)


if __name__ == '__main__':
    unittest.main()
