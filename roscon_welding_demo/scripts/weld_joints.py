"""Build mating plate edges and their weld waypoints from the same coordinates."""
import math
from pathlib import Path


def sample_polyline(corners, step=.005):
    points = [list(corners[0])]
    for start, end in zip(corners, corners[1:]):
        count = max(1, math.ceil(math.dist(start, end) / step))
        for i in range(1, count + 1):
            points.append([a + (b - a) * i / count for a, b in zip(start, end)])
    return points


def strip_mesh(path, edge, width, bottom, top):
    """Closed plate with one shaped edge; top/bottom triangulate each strip cell."""
    edge = sorted(edge, key=lambda p: p[1])
    left = [(x, y) for x, y in edge]
    right = [(x + width, y) for x, y in edge]
    triangles = []
    def quad(a, b, c, d):
        triangles.extend([(a, b, c), (a, c, d)])
    for i in range(len(left) - 1):
        xy = [left[i], right[i], right[i + 1], left[i + 1]]
        quad(*[(x, y, top) for x, y in xy])
        quad(*[(x, y, bottom) for x, y in reversed(xy)])
    outline = left[:1] + right + list(reversed(left[1:]))
    for a, b in zip(outline, outline[1:] + outline[:1]):
        quad((*a, bottom), (*b, bottom), (*b, top), (*a, top))
    with Path(path).open('w') as stream:
        stream.write('solid joint_plate\n')
        for triangle in triangles:
            a, b, c = triangle
            u = [b[i] - a[i] for i in range(3)]
            v = [c[i] - a[i] for i in range(3)]
            normal = [u[1]*v[2] - u[2]*v[1], u[2]*v[0] - u[0]*v[2],
                      u[0]*v[1] - u[1]*v[0]]
            length = math.sqrt(sum(value*value for value in normal))
            normal = [value / length for value in normal]
            stream.write('facet normal %g %g %g\nouter loop\n' % tuple(normal))
            for vertex in triangle:
                stream.write('vertex %g %g %g\n' % vertex)
            stream.write('endloop\nendfacet\n')
        stream.write('endsolid joint_plate\n')


def build_joints(config, mounts, directory):
    objects, rounds = [], []
    beam_top = config['beam_top']
    thickness = config['plate_thickness']
    standoff = config['torch_standoff']
    if thickness <= 0 or standoff <= 0:
        raise ValueError('Plate thickness and standoff must be positive')
    for index, definition in enumerate(config['joints'], 1):
        shape = definition['shape']
        if shape == 'straight':
            edge = sample_polyline(definition['edge'])
        elif shape == 'bow_curve':
            start, end = definition['edge']
            edge = sample_polyline([start, end])
            for i, point in enumerate(edge):
                t = i / (len(edge) - 1)
                point[0] += definition['bend'] * 4 * t * (1 - t)
        elif shape == 'corner':
            edge = sample_polyline(definition['edge'])
        else:
            raise ValueError('Unknown joint shape: ' + shape)
        record = dict(shape=shape, name=definition['name'], waypoints=[])
        for x, y in edge:
            record['waypoints'].append([x, y, beam_top + thickness + standoff])
        record['joint_points'] = [[x, y, beam_top + thickness] for x, y in edge]
        record['parts'] = []
        for arm, (x, y, yaw) in enumerate(mounts, 1):
            name = f'robot_{arm}_joint_plate_{index}'
            if shape == 'corner':
                xs = [p[0] for p in edge]; ys = [p[1] for p in edge]
                cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
                obj = dict(name=name, type='box', size=[max(xs)-min(xs), max(ys)-min(ys), thickness],
                           position=[x + math.cos(yaw)*cx - math.sin(yaw)*cy,
                                     y + math.sin(yaw)*cx + math.cos(yaw)*cy,
                                     beam_top + thickness/2], rpy=[0., 0., yaw])
            else:
                mesh = Path(directory) / f'joint_plate_{index}.stl'
                strip_mesh(mesh, edge, definition['width'], beam_top, beam_top + thickness)
                obj = dict(name=name, type='mesh', resource=str(mesh),
                           position=[x, y, 0.], rpy=[0., 0., yaw])
            objects.append(obj)
            record['parts'].append([name, 'left_longitudinal_beam_top' if arm == 1 else 'right_longitudinal_beam_top'])
        rounds.append(record)
    return objects, dict(home=config['home'], approach_height=config['approach_height'],
                         max_weld_speed=config['max_weld_speed'], torch_standoff=standoff,
                         rounds=rounds)
