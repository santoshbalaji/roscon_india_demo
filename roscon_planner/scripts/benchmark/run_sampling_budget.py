"""Compare traditional RRTConnect search budgets; no neural inference or CHOMP."""
import argparse
import json
from pathlib import Path
import statistics
import subprocess
import sys
import tempfile

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--budgets', default='3,15')
    parser.add_argument('--seeds', default='301,302,303')
    args = parser.parse_args()
    budgets = [float(x) for x in args.budgets.split(',')]
    if any(not 0 < x <= 30 for x in budgets):
        parser.error('Budgets must be between 0 and 30 seconds')
    seeds = [int(x) for x in args.seeds.split(',')]
    sys.path.insert(0, str(Path(get_package_prefix('roscon_planner')) / 'lib/roscon_planner'))
    from dual_robot_model import visual_model, world_environment
    arm = (Path(get_package_share_directory('roscon_description')) / 'urdf/irb1300.urdf').read_text()
    scene_file = Path(__file__).resolve().parents[1] / 'recording/dual_cluttered_cell.yaml'
    scene = world_environment(yaml.safe_load(scene_file.read_text()))
    executable = Path(get_package_prefix('roscon_planner')) / 'lib/roscon_planner/joint_query_benchmark'
    start = [.3, 0, 0, 0, 0, 0, -2.4, 0, 0, 0, 0, 0]
    goal = [2.4, 0, 0, 0, 0, 0, -.3, 0, 0, 0, 0, 0]
    report = dict(method='Traditional uniform RRTConnect', optimizer='none', sampling="uniform",
                  scene=scene, start=start, goal=goal, validation_joint_step=.01, extension_range=.4,
                  timing='Sampler draws during OMPL search only. Total includes simplification and final FCL validation, excludes setup and IK.', trials=[])
    output = Path(args.output); output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='traditional-rrt-') as folder:
        work = Path(folder)
        (work/'arm.urdf').write_text(arm)
        (work/'cell.urdf').write_text(visual_model(arm))
        (work/'scene.yaml').write_text(yaml.safe_dump(scene))
        for backend in ('fcl', 'spheres', 'sdf'):
            for seed in seeds:
                for budget in budgets:
                    job = dict(arm=str(work/'arm.urdf'), cell=str(work/'cell.urdf'),
                               environment=str(work/'scene.yaml'), start=start, goal=goal,
                               seed=seed, budget=budget, backend=backend,
                               device='cpu' if backend=='fcl' else 'cuda')
                    (work/'job.yaml').write_text(yaml.safe_dump(job))
                    subprocess.run([str(executable), str(work/'job.yaml'), str(work/'result.yaml')],
                                   check=True, timeout=budget+60, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    row = yaml.safe_load((work/'result.yaml').read_text())
                    row.pop('path'); row.pop('lower'); row.pop('upper')
                    row.update(backend=backend, device=job['device'], seed=seed, budget=budget)
                    report['trials'].append(row)
                    output.write_text(json.dumps(report, indent=2))
                    print(f"{backend} seed={seed} budget={budget:g}s: success={row['success']}, "
                          f"draws={row['sampled_states']}, rate={row['samples_per_second']:.1f}/s", flush=True)
    report['summary'] = []
    for backend in ('fcl', 'spheres', 'sdf'):
        for budget in budgets:
            rows = [r for r in report['trials'] if r['backend']==backend and r['budget']==budget]
            report['summary'].append(dict(backend=backend, budget=budget, successes=sum(r['success'] for r in rows),
                trials=len(rows), median_draws=statistics.median(r['sampled_states'] for r in rows),
                median_draws_per_second=statistics.median(r['samples_per_second'] for r in rows),
                median_search_seconds=statistics.median(r['search_seconds'] for r in rows)))
    output.write_text(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
