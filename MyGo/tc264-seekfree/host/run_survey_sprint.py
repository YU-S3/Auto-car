"""Run the opt-in dimensions-v2 sprint in TrackLab without editing the checkout."""

import argparse
import json
import platform
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seeds', nargs='+', type=int, default=list(range(1, 11)))
    args = parser.parse_args()
    if any(seed < 0 for seed in args.seeds):
        parser.error('seeds must be nonnegative integers')
    if not shutil.which('gcc'):
        parser.error('GCC is required on PATH')

    project = Path(__file__).resolve().parents[1]
    lab = project.parents[1] / 'TrackLab'
    sys.path.insert(0, str(lab))
    import mygo
    import run as tracklab
    import numpy
    from PIL import __version__ as pillow_version

    commit = tracklab.git('rev-parse', 'HEAD').decode().strip()
    commit_time = int(tracklab.git('show', '-s', '--format=%ct', commit))
    with tempfile.TemporaryDirectory(prefix='mygo-survey-sprint-') as directory:
        build = Path(directory)
        source = build / 'firmware'
        for group in ('app', 'board', 'control', 'host'):
            shutil.copytree(project / group, source / group)
        profile = source / 'control/common/course_dynamics.h'
        default = b'#define MYGO_ENABLE_SURVEY_SPRINT 0'
        data = profile.read_bytes()
        if data.count(default) != 1:
            raise RuntimeError('Expected one default survey sprint setting in the staged firmware')
        profile.write_bytes(data.replace(default, b'#define MYGO_ENABLE_SURVEY_SPRINT 1'))
        source_id = tracklab.working_id(source)
        tree, _, guard = mygo.sources(build, source)
        batch, results, _ = tracklab.run(
            source_id + '-survey-sprint', tracklab.MODEL, 'photo', args.seeds, build,
            tracklab.load_module(source / 'host/numbered_replay.py'), tree, guard, 20, 15,
            commit_time=commit_time,
            source_meta=dict(repository_commit=commit, project_path=tracklab.PROJECTS['mygo'],
                             source_id=source_id, source_mode='working-tree-survey-sprint',
                             python=platform.python_version(), system=platform.platform(),
                             numpy=numpy.__version__, pillow=pillow_version,
                             gcc=subprocess.check_output(['gcc', '-dumpfullversion'], text=True).strip()),
        )
    print(json.dumps(results, indent=2))
    print(batch / 'index.html')
    return int(not all(result['passed'] and result['gates'] == 24 and result['turns'] == 22
                       and result['fault'] == 0 and result['drive_s'] is not None
                       and result['drive_s'] < 15 for result in results))


if __name__ == '__main__':
    raise SystemExit(main())
