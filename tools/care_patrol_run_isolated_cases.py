#!/usr/bin/env python3
"""Run each ROS test in a fresh process, without retries or hiding failures."""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import sys
from time import monotonic

FILES = ('tools/test_thesis_follower.py', 'tools/test_guard_live_trial.py')


def run(args, path, timeout):
    start = monotonic()
    with path.open('w') as log:
        try:
            rc = subprocess.run(args, stdout=log, stderr=subprocess.STDOUT,
                                timeout=timeout, check=False).returncode
        except subprocess.TimeoutExpired:
            log.write('\nRUNNER: deadline exceeded; child killed\n')
            rc = 124
    return rc, round(monotonic()-start, 3), path.read_text(errors='replace')


def classify(node, rc, output):
    if rc != 0:
        return 'FAIL'
    if 'cannot use Destroyable because destruction was requested' in output:
        return 'CLEANUP_FAIL'
    if re.search(r'\b1 passed\b', output):
        return 'PASS'
    if re.search(r'\b1 skipped\b', output):
        if node.endswith('test_camera_feed_and_evidence_three_cycles[True]'):
            return 'SKIP_OPTIONAL_YOLO'
        return 'UNEXPECTED_SKIP'
    return 'UNVERIFIED'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if (os.environ.get('ROS_DOMAIN_ID') != '173'
            or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or os.environ.get('CARE_PATROL_RENYA_V4') != '1'
            or os.environ.get('ROS_STATIC_PEERS') or os.environ.get('ROS_DISCOVERY_SERVER')):
        parser.error('isolated local domain 173 required')
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    command = [sys.executable, '-u', '-m', 'pytest', '-p', 'no:cacheprovider']
    rc, _, collection = run(command + ['--collect-only', '-q', *FILES],
                            out/'collection.log', 60)
    nodes = [line.strip() for line in collection.splitlines()
             if any(line.startswith(f + '::') for f in FILES)]
    if rc or len(nodes) != len(set(nodes)) or not all(
            any(n.startswith(f + '::') for n in nodes) for f in FILES):
        print(collection, flush=True)
        raise SystemExit('test collection failed')
    print(f'Collected {len(nodes)} cases; no retries.', flush=True)
    rows = []
    for i, node in enumerate(nodes, 1):
        path = out / f'case_{i:03d}.log'
        rc, elapsed, output = run(command + ['-q', '-s', '--tb=short', '-r', 's', node],
                                  path, 120)
        result = classify(node, rc, output)
        row = dict(node=node, result=result, exit_code=rc, seconds=elapsed,
                   log=path.name)
        rows.append(row)
        print(f'[{i}/{len(nodes)}] {result} {elapsed:.1f}s {node}', flush=True)
        if result not in ('PASS', 'SKIP_OPTIONAL_YOLO'):
            print('\n'.join(output.splitlines()[-20:]), flush=True)
        (out/'summary.json').write_text(json.dumps(rows, indent=2)+'\n')
    counts = {result: sum(r['result'] == result for r in rows)
              for result in sorted({r['result'] for r in rows})}
    print('SUMMARY', json.dumps(counts), flush=True)
    return int(any(r['result'] not in ('PASS', 'SKIP_OPTIONAL_YOLO') for r in rows))


if __name__ == '__main__':
    raise SystemExit(main())
