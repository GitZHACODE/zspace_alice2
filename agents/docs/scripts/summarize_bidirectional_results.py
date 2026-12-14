"""Keep compact measured evidence and source/binary identities beside the report."""
from pathlib import Path
import argparse
import datetime
import hashlib
import json
import platform
import statistics
import subprocess


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def git(root, *args):
    return subprocess.check_output(['git', '-C', str(root), *args])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('review', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--toolsets', type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[3]
    args.output.mkdir(parents=True, exist_ok=True)
    measurements = {}
    for mode in ('baseline', 'joint', 'lagged'):
        runs = json.loads((args.review / f'actual-{mode}-final-runs.json').read_text())
        rows = []
        for r in runs['runs']:
            rows.append({key: r[key] for key in ('repeat', 'success', 'pipelineMs', 'diagnosticMs', 'effective',
                'threads', 'jointReport', 'optimizationAndRebuildMs', 'finalPathMs', 'stages', 'status')})
            rows[-1]['invariants'] = {k: v for k, v in r['invariants'].items() if k not in ('outerBudgets', 'junctionPairs')}
            rows[-1]['previousRays'] = r['previousRays']
        times = [r['pipelineMs'] for r in rows]
        measurements[mode] = dict(loadMs=runs['loadMs'], runs=rows, pipelineMedianMs=statistics.median(times),
            pipelineMinMs=min(times), pipelineMaxMs=max(times))
        audit = args.review / f'actual-{mode}-final-audit.json'
        if audit.exists():
            evidence = json.loads(audit.read_text())
            measurements[mode]['independentAudit'] = {k: v for k, v in evidence.items() if k != 'layers'}
        envelope = args.review / f'actual-{mode}-final-envelope.json'
        if envelope.exists():
            measurements[mode]['envelopeAudit'] = json.loads(envelope.read_text())
    ablation = args.review / 'same-objective-ablation.json'
    if ablation.exists():
        measurements['controlledAblation'] = json.loads(ablation.read_text())
    (args.output / 'bidirectional-measurements.json').write_text(json.dumps(measurements, indent=2), encoding='utf-8')
    manifest = dict(recordedUtc=datetime.datetime.now(datetime.timezone.utc).isoformat(), platform=platform.platform(),
        input=dict(path=str(args.input), sha256=digest(args.input)), repositories={}, files={})
    for name, repo in [('alice2', root), ('toolsets', args.toolsets), ('core', root.parent / 'zspace_core')]:
        manifest['repositories'][name] = dict(path=str(repo), head=git(repo, 'rev-parse', 'HEAD').decode().strip(),
            trackedDiffSha256=hashlib.sha256(git(repo, 'diff', '--binary', 'HEAD')).hexdigest(),
            trackedStatus=git(repo, 'status', '--short', '--untracked-files=no').decode().splitlines())
    source_files = [root / 'alice2/include/zspace/zBidirectionalExperiment.h',
        root / 'alice2/verification/bidirectional_review.cpp', root / 'alice2/verification/bidirectional_ray_review.h',
        root / 'alice2/verification/bidirectional_independent_audit.py',
        root / 'alice2/verification/bidirectional_printmesh_review.cpp',
        root / 'alice2/verification/bidirectional_envelope_audit.py',
        root / 'alice2/verification/run_bidirectional_review.ps1',
        args.toolsets / 'include/zspace/zToolsets/fabrication/slicing/utils/BidirectionalLayerOptimizer.h',
        args.toolsets / 'src/zToolsets/fabrication/slicing/zSlicer/bidirectional/BidirectionalLayerOptimizer.cpp',
        args.toolsets / 'src/zToolsets/fabrication/slicing/zSlicer/harmonic/Relax.cpp',
        args.toolsets / 'tests/smoke/zspace_toolsets_bidirectional.cpp',
        args.toolsets / 'tests/smoke/zspace_toolsets_bidirectional_benchmark.cpp']
    runtime = root / 'alice2/build_bidirectional/bin/Release'
    for path in source_files + [runtime / name for name in ('alice2.exe', 'alice2_bidirectional_review.exe',
        'alice2_bidirectional_printmesh_review.exe', 'zspace_toolsets_bidirectional_benchmark.exe', 'zSpace_Toolsets.dll', 'zSpace_Core.dll')]:
        if path.exists():
            manifest['files'][str(path)] = dict(sha256=digest(path), bytes=path.stat().st_size)
    (args.output / 'bidirectional-source-manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    print(json.dumps({mode: {k: v for k, v in data.items() if k.startswith('pipeline')} for mode, data in measurements.items()
        if 'pipelineMedianMs' in data}, indent=2))


if __name__ == '__main__':
    main()
