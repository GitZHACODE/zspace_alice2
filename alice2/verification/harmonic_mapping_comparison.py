"""Compare independently audited final paths with original desktop Harmonic.

Finite sampled non-regression is distinct from wave removal or print approval.
Run the gap, smoothness, envelope and displacement-map audits first.
"""
import argparse
import json
from pathlib import Path


def compare(candidate, baseline, destination, wall_holdouts=()):
    def read(prefix, suffix):
        return json.loads(Path(str(prefix) + suffix).read_text())
    a, b = read(candidate, '-audit.json'), read(baseline, '-audit.json')
    sa, sb = read(candidate, '-smooth.json'), read(baseline, '-smooth.json')
    ea = read(candidate, '-envelope.json')['visibleWallEnvelope']
    eb = read(baseline, '-envelope.json')['visibleWallEnvelope']
    mapping = read(candidate, '-run0-mapping-audit.json')
    candidate_run, baseline_run = read(candidate, '-run0.json'), read(baseline, '-run0.json')
    checks = []

    def check(name, current, reference, lower=True, tolerance=0.):
        passed = current <= reference+tolerance if lower else current >= reference-tolerance
        checks.append(dict(name=name, candidate=current, baseline=reference,
                           tolerance=tolerance, passed=bool(passed)))
    for group in ('targetStats', 'chordStats'):
        check(group+'.minimum', a[group]['minimum'], b[group]['minimum'], False, .0001)
        for key in ('maximum', 'bestFitRms', 'weightedRms'):
            check(group+'.'+key, a[group][key], b[group][key], tolerance=.0001)
        check(group+'.misses', a[group]['misses'], b[group]['misses'])
    for key in ('sameFaceOuterPathTurnDegrees', 'fabricationAxisDegreesPerMm'):
        for statistic in ('p95', 'max'):
            check(key+'.'+statistic, sa[key][statistic], sb[key][statistic], tolerance=.0001)
    for key in ('maxInteriorDihedralDegrees', 'maxInteriorRmsCurvature'):
        check(key, sa[key], sb[key], tolerance=.00001)
    check('sourceBoundaryDeviation', sa['sourceBoundaryDeviation']['maximum'],
          sb['sourceBoundaryDeviation']['maximum'], tolerance=.0002)
    for key in ('rmsOffset', 'maximumOutwardOvershoot', 'maximumInwardUnderfill', 'misses'):
        check('wall.'+key, ea[key], eb[key], tolerance=0 if key=='misses' else .0001)
    # Each extra pair must use identical source probes and reference the
    # requested Harmonic audit. A finer probe set can reveal a different
    # first-hit triangle even when the primary envelope comparison passes.
    for suffix in wall_holdouts:
        trial = read(candidate, suffix)
        reference = read(baseline, suffix)
        paired = trial.get('pairedVsBaseline', {})
        expected = Path(str(baseline) + suffix).resolve()
        if (not paired.get('sameSourceProbes')
                or Path(paired.get('baseline', '')).resolve() != expected
                or trial['sourceWallSamples'] != reference['sourceWallSamples']):
            raise ValueError(f'Unpaired wall holdout {suffix}')
        for key in ('rmsOffset', 'maximumOutwardOvershoot', 'maximumInwardUnderfill', 'misses'):
            check(f'wall{suffix}.{key}', trial['visibleWallEnvelope'][key],
                  reference['visibleWallEnvelope'][key], tolerance=0 if key == 'misses' else .0001)
        check(f'wall{suffix}.changedHitStatus', paired['changedHitStatus'], 0)

    invariants = dict(sameSourceGeometry=candidate_run['inputSourceMesh']==baseline_run['inputSourceMesh'],
                      sameAuthoredSettings=candidate_run['inputSettings']==baseline_run['inputSettings'],
                      sameLayerCount=a['tcpLayers']==b['tcpLayers'],
                      sameFeatureCount=a['junctions']==b['junctions'],
                      allOuterTags=a['allRequiredOuterTags'],
                      sameBraceCount=a['braceCoverage']['prescribedBraces']==b['braceCoverage']['prescribedBraces'],
                      noMissingBraceSamples=a['braceCoverage']['missingSamples']==0,
                      coherentDeformation=mapping['deformationChecksPassed'],
                      sameBracing=mapping['sameBracing'],
                      fixedSeamEndpoints=mapping['maximumSeamEndpointMovement']<.0002,
                      fixedSeamAxes=mapping['maximumSeamAxisVectorChange']<.0001)
    result = dict(sampledNonRegressionPassed=all(c['passed'] for c in checks) and all(invariants.values()),
                  checks=checks, invariants=invariants,
                  chartOrientationConsistent=mapping['materialOrientationConsistent'],
                  exactBandTCP=a['targetStats']['outsideExact']==0,
                  toleranceBandChords=a['chordStats']['outsideTolerance']==0,
                  fabricationApproved=False,
                  note='Finite probes, not a continuous certificate; visible wave removal still requires review. Inherited UVW folds remain a separate conflict.')
    result['pathSmoothnessImproved']=sa['sameFaceOuterPathTurnDegrees']['p95']<sb['sameFaceOuterPathTurnDegrees']['p95']-.0001
    result['acceptedCorrection']=bool(result['sampledNonRegressionPassed'] and result['pathSmoothnessImproved'] and candidate_run.get('fullMapping',{}).get('improved',False))
    Path(destination).write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))
    return result['acceptedCorrection']


if __name__ == '__main__':
    p=argparse.ArgumentParser()
    p.add_argument('candidate', type=Path); p.add_argument('baseline', type=Path); p.add_argument('destination', type=Path)
    p.add_argument('--wall-holdout', action='append', default=[],
                   help='Additional paired envelope report suffix, e.g. --wall-holdout=-4500-envelope.json')
    args=p.parse_args()
    raise SystemExit(0 if compare(args.candidate,args.baseline,args.destination,args.wall_holdout) else 1)
