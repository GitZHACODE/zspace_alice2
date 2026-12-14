"""Explicit comparison report; emits only to the requested generated-output path."""
import argparse
import json
from pathlib import Path


def run(prefix, destination):
    root=str(prefix)
    def read(suffix): return json.loads(Path(root+suffix).read_text())
    run=read('-run0-summary.json'); candidate=read('-audit.json'); seed=read('-seed-audit.json')
    mapping=read('-run0-mapping-audit.json'); wall=read('-envelope.json')['visibleWallEnvelope']
    old_wall=read('-seed-envelope.json')['visibleWallEnvelope']; smooth=read('-smooth.json')
    solver=run['fullMapping']
    conflicts=[]
    if not mapping['fullParameterizationChecksPassed']: conflicts.append('Inherited UVW chart is not orientation consistent. XYZ deformation does not repair those chart folds.')
    if candidate['chordStats']['outsideTolerance']: conflicts.append('Straight print segments remain outside 6–12 mm with 0.05 mm tolerance.')
    if smooth['maxInteriorDihedralDegrees']>35: conflicts.append('Large layer bends remain; the experimental 35 degree diagnostic threshold is exceeded.')
    if wall['maximumOutwardOvershoot']>.5: conflicts.append('Source boundary is fixed, but the existing bead envelope still deviates from the source wall by more than 0.5 mm.')
    if wall['rmsOffset']>old_wall['rmsOffset']+.001: conflicts.append('Sampled bead-envelope RMS deviation increased, despite any improvement in maximum outward overshoot.')
    report=dict(status='REJECTED FOR FABRICATION' if conflicts else 'Requires further continuous validation',
                fullUserObjectiveMet=False,unresolvedConflicts=conflicts,
                sourceGeometry='example_facetags_3-6.usda',
                sourceSHA256='C33E98DBF1E0753EAE1C3CFDC4E1FA8CB5EA3985EE947F03F8187510122B5603',
                bendingObjectiveReductionPercent=100*(1-solver['bending']/solver['seedBending']),
                wallTraceObjectiveReductionPercent=100*(1-solver.get('boundaryBending',0)/max(solver.get('seedBoundaryBending',0),1e-30)),
                neighbouringLayerObjectiveReductionPercent=100*(1-solver.get('stackBending',0)/max(solver.get('seedStackBending',0),1e-30)),
                sameRunSeedTCP=seed['targetStats'],candidateTCP=candidate['targetStats'],
                sameRunSeedChords=seed['chordStats'],candidateChords=candidate['chordStats'],
                sameRunSeedWall=old_wall,candidateWall=wall,mapping=mapping,
                bracing=candidate['braceCoverage'],preservation=candidate['baselineComparison'],
                maxLayerDihedralDegrees=smooth['maxInteriorDihedralDegrees'],
                research=[{'title':'SLIM: Scalable Locally Injective Maps','url':'https://igl.ethz.ch/projects/slim/','usedFor':'Distortion-aware local/global optimization and orientation safeguards; this is an independent implementation, not SLIM itself.'},
                          {'title':'S3-Slicer','url':'https://mewangcl.github.io/pubs/SIGAsia22S3Slicer.pdf','usedFor':'Deformation-based slicing and cross-layer compatibility; partial layers were not adopted.'},
                          {'title':'Neural Slicer','url':'https://arxiv.org/abs/2404.15061','usedFor':'Evaluate fabrication constraints in the final physical domain.'}],
                method='XYZ tetrahedral deformation with sliding source-wall and crease constraints, fixed caps/corners, wall-tangent trace fairing, neighbouring-layer normal coupling, rectangular bead-crest feedback, distortion control, actual TCP and 1 mm chord feedback.',
                limits='Piecewise affine, not C1. Finite sampled chord/envelope checks are not continuous certificates. Same-run seed comparisons hold layers/settings fixed; separate harmonic runs may choose a different layer count.')
    Path(destination).write_text(json.dumps(report,indent=2))
    print(json.dumps({k:report[k] for k in ('status','fullUserObjectiveMet','bendingObjectiveReductionPercent','unresolvedConflicts')},indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('prefix',type=Path);parser.add_argument('destination',type=Path)
    args=parser.parse_args();run(args.prefix,args.destination)
