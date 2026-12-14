"""Independent fixed-boundary/material-map checks; no optimizer code imported."""
import argparse
import json
from collections import Counter
from pathlib import Path
import numpy as np


def audit(prefix):
    volume=json.loads(Path(str(prefix)+'-volume.json').read_text())
    result=json.loads(Path(str(prefix)+'.json').read_text())
    seed=json.loads(Path(str(prefix)+'-seed.json').read_text())
    a=np.asarray(volume['reference'],float); b=np.asarray(volume['mapped'],float)
    t=np.asarray(volume['tetrahedra'],int); uvw=np.asarray(volume['materialUVW'],float)
    rest=np.transpose(a[t[:,1:]]-a[t[:,0,None]],(0,2,1))
    current=np.transpose(b[t[:,1:]]-b[t[:,0,None]],(0,2,1))
    deformation=current@np.linalg.inv(rest)
    material=np.transpose(uvw[t[:,1:]]-uvw[t[:,0,None]],(0,2,1))@np.linalg.inv(current)
    material_jac=np.linalg.det(material)
    jac=np.linalg.det(deformation); singular=np.linalg.svd(deformation,compute_uv=False)
    faces=Counter(tuple(sorted(face)) for ids in t for face in (ids[[0,1,2]],ids[[0,1,3]],ids[[0,2,3]],ids[[1,2,3]]))
    boundary=np.unique([v for face,n in faces.items() if n==1 for v in face])
    travel=float(np.linalg.norm(b[boundary]-a[boundary],axis=1).max())
    drift=0.; boundary_orientation=True
    for face,n in faces.items():
        if n!=1: continue
        ids=list(face); p=a[ids]; q=b[ids]
        normal=np.cross(p[1]-p[0],p[2]-p[0]); normal/=np.linalg.norm(normal)
        drift=max(drift,float(np.abs((q-p[0])@normal).max()))
        boundary_orientation &= float(np.cross(q[1]-q[0],q[2]-q[0])@normal)>0
    edges=np.unique(np.sort(np.concatenate([t[:,[i,j]] for i in range(4) for j in range(i+1,4)]),axis=1),axis=0)
    maximum=0.
    for k,level in enumerate(result['isoValues'][1:-1],1):
        w0=uvw[edges[:,0],2]; w1=uvw[edges[:,1],2]
        mask=(w0!=w1)&(np.minimum(w0,w1)<=level+1e-7)&(np.maximum(w0,w1)>=level-1e-7)
        e=edges[mask]; alpha=(level-w0[mask])/(w1[mask]-w0[mask])
        points=(1-alpha[:,None])*b[e[:,0]]+alpha[:,None]*b[e[:,1]]
        queries=np.asarray(result['sections'][k]['positions'])
        for start in range(0,len(queries),128):
            distance=np.linalg.norm(queries[start:start+128,None,:]-points[None,:,:],axis=2).min(axis=1)
            maximum=max(maximum,float(distance.max()))
    same_topology=len(seed['sections'])==len(result['sections']) and all(x['counts']==y['counts'] and x['connects']==y['connects'] for x,y in zip(seed['sections'],result['sections']))
    binding_residual=None
    binding_valid=True
    if 'sectionBindings' in volume:
        binding_residual=0.
        for k, bindings in enumerate(volume['sectionBindings']):
            if k==0 or k==len(result['sections'])-1: continue
            binding_valid &= len(bindings)==len(seed['sections'][k]['positions'])
            for i, entry in enumerate(bindings):
                ids=np.asarray(entry['ids']); w=np.asarray(entry['weights']); use=ids>=0
                binding_valid &= abs(w[use].sum()-1)<1e-7 and w[use].min()>=-1e-4
                expected=np.asarray(seed['sections'][k]['positions'][i])+np.sum(w[use,None]*(b[ids[use]]-a[ids[use]]),axis=0)
                binding_residual=max(binding_residual,float(np.linalg.norm(expected-np.asarray(result['sections'][k]['positions'][i]))))
    metadata=len(seed['paths3D'])==len(result['paths3D'])
    outer_movement=0.; outer_axis=0.; path_movement=0.; seam_movement=0.; seam_axis=0.
    for old,new in zip(seed['paths3D'],result['paths3D']):
        metadata &= len(old)==len(new)
        for p,q in zip(old,new):
            delta=np.linalg.norm(np.asarray(p['positions'])-np.asarray(q['positions']),axis=1)
            path_movement=max(path_movement,float(delta.max()))
            degree=Counter(p['edges']); endpoints=[i for i,n in degree.items() if n==1]
            if endpoints:
                seam_movement=max(seam_movement,float(delta[endpoints].max()))
                seam_axis=max(seam_axis,float(np.linalg.norm(np.asarray(p['normals'])[endpoints]-np.asarray(q['normals'])[endpoints],axis=1).max()))
            ids=sorted(set(v for piece in p['pieces'] for v in piece['vertices']))
            if ids:
                outer_movement=max(outer_movement,float(delta[ids].max()))
                outer_axis=max(outer_axis,float(np.linalg.norm(np.asarray(p['normals'])[ids]-np.asarray(q['normals'])[ids],axis=1).max()))
            for key in p:
                if key not in ('positions','normals','heights'):
                    metadata &= p[key]==q[key]
    caps=all(seed['sections'][k]==result['sections'][k] for k in (0,-1))
    report=dict(minimumJacobian=float(jac.min()),maximumStretch=float(max(singular.max(),1/singular.min())),
                materialJacobianMinimum=float(material_jac.min()),materialJacobianMaximum=float(material_jac.max()),
                materialOrientationConsistent=bool(np.all(material_jac>0) or np.all(material_jac<0)),
                negativeMaterialTetrahedra=int((material_jac<0).sum()),positiveMaterialTetrahedra=int((material_jac>0).sum()),
                invertedTetrahedra=int((jac<=0).sum()),boundaryVertices=len(boundary),maximumBoundaryDrift=drift,
                maximumBoundaryNodeTravel=travel,boundaryOrientationPreserved=bool(boundary_orientation),
                sameSectionTopology=same_topology,samePathMetadata=bool(metadata),fixedCaps=caps,
                sameBracing=seed['bracing2D']==result['bracing2D'],maximumPathMovement=path_movement,
                maximumOuterPathMovement=outer_movement,maximumOuterAxisVectorChange=outer_axis,
                maximumMaterialIsoResidual=maximum,coordinateMovement=np.abs(b-a).max(axis=0).tolist(),
                completeSections=len(result['sections']),printLayers=len(result['paths3D']),
                note='Piecewise affine volume map. Isosurface residual includes float storage. No C1 or swept-envelope certificate.')
    report['maximumDisplacementBindingResidual']=binding_residual
    report['maximumSeamEndpointMovement']=seam_movement
    report['maximumSeamAxisVectorChange']=seam_axis
    report['bindingWeightsValid']=bool(binding_valid)
    report['note']='Harmonic relaxed layers use the exported volume displacement bindings when present; the original scalar iso residual is reported separately and is not a displacement-map check. No C1 or swept-envelope certificate.'
    map_ok=maximum<.002 if binding_residual is None else binding_valid and binding_residual<.002
    report['deformationChecksPassed']=bool(jac.min()>0 and drift<.0002 and boundary_orientation and same_topology and metadata and caps and map_ok)
    report['fullParameterizationChecksPassed']=report['deformationChecksPassed'] and report['materialOrientationConsistent']
    Path(str(prefix)+'-mapping-audit.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))
    return report['fullParameterizationChecksPassed']


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('prefix',type=Path)
    raise SystemExit(0 if audit(parser.parse_args().prefix) else 1)
