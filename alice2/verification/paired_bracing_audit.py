"""Independent chart inversion and cap correspondence check for paired bracing."""
import json, argparse
from pathlib import Path
import numpy as np
from bidirectional_envelope_audit import Surface, triangles

def transfer(mesh, points, target):
    faces, _, ids = triangles(mesh)
    query = Surface(faces)
    result=[]; residual=0.
    for p in points:
        distance, triangle, q=query.nearest(np.asarray(p))
        weights=query._bary(q,np.array([triangle]))[0]
        result.append(weights @ np.asarray(target)[ids[triangle]])
        residual=max(residual,distance)
    return np.asarray(result),residual

def graph_distance(points,graphs):
    segments=[]
    for g in graphs:
        p=np.asarray(g['positions'])
        segments.extend((p[a],p[b]) for a,b in zip(g['edges'][::2],g['edges'][1::2]))
    a=np.array([s[0] for s in segments]);v=np.array([s[1]-s[0] for s in segments]);den=(v*v).sum(axis=1)
    return max(float(np.linalg.norm(a+np.clip(((q-a)*v).sum(axis=1)/den,0,1)[:,None]*v-q,axis=1).min()) for q in points)

def audit(source,output):
    d=json.loads(Path(source).read_text());p=d['pairedBracing']
    bottom=np.array(p['bottomUV']['positions']);top=np.array(p['topUV']['positions'])
    rows=[]
    for i,g in enumerate(p['graphs2D']):
        uv,residual=transfer(d['charts'][i],g['positions'],p['layerUV'][i])
        weight=p['weights'][i]
        expected=(1-weight)*bottom+weight*top
        flatUV=np.asarray(p['layerUV'][i]).copy();flatUV[:,2]=0
        uvmesh=dict(d['charts'][i],positions=flatUV)
        uvfaces,_,_=triangles(uvmesh); uvquery=Surface(uvfaces)
        closest=[];outside=0
        for target in expected:
            distance,_,q=uvquery.nearest(target)
            closest.append(q);outside+=distance>1e-5
        placement=float(np.linalg.norm(uv[:,:2]-np.asarray(closest)[:,:2],axis=1).max())
        rows.append(dict(layer=i,weight=weight,chartResidualMm=residual,
                         maximumUVResidual=float(np.linalg.norm(uv[:,:2]-expected[:,:2],axis=1).max()),
                         sameConnectivity=g['edges']==p['bottomUV']['edges'],outsideDomainTargets=outside,maximumClosestUVResidual=placement))
    caps=[]
    for i,key in [(0,'inputBottom'),(-1,'inputTop')]:
        world,residual=transfer(d['charts'][i],p['graphs2D'][i]['positions'],d['sections'][i]['positions'])
        caps.append(graph_distance(world,p[key]))
    result=dict(source=str(source),bottomCurves=len(p['inputBottom']),topCurves=len(p['inputTop']),layers=len(rows),
                capCurveResidualMm=caps,maximumUVResidual=max(r['maximumUVResidual'] for r in rows),
                allConnectivityPreserved=all(r['sameConnectivity'] for r in rows),
                outsideDomainTargets=sum(r['outsideDomainTargets'] for r in rows),
                maximumClosestUVResidual=max(r['maximumClosestUVResidual'] for r in rows),rows=rows,
                note='Independent nearest-triangle chart inversion; ambiguous UV folds require separate mapping qualification.')
    result['exactBlendSatisfied']=result['maximumUVResidual']<1e-5
    result['passed']=result['maximumClosestUVResidual']<1e-4 and max(caps)<.02 and result['allConnectivityPreserved'] and rows[0]['weight']==0 and rows[-1]['weight']==1
    Path(output).write_text(json.dumps(result,indent=2));print(json.dumps({k:v for k,v in result.items() if k!='rows'},indent=2))
    return result['passed']

if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('source');ap.add_argument('output');a=ap.parse_args()
    raise SystemExit(0 if audit(a.source,a.output) else 1)
