"""Independent saved-output oracle, deliberately separate from the native solver.

Measures all final TCP targets and sampled straight 3D TCP chords against the
previous complete section. It does not substitute chart-remapped curves or a
field-gradient proxy for the robot trajectory. No native library is loaded.
"""
import argparse
import json
import math
import time
from pathlib import Path
import numpy as np


def triangulate(mesh):
    vertices=np.asarray(mesh['positions'],dtype=float)
    triangles=[]; offset=0
    for count in mesh['counts']:
        for j in range(1,count-1): triangles.append([mesh['connects'][offset],mesh['connects'][offset+j],mesh['connects'][offset+j+1]])
        offset+=count
    if offset!=len(mesh['connects']): raise ValueError('Invalid section connectivity')
    return vertices[np.asarray(triangles)]


def first_hits(triangles,positions,normals):
    a=triangles[:,0]; u=triangles[:,1]-a; v=triangles[:,2]-a
    determinant_tolerance=1e-12*np.linalg.norm(u,axis=1)*np.linalg.norm(v,axis=1)
    result=[]
    for begin in range(0,len(positions),64):
        axis=normals[begin:begin+64]
        if np.any(~np.isfinite(axis)) or np.any(np.linalg.norm(axis,axis=1)<=1e-12): raise ValueError('Invalid target axis')
        direction=(-axis/np.linalg.norm(axis,axis=1)[:,None])[:,None,:]
        delta=positions[begin:begin+64,None,:]-a[None,:,:]
        cross=np.cross(direction,v[None,:,:]); determinant=np.einsum('tj,btj->bt',u,cross)
        usable=np.abs(determinant)>determinant_tolerance[None,:]
        inverse=np.divide(1.,determinant,out=np.zeros_like(determinant),where=usable)
        beta=np.einsum('btj,btj->bt',delta,cross)*inverse
        q=np.cross(delta,u[None,:,:]); gamma=np.einsum('btj,btj->bt',direction,q)*inverse
        height=np.einsum('tj,btj->bt',v,q)*inverse
        valid=usable&(beta>=-1e-8)&(beta<=1+1e-8)&(gamma>=-1e-8)&(beta+gamma<=1+1e-8)&(height>1e-6)
        result.extend(np.min(np.where(valid,height,np.inf),axis=1))
    return np.asarray(result)


def statistics(values,weights,target,lower,upper,tolerance):
    finite=np.isfinite(values); h=values[finite]; w=weights[finite]
    if not len(h): return dict(samples=len(values),hits=0,misses=len(values))
    w=w/w.sum(); deviations=np.abs(h-target); order=np.argsort(deviations)
    best_mean=float(np.sum(w*h)); best_minimax=float((h.min()+h.max())/2)
    return dict(samples=len(values),hits=int(finite.sum()),misses=int((~finite).sum()),minimum=float(h.min()),maximum=float(h.max()),
        nominalTarget=target,weightedRms=float(np.sqrt(np.sum(w*(h-target)**2))),maximumDeviation=float(deviations.max()),
        unweightedRms=float(np.sqrt(np.mean((h-target)**2))),unweightedP95Deviation=float(np.quantile(deviations,.95)),
        weightedP95Deviation=float(deviations[order][min(np.searchsorted(np.cumsum(w[order]),.95),len(h)-1)]),
        bestFitMeanHeight=best_mean,bestFitRms=float(np.sqrt(np.sum(w*(h-best_mean)**2))),
        bestFitMinimaxHeight=best_minimax,bestFitMaximumDeviation=float(np.max(np.abs(h-best_minimax))),
        outsideExact=int(((h<lower)|(h>upper)).sum()),outsideTolerance=int(((h<lower-tolerance)|(h>upper+tolerance)).sum()))


def ordered_graph(graph):
    points=np.asarray(graph['positions'],float); edges=np.asarray(graph['edges'],int).reshape(-1,2); adjacency=[[] for _ in points]
    for edge,(a,b) in enumerate(edges): adjacency[a].append((b,edge)); adjacency[b].append((a,edge))
    if any(len(a)>2 for a in adjacency): raise ValueError('Branched prescribed brace')
    start=next((i for i,a in enumerate(adjacency) if len(a)==1),next((i for i,a in enumerate(adjacency) if a),None))
    if start is None: raise ValueError('Empty prescribed brace')
    order=[start]; used=set(); current=start
    while True:
        step=next(((i,e) for i,e in adjacency[current] if e not in used),None)
        if step is None: break
        current,edge=step;used.add(edge);order.append(current)
    if len(used)!=len(edges): raise ValueError('Disconnected prescribed brace source')
    return points[order]


def brace_coverage(data):
    if 'bracing2D' not in data: return dict(available=False)
    sources=data['bracing2D']; paths=data['paths2D']; cell=float(data.get('effective',{}).get('fieldCellSize',2))
    if len(sources)!=len(paths)+1: raise ValueError('Prescribed brace section window does not match paths')
    samples=missing=braces=0; maximum=ratio=0.; details=[]
    for layer,groups in enumerate(paths):
        segments=[]
        for group in groups:
            p=np.asarray(group['positions'],float); e=np.asarray(group['edges'],int).reshape(-1,2);segments.extend(p[e])
        segments=np.asarray(segments); a=segments[:,0];d=segments[:,1]-a;length_squared=np.einsum('ij,ij->i',d,d)
        for component,source in enumerate(sources[layer+1]):
            braces+=1; chain=ordered_graph(source); lengths=np.r_[0,np.cumsum(np.linalg.norm(np.diff(chain,axis=0),axis=1))]; total=lengths[-1]
            width=float(source['width']); trim=source.get('trim')
            if trim is None: raise ValueError('Missing authored brace trim coordinate: cannot silently assume gap position')
            center=trim*total;half_gap=.75*width+2*cell;allowed=1.25*width+2*cell;steps=max(16,math.ceil(total/max(cell,.25*width)))
            failures=0;side=[0,0];worst=0.
            for j in range(1,steps):
                arc=total*j/steps
                if 0<=trim<=1 and abs(arc-center)<=half_gap: continue
                k=min(np.searchsorted(lengths,arc,side='right'),len(chain)-1);alpha=(arc-lengths[k-1])/(lengths[k]-lengths[k-1]);q=(1-alpha)*chain[k-1]+alpha*chain[k]
                t=np.divide(np.einsum('ij,ij->i',q-a,d),length_squared,out=np.zeros(len(d)),where=length_squared>0);t=np.clip(t,0,1)
                distance=float(np.min(np.linalg.norm(q-a-t[:,None]*d,axis=1)));samples+=1;side[0 if arc<center else 1]+=1
                maximum=max(maximum,distance);ratio=max(ratio,distance/allowed);worst=max(worst,distance)
                if distance>allowed: failures+=1;missing+=1
            if failures: details.append(dict(layer=layer,brace=component,missingSamples=failures,maximumDistance=worst,allowedDistance=allowed,sideSamples=side))
    return dict(available=True,prescribedBraces=braces,samples=samples,missingSamples=missing,maximumDistance=maximum,maximumDistanceOverTolerance=ratio,missing=details,
        method='Mapped prescribed brace centerline, retained sides outside authored 1.5-width trim gap plus two grid cells, compared to final fabricated 2D path segments')


def compare_baseline(data,filename):
    if filename is None: return dict(available=False)
    old=json.load(open(filename,encoding='utf-8')); a=old['sections'];b=data['sections']
    result=dict(available=True,sameCompleteLayerCount=len(a)==len(b),sameSectionConnectivity=len(a)==len(b))
    caps=[(a[0],b[0]),(a[-1],b[-1])]
    result['sameFixedCapConnectivity']=all(x['counts']==y['counts'] and x['connects']==y['connects'] for x,y in caps)
    result['maximumFixedCapDrift']=max(float(np.max(np.abs(np.asarray(x['positions'])-np.asarray(y['positions'])))) for x,y in caps) if all(len(x['positions'])==len(y['positions']) for x,y in caps) else None
    if len(a)!=len(b): return result
    for x,y in zip(a,b): result['sameSectionConnectivity'] &= x['counts']==y['counts'] and x['connects']==y['connects']
    return result


def run(source,destination,target,lower,upper,tolerance,spacing,baseline):
    start=time.perf_counter(); data=json.load(open(source,encoding='utf-8'))
    sections=data['sections']; layers=data['paths3D']
    if len(sections)!=len(layers)+1: raise ValueError('Full S0..top section window does not match TCP S1..top paths')
    target_values=[]; target_weights=[]; chord_values=[]; chord_weights=[]; maxima=0.; details=[]; target_ids=[]
    components=targets=features=0; budgets=[]; junction_counts=[]; layer_tags=[]
    for layer,paths in enumerate(layers):
        triangles=triangulate(sections[layer]); points=[]; normals=[]; widths=[]; heights=[]; weights=[]; identities=[]; probes=[]; axes=[]; probe_weights=[]
        counts={}; tags=set(); junctions=0; components+=len(paths)
        for component,path in enumerate(paths):
            p=np.asarray(path['positions'],float); n=np.asarray(path['normals'],float); e=np.asarray(path['edges'],int).reshape(-1,2)
            if len(p)!=len(n) or len(p)!=len(path['heights']) or len(p)!=len(path['widths']): raise ValueError('Incomplete final target attributes')
            w=np.zeros(len(p))
            for edge,(a,b) in enumerate(e):
                length=np.linalg.norm(p[b]-p[a]); w[a]+=.5*length; w[b]+=.5*length
                pieces=max(1,math.ceil(length/spacing))
                for j in range(1,pieces):
                    alpha=j/pieces; probes.append((1-alpha)*p[a]+alpha*p[b]); axes.append((1-alpha)*n[a]+alpha*n[b]); probe_weights.append(length/pieces)
            points.extend(p); normals.extend(n); widths.extend(path['widths']); heights.extend(path['heights']); weights.extend(w); identities.extend((layer,component,i) for i in range(len(p)))
            junctions+=sum(bool(x) for x in path.get('features',[]))
            tags.update(x for x in path.get('edgeTags',[]) if 3<=x<=6)
            for piece in path.get('pieces',[]):
                if 3<=piece['tag']<=6: counts[piece['tag']]=counts.get(piece['tag'],0)+len(piece['vertices'])
        p=np.asarray(points,float); n=np.asarray(normals,float); h=first_hits(triangles,p,n)
        q=first_hits(triangles,np.asarray(probes,float),np.asarray(axes,float)) if len(probes) else np.empty(0)
        finite=np.isfinite(h); stored=np.asarray(heights,float)
        if finite.any(): maxima=max(maxima,float(np.max(np.abs(h[finite]-stored[finite]))))
        target_values.extend(h); target_weights.extend(weights); target_ids.extend(identities); chord_values.extend(q); chord_weights.extend(probe_weights)
        targets+=len(p); features+=junctions; budgets.append(counts); junction_counts.append(junctions); layer_tags.append(sorted(tags))
        details.append(dict(layer=layer,components=len(paths),targetStats=statistics(h,np.asarray(weights),target,lower,upper,tolerance),
            chordStats=statistics(q,np.asarray(probe_weights),target,lower,upper,tolerance),outerTags=sorted(tags),outerBudgets=counts,junctions=junctions))
    values=np.asarray(target_values); weights=np.asarray(target_weights); order=np.argsort(np.where(np.isfinite(values),-np.abs(values-target),-np.inf))
    worst=[dict(layer=target_ids[i][0],component=target_ids[i][1],target=target_ids[i][2],height=float(values[i]) if np.isfinite(values[i]) else None) for i in order[:10]]
    result=dict(method='Independent brute-force first-positive triangle rays; targets S1..top against S0..previous; straight 3D chords with normalized linear axis interpolation',
        targetStats=statistics(values,weights,target,lower,upper,tolerance),
        chordStats=statistics(np.asarray(chord_values),np.asarray(chord_weights),target,lower,upper,tolerance),
        maximumChordSpacing=spacing,maximumDifferenceFromStoredHeights=maxima,completeSections=len(sections),tcpLayers=len(layers),components=components,
        targets=targets,junctions=features,allRequiredOuterTags=all(t==[3,4,5,6] for t in layer_tags),
        fixedOuterBudgets=all(b==budgets[0] for b in budgets),fourJunctionsPerLayer=all(n==4 for n in junction_counts),worstTargets=worst,layers=details,
        braceCoverage=brace_coverage(data),baselineComparison=compare_baseline(data,baseline),
        authoredPrintSynSettings=data.get('inputSettings',{}).get('printSyn',{}),
        diagnosticSeconds=time.perf_counter()-start,continuousGuarantee=False)
    json.dump(result,open(destination,'w',encoding='utf-8'),indent=2,allow_nan=False)
    print(json.dumps({k:v for k,v in result.items() if k not in ('layers','worstTargets')},indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('source',type=Path);parser.add_argument('destination',type=Path)
    parser.add_argument('--target',type=float,default=8);parser.add_argument('--minimum',type=float,default=6);parser.add_argument('--maximum',type=float,default=12)
    parser.add_argument('--tolerance',type=float,default=.05);parser.add_argument('--spacing',type=float,default=1)
    parser.add_argument('--baseline',type=Path)
    args=parser.parse_args();run(args.source,args.destination,args.target,args.minimum,args.maximum,args.tolerance,args.spacing,args.baseline)
