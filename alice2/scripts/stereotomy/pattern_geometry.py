"""Stable feature correspondence and closed-loop sampling for stereotomy patterns.
All returned geometry is local Y-up millimetres. Returned samples are UNIQUE;
append sample zero only after applying displacement to serialize a closed loop.
"""
import numpy as np


def _closed_points(layer):
    if isinstance(layer, list) and layer and isinstance(layer[0], dict):
        if len(layer) != 1:
            raise ValueError('Expected exactly one outer track per layer')
        layer = layer[0]
    p = np.asarray(layer['points'] if isinstance(layer, dict) else layer, dtype=float)
    if len(p) > 1 and np.linalg.norm(p[-1]-p[0]) < 1e-6:
        p = p[:-1]
    if p.ndim != 2 or p.shape[1] != 3 or len(p) < 3 or not np.isfinite(p).all():
        raise ValueError('Invalid closed path points')
    keep = np.r_[True, np.linalg.norm(np.diff(p,axis=0),axis=1)>1e-7]
    p = p[keep]
    if np.any(np.linalg.norm(np.roll(p,-1,axis=0)-p,axis=1)<1e-7):
        raise ValueError('Degenerate closing edge')
    return p


def _metric(p):
    lens=np.linalg.norm(np.roll(p,-1,axis=0)-p,axis=1)
    return lens,np.r_[0.,np.cumsum(lens)]


def _project(p, targets):
    lens,cum=_metric(p);d=np.roll(p,-1,axis=0)-p
    delta=np.asarray(targets)[:,None,:]-p[None,:,:]
    t=np.clip(np.sum(delta*d[None,:,:],axis=2)/(lens*lens)[None,:],0.,1.)
    q=p[None,:,:]+t[:,:,None]*d[None,:,:]
    d2=np.sum((q-np.asarray(targets)[:,None,:])**2,axis=2)
    idx=d2.argmin(axis=1);rows=np.arange(len(idx))
    return (cum[idx]+t[rows,idx]*lens[idx])%cum[-1],d2[rows,idx]


def _at(p, arcs):
    lens,cum=_metric(p);a=np.asarray(arcs)%cum[-1]
    i=np.minimum(np.searchsorted(cum,a,side='right')-1,len(p)-1)
    t=(a-cum[i])/lens[i]
    return p[i]+t[:,None]*(p[(i+1)%len(p)]-p[i])


def _centroid(p):
    lens,_=_metric(p)
    return np.sum((p+np.roll(p,-1,axis=0))*.5*lens[:,None],axis=0)/sum(lens)


def _feature_columns(sections, threshold):
    incoming=sections-np.roll(sections,1,axis=1)
    outgoing=np.roll(sections,-1,axis=1)-sections
    incoming/=np.linalg.norm(incoming,axis=2)[:,:,None]
    outgoing/=np.linalg.norm(outgoing,axis=2)[:,:,None]
    turns=np.degrees(np.arccos(np.clip(np.sum(incoming*outgoing,axis=2),-1,1)))
    score=np.max(turns,axis=0);candidate=score>180.-threshold
    if not np.any(candidate):
        return [0],score # Smooth loops retain one stable seam anchor.
    n=len(score);groups=[];visited=set()
    for i in np.flatnonzero(candidate):
        if int(i) in visited:continue
        stack=[int(i)];g=[];visited.add(int(i))
        while stack:
            j=stack.pop();g.append(j)
            for k in ((j-1)%n,(j+1)%n):
                if candidate[k] and k not in visited:visited.add(k);stack.append(k)
        groups.append(g)
    features=sorted(max(g,key=lambda j:(score[j],-j)) for g in groups)
    return features,score


def prepare_block(layers, column_data, spacing_mm=20.0, feature_angle_deg=120.0, mesh=None):
    """Match sharp source-column features, resample corresponding arcs consistently.

    layers: outer_loop_paths JSON layers, whose points are local Y-up mm.
    column_data: native section JSON, whose meshPoints are local Z-up mm.
    mesh: reserved; not required. Outward vectors use matched-layer wall tangents.
    Raises ValueError on nonmonotone projected feature anchors or degenerate frames.
    """
    if spacing_mm<=0 or not 0<feature_angle_deg<180:
        raise ValueError('Invalid spacing/feature-angle setting')
    paths=[_closed_points(layer) for layer in layers]
    raw=np.asarray([s['meshPoints'] for s in column_data['sections']],dtype=float)
    if raw.ndim!=3 or len(raw)<2:
        raise ValueError('Need consistent native section column arrays')
    sections=raw[:,:,[0,2,1]].copy();sections[:,:,2]*=-1 # Z-up -> Y-up
    centers=np.asarray([_centroid(p) for p in sections]);matched=[];fit=[]
    for p in paths:
        nearest=np.argsort(np.linalg.norm(centers-_centroid(p),axis=1))[:min(5,len(sections))]
        sample=p[::max(1,len(p)//64)]
        scores=[float(np.mean(_project(sections[k],sample)[1])) for k in nearest]
        q=int(np.argmin(scores));matched.append(int(nearest[q]));fit.append(scores[q]**.5)
    if any(b<a for a,b in zip(matched,matched[1:])):
        raise ValueError('Outer layers do not map monotonically to native sections')
    features,scores=_feature_columns(sections[np.unique(matched)],feature_angle_deg)
    anchors=[];lengths=[];reversed_layers=[]
    for li,(p,k) in enumerate(zip(paths,matched)):
        a,_=_project(p,sections[k,features]);L=_metric(p)[1][-1]
        if len(features)>1:
            forward=float(np.sum((np.roll(a,-1)-a)%L));reverse=float(np.sum((a-np.roll(a,-1))%L))
            if min(forward,reverse)>L+max(1e-4,L*1e-7):
                raise ValueError('Projected feature anchors are not in cyclic monotone order')
            if reverse<forward:
                paths[li]=np.vstack([p[:1],p[:0:-1]]);a=(L-a)%L;reversed_layers.append(li)
        anchors.append(a);lengths.append(L)
    # An inset can collapse two source corners into one. Merge that pair once
    # for the entire block, never independently by layer; report every merge.
    merged=[]
    while len(features)>1:
        bad=None
        for a,L in zip(anchors,lengths):
            gaps=(np.roll(a,-1)-a)%L
            ids=np.flatnonzero(gaps<1e-3)
            if len(ids):bad=int(ids[0]);break
        if bad is None:break
        pair=[bad,(bad+1)%len(features)]
        remove=min(pair,key=lambda j:(scores[features[j]],-features[j]))
        retain=pair[1] if remove==pair[0] else pair[0]
        merged.append(dict(removed=features[remove],retained=features[retain],reason='source corners coincide on inset contour in at least one layer'))
        features.pop(remove);anchors=[np.delete(a,remove) for a in anchors]
    spans=[]
    for a,L in zip(anchors,lengths):
        d=(np.roll(a,-1)-a)%L if len(a)>1 else np.array([L])
        if np.any(d<1e-4):
            raise ValueError('Distinct source features collapse to the same outer-loop anchor')
        if abs(float(sum(d))-L)>max(1e-4,L*1e-7):raise ValueError('Feature arcs fail to partition loop')
        spans.append(d)
    spans=np.asarray(spans);counts=np.maximum(1,np.ceil(np.max(spans,axis=0)/spacing_mm).astype(int))
    if int(sum(counts))%2:counts[int(np.argmax(np.max(spans,axis=0)))]+=1
    feature_indices=np.r_[0,np.cumsum(counts)[:-1]].astype(int);sampled=[]
    for p,a,d in zip(paths,anchors,spans):
        arc=np.concatenate([a[j]+np.arange(counts[j])*d[j]/counts[j] for j in range(len(counts))])
        sampled.append(_at(p,arc))
    sampled=np.asarray(sampled);out=[];max_segment=0.;max_arc=float(np.max(spans/counts))
    for l,p in enumerate(sampled):
        incoming=p-np.roll(p,1,axis=0);outgoing=np.roll(p,-1,axis=0)-p
        incoming/=np.linalg.norm(incoming,axis=1)[:,None];outgoing/=np.linalg.norm(outgoing,axis=1)[:,None]
        tangent=incoming+outgoing;tmag=np.linalg.norm(tangent,axis=1)
        if np.any(tmag<1e-8):raise ValueError('180-degree cusp has no outward bisector')
        tangent/=tmag[:,None]
        if len(sampled)>1:
            v=sampled[min(l+1,len(sampled)-1)]-sampled[max(l-1,0)]
        else:
            k=matched[l];v=np.tile((_centroid(sections[min(k+1,len(sections)-1)])-_centroid(sections[max(k-1,0)])),(len(p),1))
        newell=np.sum(np.cross(p-p.mean(axis=0),np.roll(p,-1,axis=0)-p.mean(axis=0)),axis=0)
        if np.linalg.norm(newell)<1e-8:raise ValueError('Layer has no stable oriented area normal')
        direction=1. if np.dot(newell,np.mean(v,axis=0))>=0 else -1.
        normal=np.cross(tangent,v)*direction;mag=np.linalg.norm(normal,axis=1)
        if np.any(mag<1e-8):raise ValueError('Degenerate contour/layer progression frame')
        normal/=mag[:,None]
        if np.any(np.sum(normal*np.cross(tangent,newell),axis=1)<-1e-6):
            raise ValueError('Local wall progression reverses relative to oriented layer')
        max_segment=max(max_segment,float(np.max(np.linalg.norm(np.roll(p,-1,axis=0)-p,axis=1))))
        out.append(dict(basePoints=p.tolist(),outwardVectors=normal.tolist(),featureIndices=feature_indices.tolist(),sourceSectionIndex=matched[l]))
    return dict(layers=out,spanCounts=counts.tolist(),fixedFeatureCount=len(features),uniqueSampleCount=int(sum(counts)),sourceFeatureColumns=features,featureIndices=feature_indices.tolist(),maxBaseSegmentLengthMM=max_segment,maxBaseArcStepMM=max_arc,sourceSectionIndices=matched,sourceFitRMSEMM=fit,featureAngleDegrees=feature_angle_deg,mergedFeatureColumns=merged,reversedLayerIndices=reversed_layers)

build_pattern_geometry=prepare_block
