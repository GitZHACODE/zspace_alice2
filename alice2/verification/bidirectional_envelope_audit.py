"""Sampled exterior-envelope audit of the authoritative native bead mesh.

Only NumPy is required. No geometry is reconstructed from an ideal ellipse:
the exported native 16-sided profiles, loft quads and caps are triangulated.
Normal rays start outside the nominal part and select the first bead hit, so
buried surfaces and internal bracing are not mistaken for the visible envelope.
These finite samples are diagnostics, never a Hausdorff/continuous certificate.
"""
import argparse
import heapq
import json
import math
import time
from pathlib import Path
import numpy as np


def triangles(mesh):
    points=np.asarray(mesh['positions'],float); ids=[]; polygons=[]; offset=0
    for polygon,count in enumerate(mesh['counts']):
        for j in range(1,count-1): ids.append([mesh['connects'][offset],mesh['connects'][offset+j],mesh['connects'][offset+j+1]]);polygons.append(polygon)
        offset+=count
    return points[np.asarray(ids)],np.asarray(polygons),np.asarray(ids)


class Surface:
    def __init__(self,faces,leaf=64):
        self.f=np.asarray(faces,float);self.a=self.f[:,0];self.u=self.f[:,1]-self.a;self.v=self.f[:,2]-self.a
        cross=np.cross(self.u,self.v);length=np.linalg.norm(cross,axis=1);self.area=.5*length
        self.n=np.divide(cross,length[:,None],out=np.zeros_like(cross),where=length[:,None]>0)
        self.uu=np.einsum('ij,ij->i',self.u,self.u);self.uv=np.einsum('ij,ij->i',self.u,self.v);self.vv=np.einsum('ij,ij->i',self.v,self.v)
        determinant=self.uu*self.vv-self.uv*self.uv;self.inverse=np.divide(1.,determinant,out=np.zeros_like(determinant),where=determinant>1e-30)
        self.low=self.f.min(axis=1);self.high=self.f.max(axis=1);self.centers=.5*(self.low+self.high);self.order=np.arange(len(self.f));self.nodes=[]
        self.leaf=leaf;self._build(0,len(self.f))

    def _build(self,begin,end):
        ids=self.order[begin:end];low=self.low[ids].min(axis=0);high=self.high[ids].max(axis=0);node=len(self.nodes)
        self.nodes.append([tuple(low),tuple(high),-1,-1,begin,end])
        if end-begin>self.leaf:
            axis=int(np.argmax(high-low));middle=(end-begin)//2
            self.order[begin:end]=ids[np.argpartition(self.centers[ids,axis],middle)]
            left=self._build(begin,begin+middle);right=self._build(begin+middle,end);self.nodes[node][2:4]=left,right
        return node

    def _bary(self,q,ids):
        d=q-self.a[ids];du=np.einsum('ij,ij->i',d,self.u[ids]);dv=np.einsum('ij,ij->i',d,self.v[ids])
        beta=(self.vv[ids]*du-self.uv[ids]*dv)*self.inverse[ids];gamma=(self.uu[ids]*dv-self.uv[ids]*du)*self.inverse[ids]
        return np.c_[1-beta-gamma,beta,gamma]

    @staticmethod
    def box_ray(node,p,d,maximum):
        lo,hi=node[0],node[1];near=0.;far=maximum
        for axis in range(3):
            if abs(d[axis])<1e-15:
                if p[axis]<lo[axis] or p[axis]>hi[axis]: return math.inf
            else:
                a=(lo[axis]-p[axis])/d[axis];b=(hi[axis]-p[axis])/d[axis]
                if a>b:a,b=b,a
                near=max(near,a);far=min(far,b)
                if near>far:return math.inf
        return near

    def ray(self,p,d,maximum):
        best=maximum;found=False;stack=[(0,self.box_ray(self.nodes[0],p,d,best))]
        while stack:
            index,near=stack.pop()
            if near>best:continue
            node=self.nodes[index]
            if node[2]>=0:
                left,right=node[2:4];a=self.box_ray(self.nodes[left],p,d,best);b=self.box_ray(self.nodes[right],p,d,best)
                if a<b:stack.extend([(right,b),(left,a)])
                else:stack.extend([(left,a),(right,b)])
                continue
            ids=self.order[node[4]:node[5]];denominator=self.n[ids]@d
            h=np.divide(np.einsum('ij,ij->i',self.a[ids]-p,self.n[ids]),denominator,out=np.full(len(ids),np.inf),where=np.abs(denominator)>1e-12)
            candidate=(h>1e-7)&(h<=best)
            if not candidate.any():continue
            ids=ids[candidate];h=h[candidate];bary=self._bary(p+h[:,None]*d,ids);valid=(bary>=-1e-8).all(axis=1)
            if valid.any():best=min(best,float(h[valid].min()));found=True
        return best if found else math.inf

    @staticmethod
    def box_distance(node,p):
        return sum(max(node[0][i]-p[i],p[i]-node[1][i],0.)**2 for i in range(3))

    def nearest(self,p):
        heap=[(self.box_distance(self.nodes[0],p),0)];best=math.inf;triangle=-1;closest=None
        while heap:
            distance,index=heapq.heappop(heap)
            if distance>best:continue
            node=self.nodes[index]
            if node[2]>=0:
                for child in node[2:4]:
                    distance=self.box_distance(self.nodes[child],p)
                    if distance<=best:heapq.heappush(heap,(distance,child))
                continue
            ids=self.order[node[4]:node[5]];height=np.einsum('ij,ij->i',p-self.a[ids],self.n[ids]);q=p-height[:,None]*self.n[ids]
            inside=(self._bary(q,ids)>=-1e-10).all(axis=1);squared=np.where(inside,height*height,np.inf);points=q.copy()
            for edge in range(3):
                a=self.f[ids,edge];d=self.f[ids,(edge+1)%3]-a;den=np.einsum('ij,ij->i',d,d)
                t=np.divide(np.einsum('ij,ij->i',p-a,d),den,out=np.zeros(len(ids)),where=den>0);t=np.clip(t,0,1);hit=a+t[:,None]*d
                current=np.einsum('ij,ij->i',p-hit,p-hit);better=current<squared;squared[better]=current[better];points[better]=hit[better]
            local=int(np.argmin(squared))
            if squared[local]<best:best=float(squared[local]);triangle=int(ids[local]);closest=points[local]
        return math.sqrt(best),triangle,closest


def summary(values,weights=None):
    values=np.asarray(values,float);weights=np.ones(len(values)) if weights is None else np.asarray(weights,float);finite=np.isfinite(values)
    result=dict(samples=len(values),hits=int(finite.sum()),misses=int((~finite).sum()))
    if not finite.any():return result
    x=values[finite];w=weights[finite];w=w/w.sum();order=np.argsort(x);cumulative=np.cumsum(w[order])
    quantile=lambda q:float(x[order[min(int(np.searchsorted(cumulative,q)),len(x)-1)]])
    result.update(minimumSignedOffset=float(x.min()),maximumSignedOffset=float(x.max()),meanSignedOffset=float(w@x),rmsOffset=float(np.sqrt(w@(x*x))),
        p05SignedOffset=quantile(.05),medianSignedOffset=quantile(.5),p95SignedOffset=quantile(.95),
        maximumOutwardOvershoot=max(0.,float(x.max())),maximumInwardUnderfill=max(0.,float(-x.min())),
        weightedFractionBeyondDiagnosticHalfMillimeter=float(w[np.abs(x)>.5].sum()))
    return result


def source_probes(source,tags,budget):
    eligible=np.flatnonzero((tags>=3)&(tags<=6));area=source.area[eligible];total=float(area.sum());cumulative=np.cumsum(area)
    selected=eligible[np.searchsorted(cumulative,(np.arange(budget)+.5)*total/budget)]
    rng=np.random.default_rng(20261030);r=rng.random((budget,2));a=np.sqrt(r[:,0]);bary=np.c_[1-a,a*(1-r[:,1]),a*r[:,1]]
    points=np.einsum('ij,ijk->ik',bary,source.f[selected]);return points,source.n[selected],tags[selected],np.full(budget,total/budget)


def crease_probes(mesh,polygon_tags,maximum=800):
    p=np.asarray(mesh['positions'],float);offset=0;edges={};normals=[]
    for polygon,count in enumerate(mesh['counts']):
        ids=mesh['connects'][offset:offset+count];offset+=count;n=np.zeros(3)
        for j in range(1,count-1):n+=np.cross(p[ids[j]]-p[ids[0]],p[ids[j+1]]-p[ids[0]])
        n/=np.linalg.norm(n);normals.append(n)
        for j in range(count):edges.setdefault(tuple(sorted((ids[j],ids[(j+1)%count]))),[]).append(polygon)
    probes=[];axes=[];weights=[]
    for (a,b),faces in edges.items():
        walls=[f for f in faces if 3<=polygon_tags[f]<=6]
        if len({polygon_tags[f] for f in walls})!=2:continue
        axis=np.sum(np.asarray(normals)[walls],axis=0);axis/=np.linalg.norm(axis);length=np.linalg.norm(p[b]-p[a]);steps=max(1,math.ceil(length/8))
        for j in range(steps):probes.append(p[a]+(j+.5)/steps*(p[b]-p[a]));axes.append(axis);weights.append(length/steps)
    if len(probes)>maximum:
        keep=np.linspace(0,len(probes)-1,maximum).astype(int);return np.asarray(probes)[keep],np.asarray(axes)[keep],np.asarray(weights)[keep]
    return np.asarray(probes),np.asarray(axes),np.asarray(weights)


def outside_origin(surface,p,n,minimum):
    """Stand-off beyond the bead mesh's entire bounding box, not just a wall."""
    low,high=surface.nodes[0][0:2];near=-math.inf;far=math.inf
    for axis in range(3):
        if abs(n[axis])<1e-15:
            if p[axis]<low[axis] or p[axis]>high[axis]:near,far=math.inf,-math.inf;break
        else:
            a=(low[axis]-p[axis])/n[axis];b=(high[axis]-p[axis])/n[axis]
            if a>b:a,b=b,a
            near=max(near,a);far=min(far,b)
    distance=max(minimum,far+1.) if near<=far and far>=0 and math.isfinite(far) else minimum
    origin=p+distance*n
    if not any(origin[i]<low[i] or origin[i]>high[i] for i in range(3)):raise ValueError('Ray origin remained inside bead bounding box')
    return origin,distance


def brute_ray(faces,p,d,maximum):
    # Independent Moller-Trumbore cross-product implementation, no tree/plane
    # intersection or cached barycentric data from Surface.ray are reused.
    a=faces[:,0];u=faces[:,1]-a;v=faces[:,2]-a;cross=np.cross(d,v);det=np.einsum('ij,ij->i',u,cross)
    usable=np.abs(det)>1e-12*np.linalg.norm(u,axis=1)*np.linalg.norm(v,axis=1);inverse=np.divide(1.,det,out=np.zeros_like(det),where=usable)
    delta=p-a;beta=np.einsum('ij,ij->i',delta,cross)*inverse;q=np.cross(delta,u);gamma=(q@d)*inverse;h=np.einsum('ij,ij->i',v,q)*inverse
    valid=usable&(beta>=-1e-8)&(gamma>=-1e-8)&(beta+gamma<=1+1e-8)&(h>1e-7)&(h<=maximum)
    return float(h[valid].min()) if valid.any() else math.inf


def paired_change(offsets,visible,points,baseline,output):
    if baseline is None:return dict(available=False)
    old=np.load(Path(baseline).with_suffix('.probes.npz'))
    if old['positions'].shape!=points.shape or not np.array_equal(old['positions'],points):raise ValueError('Paired envelope probes changed source identity')
    previous=old['offsets'];finite=np.isfinite(offsets);old_finite=np.isfinite(previous);both=finite&old_finite&visible&old['visible']
    delta=offsets[both]-previous[both];absolute=np.abs(offsets[both])-np.abs(previous[both])
    return dict(available=True,baseline=str(baseline),sameSourceProbes=True,pairedVisibleHits=int(both.sum()),changedHitStatus=int((finite!=old_finite).sum()),
        largestAbsoluteEnvelopeChange=float(np.max(np.abs(delta))) if len(delta) else None,p95AbsoluteEnvelopeChange=float(np.quantile(np.abs(delta),.95)) if len(delta) else None,
        meanSignedEnvelopeChange=float(np.mean(delta)) if len(delta) else None,maximumIncreaseInAbsoluteSourceError=max(0.,float(np.max(absolute))) if len(delta) else None,
        meanChangeInAbsoluteSourceError=float(np.mean(absolute)) if len(delta) else None)


def run(mesh_file,path_file,output,budget,baseline=None):
    started=time.perf_counter();native=json.load(open(mesh_file,encoding='utf-8'));paths=json.load(open(path_file,encoding='utf-8'))
    source_mesh=native.get('inputSourceMesh',native.get('sourceMesh'));polygon_tags=np.asarray(native.get('inputSourceFaceTags',native.get('sourceFaceTags')),int)
    if len(polygon_tags)!=len(source_mesh['counts']):raise ValueError('Source FaceTags must match original polygons')
    if native.get('units')!='mm':raise ValueError('Native export must explicitly use millimeters')
    faces,_,_=triangles(native);source_faces,polygons,_=triangles(source_mesh);source_tags=polygon_tags[polygons]
    print('[envelope] building native bead/source spatial trees',flush=True);beads=Surface(faces);source=Surface(source_faces)
    volume=np.einsum('ij,ij->i',source_faces[:,0],np.cross(source_faces[:,1],source_faces[:,2])).sum()/6
    if volume<0:source.n*=-1
    wall_trees={tag:Surface(source_faces[source_tags==tag],32) for tag in [3,4,5,6] if np.any(source_tags==tag)}
    if volume<0:
        for tree in wall_trees.values():tree.n*=-1
    max_width=max(w for layer in paths['paths3D'] for path in layer for w in path['widths']);max_height=max(h for layer in paths['paths3D'] for path in layer for h in path['heights'])
    stand_off=max(100.,2*max_width+2*max_height);inward=max(60.,2*max_width+2*max_height)
    probes,axes,tags,weights=source_probes(source,source_tags,budget);offsets=[];visibility=[];origins=[];distances=[]
    print('[envelope] visible union rays:',len(probes),flush=True)
    for i,(p,n) in enumerate(zip(probes,axes)):
        origin,distance=outside_origin(beads,p,n,stand_off);hit=beads.ray(origin,-n,distance+inward);offsets.append(distance-hit if math.isfinite(hit) else math.nan)
        source_hit=source.ray(origin,-n,distance+.01);visibility.append(math.isfinite(source_hit) and abs(source_hit-distance)<=.01);origins.append(origin);distances.append(distance)
    offsets=np.asarray(offsets);cp,cn,cw=crease_probes(source_mesh,polygon_tags);corners=[]
    visibility=np.asarray(visibility,bool)
    if volume<0:cn*=-1
    for p,n in zip(cp,cn):
        origin,distance=outside_origin(beads,p,n,stand_off);hit=beads.ray(origin,-n,distance+inward);corners.append(distance-hit if math.isfinite(hit) else math.nan)
    print('[envelope] independent brute-force ray checks',flush=True)
    verification_error=0.;status_mismatch=0
    for i in np.linspace(0,len(probes)-1,min(24,len(probes))).astype(int):
        h=brute_ray(faces,origins[i],-axes[i],distances[i]+inward);actual=distances[i]-offsets[i] if math.isfinite(offsets[i]) else math.inf
        if math.isfinite(h)!=math.isfinite(actual):status_mismatch+=1
        elif math.isfinite(h):verification_error=max(verification_error,abs(h-actual))
    plane=Surface(np.asarray([[[0.,0.,0.],[1.,0.,0.],[0.,1.,0.]]]))
    if abs(plane.ray(np.array([.2,.2,1.]),np.array([0.,0.,-1.]),2)-1)>1e-12 or math.isfinite(plane.ray(np.array([2.,2.,1.]),np.array([0.,0.,-1.]),2)):
        raise ValueError('Ray oracle failed known plane hit/miss control')
    if status_mismatch or verification_error>1e-6:raise ValueError('AABB ray disagreed with independent brute-force oracle')
    print('[envelope] exact native ring crest supports',flush=True)
    vertices=np.asarray(native['positions'],float);sites=native.get('ringSites',[]);sides=int(native.get('profileSides',16))
    if len(sites)*sides!=len(vertices):raise ValueError('Native ring provenance does not match vertex count')
    ring_offsets=[];ring_weights=[];corner_offsets=[];top_error=0.;per_tag={tag:[] for tag in [3,4,5,6]}
    prepared={}
    for l,layer in enumerate(paths['paths3D']):
        for component,path in enumerate(layer):
            p=np.asarray(path['positions'],float);e=np.asarray(path['edges'],int).reshape(-1,2);local=np.zeros(len(p));incident=[set() for _ in p]
            for edge,(a,b) in enumerate(e):
                length=np.linalg.norm(p[b]-p[a]);local[a]+=.5*length;local[b]+=.5*length;edge_tags=path.get('edgeTags',[]);tag=edge_tags[edge] if edge<len(edge_tags) else 0
                if 3<=tag<=6:incident[a].add(tag);incident[b].add(tag)
            prepared[(l,component)]=(p,local,incident)
    for ring,(layer,component,index) in enumerate(sites):
        p,local,incident=prepared[(layer,component)];profile=vertices[ring*sides:(ring+1)*sides]
        top=(profile[0]+profile[3])*.5 if sides==4 else profile[0]
        top_error=max(top_error,float(np.linalg.norm(top-p[index])))
        for tag in incident[index]:
            tree=wall_trees[tag];_,triangle,_=tree.nearest(p[index]);normal=tree.n[triangle];offset=float(np.max((profile-tree.a[triangle])@normal))
            ring_offsets.append(offset);ring_weights.append(max(float(local[index]),1e-8));per_tag[tag].append(offset)
            if len(incident[index])>1:corner_offsets.append(offset)
    finite=np.isfinite(offsets);worst=np.argsort(np.where(finite,offsets,np.inf));extremes=[]
    for i in list(worst[:5])+list(worst[-5:]):extremes.append(dict(position=probes[i].tolist(),faceTag=int(tags[i]),signedOffset=float(offsets[i]) if finite[i] else None))
    local=np.isfinite(offsets)&visibility&(np.abs(offsets)<=max(max_width,2*max_height))
    np.savez_compressed(Path(output).with_suffix('.probes.npz'),positions=probes,normals=axes,tags=tags,weights=weights,offsets=offsets,visible=visibility,
        cornerPositions=cp,cornerOffsets=np.asarray(corners),ringOffsets=np.asarray(ring_offsets),ringWeights=np.asarray(ring_weights),cornerRingOffsets=np.asarray(corner_offsets))
    result=dict(method='Area-weighted source outer-wall samples cast inward from outward stand-off to FIRST native bead-triangle hit; visible union envelope, no Boolean reconstruction',
        mesh=str(mesh_file),paths=str(path_file),units=native.get('units','mm'),profileSides=sides,
        sourceWallSamples=len(probes),sourceWallArea=float(weights.sum()),standOff=stand_off,inwardRayLimit=inward,
        visibleWallEnvelope=summary(offsets[visibility],weights[visibility]),allWallRaysIncludingOccluded=summary(offsets,weights),sourceOccludedOrUnresolvedProbes=int((~visibility).sum()),
        perFaceTag={str(tag):summary(offsets[(tags==tag)&visibility],weights[(tags==tag)&visibility]) for tag in [3,4,5,6]},
        localEnvelopeWithinOneWidth=summary(offsets[local],weights[local]),distantHitOrMissingSamples=int((~local).sum()),
        cornerBisectorEnvelope=summary(corners,cw),nativeRingWallPlaneCrests=summary(ring_offsets,ring_weights),
        cornerRingWallPlaneCrests=summary(corner_offsets),ringCrestsPerFaceTag={str(t):summary(v) for t,v in per_tag.items()},
        maximumNativeProfileTopTCPError=top_error,extremeWallSamples=extremes,
        rayOracleVerification=dict(bruteForceRays=min(24,len(probes)),maximumHitDistanceDifference=verification_error,hitStatusMismatches=status_mismatch,knownPlaneHitMiss=True,
            everyOriginOutsideWholeBeadBoundingBox=True,maximumActualStandOff=max(distances)),
        pairedVsBaseline=paired_change(offsets,visibility,probes,baseline,output),
        sourceWinding=dict(signedVolume=float(volume),outwardNormalsFlipped=bool(volume<0),originalPolygonFaceTagsValidated=True),
        generatedProbeArchive=str(Path(output).with_suffix('.probes.npz')),
        interpretation=['Positive offset is outward overshoot; negative is inward underfill.',
          'Wall-ray results include bead scallops and intended seam/slot openings; no openings are silently masked.',
          'Ring crest support is against the nearest matching-tag source triangle plane, not a complete-solid distance.',
          'Input caps are excluded: hollow/infill and the unprinted substrate are not wall-envelope failures.',
          'The 0.5 mm fraction is a descriptive diagnostic, not a user-specified acceptance tolerance.',
          'Native loft quads use fan triangulation; finite wall/corner probes are not a continuous or Hausdorff certificate.'],
        diagnosticSeconds=time.perf_counter()-started)
    json.dump(result,open(output,'w',encoding='utf-8'),indent=2,allow_nan=False)
    print(json.dumps({k:v for k,v in result.items() if k not in ['extremeWallSamples','perFaceTag','ringCrestsPerFaceTag','interpretation']},indent=2),flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--mesh',required=True,type=Path);parser.add_argument('--paths',required=True,type=Path);parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--samples',type=int,default=5000);parser.add_argument('--baseline-envelope',type=Path)
    args=parser.parse_args();run(args.mesh,args.paths,args.output,args.samples,args.baseline_envelope)
