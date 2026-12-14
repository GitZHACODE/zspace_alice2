"""Compute every native outer-loop path, then apply the color-driven stagger pattern."""
import argparse, ast, hashlib, json, math, os, re, subprocess, sys, time
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent
DEFAULT_ORIGIN=np.array([638.9014,2.464206,-14.229294])

def read_array(text,name):
    m=re.search(re.escape(name)+r'\s*=\s*(\[.*?\])',text,re.S)
    if not m: raise ValueError('Missing USD array: '+name)
    return ast.literal_eval(m.group(1))

def placement(text):
    m=re.search(r'double3 sourceTranslation\s*=\s*(\([^)]*\))',text)
    if not m: raise ValueError('Input must retain sourceTranslation placement metadata')
    return np.array(ast.literal_eval(m.group(1)),dtype=float)

def mesh_data(path):
    text=path.read_text();pts=np.array(read_array(text,'point3f[] points'),dtype=float)
    if 'xformOp:' in text: raise ValueError('Transformed USD input requires flattening before pattern computation')
    return text,pts,read_array(text,'faceVertexCounts'),read_array(text,'faceVertexIndices')

def display_points(points):
    a=np.asarray(points);return a[:,[0,2,1]].dot(np.diag([1,-1,1])).tolist()

def nearest_vertices(targets,vertices):
    # Exact Euclidean nearest vertices, chunked to bound memory. No interpolated colors.
    ids=[];distances=[];v2=np.einsum('ij,ij->i',vertices,vertices)
    for start in range(0,len(targets),128):
        q=targets[start:start+128]
        d=np.maximum(np.einsum('ij,ij->i',q,q)[:,None]+v2[None,:]-2*q.dot(vertices.T),0)
        j=np.argmin(d,axis=1);ids.extend(j.tolist());distances.extend(np.sqrt(d[np.arange(len(q)),j]).tolist())
    return np.asarray(ids,dtype=int),np.asarray(distances)

def fmt_points(p):return '['+', '.join('('+', '.join(format(float(x),'.10g') for x in v)+')' for v in p)+']'
def fmt_values(v):return '['+', '.join(str(int(x)) if isinstance(x,(int,np.integer)) else format(float(x),'.10g') for x in v)+']'
def usd_header(origin):
    x,y,z=map(float,origin)
    return '#usda 1.0\n(\n metersPerUnit = 1\n upAxis = "Y"\n defaultPrim = "StaggeredPattern"\n customLayerData = {\n double3 sourceTranslation = '+str((x,y,z))+'\n matrix4d localToSource = ((1,0,0,0),(0,1,0,0),(0,0,1,0),'+str((x,y,z,1))+')\n matrix4d sourceToLocal = ((1,0,0,0),(0,1,0,0),(0,0,1,0),'+str((-x,-y,-z,1))+')\n string coordinateFrame = "near-origin, original placement retained as metadata"\n }\n)\ndef Xform "StaggeredPattern" {\n'

def native_run(exe,args,output_log,environment):
    si=None
    if os.name=='nt':
        si=subprocess.STARTUPINFO();si.dwFlags|=subprocess.STARTF_USESHOWWINDOW;si.wShowWindow=0
    p=subprocess.run([str(exe)]+[str(a) for a in args],cwd=exe.parent,env=environment,capture_output=True,text=True,timeout=180,startupinfo=si)
    output_log.write_text(p.stdout+'\n'+p.stderr)
    if p.returncode: raise RuntimeError('Native slicer failed; see '+str(output_log))

def compute(request,display_file):
    global ROOT
    if request.get("assetRoot"):
        ROOT=Path(request["assetRoot"])
    elif not (ROOT/"native/outer_loop/path_export.exe").exists() and request.get("inputDirectory"):
        for candidate in Path(request["inputDirectory"]).resolve().parents:
            if (candidate/"native/outer_loop/path_export.exe").exists():
                ROOT=candidate;break
    from pattern_geometry import build_pattern_geometry
    started=time.time();input_dir=Path(request.get('inputDirectory',ROOT/'near_origin/blocks'));pattern_path=Path(request.get('patternMesh',ROOT/'patterns_original.usda'))
    out=Path(request.get('outputDirectory',display_file.parent));out.mkdir(parents=True,exist_ok=True)
    spacing=float(request.get('resampleMm',20));amplitude=float(request.get('amplitudeMm',10));angle=float(request.get('featureAngleDeg',120))
    if not (spacing>0 and math.isfinite(spacing) and 0<=amplitude<=100 and 0<angle<180): raise ValueError('Invalid pattern spacing, amplitude or feature-angle setting')
    progress_path=Path(request['progressFile']) if request.get('progressFile') else None
    def progress(message):
        print(message,flush=True)
        if progress_path:
            progress_path.parent.mkdir(parents=True,exist_ok=True);progress_path.write_text(json.dumps({"message":message}))
    ptext,pattern_points,pattern_counts,pattern_indices=mesh_data(pattern_path)
    if len(re.findall(r'def Mesh\b',ptext))!=1: raise ValueError('Pattern USD must contain exactly one untransformed colored mesh')
    colors=np.array(read_array(ptext,'primvars:vertexColors'),dtype=float)
    if colors.shape!=pattern_points.shape or not np.isfinite(colors).all() or not np.isfinite(pattern_points).all(): raise ValueError('Pattern requires finite per-vertex RGB colors')
    if colors.min()<-1e-6 or colors.max()>1.000001: raise ValueError('USD vertex colors must be normalized to [0,1]')
    color_attr=ptext[ptext.index('primvars:vertexColors'):];color_attr=color_attr[:color_attr.index(')\n')+2] if ')\n' in color_attr else color_attr
    blue=np.clip(colors[:,2],0,1)
    meter=re.search(r'metersPerUnit\s*=\s*([\d.eE+-]+)',ptext);meters=float(meter.group(1)) if meter else .01
    if 'upAxis = "Z"' in ptext:pattern_points=pattern_points[:,[0,2,1]]*np.array([1,1,-1])
    pattern_world_mm=pattern_points*(meters*1000)
    if re.search(r"double3 sourceTranslation\s*=",ptext):
        pattern_world_mm+=placement(ptext)*1000
    inputs=sorted(input_dir.glob('block_*.usda'))
    if not inputs:raise ValueError('No block_*.usda inputs found in '+str(input_dir))
    native=ROOT/'native/outer_loop';environment=os.environ.copy();environment['PATH']=str(native)+';'+environment.get('PATH','');environment['OMP_NUM_THREADS']='4'
    report=[];display_blocks=[];pattern_blocks=[];assembly=[];assembly_origin=None
    for bi,path in enumerate(inputs):
        progress(f'Computing block {bi+1}/{len(inputs)}: {path.stem}')
        text,mesh,counts,indices=mesh_data(path);origin=placement(text)
        if assembly_origin is None:assembly_origin=origin
        if not np.allclose(assembly_origin,origin,rtol=0,atol=1e-10):raise ValueError('All blocks must share a placement transform')
        provisional=path.stem in ('block_04','block_09','block_10')
        display_block=dict(name=path.stem,mesh=dict(points=display_points(mesh*1000),counts=counts,indices=indices),paths=[],provisional=provisional)
        display_blocks.append(display_block)
        try:
            work=out/path.stem;work.mkdir(exist_ok=True)
            native_run(native/'path_export.exe',[path,work/'native_paths.json',work/'native_paths.usda'],work/'native_paths.log',environment)
            native_paths=json.loads((work/'native_paths.json').read_text())
            if not native_paths.get('processed') or not native_paths.get('onePathPerLayer') or not native_paths.get('allOuterTracks') or native_paths.get('maxSeamGapMM',1)>1e-5:raise ValueError('Native paths did not pass outer-only/no-seam checks')
            tags=read_array(text,'block:FaceTag');anchor=indices[sum(counts[:tags.index(1)])]
            section_input=dict(points=display_points(mesh*1000),counts=counts,indices=indices,tags=tags,widthIds=read_array(text,'block:widthid'),anchor=anchor)
            (work/'section_input.json').write_text(json.dumps(section_input))
            native_run(ROOT/'native/section_export.exe',[work/'section_input.json',work/'native_sections.json'],work/'native_sections.log',environment)
            geometry=build_pattern_geometry(native_paths['layers'],json.loads((work/'native_sections.json').read_text()),feature_angle_deg=angle,spacing_mm=spacing)
            source_layers=geometry['layers'];n=int(geometry['uniqueSampleCount']);feature_ids=list(map(int,source_layers[0]['featureIndices']))
            if n%2:raise ValueError('Alternation requires an even unique target count')
            base=np.array([layer['basePoints'] for layer in source_layers]);normals=np.array([layer['outwardVectors'] for layer in source_layers]);norm=np.linalg.norm(normals,axis=2)
            if not np.isfinite(base).all() or not np.isfinite(normals).all() or np.max(abs(norm-1))>1e-5:raise ValueError('Invalid target geometry or outward vectors')
            for layer in source_layers:
                if len(layer['basePoints'])!=n or list(map(int,layer['featureIndices']))!=feature_ids:raise ValueError('Feature/sample correspondence changed between layers')
            progress(f'Sampling blue values for {path.stem}: {len(source_layers)} layers, {n} targets/layer')
            local_pattern=pattern_world_mm-origin*1000
            near,nearest_dist=nearest_vertices(base.reshape(-1,3),local_pattern);factors=blue[near].reshape(base.shape[:2])
            sign=np.where((np.arange(len(source_layers))[:,None]+np.arange(n)[None,:])%2==0,1.,-1.)
            shift=sign*factors*amplitude;result=base+normals*shift[:,:,None]
            actual=np.linalg.norm(result-base,axis=2)
            assert np.max(np.abs(actual-abs(shift)))<1e-6 and actual.max()<=amplitude+1e-6
            # Verify exact nearest-vertex selection independently on evenly distributed targets.
            flat=base.reshape(-1,3)
            for k in np.linspace(0,len(flat)-1,min(32,len(flat)),dtype=int):
                exact=np.linalg.norm(local_pattern-flat[k],axis=1);assert abs(exact[near[k]]-exact.min())<1e-6
            body=' def Xform "'+path.stem+'" {\n custom int featureCount = '+str(len(feature_ids))+'\n custom int targetsPerLayer = '+str(n)+'\n custom double nominalTargetSpacingMM = '+str(spacing)+'\n custom double maximumAmplitudeMM = '+str(amplitude)+'\n'
            if provisional:body+=' custom bool provisional = true\n custom string reviewReason = "Original fork block: terminal topology coverage and joint fit require review."\n'
            for li,points in enumerate(result):
                features=points[feature_ids]
                display_block['paths'].append(dict(points=display_points(points),closed=True,features=display_points(features),targets=display_points(points),layerIndex=li))
                body+=' def BasisCurves "Layer_%03d" {\n int[] curveVertexCounts = [%d]\n point3f[] points = %s\n uniform token type = "linear"\n uniform token wrap = "periodic"\n float[] widths = [0.02] (interpolation = "constant")\n custom int layerIndex = %d\n custom int[] featureTargetIndices = %s\n custom float[] blueFactors = %s\n custom float[] signedDisplacementMM = %s\n }\n'%(li,n,fmt_points(points/1000),li,fmt_values(feature_ids),fmt_values(factors[li]),fmt_values(shift[li]))
            body+=' }\n';assembly.append(body);(out/(path.stem+'_pattern.usda')).write_text(usd_header(origin)+body+'}\n')
            r=dict(block=path.stem,success=True,provisional=provisional,layers=len(result),featureCount=len(feature_ids),featureTargetIndices=feature_ids,targetsPerLayer=n,spanCounts=geometry['spanCounts'],sourceFeatureColumns=geometry['sourceFeatureColumns'],maxBaseSegmentLengthMM=geometry['maxBaseSegmentLengthMM'],maxBaseArcStepMM=geometry['maxBaseArcStepMM'],mergedFeatureColumns=geometry['mergedFeatureColumns'],reversedLayerIndices=geometry['reversedLayerIndices'],maxDisplacementMM=float(actual.max()),maxNearestPatternVertexDistanceMM=float(nearest_dist.max()),nearestBlueSampling=True,parityCorrect=True,evenClosedLoopCount=True,featureCountConstant=True,sourceSections=[l.get('sourceSectionIndex') for l in source_layers])
            report.append(r);pattern_blocks.append(dict(name=path.stem,basePoints=base.tolist(),points=result.tolist(),outwardVectors=normals.tolist(),featureIndices=feature_ids,blueFactors=factors.tolist(),nearestPatternVertex=near.reshape(base.shape[:2]).tolist(),signedDisplacementMM=shift.tolist()))
        except Exception as exc:
            display_block['error']=str(exc);report.append(dict(block=path.stem,success=False,error=str(exc)));progress('FAILED '+path.stem+': '+str(exc))
    success=sum(r['success'] for r in report);layers=sum(r.get('layers',0) for r in report);summary=f'{success}/{len(inputs)} blocks | {layers} layers | {spacing:g} mm target spacing | blue x {amplitude:g} mm stagger'
    if success<len(inputs):summary+=' | Some blocks failed: see validation report'
    pattern_display=dict(points=display_points(pattern_world_mm-assembly_origin*1000),counts=pattern_counts,indices=pattern_indices,colors=colors.tolist())
    final=dict(patternMesh=pattern_display,units='mm',upAxis='Z',summary=summary,success=success==len(inputs),blocks=display_blocks,outputDirectory=str(out),elapsedSeconds=time.time()-started)
    display_file.parent.mkdir(parents=True,exist_ok=True);temp=display_file.with_suffix('.tmp');temp.write_text(json.dumps(final));temp.replace(display_file)
    (out/'validation_report.json').write_text(json.dumps(dict(summary=summary,blocks=report,settings=dict(resampleMm=spacing,amplitudeMm=amplitude,featureAngleDeg=angle),patternMesh=str(pattern_path),patternSha256=hashlib.sha256(pattern_path.read_bytes()).hexdigest(),sourceTranslation=assembly_origin.tolist(),elapsedSeconds=time.time()-started),indent=2))
    (out/'pattern_targets.json').write_text(json.dumps(dict(units='mm',upAxis='Y',sourceTranslation=assembly_origin.tolist(),blocks=pattern_blocks)))
    (out/'all_blocks_staggered_pattern.usda').write_text(usd_header(assembly_origin)+''.join(assembly)+'}\n')
    progress(summary)
    return final

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--request',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    try:compute(json.loads(args.request.read_text()),args.output)
    except Exception as exc:
        print('ERROR: '+str(exc),file=sys.stderr);sys.exit(1)
