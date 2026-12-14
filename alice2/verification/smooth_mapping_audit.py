"""Independent geometric smoothness audit; caps and mandatory path features separate."""
import argparse
import json
from pathlib import Path
import numpy as np
from bidirectional_envelope_audit import Surface, triangles


def layer_metrics(mesh):
    p = np.asarray(mesh['positions'], float)
    triangles, offset = [], 0
    for count in mesh['counts']:
        triangles.extend([mesh['connects'][offset], mesh['connects'][offset+j], mesh['connects'][offset+j+1]] for j in range(1, count-1))
        offset += count
    t = np.asarray(triangles, int)
    raw = np.cross(p[t[:, 1]]-p[t[:, 0]], p[t[:, 2]]-p[t[:, 0]])
    areas = np.linalg.norm(raw, axis=1)/2
    n = raw/(2*areas[:, None])
    centers = p[t].mean(axis=1)
    edges, angles, curvature, weights = {}, [], [], []
    for f, tri in enumerate(t):
        for a, b in zip(tri, np.roll(tri, -1)):
            key = tuple(sorted((int(a), int(b))))
            if key in edges:
                other = edges[key]
                angle = np.arccos(np.clip(n[f]@n[other], -1, 1))
                length = np.linalg.norm(p[a]-p[b])
                dual = 2*(areas[f]+areas[other])/(3*length)
                angles.append(np.degrees(angle)); curvature.append(angle/dual); weights.append(length*dual)
            else:
                edges[key] = f
    return dict(maxDihedralDegrees=max(angles, default=0), p95DihedralDegrees=float(np.quantile(angles, .95)) if angles else 0,
                rmsCurvature=float(np.sqrt(np.average(np.square(curvature), weights=weights))) if weights else 0,
                maxCurvature=max(curvature, default=0), area=float(areas.sum()))


def run(source, destination):
    data = json.loads(Path(source).read_text())
    layers = [layer_metrics(m) for m in data['sections']]
    angles, curvatures, feature_angles, outer_angles, axis_rates = [], [], [], [], []
    for layer in data['paths3D']:
        for path in layer:
            p = np.asarray(path['positions'], float)
            neighbors = [[] for _ in p]
            tags = [[] for _ in p]
            normals = np.asarray(path['normals'], float)
            for edge, (a, b) in enumerate(np.asarray(path['edges'], int).reshape(-1, 2)):
                neighbors[a].append(b); neighbors[b].append(a)
                tag = path.get('edgeTags', [0]*(len(path['edges'])//2))[edge]
                tags[a].append(tag); tags[b].append(tag)
                length = np.linalg.norm(p[b]-p[a])
                if length > 1e-6:
                    dot = normals[a]@normals[b]/(np.linalg.norm(normals[a])*np.linalg.norm(normals[b]))
                    axis_rates.append(float(np.degrees(np.arccos(np.clip(dot, -1, 1)))/length))
            features = path.get('features', [0]*len(p))
            for i, adj in enumerate(neighbors):
                if len(adj) != 2: continue
                a, b = p[i]-p[adj[0]], p[adj[1]]-p[i]
                la, lb = np.linalg.norm(a), np.linalg.norm(b)
                if min(la, lb) < 1e-9: continue
                angle = np.arccos(np.clip(a@b/(la*lb), -1, 1))
                if features[i]: feature_angles.append(float(np.degrees(angle)))
                else: angles.append(float(np.degrees(angle))); curvatures.append(float(2*angle/(la+lb)))
                if not any(features[j] for j in [i]+adj) and tags[i][0] == tags[i][1] and tags[i][0] in (3,4,5,6):
                    outer_angles.append(float(np.degrees(angle)))
    interior = layers[1:-1]
    source_surface = Surface(triangles(data['inputSourceMesh'])[0])
    deviations = []
    for section in data['sections'][1:-1]:
        positions = np.asarray(section['positions'], float)
        counts, offset = {}, 0
        for count in section['counts']:
            face = section['connects'][offset:offset+count]; offset += count
            for a,b in zip(face,face[1:]+face[:1]):
                key = tuple(sorted((a,b))); counts[key] = counts.get(key,0)+1
        for (a,b),count in counts.items():
            if count == 1:
                for alpha in (0.,.5,1.):
                    distance,_,_ = source_surface.nearest((1-alpha)*positions[a]+alpha*positions[b])
                    deviations.append(float(distance))
    result = dict(source=str(source), completeSections=len(layers),
                  maxInteriorDihedralDegrees=max(m['maxDihedralDegrees'] for m in interior),
                  maxInteriorRmsCurvature=max(m['rmsCurvature'] for m in interior),
                  nonFeaturePathTurnDegrees=dict(max=max(angles, default=0), p95=float(np.quantile(angles, .95)) if angles else 0),
                  nonFeaturePathCurvature=dict(max=max(curvatures, default=0), p95=float(np.quantile(curvatures, .95)) if curvatures else 0),
                  mandatoryFeatureCount=len(feature_angles), layers=layers,
                  sameFaceOuterPathTurnDegrees=dict(max=max(outer_angles, default=0), p95=float(np.quantile(outer_angles, .95)) if outer_angles else 0),
                  fabricationAxisDegreesPerMm=dict(max=max(axis_rates, default=0), p95=float(np.quantile(axis_rates, .95)) if axis_rates else 0),
                  sourceBoundaryDeviation=dict(samples=len(deviations), maximum=max(deviations, default=0),
                                               note='Section-boundary vertices and edge midpoints, not the swept bead envelope.'),
                  note='Discrete curvature and path turns; not a continuous smoothness or swept-envelope certificate.')
    Path(destination).write_text(json.dumps(result, indent=2, allow_nan=False))
    print(json.dumps({k:v for k,v in result.items() if k != 'layers'}, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('source'); parser.add_argument('destination')
    args = parser.parse_args(); run(args.source, args.destination)
