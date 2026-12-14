# Height Band slicer — actual-model verification, 30 October 2026

The separate **Height Band** method now meets the authored TCP-target height
domain on the actual tagged block. This is endpoint compliance with the existing
0.05 mm numerical allowance, not a continuous robot-motion guarantee. Rectangular
print profiles are restored for all slicing methods.

## Run

From the repository root:

```bat
alice2\run_with_zspace.bat build_bidirectional
```

Import the tagged USD with `i`, then choose **Height Band**. Normal launches start
empty. The previous Harmonic, Topology and Heat/Geodesic methods remain available.
The new button constructs `VolumetricBandSlicer`; it is not a new SDK factory enum.

## Method and preserved constraints

- Start from the Harmonic volumetric scalar field and material UV coordinates.
  Optimize scalar nodal values and re-extract complete layers after each trial,
  rather than moving targets or independently deforming fixed section meshes.
- Measure actual normal rays from the current TCP positions to the previous
  complete section. Normals follow the current geometry; heights are not clamped.
- Cache one sparse factorization of the step energy
  `K + length² Kᵀ M_lumped⁻¹ K`. The automatic smoothness length is twice the
  maximum height, 24 mm for this input. Solve a small active height problem and
  impose scalar bounds, tetrahedral gradient and material-orientation guards.
- Keep source geometry and cap values fixed. Reject invalid sections, component
  or FaceTag loss. Preserve outer FaceTag junction features, equal per-face outer
  budgets, independent 20 mm inner sampling and inner corner reconstruction.
- Retain auxiliary surface-curve coverage during the main correction. When at
  most 32 actual targets remain outside tolerance, finish on **all** actual TCP
  targets. Auxiliary sites cannot outweigh the final physical constraints. Rebuild
  and validate every regenerated target after each correction.

Defaults are 96 total correction iterations, a shared 30 s correction budget and
up to six feedback rebuilds. The time limit is checked at operation boundaries;
chart/SDF/path rebuilds and mesh generation are additional pipeline work.
The automatic surface-movement budget is eight times the maximum height, 96 mm
here. A positive authored `HPrintHeight.MaxDisplacement` remains authoritative;
other methods retain their previous automatic budget. This displacement guard
measures section-vertex distance and is not a bead-envelope constraint.

The native print mesh uses four rectangle vertices per target. The TCP is the
midpoint of its top edge; the full profile height extends below the TCP. Width,
corner tangent, fabrication orientation, winding and end caps are retained.

## Actual input and measured results

Input: unchanged shared `slicer_inputs/example_facetags_3-6.usda`.
SHA-256: `C33E98DBF1E0753EAE1C3CFDC4E1FA8CB5EA3985EE947F03F8187510122B5603`.
Imported nominal spacing is 8 mm, height bounds 6–12 mm with 0.05 mm allowance,
field cells 2 mm, outer sampling 10 mm and inner sampling 20 mm.

Three sequential runs used the production class defaults, unchanged USD settings,
20 threads on the Xeon W-2255, and no forced section count or displacement override.
Times include the native rectangular print mesh; import and diagnostic audits
are excluded.

| Run | Full pipeline | TCP targets | Actual minimum–maximum | Outside 6–12 ±0.05 mm |
| --- | ---: | ---: | ---: | ---: |
| First | 32.395 s | 16,729 | 5.956213–12.037015 mm | 0 |
| Repeat 1 | 32.592 s | 16,729 | 5.956213–12.037015 mm | 0 |
| Repeat 2 | 40.886 s | 16,755 | 5.960297–12.043209 mm | 0 |

All retain 62 complete sections / 61 printed TCP layers. The median is 32.592 s,
about 21% below the first passing implementation's 41.393 s. The shared wall-time
budget can change the accepted field and number of feedback passes between runs;
bitwise deterministic geometry is not claimed.

The independently audited median run has all 16,729 ray hits, zero tolerated
target violations, all required outer FaceTags, equal outer budgets and four
junctions per layer (244 total). All 183 prescribed braces pass 3,688 coverage
probes. Fixed-cap connectivity is unchanged and maximum cap drift is zero.
Interior section triangulation changes as the scalar field is re-extracted.

105 targets lie outside the exact mathematical interval by less than 0.05 mm.
The method optimizes band compliance; it does not make every height equal to
the nominal 8 mm.

## Runtime changes and checks

- Strict graph parameterization now queries conservative triangle AABBs, then
  visits every candidate in original source order. The original two containment
  passes, projection tolerances, overlap checks and nearest-mode behavior remain.
  Exhaustive-reference tests cover shared edges, overlapping supports, tolerance
  cases, thin/large triangles and rejected off-chart points.
- UV and ray-query traversals use bounded stack storage instead of allocating
  heap stacks millions of times. Visit order and geometric predicates are unchanged.
- Sparse contacts skip unused section queries; sparse/full parity is tested.
- Reducing auxiliary coverage was tested and reverted because regenerated-target
  convergence deteriorated. The delivered version retains full coverage.

The final zSpace-enabled Alice2 build passes **34/34 native tests** in 22.39 s,
including nonzero manufactured-field convergence, in-band no-op behavior, the
complete field/material-UV/normal/first-hit derivative chain, strict mapping
parity and rectangular profile dimensions/orientation/winding.

The disabled-corrector baseline takes 3.202 s after acceleration versus 4.094 s
before it. Complete saved sections, 2D paths, 3D paths with attributes, source
mesh and mapped bracing compare exactly equal (`band-baseline-parity.json`).

The real Alice2 default run also passes: 61 printed layers, zero tolerated TCP
violations, 5.95424–12.0353 mm, 32.825 s including display-cache/mesh work.
The saved F1 camera was captured at 2400×1600 and visually checked:

![Alice2 Height Band rectangular print mesh](images/height-band-rectangular-alice2.png)

## Remaining physical limitation

The independent audit also samples straight 3D target-to-target chords at at most
1 mm intervals with normalized linearly interpolated axes. These are not snapped
back to a section surface. All 217,014 samples hit the previous section, but 354
remain outside 6–12 ±0.05 mm, with a range of 4.381327–12.181226 mm. Most problems
occur where straight moves cut across curved upper sections. Continuous motion
needs explicit chord constraints or an agreed change to target sampling.

The swept-bead envelope constraint remains deferred as requested. Neither that
surface-fidelity constraint nor continuous motion compliance is claimed here.

The existing combined-path USD exporter requires one connected unbranched curve.
This input retains multiple components on some complete layers, so the optional
validation export is rejected. Exporter changes are outside this height task;
no components were discarded to bypass that restriction.

Raw evidence is in `alice2/build_bidirectional/review/`:

- `band-polish-default-run0-summary.json`, `band-polish-repeat-run*-summary.json`
- `band-polish-final-audit.json` and `band-accelerated-baseline-run0.json`
- `build-band-polish.log` (official build and all 34 checks)

No commit, push, source-USD edit or JS/WASM runtime refresh was performed.
