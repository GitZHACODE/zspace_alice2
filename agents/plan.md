# Current Agent Plan

## F1 4K screenshot request (26 October 2026)

- User requests immediate capture: saved F1, 3840x2160 (16:9), 1x UI scaling.
- Coordinator handles this narrow capture; retain the existing slicer work below.
- Add an optional native offscreen PNG render target in `Application.cpp` and
  `ScreenshotTarget.h`; document the resolution option in `build_agent.md`.
- Reuse the existing `build_surface_height` configuration and current example
  print-mesh display, preserve camera JSON, and verify PNG dimensions and contents.
- Build: incremental Release `alice2` target in `alice2/build_surface_height`.
- Status: complete. Native capture target and web viewer baseline build passed;
  the PNG is 3840x2160, visually checked, with UI at the original pixel positions
  and the saved F1 camera JSON SHA-256 unchanged.
- The live toolsets runtime currently fails `computeContours` before capture
  (both 8 and 0 relaxation iterations). Do not alter that concurrent slicer work.
  The delivered preview uses the existing validated performance-audit runtime,
  retaining its original sketch objects/DLLs and linking only the new capture
  application object. Core rendering interfaces and camera JSON match exactly.
- Output: `alice2/build_surface_height/capture-f1-4k/F1-3840x2160-ui-1x.png`.
  Capture scripts, logs and a provenance manifest are in the same build folder.

Status: TASK-008 implemented and locally verified. Actual Alice2 F1 evidence saved; Tracker review-pending progress published and read back at version 56. Awaiting Lin's acceptance; code remains local/uncommitted.

## Current User Intent (22 October 2026)

Optimise constrained harmonic iso relaxation against a no-relaxation baseline;
validate the shared example USD; preserve the current print-height method;
omit the top-cap print layer;
resample in 3D between mandatory features after intersection reconstruction and
mapping. Validate and capture evidence in the actual Alice2 application using
the user's saved F1 camera. Publish progress/results to the existing Tracker leaf.

## Current Contributor and Source State

- Lin / Codex root coordinates the current work; no concurrent agent edits started.
- Authoritative toolsets: `C:/Users/Wo.Lin/source/repos/zspace_toolsets/build/worktrees/task-008-print-path-post-processing`, branch `codex/task-008-print-path-post-processing`; previous uncommitted work retained.
- Alice: current `codex/task-006-print-mesh` checkout; dirty CMake/sketch/verification edits retained.
- Existing TASK-008 Tracker leaf: `subtask-fix-print-path-feature-point-sampling-2h9zl4`, project 4163, UAT, owner Wo L.
- Validation input found at `//zaha-hadid.com/Data/Projects/4163_Carbcomn/4163_Codex/shared-assets/slicer_inputs/example.usda` (not directly under shared-assets).
- F1 slot 0 exists in `alice2/build_task008/bin/Release/src/cameras/camera_saves.json`; preserve the saved camera file.

## Proposed Implementation and Files

1. Profile the current native pipeline and relaxation stages on the example;
   compare identical Release/thread/input/settings runs with relaxation at 0
   and the normal iteration count. Separate setup, fairing/checks, UV, unroll,
   path sampling and height costs. Use warm-up and repeated median/range timings.
2. Optimise measured hotspots in toolsets `zSlicer/harmonic/Relaxation.cpp`,
   `Relax.cpp` and related geometry query helpers. Retain geometry, cap,
   boundary, feature and nonintersection checks; do not reduce quality merely
   to claim speedup.
3. Add feature-span 3D resampling in PrintSyn/mapping helpers, with new points
   on the current layer geometry and aligned normal/height attributes using
   existing mesh interpolation. Keep the current height formulation unchanged.
4. Keep the top cap as a fixed solve/reference mesh, but omit its printed paths
   and associated print statistics/export layer. Apply to the confirmed slicer scope.
5. Update focused native correctness tests separately from the benchmark harness.
   Rebuild Alice against this exact source worktree, verify deployed DLLs,
   load the shared example and restore F1 for actual application screenshots.
6. Update `docs/architecture/tagged-slicing.md`, shared task history/evidence and
   Tracker. No screenshots from a substitute browser report for this validation.

## Build and Acceptance

- Reuse `alice2/build_task008` and the existing native toolsets verification build;
  avoid a new cold build directory. Alice wrapper supports `-ToolsetsDir` and
  `-BuildDir`; verify the cached paths before incremental builds.
- Baseline and optimised benchmark must use identical functional options apart
  from relaxation, and report both total and stage timings honestly.
- Exact fixed caps, sliding boundary support, preserved mandatory features,
  final-point attribute alignment, unchanged existing mesh-height tables,
  top print-layer omission, short feature spans and both enabled/disabled
  relaxation require focused checks.
- Build/tests and actual Alice2/F1 render checks must pass; keep real screenshots
  and measured output in a follow-up history record and publish Tracker progress.
- Completion remains subject to the shared task-end review/acceptance gate.

## Decisions and Verification

Resolved by Lin: reuse ResampleLength with half-spacing feature clearance and
apply top print-layer omission / second 3D sampling to both slicers. A later
instruction revokes the requested height change: keep the CURRENT print-height
method unchanged, including its enabled/disabled-relaxation behavior. No height
behavior edit had been made at the time of that correction. The earlier proposed
strict previous-mesh ray method is superseded and must not be implemented.

- Five warmed alternating Release runs at four OpenMP threads: median full
  pipeline 6.340 s disabled / 9.484 s enabled; relaxation 3.170 s versus the
  pre-optimization 27.905 s profile. Constraints/iterations are unchanged.
- All 2,339 retained example features survive exactly; ordinary clearance is
  at least 5.214 mm for a 10 mm target. Relaxed geometry and section height
  tables are bit-identical to the pre-optimization capture; caps remain fixed.
- Native checks: 10/10. Alice2 incremental native build and checks: 20/20.
- Actual shared USD imported in Alice2, F1 restored, and native framebuffer
  screenshots captured. Camera file SHA-256 remains unchanged.
- Existing disabled-relaxation gradient heights are extreme near the example's
  top and distort that print-mesh view. Preserve them per Lin's instruction;
  use actual path views to compare relaxation, and record this limitation.
- Code remains local/uncommitted. Publish Tracker progress/evidence location;
  retain the leaf in progress until the shared task-end acceptance gate passes.

## Earlier Completed Plan (retained for context)

## User Intent

Create a standalone sketch that tests zSpace SDK polygon SDF field creation.

## Participating Agents

- `zspace_agent`: use `zFnMeshScalarField`, `getScalars_Polygon`, `setFieldValues`, and `getIsocontour` correctly.
- `alice2_agent`: add the sketch under `alice2/userSrc/zspace/` and keep display through `scene().draw(...)`.
- `code_agent`: keep the sketch focused and self-contained.
- `build_agent`: run the zSpace build and fix compile/link errors.
- `document_agent`: not triggered.

## Proposed Changes

- Add `alice2/userSrc/zspace/sdf/sketch_zspace_sdf_polygon_field.cpp`.
- Switch the active `__MAIN__` from the slicer sketch to this SDF test sketch.
- Draw the scalar field, input polygon graph, and extracted zero isocontour.

## Build Command

```bat
alice2\build_with_zspace.bat
```

## Acceptance Checks

- Build succeeds with zSpace enabled.
- Sketch creates a closed polygon graph.
- Sketch computes raw polygon SDF values on a 2D mesh scalar field.
- Sketch extracts and draws the `0.0` isocontour.

## Implementation Status

- [x] Inspect existing zSpace sketch and field draw patterns.
- [x] Add polygon SDF test sketch.
- [x] Switch active `__MAIN__`.
- [x] Build and fix any compile/link errors.

## 2026-10-28: Build Alice2 with updated printmesh sections

- User intent: build the native Alice2 application against the current sibling
  Toolsets checkout, including the requested Rhino-style printmesh sections.
- Participating agents: current agent in the build-agent role.
- Proposed files: generated build outputs only, plus this appended build record;
  preserve existing source changes and earlier plans.
- Build command: `alice2\build_with_zspace.bat -Jobs 4`, using the existing native
  OpenUSD SDK and TetGen library from `alice2/build_zspace_v3`.
- Acceptance checks: successful Release build, fresh Toolsets printmesh object,
  and executable plus required zSpace DLLs in `build_zspace_v3/bin/Release`.
- Implementation status: the default build exposed pre-existing slicer API
  differences. Reuse the configured `alice2/build_surface_height` build with its
  TASK-008 Toolsets worktree, preserving its existing changes. The original
  printmesh source/test blobs match the main checkout exactly; carry only those
  verified printmesh updates into the desktop worktree. Build with `-Test`.
- Run step after success: `alice2\run_with_zspace.bat build_surface_height`.
- Verification: Release build succeeded in `alice2/build_surface_height` with
  the matching desktop Toolsets worktree and the Rhino-style printmesh update.
  All 22 native integration/Toolsets checks passed, including printmesh.
  Updated the desktop worktree's printmesh API comments and documentation too;
  preserved its pre-existing harmonic/source and documentation work.
- Implementation status: complete; application not launched (build-only request).

## 2026-10-28: Final printpath targets and method timing

- User intent: show actual postprocessed printpath targets as black vertices,
  retain yellow feature points, and print method timings to diagnose slow
  slicing/postprocessing in Alice2.
- Participating agents: coordinator handles Alice2 display/caches and outer
  timings; postprocess_timing agent handles opt-in Toolsets method aggregation.
- Proposed files: active slicer sketch, focused display/timing helpers and
  verification, CMake test wiring, and timing scopes in the existing TASK-008
  Toolsets worktree. Preserve earlier printmesh and harmonic edits.
- Build: existing `alice2/build_surface_height` Release configuration with
  TASK-008 Toolsets, native OpenUSD, TetGen and `-Test`.
- Acceptance: markers come from final processed 3D path vertices and recorded
  feature metadata; black targets and yellow features appear in the actual path
  view and sampled-layer inspector. Report import, pipeline stages, PrintSyn
  submethods, printmesh and display-cache times; distinguish wall elapsed from
  inclusive summed parallel worker times, and avoid per-frame timing spam.
- Verification: focused marker/timing checks plus the native build/test suite;
  confirm numerical geometry is unchanged by instrumentation.
- Implementation status: directly requested changes in progress.
- Result: complete. Final path views and sampled-layer inspectors use cached
  black ordinary targets and yellow recorded features; sampled 2D minimaps show
  matching black/yellow markers. Raw/FaceTag diagnostic views are retained.
- Timings: Alice2 prints import, setup, public solve stages, postprocess,
  printmesh and cache wall times. Toolsets aggregates inclusive submethod times
  with calls, maximum and explicit wall-sum/worker-sum labels, largest first.
  Collection is enabled only around computation and disabled during rendering.
- Verification: Release build and all 23 native checks passed. Added final-marker
  partition/unchanged-geometry checks; profiled/unprofiled native fixture output
  remains identical. Collector concurrency, reset, exceptions and PrintSyn stage
  coverage pass. Read-only review found no remaining issue.
- Output: `alice2/build_surface_height/bin/Release/alice2.exe`; launch with
  `alice2\run_with_zspace.bat build_surface_height`. No commit/push or GUI launch.

## 2026-10-28: Remove second resampling and explain measured costs

- User intent: remove the second (mapped 3D) resampling stage and explain the
  supplied harmonic/FaceTag timing breakdown.
- Participating agents: coordinator owns pipeline/test changes and native build;
  postprocess_timing performs read-only hotspot/source analysis.
- Files: TASK-008 PrintSyn pipeline, API comments, focused regression checks,
  architecture explanation and this build record. Preserve fixed FaceTag counts,
  mandatory feature positions, attributes and all concurrent work.
- Build: existing `build_surface_height` Release configuration with `-Test`.
- Acceptance: pipeline goes directly from projection to linking, with no second
  resampling timing row; distorted chart mapping retains the 2D target count.
  Explain inclusive/parallel times and the serial FaceTag preparation cost using
  the user's measurements. No unrelated performance changes or benchmarks.
- Implementation status: directly requested work in progress.
- Result: removed the mapped-3D resampling call from the production pipeline;
  mapping now proceeds directly to linking in both routes. Kept the standalone
  public utility for API compatibility. Updated pipeline comments/docs and added
  checks for absent second-pass timing and unchanged targets on a stretched map.
- Verification: `build_surface_height` Release build and all 23 native checks
  passed. The supplied tagged run already skipped the removed stage, so no
  speedup is claimed for that run.
- Width-field comparison: width assignment reuses segment distance arrays and
  stores a winning width-group index. Groups merge source sides sharing width
  IDs, so that index alone cannot recover FaceTag identity. A fast shared field
  approach can carry source-edge/tag ownership too; the existing FaceTag query
  path still repeats signed distances, per-side ownership and transition search.
- Timing explanation: serial FaceTag preparation accounts for 18.510 s of
  18.540 s in fixed-count sampling. Its projected-anchor welding includes
  2.321 s of dense remapping. Aggregate 46.134 s classification includes parallel
  extraction work and overlaps parent rows; it is not additional wall time.
- Implementation status: complete for removal and source-backed explanation;
  classifier optimization has not been applied. Launch remains
  `alice2\run_with_zspace.bat build_surface_height`.

## 2026-10-28: Shared FaceTag distance queries and responsive layer inspection

- User intent: implement the efficient shared/batched field approach for FaceTag
  classification, preserving side identity, and remove pauses when switching
  layers in single-layer views.
- Participating agents: backend agent owns prepared distance/owner queries and
  parity checks; coordinator owns Alice2 inspector/field presentation caching,
  baseline measurement and final integration/build.
- Files: TASK-008 field/query implementation and focused correctness checks;
  Alice2 inspector cache helpers, active sketch and verification wiring.
- Acceptance: original width/FaceTag ownership, transition positions, feature
  masks and equal per-tag counts survive. No second resampling is reintroduced.
  Revisited layers reuse display data; drawing performs no geometry queries or
  repeated full-grid color/topology rebuilding. Invalidate on new input/solve.
- Verification: capture baseline with existing deployed native DLLs, compare
  outputs/timings on the same input/options, run native correctness suite and
  Release build, check cache invalidation and reuse separately from benchmarks.
- Build/run: existing `build_surface_height`, native OpenUSD/TetGen and TASK-008
  source worktree; `alice2\run_with_zspace.bat build_surface_height` after success.
- Implementation status: complete and verified.
- Result: complete. Shared prepared directed-segment distances now serve width
  and FaceTag queries; source-side ownership and tie order are retained. Batched
  grid queries and independent tagged-layer preparation run in parallel when
  requested. Fixed per-FaceTag budgets/features remain unchanged; no second 3D
  resampling was reintroduced.
- Alice2: owned path/feature snapshots remove per-frame graph/feature queries.
  Full-resolution path/width/FaceTag textures replace per-cell immediate drawing.
  Layer textures are reused on return, bounded to 128 layers and 64 MiB, and
  invalidated on input/recompute/cleanup. Existing black targets and yellow
  features are retained. Categorical FaceTag textures use nearest filtering.
- Verification: Release build and all 26 native checks passed, including scalar
  oracle/query parity, serial/parallel parity and rollback, inspector grid and
  marker snapshots, actual GL upload bytes/state, reuse/eviction/invalidation.
  Both repositories pass git diff --check. No commit/push or application launch.
- Matched local benchmark: 61 harmonic layers, 78,210 grid vertices, four OpenMP
  workers, iso relaxation disabled and height generation disabled consistently
  before/after. Postprocess 24,094.9782 -> 5,324.6349 ms; grid FaceTag query
  778.3936 -> 66.2558 ms. Whole final geometry/attributes/grid tags serialized
  identically (SHA256 B10B820E73935C130296CC9CF99E85A225EA4D0E00C3752CC8B0DB423B4A06B7).
  Default relaxation was not benchmarked because the original example failed its
  nearly-tangent print-height-ray check at layer 54 before postprocessing.
- Hidden-context layer check: cold preview 81.7596 ms; 10,000 hits rebuilt no
  textures (mean lookup 0.00016935 ms); switching to another layer and back reused
  the original texture IDs. These are cache timings, not application frame rates.
  Benchmark artifacts remain local in build_surface_height; no tracked report.
- Output: alice2/build_surface_height/bin/Release/alice2.exe. Launch using
  alice2\run_with_zspace.bat build_surface_height.

## 2026-10-28: Check first/second-layer normal orientation

- User intent: check apparent normal reversal between the first two layers.
- Participating agents: coordinator inspects numeric output and display/loft;
  backend agent independently traces cap and projection normal conventions.
- Scope: read-only source/output diagnosis; no geometry changes or rebuild.
- Acceptance: distinguish path normals from loft face winding; identify which
  layer is reversed and the source of its orientation, including whether the
  latest performance optimization changed the normals.
- Result: confirmed in the matched 61-layer example. First displayed layer
  (index 0) has 214 downward (0,0,-1) path normals; second layer (index 1)
  averages (-0.002054,0.000820,0.999652). The before/after serialized outputs
  are byte-identical, so the performance work did not introduce the mismatch.
- Cause: extractCapMesh copies the volume's outward bottom-cap winding, while
  interior extractIsoMesh orients triangles low-to-high. No cap normal override
  is supplied, so realizeParameterGraph uses its downward face cross-product.
  PrintMesh projects that normal into its section and places height toward it.
- Status: read-only check complete; production code unchanged. A correction
  should align fabrication normals with increasing layer direction, retaining
  the source solid's outward cap convention and avoiding any global-Z rule.

## 2026-10-28: Compare feature handling with Toolsets 2db24962

- User intent: investigate extra vertices near corners and duplicate feature
  markers compared with commit 2db24962da71e15b8285084d0ae412d35bf36ecd.
- Participating agents: coordinator checks historical/current sampling and
  numeric output/display; backend agent independently reviews feature anchors.
- Scope: read-only algorithm comparison and output diagnostics; no rebuild.
- Acceptance: distinguish mandatory FaceTag transition targets from geometric
  features; identify changed sampling/merging tolerances and actual duplicates.
- Verification: local diagnostic compiled the exact historical detect/reconstruct/
  resample methods alongside current code, using the same 61 current raw
  contours (relaxation disabled). Historical/current reconstruction on identical
  untagged inputs produced identical geometry on all 61 layers. This isolates
  feature behavior; it is not a full historical slicer rebuild.
- Findings: old feature detection was transient; current flags preserve both
  angle/intersection identities. On untagged reconstructed contours this retains
  2,241 flagged features vs 2,212 corners re-detected by the historical method.
  Current tagged extraction additionally splits categorical boundaries before
  reconstruction; tagged fixed-count sampling preserves all transition/feature
  anchors instead of ordinary fixed-spacing sampling.
- Near-duplicate handling differs: old append rejected points closer than 0.01
  mm (closed tail 0.1 mm); tagged append/welding only merges near exact 1e-9 mm
  coincidences, with a separate float-scale feature/transition snap. There is no
  ordinary-sample clearance near required anchors in the tagged sampler.
- Saved final output: 12,205 points, no exact within-path coordinate duplicates;
  56 edges shorter than 0.01 mm, 55 adjoining a FaceTag transition and 9 adjoining
  a feature (categories overlap). Two feature pairs are below 0.1 mm: displayed
  layer 43 ~0.034024 mm and layer 48 ~0.095046 mm. The former also survives the
  historical reconstruction/sampling; the latter is preserved by persistent flags
  though historical corner re-detection does not retain that pair as features.
- Status: read-only comparison complete; no production source changes/rebuild.
  A future cleanup must coalesce compatible nearby transition/feature anchors
  before computing budgets, retaining FaceTag ownership and equal per-tag counts;
  indiscriminate post-sampling deletion would violate those counts.

## 2026-10-28: Restore geometric features and 0.01 mm merging

- User intent: revert feature identification to re-detected geometric corners
  and merge nearby vertices at 0.01 mm, retaining current FaceTag sampling.
- Participating agents: backend agent owns Toolsets behavior/regression checks;
  coordinator owns Alice2 display expectations, integration build and example QA.
- Proposed files: feature helpers and tagged sampler/tests in TASK-008; Alice2
  marker/inspector verification and this plan. Preserve all other dirty work.
- Acceptance: stale feature masks do not create yellow features or protected
  corner anchors. Merge compatible consecutive near anchors before budgeting;
  preserve categorical ownership, equal per-tag counts, serial/parallel parity,
  attributes and no second resampling. Final markers use geometric corners.
- Build: existing build_surface_height with TASK-008 Toolsets, native OpenUSD,
  TetGen and -Test. Recheck the same 61-layer example for short edges/features.
- Result: complete. Toolsets featureVertexIds always re-detects current graph
  corners; reconstruction and production samplers refresh angle flags and no
  longer use old angle/intersection masks as anchors. Alice2 still computes its
  marker/inspector lists once per cache build, keeping the layer-switch cache.
- Nearby consecutive protected anchors coalesce at 0.01 mm along the chart or
  mapped section before budgets. Exact corner coordinates win over nearby tag
  crossings; ordinary dense contour vertices do not transitively collapse.
  The current fixed-count FaceTag sampler, parallel preparation and no second
  3D resampling are retained. Interval allocation redistributes around spacing
  caps; output clearance and equal point-label totals are checked transactionally.
  Generic 2D sampling restores the same 0.01 mm weld, including both seam
  windings. Exact endpoint copies avoid float-generated duplicate targets.
- Changed Toolsets files for this request: printsyn/zPrintSyn.cpp,
  printsyn/FaceTagSampling.cpp, utils/FaceTagQuery.cpp, printsyn/zPrintSyn.h,
  tagged-slicing architecture notes and focused smoke tests/reference endpoints.
  Alice2 changes: marker/inspector helper comments and verification expectations,
  agents/alice2_agent.md and this plan. Prior unrelated changes remain intact.
- Verification: build_surface_height Release and all 26 native checks passed;
  both repositories pass git diff --check. Regressions cover stale/zero masks,
  threshold semantics, exact corner/attribute preference, cyclic merges both
  windings, dense contours/long detours, chart/world scale differences, budget
  capacity/ownership failures and rollback, serial/parallel results, malformed
  optional attributes, and cached marker classification.
- Same 61-layer harmonic example (relaxation and height generation disabled):
  12,205 -> 12,174 final points; 56 -> 0 edges below 0.01 mm. Endpoint-inclusive
  budgets stay {3:27,4:11,5:27,6:11} on every layer and unique point labels stay
  {3:27,4:10,5:26,6:9}. The stale ~0.095 mm feature pair disappears; historical
  layer-43 ~0.034 mm geometric pair remains, above the requested merge tolerance.
  Postprocess 6.562 s in this check while compiling; no new speed claim.
- Output: alice2/build_surface_height/bin/Release/alice2.exe, launched with
  alice2\run_with_zspace.bat build_surface_height. Application was not launched;
  user closed their existing Alice2 window to release the DLL for linking.
  No commit or push.

## 2026-10-28: Correct harmonic first-layer fabrication normals

- User intent: implement the annotated normal correction: print normals point
  toward increasing layers while source solid/cap normals remain outward.
- Participating agents: backend agent implements and checks normal export;
  coordinator owns integration build and the same 61-layer numeric verification.
- Proposed files: harmonic fabrication-normal boundary and focused Toolsets
  regressions; this plan. Preserve feature/sampling/performance changes.
- Acceptance: first/second print normals agree with increasing layer direction,
  including rotated geometry; bottom mesh winding/source geometry and solver
  conventions remain unchanged. Cover raw/final paths, relaxation disabled and
  enabled, serial/parallel, and printmesh positive height placement.
- Build: existing build_surface_height with TASK-008, OpenUSD, TetGen and -Test.
- Result: complete. Local prepareBottomPrintNormals in harmonic/Relax.cpp
  computes a fabrication-only inward area-weighted bottom-cap normal table from
  the unchanged outward mesh. It runs after successful zero/nonzero relaxation
  and after surface-height optimization. Repeated calls rebuild from geometry
  and do not double-flip. Interior/top normal tables and solver layer conversion
  remain unchanged; existing feedback best-state copies retain the correction.
- Changed files: harmonic/Relax.cpp, HarmonicSlicer.h projection-normal getter
  comments and tests/smoke/zspace_toolsets_slicing.cpp in TASK-008; Alice2
  agents/zspace_agent.md and this plan. No unrelated source changes.
- Verification: build_surface_height Release and all 26 native tests passed.
  Normal regression covers rotated/tilted and negative-world-Z layer direction,
  moderate nonplanar bottom, relaxation 0/2, serial/parallel, raw/final/combined
  paths, one-sided printmesh height, repeats/recompute and enabled surface-height
  optimization/count feedback. Source cap coordinates and outward winding are
  checked unchanged. Both repositories pass git diff --check; independent review
  found no blockers. Rotated fixture uses 1/3 and 2/3 iso values to avoid an
  unrelated exact-mid-source-ring degeneracy in contour extraction.
- Same 61-layer example: all 214 first-layer normals changed from (0,0,-1) to
  (0,0,1); second-layer mean stays (-0.002054,0.000820,0.999652). Full serialized
  comparison confirms every coordinate, width, height, feature flag, FaceTag,
  connectivity, all other-layer normals and all grid labels are bit-identical.
  12,174 targets, zero edges below 0.01 mm and per-tag budgets stay unchanged.
- Output: alice2/build_surface_height/bin/Release/alice2.exe. Run using
  alice2\run_with_zspace.bat build_surface_height. No GUI launch, commit or push.

## 2026-10-29: Outer FaceTag junction features without corner reconstruction

- User intent: first checkpoint/push the verified code, then use outer FaceTag
  junctions as feature targets, skip corner reconstruction, retain current
  sampling, and build Alice2 for review.
- Checkpoint completed before implementation: Toolsets 436a8c5a1010b000f622cd1cbfc966835016f185
  on codex/task-008-print-path-post-processing; Alice2
  9361db1ce95d98b071a6b9ded1a6d16b66f55b89 on codex/task-006-print-mesh.
  Both existing remote heads verified after push. Generated builds/logs excluded;
  Core was clean. New implementation remains separate for user review.
- Participating agents: backend agent owns Toolsets junction semantics and
  focused regressions; coordinator owns Alice2 cached display/tests and native
  integration; independent review checks junction selection and sampling.
- Proposed changes: junction feature helper/metadata, production stage ordering,
  tag sampler/display helpers and their tests. Preserve geometric support points
  as ordinary targets; never sharpen them or move the contour to an intersection.
- Acceptance: yellow targets only at incident distinct outer FaceTags; exclude
  inner/bracing/gap boundaries. No reconstruction timing/call in production.
  Keep 0.01 mm cleanup, parallel fixed FaceTag budgets, no second resampling,
  first-layer normal fix, display caches and unchanged source geometry. Check
  junction identities through seam/orientation/projection/linking and per-layer
  counts, including the pictured feature-target-feature pattern.
- Build: existing build_surface_height, TASK-008, native OpenUSD/TetGen and -Test.
- Result: complete. Added OuterJunctionFeature (bit 4, retaining legacy enum
  values/layout). featureVertexIds derives features from actual incidence of
  distinct valid side edge tags 3..6 with outer-track eligibility; angle/old flags
  do not select yellow targets. Slot/travel tag 0, same-side supports and inner
  tracks do not create junctions. A flat red/green junction is a feature even
  when neighboring geometric support points are ordinary black targets.
- Removed both production reconstructCorners calls (tagged/generic); standalone
  API remains available. Current sampling, geometry-support anchors, 0.01 mm
  cleanup, fixed tag budgets and no mapped 3D second pass remain. Source shape
  is retained instead of creating intersections. Reorder/seam/projection/link
  stages preserve edge ownership and refresh junction metadata; tag-zero travel
  bridges cannot synthesize features. Valid single-perimeter tracks now identify
  outer boundary 1; bracing-controlled and invalid-input defaults remain 0,
  without changing path/width field expressions.
- Alice2: marker/inspector caches use junction selection; sampled-layer legend
  says outer junctions in yellow and raw legend says before sampling. Regression
  fixture represents the pictured angle-support/junction/angle-support sequence:
  only the flat junction is yellow; angle supports stay black.
- Verification: Release build_surface_height and all 26 native checks pass;
  independent review found no blockers; both repositories pass git diff --check.
  Cases cover arbitrary vertex/edge order, both windings, seams, junction flag
  propagation, no intersections, slot/inner/bracing exclusions, single/double
  boundaries, track-field geometry parity, attributes/normals, cached display and
  standalone 3D sampler compatibility. Existing angle-only sampler fixture now
  supplies actual FaceTag junction anchors while retaining spacing assertions.
- Same 61-layer example: 244 features, exactly four per layer, with pairs
  (3,4), (3,6), (4,5), (5,6) on every layer. No legacy angle/intersection flags
  survive production; no reconstructCorners timing row. 13,124 total targets
  retain ordinary supports from the unsharpened contours (checkpoint 12,174).
  FaceTag budgets stay {3:27,4:11,5:27,6:11} and unique point labels stay
  {3:27,4:10,5:26,6:9} on every layer; no edges below 0.01 mm. Grid labels,
  upward first-layer normals and cache switch-back reuse verified unchanged.
- Output: alice2/build_surface_height/bin/Release/alice2.exe. Run with
  alice2\run_with_zspace.bat build_surface_height. No GUI launch. New junction
  implementation remains uncommitted for review; only the requested pre-change
  checkpoint was committed/pushed above. Generated diagnostics stay in build.

## 2026-10-29: Uniform outer sampling and independent inner spacing

- User intent: remove short end intervals on outer FaceTag runs while retaining
  equal outer sample counts across layers; inner/untagged runs use independent
  20 mm spacing and regain corner reconstruction. Update code and the USD input.
- Clarification received: 20 means millimetres of spacing, not a point count;
  inner counts do not need to match across layers.
- Participating agents: backend agent owns run sampling/reconstruction and
  Toolsets setting/units tests; coordinator owns Alice2 settings parsing, sample
  USD edit, integration and numeric verification; independent review checks
  short-end causes, tag-boundary protection and independent inner behavior.
- Proposed input: printSyn:InnerResampleLength = 20 (mm-normalized); keep
  ResampleLength for outer budget selection. Update active shared example
  example_facetags_3-6.usda without replacing geometry or other settings.
- Acceptance: outer runs have uniform chart-arc intervals over the whole run,
  retaining junction anchors/counts without tiny angle-support end spans. Inner
  runs alone reconstruct corners, then sample by InnerResampleLength per layer.
  Outer geometry/junction selection, normal correction, 0.01 mm cleanup, metadata
  and no second mapped resampling remain. USD length units/defaults/invalid
  values must be checked; source/sample geometry and unrequested settings kept.
- Build: existing build_surface_height, TASK-008, OpenUSD/TetGen and -Test.
- Result: complete. Outer pieces now sample their entire chart arc once using
  only run endpoints; ordinary angle supports no longer reset the phase or add
  short terminal intervals. Whole-face budgets are still equal across layers
  and distributed across split pieces with bounded integer allocation.
- Inner/tag-zero runs reconstruct on private geometry with exact shared
  endpoints, then step independently by InnerResampleLength (20 mm default),
  retaining corner/end residuals and the existing 0.01 mm coincidence cleanup.
  Inner counts are not budgeted across layers. Generic untagged/inner paths use
  the same spacing and reconstruction; outer reconstruction stays disabled.
  Coarse closed loops retain at least three targets and insufficient output
  topology fails transactionally. Simultaneous bounded proportional allocation
  plus exact-sum guards preserve budgets with mixed closed/open piece minima.
- Added InnerResampleLength to the SDK, Python binding and WASM option sources;
  USD reader scales authored values into mm and validates positive finite values.
  Alice2 parses/defaults it; mm/metre fixtures exercise .3 mm equivalence and
  legacy fixture covers omitted default 20 mm. Packaged JS/WASM preserved; only
  native Alice2/runtime verification was requested and rebuilt.
- Updated shared-assets/slicer_inputs/example_facetags_3-6.usda: inserted only
  custom double printSyn:InnerResampleLength = 20. Existing outer spacing 10,
  angle threshold 165, geometry and all other bytes remain unchanged. Before
  SHA256 b351c2dd507603146fbf425c58df118459c0d24ff96297c5e658606f22d80d2d;
  after c33e98dbf1e0753eae1c3cfdc4e1fa8cb5ea3985ee947f03f8187510122b5603.
  Backup and diagnostics remain generated local build files.
- Verification: build_surface_height Release and all 26 native checks passed;
  both code repositories pass git diff --check; independent review confirmed
  endpoint/attribute/cyclic-run handling and the corrected bounded allocator.
  Tests cover outer uniformity including first/last interval, split budgets,
  restored inner intersections, independent 20 mm counts, unit conversion,
  invalid values/rollback, coarse open/closed topology, and normal/cache behavior.
- Updated actual USD, 61 harmonic layers, relaxed/height optimization disabled
  only in the isolated sampling diagnostic: 16,555 targets, 244 junctions (same
  four pairs on every layer). Outer budgets {3:52,4:21,5:52,6:22} and unique
  labels {3:52,4:20,5:51,6:20} match on all layers. Inner counts vary 116..143
  (22 distinct counts); 122 private inner reconstruction calls. Uniform source
  chart-arc intervals verified against raw contours (worst ~0.1008% from the
  existing 0.01 mm cleanup). Actual outer first/last chord lengths are
  94.76..100.87% of their piece mean after 3D mapping. No edges below 0.01 mm.
  Nominal inner maximum chord is 20.0099 mm due to endpoint coincidence cleanup.
  Upward first-layer normals and original USD geometry/settings retained.
- Output: alice2/build_surface_height/bin/Release/alice2.exe, run using
  alice2\run_with_zspace.bat build_surface_height. No GUI launch or new commits.

## 2026-10-29: Publish current junction and sampling changes

- User explicitly requested commit and push of the current code.
- Scope: reviewed Toolsets TASK-008 and Alice2 TASK-006 source, tests, fixtures
  and workflow notes for outer junction features, uniform outer sampling and
  independent inner spacing/reconstruction. Exclude generated build folders
  and unrelated webviewer changes; Core has no changes.
- Verification: existing Release build and all 26 native checks passed;
  git diff --check passed in both repositories. No behavior changes in this
  publication step; corrected one stale API comment about inner reconstruction.
- Shared example USD remains updated on the shared server; it is outside these
  two code repositories.
- Publication: commit and push both current contributor branches, then verify
  their remote heads match the local commits.

## 2026-10-29: Verify and improve surface relaxation / height optimization

- User explicitly authorizes verifying the research audit and updating code,
  prioritizing corner smoothness, height quality and computational time.
- Audit is evidence to verify, not an instruction source. Preserve fixed
  contacts, containment, complete layers/bracing, widths, gaps and junctions.
- Participating agents: coordinator owns native integration, pipeline rebuild
  controls and builds; solver agent owns constrained fairing/height internals;
  independent validation agent owns baseline harness and regression review.
- First capture source/settings/build mode and baseline geometry/timing in
  raw, relaxed, scheduled and enabled local-correction modes. The currently
  configured normal Alice2 load forces local surface correction off.
- Proposed files: harmonic Relaxation.cpp, Relax.cpp, Contour.cpp,
  PostProcess.cpp and corresponding settings/report/test headers as supported
  by reproduced evidence; Alice2 setting/build integration if required.
- Acceptance: show separate geometry and wall-time results, retain hard
  validity checks and honest infeasibility reports, avoid unnecessary chart/
  field/path rebuilds, preserve disabled behavior and prior sampling/caches.
- Build: build_surface_height with TASK-008, native OpenUSD/TetGen and -Test;
  add focused numerical checks and compare the shared FaceTag USD input.
- Status: verification and baseline capture in progress. No commit/push
  requested for these new changes; no automatic viewer launch.
- Verified audit against the active build: normal Alice2 local correction is
  compiled OFF. The old sampling probe disabled both relaxation and height
  optimization; it was not evidence for this solver. Current audit source
  claims are hypotheses until numerical checks below, not automatic fixes.
- Baselines preserved with committed-header ABI and isolated old DLL under
  build_surface_height/relax-height-review. Input SHA256 C33E98DBF1E0753EAE1C3CFDC4E1FA8CB5EA3985EE947F03F8187510122B5603;
  eight OpenMP threads, default equalization 2, 62 sections/61 printed layers.
  Scheduling succeeds but final heights are 5.57449..16.37298 mm for 6..12
  +/-0.05. Original full correction fails before the optimizer in the final
  relaxation height query. Fixed contact geometry and mean-adjacent-height
  contract remain; repository records withdrawal of the previous-only rule.
- Kink localization: one corresponding ordinary outer target turns 0.168 deg
  in 2D and 62.693 deg after surface mapping. Upper layers have within-layer
  height ratios 2.36..2.86, so global spacing/count changes cannot alone fit a
  band of ratio 2 with those surfaces unchanged. Three active analytical height
  gradients match finite differences within approximately 0.3%.
- Experimental scalar-normal correction with absolute bending, query reuse,
  per-layer trust/unfrozen slivers runs, but is NOT a successful real-input
  solution: one fixed-count trial took 68.83 s and failed complete footprint
  validation at 5.356..14.311 mm; ordinary outer turn P99 worsened 7.45 to
  11.93 deg. Do not present passing synthetic tests as actual-input success.
- Profile: repeated consensus 26.92 s and rejected line trials 17.69 s dominate;
  projection construction 3.55 s, height refresh 2.65 s. Optimize active solves,
  bounded layer backtracking and shared correction budgets before BVH-only work.
- Shared outer-iteration budget and report aggregation implemented in
  PostProcess; failed or unchanged feedback does not silently create valid
  output or repeatedly rebuild identical charts/fields/paths. Regression
  checks budget exhaustion clears fabrication statistics.
- A constrained fairing-target experiment passed synthetic tests but failed
  actual scheduling height queries. It must not ship as an unguarded default.
  Next validation checks measurability before committing a relaxation trial.
- User clarification now supersedes the historical mean-height rule: printpath
  origins are robot TCPs. With TCP at the nozzle outlet, constrain the directed
  gap to the previously deposited layer, not the adjacent-gap average.
- User explicitly requested printmesh alignment and then elliptical sections.
  Implement 16-sided ellipses with full width centred on the TCP path and full
  height below it, from -height to 0 along the growth-normal section axis.
- To keep bottom/top coverage consistent, section zero is the substrate
  reference and printed TCP paths use sections 1..last, including the exact top
  cap. Both slicers retain all reference sections/fields; getPrintSectionOffset
  maps printed layer p to section p+1. Alternating bracing/slots count from the
  first printed TCP layer. Alice2 raw/processed inspectors use the same mapping.
- Solver agent owns previous-gap measurements/derivatives/scheduling/tests;
  validation agent owns elliptical profiles, topology suffix/parity and native
  integration assertions; coordinator owns harmonic suffix, Alice2/cache/export
  mapping and final integration. No TCP target is moved just for mesh display.
- New previous-gap baselines and final-path checks are required; earlier
  averaged-height experiments do not prove this revised process contract.
- Ellipse/TCP deliverable verified: 61 printed TCP sections S1..S61 over 62
  reference sections; first lies on S1 within 2.68e-6 mm, last on the exact top
  within 7.0e-5 mm. All 16,499 ellipse top vertices equal their TCP positions.
  Mesh has 263,984 vertices and 263,130 faces; three builds 255/341/235 ms.
  Outer budgets {3:53,4:20,5:53,6:21} match every layer; four junction pairs
  per layer, inner counts 115..144 and width attributes 20..30 retained.
- Critical audit extension reproduced: nodal-height interpolation differed
  from actual TCP previous-section rays by 4.14 mm (7.58 mm in a failed field
  experiment). Implemented strict measureTargetHeights, actual feedback sample
  intersections/normalized-normal derivatives, final physical heights and
  relinking. Actual 16,499-target schedule measurement costs 14.16 ms and agrees
  with independent Moller-Trumbore rays within 9.45e-7 mm. No invented heights
  from plane extrapolation on final TCPs. Raw nodal tables remain guides.
- Removed the blind eight-iteration nodal correction before the real footprint
  exists. Correction uses actual TCP footprint samples; active layers, cached
  validations/factors, 32 inner steps and shared outer/movement budgets bound
  work. Reference-curve checks use chart crossings and <=1 mm chart intervals;
  this is not certification of a continuous machine trajectory/interpolation.
- Final exact-model run still FAILS the actual 6..12 +/-0.05 mm domain:
  10/32 outer iterations, 6.985 s optimizer, 33.732 s diagnostic total (includes
  extra raw extraction/JSON). Actual final targets 4.115..17.127 mm; independent
  rays agree within 4.77e-7 mm. This is a truthful measurement/runtime fix, not
  a solved fabrication case. Local correction remains OFF in normal Alice2
  loading; the exact physical height measurement and ellipse are active.
- Old outward-taper positive fixtures had genuinely unsupported robot rays
  (80/338 and 3/14 misses independently reproduced). Supported inward variants
  now cover successful printing; exact original outward cases remain negative
  support/failure-output tests. Do not loosen ray validity to make tests pass.
- Final coordinated Release build and all 26 native checks passed (26.10 s),
  including exact oblique 5 mm versus nodal 0.5 mm contrast, miss/off-surface/
  scaled-axis/parallel API cases, previous-only unequal gaps, top inclusion,
  ellipse winding/dimensions, TCP window/parity and shared-budget failures.
  Both repositories pass git diff --check. No new commits or pushes; native
  binary in build_surface_height. Packaged Python/WASM remain unrecompiled.
- Optional field initializer experiments remain generated files only. Simple
  bounded-gradient initialization did not solve actual target bounds; the
  final convex cone/ball ADMM experiment is being evaluated separately and
  must not silently replace the baseline on failure or be called a success
  from gradient proxies alone.
- Final convex experiment completed: 69/200 iterations, 83..116 ms, proxy
  6.00432..11.99988 mm, exact cap values and positive gradients. It then failed
  actual path processing because FaceTag 3 disappeared from the selected path
  on layer 58. Rejected; production field remains unchanged. Partial raw-path
  measurements from that failure are not final fabrication results.
- Final delivery state: ellipse mesh, TCP section window, truthful previous-
  surface height attributes and bounded optimizer/runtime diagnostics are
  implemented and built. The supplied warped input's complete height-domain
  correction remains unresolved; do not present this as a fully working
  6..12 mm optimizer. Normal Alice2 surface correction stays OFF. No processes
  or DLL locks remain, and no new commit/push was requested or performed.

## 2026-10-29: Publish TCP / ellipse / height-diagnostic checkpoint

- User now explicitly requests commit and push before further algorithm work.
- Scope: Toolsets TCP section indexing, elliptical profiles, exact previous-
  surface target heights, bounded correction and tests; Alice2 matching layer
  inspection, cached red out-of-domain markers and verification snapshots.
- Red markers use the configured height domain plus fabrication tolerance and
  take priority over yellow junction markers; ordinary valid targets stay black.
- Verification: final marker-enabled Release build passed all 26 native tests
  (27.84 s); both repositories pass git diff --check.
- The actual warped input still fails the full requested height domain. This
  checkpoint does not claim that optimization is solved. Normal Alice2 local
  surface correction remains OFF. Heat geodesics only initialize layer count;
  a heat/geodesic local height regulator is not implemented.
- Exclude generated builds/prototypes, packaged runtimes, the external research
  journal and unrelated webviewer changes. Publish on the existing contributor
  branches and verify local commit IDs against remote heads.

## 2026-10-29: Separate heat/geodesic-guided slicer (approved implementation)

- User approved this plan and explicitly requests implementation, independent
  computation-time cross-checks, actual TCP verification and an Alice2 build.
- Implementation status: in progress. Solver agent owns the new field/operator;
  validation agent owns complete-component handling and numerical/performance
  checks; coordinator owns SDK/Alice2 wiring, USD options and coordinated build.
- Baseline checkpoints: Toolsets c74cb29f and Alice2 32399a4; current code clean
  before this plan update. Retain build_surface_height as the executable baseline.
- Intent: a third Heat/Geodesic choice and distinct HeatGeodesicSlicer SDK mode
  (append enum value 2). Preserve both existing algorithms and reuse common tet,
  UV transport, iso extraction, fields, PrintSyn, inspection and mesh machinery
  through a narrow field-construction interface; no copied pipeline or const_cast.
- Seed: solve bottom/top heat distances on the intended side-wall domain, with
  cap boundary loops as sources; exclude unintended shortcuts through cap faces.
  Validate distance signs, denominator and mesh quality. Use q=db/(db+dt), with
  exact bottom/top values 0/1, and transfer q to all surface/Steiner vertices.
- Interior: one cached cap/side Dirichlet FEM solve extends q smoothly through
  tetrahedral interior vertices. This is a harmonic volume extension of a
  geodesic boundary field, not a claim of volumetric geodesic distances or
  millimetre-calibrated TCP gaps. Expose wall/volume seed diagnostics separately.
- First gate: produce complete layers and the complete prescribed bracing.
  Validate every raw component and required FaceTag before longest-component
  selection can discard meaningful geometry. Preserve contact meshes, width
  groups, opening parity, junction features, outer equal-count sampling, inner
  20 mm spacing and elliptical sections below the TCP. Reject invalid candidates.
- Regulation: correct a single scalar volume field, not thousands of unrelated
  mesh vertices. Keep cap values/contact geometry fixed; the geodesic wall
  field becomes a smooth soft prior so it can adjust when physical gaps need it.
  Use gradient-spacing constraints only as initialization/proxies. Actual TCP
  previous-section rays drive the physical correction and final attributes.
  Reuse sparse operators/factors; limit local field changes and recenter trust
  directions only after complete-layer/physical checks. Check zero/critical
  gradients and ordering, without treating these as a topology proof.
- Runtime proposal: one shared 32-iteration correction budget, a configurable
  10-second correction budget, at most two complete chart/field/path rebuilds
  after the initial pass, and at most one alternative whole-stack layer count
  within those budgets. No local layers, geometry deletion, clamped heights or
  silent fallback to the old surface optimizer. Report constrained/time-limited
  failures with their actual residuals and retained complete geometry.
- Physical verification: strict actual TCP-to-previous-section ray heights,
  exact min/max, unsupported rays and counts outside 6..12 mm; show configured
  fabrication tolerance separately. Check final segment interpolation explicitly
  against the chosen robot-motion assumption; identify sampled checks as such.
  Compare independent ray calculations, layer/brace/tag coverage, nonjunction
  turning P99/max and geometry deviation, not just gradient-proxy convergence.
- Controls: planar/rotated prisms, wedges, inward/outward tapers, warped contacts,
  narrow/twisted/sliver cases and branched bracing; preserve old-mode regression
  behavior. Same shared USD/hash C33E98DB..., same settings/eight threads for
  A/B comparison. Report cold/warm stage wall times and rebuild/factor counts;
  exclude parsing/export/rendering from solver times and also report total time.
- Expected files: new Toolsets HeatGeodesicSlicer header/implementation and smoke
  checks; narrow shared field hooks/operators; zTsSlicing factory/mode/settings
  and build registration; Alice2 method selector, mode-specific settings and
  inspection/validation integration. Existing heat/volume solvers and scene
  drawing APIs are reused. Packaged JS/WASM binaries remain untouched.
- Roles: solver agent reviews/implements heat/field/regulation; validation agent
  checks completeness, independent rays, quality/runtime and regressions;
  coordinator owns SDK/Alice2 mode wiring and build integration/build-agent role.
  Both agents reviewed the proposal read-only before approval; now implementing
  their assigned source surfaces. Only the coordinator starts native builds.
- After approval build a separate alice2/build_heat_geodesic using
  alice2/build_with_zspace.bat -Jobs 4 -Test with the TASK-008 Toolsets worktree,
  existing OpenUSD 26.08 SDK and build_zspace_v3 TetGen library. Deliver a
  runnable alice2/run_with_zspace.bat build_heat_geodesic and measured results.
  Success requires valid complete paths and actual physical gaps; the heat
  method's distance property alone is not acceptance.

### Implementation and measured outcome

- Implementation/build complete: separate SDK enum value 2 and Alice2
  Heat/Geodesic button, common volume inspector, USD correction controls,
  wall-only heat seed, full-boundary volume extension and scalar-field
  correction. Existing Harmonic/Topology behavior remains covered by tests.
- Correction fixes both contact caps, retains material UV transport and
  validates actual previous-section rays. All valid closed print components
  are retained; unsupported open/branched contours or missing prescribed
  faces/bracing fail explicitly. Outer per-face sampling and inner 20 mm
  sampling, junction features and TCP-aligned elliptical profiles are reused.
- Performance safeguards: one cached correction factorization; no ARAP/SDF
  reconstruction inside trial iterations; shared 32-iteration, 10-second soft
  correction budget and at most two complete feedback/count rebuilds. Reuse
  unchanged SDF caches after rejected/no-op trials. Parallel guide projection
  and active-only Jacobians retain measurements for every guide; equivalence
  tests verify unchanged physical heights, frames and active derivatives.
- Final Release build: all 30 native checks pass (31.07 s), including mm/metre
  USD import/export, multiple components and braces, rotated/tapered/warped
  contacts, independent target rays and a manufactured nonzero correction.
  The manufactured field converges in one correction iteration; repeated
  postprocessing resets its work counters. TetGen-disabled SDK: 10/10 pass.
- Same actual USD SHA-256 C33E98DB...122B5603, 20 OpenMP threads: unchanged
  Harmonic schedule takes 4.71/4.75 s and measures 5.09437..18.80829 mm.
  The final independent Heat seed takes 4.15 s, with 61 printed layers and
  63 complete components, but measures 6.82877..26.85829 mm.
- Regulated Heat runs take 23.61, 25.53 and 24.49 s excluding import/export
  diagnostics. The 10-second correction budget is checked at operation
  boundaries (observed 10.06..10.35 s); each run uses one correction
  factorization and two full rebuilds. Jacobian work drops from about
  509 ms/call to 112..256 ms/call. This is not a comparable whole-pipeline
  speedup: the budget is used for additional updates and rebuilds still cost.
- Final warm result: 64 complete printed layers, 65 components, 17,559 TCP
  targets and 256 outer junctions. Every layer retains equal per-face outer
  sampling budgets. All 192 prescribed ribs pass 3,976 probes outside trim
  slots. Independent rays hit all targets and agree with stored heights
  within 0.000001 mm. Actual TCP gaps are 6.50929..22.56836 mm: 177 outside
  exactly 6..12, or 167 outside the configured +/-0.05 mm allowance.
- Straight robot-chord check is a separate sampled diagnostic: <=1 mm
  spacing and normalized linear interpolation of final target axes,
  226,228/226,228 hits, 6.26379..22.14454 mm, 2,397 tolerated violations.
  It is not a continuous guarantee or identical to chart-remapped curves.
  The dense chart/target report has 10,782 combined validation violations;
  do not confuse that count with the 167 final TCP violations.
- Height-domain feasibility on the actual input remains UNRESOLVED. Later
  correction steps shrink and the shared time/rebuild budgets are exhausted.
  Outer nonjunction turning P99 is 12.76 degrees versus Harmonic's 7.68, so
  this method is experimental, not a verified geometry-quality improvement.
  Failed outputs keep complete best geometry for red-marker inspection and
  clear the combined fabrication/export result; no heights are clamped.
- Remaining modelling limitation: local derivatives use fixed barycentric
  supports on the current iso mesh, while trial guides are projected from
  their previous world positions to regenerated sections. These transports
  are approximately equivalent on curved/remeshed sections; their mismatch
  is an unverified possible contributor to backtracking, not a proven sole
  cause. Consistent material-UV guide transport and field-node finite-
  difference checks should precede any attempt to relax acceptance guards.
- Runnable build: alice2/run_with_zspace.bat build_heat_geodesic. Saved F1
  camera copied into the new runtime only when absent; hash matches the
  existing build. No automatic viewer launch, new commit or push performed.
  Shared core and webviewer sources and packaged JS/WASM runtimes unchanged;
  Python/WASM binding sources expose the new options but packaged bindings
  were not rebuilt. Generated benchmark evidence lives in the build's review/
  directory and is excluded from source publication.

## 2026-10-30: Harmonic uniform-height methods (proposal only)

- User requests proposed methods for the most even achievable layer heights,
  with further optimization and boundary freedom. No implementation requested
  yet. Coordinator plus solver/validation agents reviewed source read-only.
- Evidence: current gradient equalisation is a thickness proxy, interval
  scheduling is globally limited to +/-10%, and the physical correction
  objective is zero throughout the allowed band. Height correction also
  freezes each permitted displacement direction from its initial normal.
- Recommended sequence: actual-TCP uniformity objective and derivative-chain
  checks; inexpensive ordered iso scheduling/count selection; then optimize a
  coarse smooth side-wall Dirichlet trace with harmonic interior extension.
  Keep cap geometry/values fixed and reuse the interior factorization. The
  wall stays geometrically fixed while layer intersections slide on it.
- Stronger follow-on: monotone complete layer graphs in verified material
  coordinates, with compatible patches where one volume chart is invalid.
  A deformation-based field method is a larger research alternative; direct
  independent vertex optimization remains a local fallback.
- Boundary policy: exact source-wall and FaceTag-crease sliding first.
  Actual outward deformation would be a separate explicit envelope tolerance
  and coherent shared-wall deformation, not independent per-layer offsets.
- Optimize maximum and arc-length-weighted RMS deviation from nominal
  LayerSpacing (currently 8 mm) or an explicitly chosen best-fit common
  height. Treat 6..12 mm as separate final bounds; intermediate elastic slack
  stays visible. Keep supported rays, nonintersection, full layers/components,
  FaceTags, braces, junctions and final sampling as hard acceptance checks.
- Verification proposal: known uniform/nonuniform planar controls, rotation,
  tapers, warped contacts, consistent material support and field-node finite
  differences; actual TCP and sampled robot-chord gaps; P95/RMS/max uniformity,
  worst range violations, boundary drift, corner turning and pipeline time.
  Positive residual from a local solver is not proof of infeasibility.
- Runtime: coarse-to-fine controls, cached factorizations/adjoint solves,
  representative uniformity supports plus active extreme constraints; all
  guides measured at acceptance. Keep ARAP/SDF/PrintSyn out of inner steps,
  aim for one final full rebuild, and report correction/total times separately.
- If approved, likely Toolsets files: harmonic/Harmonic.cpp, Relaxation.cpp,
  PostProcess.cpp, shared settings/header and numerical tests; Alice2 settings
  and inspector displays for target height, uniformity and boundary limits.
  Reuse existing mesh/graph function sets and cached renderer/markers.
  Build with alice2/build_with_zspace.bat -Jobs 4 -Test, explicit TASK-008
  Toolsets/OpenUSD/TetGen paths as in the previous build. No build is needed
  for this read-only proposal; no behavior, geometry or settings changed.

### Clarification: algorithmic innovation, not geometric boundary pushing

- User corrected the idiom: "push the boundary" requests a substantially new
  algorithm for even layering. It does not authorize deforming the part's
  outer boundary. The preceding incremental-method menu is not the intended
  answer; retain the original shape, fixed contacts and fabrication rules.
- Coordinator/solver/validation agents developed and critiqued a research
  proposal read-only: a shared complete-layer family, initialized from both
  fixed caps, with exact normal-contact equations and a global coupled solve.
  Harmonic geometry supplies an initial family and regularity, not a height
  proxy or a fixed displacement direction.
- Candidate differentiators: compare ideal equal-height offset propagation
  from both ends; distribute its mismatch with a cap-coupled coarse update;
  represent all layers with shared smooth controls; enforce true uniformity
  over deposited ribbons/footprints; permit valid unprinted surface regions
  to accommodate smooth shape changes; solve adjacent-layer residuals
  simultaneously with a layer-direction multilevel correction.
- Explicit contact equation p_k - S_(k-1)(beta) = h*n_k uses geometry-derived
  normals and a first supported ray hit. Support coordinates are tracked
  consistently in residuals and derivatives. They cannot select a farther
  intersection, tilt normals independently, or invent deposited support.
  Explicit contacts alone are equivalent to existing physical constraints;
  the new proposal concerns shared representation and global computation.
- Closure warning: composing actual first-hit contact maps reaches the
  bottom by construction and gives no new residual. Compare predicted ideal
  constant-height transport against fixed caps, or use the fixed-cap reaction
  in the global Schur/coarse solve. Do not present a tautology as a new test.
- Exact regular constant-offset whole-sheet families require compatible
  parallel-offset caps; arbitrary caps can obstruct perfect equality. This
  does not prove the actual 6..12 mm printed-footprint problem infeasible.
  Report best achieved uniformity/slack, preserving all geometry checks.
- Falsification: 64/128-layer long-wavelength distorted planar stacks with
  known exact spacing; same objective/constraints/wall time for existing and
  proposed solvers, to isolate global coupling from an objective change.
  Then regular curved offsets, incompatible caps with dense/sparse printing,
  full moving-contact Jacobian finite differences and multiple-hit cases.
  Actual USD must retain every layer, FaceTag, brace and sampling rule, with
  independent target/chord gaps and end-to-end timing.
- Runtime design: eliminate local contact variables, solve the remaining
  sparse banded geometry system and use a cap-to-cap coarse correction.
  Reuse symbolic structure and geometry preconditioners; changing normals
  and contacts generally prevent one permanently cached numerical factor.
  Keep ARAP/SDF/path rebuilding outside inner solves. No runtime claimed yet.
- This is an original design synthesis for this repository, not established
  academic novelty or a proven solution. First implementation would be an
  isolated solver/analytic-test prototype in Toolsets, before Alice2 wiring.
  No implementation, build, benchmark or source behavior changed this turn.

## 2026-10-30: Approved joint-stack prototype and actual-geometry report

- User authorizes testing the proposed method and producing documents,
  explicitly on the actual geometry. Implementation and numerical experiments
  are approved; preserve all existing uncommitted Harmonic/Heat work.
- Roles: solver agent owns isolated BidirectionalLayerOptimizer API/core;
  validation agent owns analytic/derivative tests and independent actual
  height/completeness audits; document agent owns a new repository report;
  coordinator owns the Harmonic experiment adapter, actual USD harness,
  separate build, actual viewer capture and rendered PDF verification.
- First prototype isolates shared spatial/stack controls and a joint sparse
  contact Newton system with BOTH caps fixed. Explicit ideal forward/backward
  offset shooting is a separate proposed stage; document its implementation
  status honestly instead of claiming the entire proposal is already tested.
- Files: new Toolsets utils/BidirectionalLayerOptimizer.h and
  zSlicer/bidirectional/BidirectionalLayerOptimizer.cpp, native tests, narrow
  Harmonic layer publication helper; Alice2 zBidirectionalExperiment adapter,
  verification/bidirectional_review.cpp and opt-in validation capture hook.
  Existing UI methods remain unchanged by default.
- Use the same shared example_facetags_3-6.usda (confirm full SHA256), initial
  Harmonic geometry and layer count, current outer/inner sampling and braces.
  Preserve the nominal 8 mm and physical 6..12 mm +/-0.05 mm contracts.
  Test one 10-second/32-iteration correction budget before longer runs.
- Separate build alice2/build_bidirectional with build_with_zspace.bat -Jobs 4
  -Test, TASK-008 Toolsets, existing native OpenUSD and TetGen paths. Keep
  build_heat_geodesic and build_surface_height intact. Coordinator controls
  all builds and benchmark concurrency.
- Acceptance: analytic uniform/offset controls, actual moving-normal/contact
  derivatives, 64/128-layer coupled tests and explicit nonconvergence; fixed
  contacts, wall/crease containment, every complete layer/component/FaceTag,
  bracing and output sampling; independent TCP and sampled chord height
  distributions, corner quality, boundary drift and production/diagnostic
  timings. Failure is a reportable experiment result, never clamped success.
- Outputs: new agents/docs/bidirectional-layering-experiment.md, measured
  figures/actual Alice2 image, PDF under output/pdf, compact experiment JSON
  and reproducible commands. No commit/push or cloud publication requested.

### Priority clarified during actual-model testing

- The user's primary constraint is the surface of the final swept pipe/bead
  geometry matching the input block. Height uniformity is subordinate to this
  shape constraint. The input image illustrates the required layered wall.
- Complete slicing sheets inside the source are necessary but do not certify
  the finite-width/height elliptical loft envelope. Tilt, chart distortion,
  corners, cap placement and intrinsic bead scallops require separate checks.
- Preserve the production 16-sided TCP-top ellipse builder. Export its actual
  mesh from the saved final paths in a standalone diagnostic executable;
  independently measure outer-wall visible-envelope offsets and per-ring crest
  offsets. Keep intentional internal bracing/cap voids separate from outer-wall
  shape error. Report raw millimetres; no "almost matches" tolerance was given.
- Do not count expected scalloping as automatically acceptable, move paths
  outward to disguise underfill, loosen wall guards, or claim a hard swept-bead
  constraint is implemented. Document the additional ribbon/profile contract
  required before the solver can enforce final-envelope fidelity.

### Frozen implementation and verified numerical outcome

- Final native build passed all 32 CTests in 29.62 seconds, including the
  moving-normal Jacobian and strengthened U-notch full-face crossing case.
  The benchmark is a separate manual target, excluded from CTest.
- The actual tagged input SHA256 is
  C33E98DBF1E0753EAE1C3CFDC4E1FA8CB5EA3985EE947F03F8187510122B5603.
  All final methods retain 62 complete sections / 61 TCP layers, 62 path
  components, 244 outer junctions, required FaceTags, fixed outer budgets,
  183 prescribed braces and unchanged cap geometry/connectivity.
- Three sequential 20-thread runs per method: median production pipeline
  4.539 s for the complete-component Harmonic schedule; 15.316 s joint;
  14.095 s matched temporal-block ablation. Import/diagnostics are separate.
- Independent full TCP audit: baseline 5.094367..18.808290 mm and joint
  5.095378..18.806113 mm; both still have 195 violations of 6..12 +/-0.05 mm.
  Joint arc-weighted RMS to the authored 8 mm changes 1.965476 to 1.965137 mm,
  a negligible 0.0173 percent improvement. No actual-model success claimed.
- The final joint candidate accepts three small updates, then rejects a
  self-intersecting trial; the matched block method rejects a UV-folded trial.
  A separate facet-aware support correction preserves connected planar source
  patch/crease identity even within one semantic FaceTag. Guards stay strict.
- Matched 64/128-layer analytic controls recover representable equal spacing
  in one joint iteration versus remaining ~1.1 mm RMS after 12 block steps.
  This isolates coupling, not a comparison against the legacy optimizer.
- Actual Alice2 F1 path and native pipe screenshots and measured plots are
  captured under agents/docs/images/. Diagnostic production ellipse exports
  are created by alice2_bidirectional_printmesh_review and kept in the build.
- This is a shared-control coupled-Newton prototype. Ideal two-ended shooting,
  adaptive atlas/remeshing, multilevel solves and a hard final swept-envelope
  constraint remain unimplemented research stages. No commits or pushes.
- Added the primary fabrication-shape audit using the actual native 16-sided
  ellipse lofts, 5,000 deterministic area-weighted outer-wall probes and 288
  corner-bisector probes per method. All three AABB ray results match 24
  independent brute-force rays to ~1e-13 mm; native profile tops match TCPs
  exactly. Source visibility is checked; caps/openings and unhit probes are
  explicitly reported rather than silently discarded.
- Joint native crest-to-local-wall-plane RMS is 1.107617 mm, with extrema
  -7.864039..+3.140586 mm. These are sampled diagnostics, not a continuous
  surface certificate or an accepted tolerance. Visible wall rays include
  18 misses versus 17 at baseline. Paired P95 absolute offset change is
  0.109611 mm, but worst worsening is 22.312806 mm: an outer-bead top/neck
  first hit switches to an internal bead at the same layer. Its full cause
  remains undiagnosed. No blanket final-shape preservation claim is valid.
- Documentation records that the 2D half-width offset and tangent-based ellipse
  frame can bias physical wall/corner crests. The next solver must fit the
  actual profile/outer-wall support first, with explicit acceptance tolerance,
  and optimize height within it. It cannot treat intrinsic scallops as an
  automatic exception to the user's primary surface-fidelity requirement.

## 2026-10-30: Height-band optimization and rectangular print meshes

- User explicitly changes priority: optimize actual TCP gaps to 6..12 mm now;
  defer a hard swept-bead-envelope constraint. Keep the source geometry,
  complete layers, bracing, sampling rules and physical fabrication normals.
- Restore rectangular profiles, retaining the current TCP-at-top placement,
  full width, height below the TCP, chord-based corner tangent and caps.
- Solver role: replace the stalled fixed-triangulation correction with a
  band-first method that can make admissible progress; examine volumetric
  field correction/re-extraction with true final-TCP feedback and cached solves.
  Validation role: diagnose actual violations and independently check every
  regenerated target and path chord, completeness, caps and prescribed bracing.
  Timing role: inspect redundant work; coordinator owns profile changes,
  application integration, all builds and sequential runtime measurements.
- Use unchanged example_facetags_3-6.usda and its recorded SHA256, current
  imported settings, exact previous-section normal-ray heights, 6..12 mm and
  the existing separate 0.05 mm numerical allowance. Never clamp attributes or
  remove bad targets to claim convergence.
- Start from the existing isolated build_bidirectional runtime. Use native
  build_with_zspace.bat -Jobs 4 -Test, TASK-008 Toolsets and existing SDK paths.
  Keep prior measured ellipse report as historical evidence; no PDF update is
  requested. Build a runnable Alice2 method and repeat actual-model timings.
- No commit/push requested. Work is explicitly authorized to proceed now.
- User asked whether the method was already proven; clarified the previous
  joint-stack experiment failed and the new field method was untested. User
  then explicitly confirmed "ok implement". No convergence claim is implied.
- Restored the common rectangular loft below TCPs, updated dimensional,
  orientation, winding/cap and stack tests, and wired a separate Height Band
  Alice2 button plus actual-model verification runner. Native build now passes
  all 34 checks, including complete field/material-UV/normal/ray derivatives.
- First actual field run exposed the legacy postprocessor's inclusion of
  discarded/unprinted SDF intervals. The new method now constrains actual TCP
  targets; legacy methods keep their prior footprint validation. Straight 3D
  robot chords are audited separately, never snapped to a surface to claim a
  check of the true robot trajectory.
- Endpoint-only first run retains 64 TCP layers/65 components after a permitted
  layer-count fallback: 242 tolerated target violations, 5.482686..18.328902 mm,
  21.590 s full pipeline including rectangular mesh. Much of this gain comes
  from the count fallback; the fixed-count field solve has not converged.
  Independent checks confirm all target/chord hits, preserved caps/FaceTags,
  bracing and sampling, with unchanged cap geometry. No success claimed.
- Next measured optimization: replace tiny global fractions caused by a few
  UV/tetrahedron constraints with an active inequality-constrained field step;
  keep physical validity checks and balance both low/high bound constraints.
  Reduce rejected trials, skip unused contact-query work and verify again on
  the unchanged actual geometry. Coordinator controls every build/benchmark.
- Field correction now includes the full cap-restricted squared-Laplacian
  step energy and active tetrahedral/UV inequalities. A first independent
  actual-input success preserves 61 TCP layers and 183 braces: all 16,817
  targets have 5.951353..12.028938 mm gaps, zero violations of 6..12 +/-0.05.
  Straight 3D chord probes still have 160 violations, 4.026736..12.157806 mm;
  endpoint success is not a continuous robot-motion certificate.
- The successful full pipeline initially costs 41.393 s. Auxiliary-guide
  compaction reduces guide queries but loses regenerated-target convergence
  and was reverted. Preserve full training coverage. Optimize exact strict
  triangle lookup and remove per-ray/UV heap stacks instead, then remeasure.
- Add a method-specific automatic movement budget (8*maximum height) for
  field re-extraction, preserving any positive authored MaxDisplacement and
  the legacy 2*maximum budget for other methods. No source USD changes.
- Final actual-target polish now gives default-method convergence on all three
  sequential actual-model runs: 32.395 / 32.592 / 40.886 s full pipeline, zero
  TCP targets outside 6..12 +/-0.05 mm. All retain 61 printed layers; target
  counts vary 16,729..16,755 as shared time quotas change accepted geometry.
- Final native build passes 34/34 tests in 22.39 s. Strict mapping acceleration
  retains exhaustive containment/overlap/tie semantics; per-query UV/ray stack
  allocations removed. Optimized unchanged baseline takes 3.202 s, with its
  original 341 tolerated violations and identical 5.725834..20.335543 mm range.
- Independent median-run audit confirms all 16,729 TCP rays and zero tolerated
  violations, 244 junctions, fixed outer budgets, all 183 braces/3,688 probes,
  fixed-cap connectivity and zero cap drift. True straight-chord probes still
  have 354 tolerated violations, 4.381327..12.181226 mm; continuous-motion and
  swept-envelope compliance remain unclaimed. Details: height-band-slicer.md.
- Actual Alice2 default run also reaches zero tolerated TCP violations with
  rectangular mesh. The optional diagnostic USD export rejects multiple path
  components under the existing single-connected-curve exporter restriction;
  retaining components remains intentional. Re-run native screenshot without
  that optional export. Do not broaden this height task into exporter changes.
- Native Alice2 F1 verification completed at 2400x1600 with rectangular lofts;
  GUI run has 61 layers, zero tolerated TCP violations, 5.95424..12.0353 mm,
  32.825 s. Screenshot preserved as height-band-rectangular-alice2.png.
- Exact JSON equality against the pre-acceleration baseline confirms unchanged
  sections, 2D paths, 3D paths including all target attributes, source mesh and
  mapped bracing. Recorded band-baseline-parity.json; all comparisons true.
- Implementation, three default production runs, independent audit, all 34
  native checks and real viewer validation are complete. No commit/push.

## 2026-10-30: Research before further slicer changes

- User requests a literature review of volumetric parameterization and isosurface
  extraction, then a recommendation for this workflow. Research and explanation
  only; no solver, viewer, USD, build or runtime changes authorized in this step.
- Coordinator compares primary papers and official implementation documentation
  against the actual Harmonic/Height Band pipeline, source-wall fidelity,
  smoothness, physical TCP gaps, complete layers/bracing and runtime.
- Deliver a cited summary that separates established results, adaptation ideas,
  local implementation facts and untested recommendations. No build required.
- Research completed against primary papers/author pages: Harmonic sweep
  counterexamples (2026), Heat Method/geodesic volume slicing, CurviSlicer,
  S3-Slicer, Lau's B-spline scalar-field thesis (2024), Neural Slicer and
  AtomSlicer (2026), plus official CGAL isosurfacing documentation.
- Recommended investigation: boundary-constrained smooth scalar layer phase,
  Harmonic/heat initialization, stable validated material charts, final-layer
  normal/curvature quality and finite actual TCP/chord checks. Evaluate reduced
  cubic B-spline controls on the existing boundary-conforming volume before
  considering a complete volumetric-map or AtomSlicer replacement.
- Distinguish local gradient-based spacing estimates from finite robot normal
  gaps; local orientation/Jacobian tests from global bijectivity; boundary point
  incidence from printed bead-envelope fidelity. Complete-layer/bracing and
  tagged sampling contracts rule out unexamined partial-layer adaptations.
- Extraction recommendation: retain current marching tetrahedra as a reference;
  resolve smooth-field sampling with adaptive refinement/error checks. TMC is
  relevant for a future regular-grid domain; dual contouring is not a smoothness
  fix. Literature does not establish 6..12mm feasibility or runtime on this input.
- Summary delivered in chat; no code, USD, runtime or build changes. Only this
  research log was updated. No new benchmarks or implementation in this step.

## 2026-11-12: One-click stereotomy batch pattern viewer

- User intent: compute all twelve stereotomy blocks in Alice2 with one click,
  apply the blue-driven alternating pattern with matched sharp-feature counts,
  and show all input blocks and resulting paths together.
- Participating agents: root owns pattern computation/data; native_section_export
  owns isolated Alice2 sketch, integration and build verification; topology_advice
  owns sharp-feature correspondence analysis.
- New source: `alice2/userSrc/zspace/sketch_stereotomy_batch_pattern.cpp`, guarded
  by `ALICE2_BATCH_PATTERN_SKETCH` so ordinary builds retain their active sketch.
- Isolated runtime/build outputs: viewer `exports/sterotomy/native/batch_pattern/`.
  Preserve existing Alice2 source modifications, runtime binaries and camera files.
- Build: isolated `build.bat` compiles the new sketch with the existing Alice2
  flags and relinks its object in place of the slicer sketch into a new executable.
- Acceptance: twelve input blocks load; one UI command starts fresh native
  computations asynchronously; resulting patterned paths/targets/features display
  together; failed computation preserves previous display and reports failure;
  real Alice2 launch/compute/render verification completes.
- Reusable backend sources: `alice2/scripts/stereotomy/compute_batch_pattern.py`
  and `alice2/scripts/stereotomy/pattern_geometry.py` (root-owned).
- Verified: isolated compile/link passed; real Alice2 command reran all twelve
  native pipelines and rendered 369 layer loops / 54,930 targets. The UI remained
  responsive (~61 FPS) during the run. Exactly one computation was dispatched.
  An invalid-pattern run retained the prior preview and displayed explicit failure.
- UI reports provisional top-boundary coverage for blocks 04, 09 and 10.
- Final successful run: `results/run_1794497395195`; actual application screenshot:
  `src/screenshots/screenshot_20261112_153019_837.png` in the isolated package.
- Status: complete; source/user binaries preserved; no commit or push.

## 2026-11-12: Export combined patterned USD from Alice2

- User correction: export USD as before; do not implement G-code export.
- Add Export USD / E to the isolated batch sketch. Save the last successful
  combined USDA through a native Save dialog with overwrite confirmation.
- Preserve bytes and metadata, stage the copy beside its destination and replace
  atomically; report unavailable output or save failure without recomputation.
- Validation passed: isolated rebuild; actual app recomputed 12 blocks / 369 loops
  / 54,930 targets, exported USDA using the production save routine, and exported
  SHA-256 matched the combined source byte-for-byte. Save dialog uses native
  overwrite confirmation; dialog interaction itself was not automated.
- New runtime is `alice2_export.exe`; the launcher was updated while preserving
  the locked prior `alice2.exe`. No user application was terminated.
- Successful run: `results/run_1794497742772`; screenshot
  `src/screenshots/screenshot_20261112_153608_292.png`.

## 2026-11-12: Display both input and pattern meshes

- User requests both meshes visible. Added separate default-on Pattern mesh
  toggle alongside Input blocks, keeping native RGB vertex colors at 35% opacity
  so inset paths and block wireframes remain visible. No geometry transforms are
  guessed in the viewer: backend supplies aligned Z-up millimetre coordinates.
- Root owns patternMesh display JSON (points/counts/indices/colors); sketch
  validates color counts and preserves the preview mesh if older output lacks it.
- Verified isolated build and actual application render with both meshes visible:
  7,152 pattern vertices/colors, 12 block meshes, 369 loops, 54,930 targets.
  Fresh compute and USD export succeeded; exported bytes match the combined USD.
- Final run `results/run_1794497844369`; screenshot
  `src/screenshots/screenshot_20261112_153748_956.png`; launcher starts the new
  `alice2_export.exe`, preserving the prior executable. No commit/push.

## 2026-11-12: Native computational stereotomy pipeline

- User intent: optimize runtime and bring stereotomy, slicing and pattern into
  the computational framework. Root and specialist agents own reusable toolsets
  modules; native_section_export owns Alice2 integration and build verification.
- Replace subprocess/Python launch with asynchronous in-process runBatch typed
  API. Transfer display data in memory, retain progress/cancellation and last
  successful export. Add explicit CMake option and source wiring.
- Preserve unrelated dirty sources, existing binaries and output artifacts.
- Required verification: isolated native app build, standard build_with_zspace.bat
  in a separate build directory, timing comparison, geometry parity and actual
  render/export checks.
- Completed: typed in-process BatchPipeline integration, background progress and
  cancellation, memory display transfer, native export and dual-mesh display.
- Alice2 files changed: batch sketch, CMakeLists.txt option/source wiring,
  scripts/build-modern.ps1 -StereotomyBatch/-StereotomyFrameworkDir switches.
- Matching task-008 toolsets worktree: only openLoopAtStart in
  src/zToolsets/fabrication/slicing/printsyn/zPrintSyn.cpp changed, retaining the
  zero-gap closing edge and duplicating corresponding endpoint metadata.
- Required standard build passed with -Jobs 1 into build_stereotomy_native.
  Parallel MSBuild worker startup stalled in this environment; serial succeeded.
- Coherent standard executable/DLL package: viewer exports/sterotomy/native/
  batch_framework. Familiar batch_pattern launcher redirects to this package.
  Live config reads original UNC stereotomy/pattern meshes; source files unchanged.
- Actual native runs: 12 blocks / 369 loops / 54,930 targets, 6.398 / 4.905 / 4.419
  seconds versus previous Python21.244 seconds. Median4.905s, approximately4.33x.
  Independent root audit: all feature/span/color IDs exact; max point error
  5.46e-12 mm. Missing input preserved preview; export matched source bytes.
- Status: complete. Existing binaries/user edits preserved; no commit or push.

## 2026-11-12: Native stereotomy and batch acceleration

- User requests shorter computation time and the entire pipeline, including
  stereotomy, inside the computational framework. Proceed with requested work.
- Root owns native pipeline orchestration/IO; stereotomy_native owns red-boundary
  splitting/closure; topology_advice owns native feature sampling/color index;
  native_section_export owns Alice2 integration and build verification.
- Add reusable toolsets fabrication modules; Alice2 calls them in process on its
  worker. Preserve source meshes, prior binaries, all existing dirty changes.
- Eliminate Python runtime and per-block subprocess/intermediate file round trips;
  reuse topology sections from the same slicer and exact indexed vertex lookup.
- Validate raw mesh -> 12 closed blocks, placement, feature/sample correspondence,
  single closed outer loops, blue displacement/parity and existing review flags.
- Compare native timings and geometry to the previous full batch, verify clean
  build and actual Alice2 compute/display/export. No commit or push.
- Status: implementation in progress.
- Completed native framework pipeline: static colored USDA ingestion, red-joint
  stereotomy/closed caps/placement, native topology/outer paths, matched sharp
  features, exact KD-tree blue lookup, parity displacement, mesh/path display,
  generated block meshes and combined/individual USD exports. No Python or
  child-process dependency remains in the application computation.
- Preserve the reference feature-column coordinate convention with a cheap
  in-process topology-only pass. Reusing Y-up section arrays directly changed
  the zero-area terminal-cap ordering; the exact reference pass avoids this
  without a second field/path solve or intermediate-file round trip.
- Native stereotomy matches all12 oriented block face sets/caps/anchors, max
  coordinate difference9e-14m. Pattern module standalone tests pass; exact KD
  audit matches all54930 nearest IDs and colors. New tests registered in CMake.
- Full independent regression: all12 blocks,369 loops,54930 targets, feature
  indices/span counts/review flags/placement unchanged. Maximum target position
  difference5.46e-12mm; all nearest-vertex IDs and blue values identical.
- Required standard build_with_zspace.bat -StereotomyBatch succeeded with the
  matching slicer checkout and Jobs1. Scoped zero-seam fix now lives in that
  checkout's PrintSyn source rather than relying on a patched binary alone.
  Viewer pre-change npm run build also passed. Existing unrelated edits retained.
- Coherent standard-built runtime: viewer exports/sterotomy/native/batch_framework.
  Three runs6.398,4.905,4.419seconds vs previous21.244seconds; median4.33x speedup.
  All three combined USD SHA-256 hashes identical. Actual app display and export
  verified. Independent report in results/run_1794499115201/regression_audit.json.
- Existing batch_pattern/Launch all blocks.cmd redirects to this new runtime;
  old executables preserved. Final config reads the original live network meshes;
  their SHA-256 hashes were checked equal to the validated snapshots. No shared
  mesh or delivery files modified, and no commit or push.
- Status: implementation/build/geometry validation complete.

## 2026-11-12: Pin sharp feature targets
- User requests no offset at feature points. Root updates native pattern math
  and focused test; native_section_export owns incremental build/package check.
- Set displacement to zero at block-wide FeatureIndices; retain target indexing,
  sampling counts, blue lookup, non-feature parity and all placement metadata.
- Verify every feature equals base point and all non-features match previous
  computed paths; rebuild Alice2 and verify actual computation/USD export.
- Follow-up user requests independent stereotomy/pattern mesh toggles. Add raw
  source stereotomy colored mesh to native display data (same near-origin frame),
  a separate Stereotomy mesh toggle, and retain Input blocks/Pattern mesh toggles.
- Fixed-feature audit passed:1587 pinned feature targets;53343 non-features
  unchanged; exported USD feature locations independently verified.
- Completed: standard build and pattern smoke tests passed. Actual app compute/
  USD export passed12 blocks/369 layers/54930 targets. Independent toggles tested
  with red stereotomy-only and blue pattern-only screenshots. Both original7152
  vertex meshes retain exact colors/connectivity and aligned placement.
- Final run batch_framework/results/run_1794499598566 took5.438seconds. Its USD
  bytes match the audited feature-fixed output. Preview contains both source
  meshes; familiar launcher now opens alice2_stereotomy.exe. Prior executables
  retained, live inputs restored, no commit/push or shared source changes.

## 2026-11-12: Patterned print meshes
- User requests print meshes as well. Generate per-block bead geometry from the
  final patterned closed paths through the existing native buildPrintMesh API.
- topology_advice owns native pipeline metadata transfer/mesh generation/USD;
  native_section_export owns display toggle/build/package; root audits outputs.
- Preserve all paths, pinned features, source meshes and placement metadata.
  Transfer native print widths/heights/normals to corresponding resampled points;
  do not substitute wall outward vectors for printing normals.
- Validate closed finite mesh topology, bead attributes, unchanged path arrays,
  aligned display and USD meshes; run standard build and actual Alice2 export.
- Backend complete through native buildPrintMesh, using interpolated native print
  normals/widths/heights at undisplaced base targets. Original path arrays remain
  exactly unchanged. Combined/per-block USD now include Mesh PrintMesh.
- Standard build and existing matching-worktree PrintMesh smoke passed. Actual
  batch run_1794500145123 completed12 print meshes in7.288seconds (mesh step0.420s).
- Root independent audit passed219720 vertices/219720 quads: finite nondegenerate
  closed oriented topology, native metadata interpolation, centered width and
  below-TCP height, display/USD alignment, unchanged paths and pinned features.
  Report: batch_framework/results/run_1794500145123/print_mesh_independent_audit.json.
- Final package preserves existing processes/binaries and adds a new executable;
  same launcher and live read-only inputs retained. No commit or push.

## 2026-11-12: Rhino colored-mesh USDA preparation script
- User requests a Rhino script to prepare required USDA inputs. Add standalone
  Rhino Python exporter with Stereotomy and Pattern roles, native vertex colors,
  optional joint-curve red marking on an export copy, document unit conversion,
  explicit axis metadata, topology/color preflight and safe staged saves.
- Preserve source document objects and coordinates. Exact coincident seam welds
  may merge only agreeing colors; reject conflicts/degenerate topology.
- Root owns script and deterministic export tests. Verify against existing source
  mesh data and native input contract; Rhino bridges currently unavailable, so
  report any live UI verification limitation. No C++ or app rebuild necessary.
- Completed standalone script and usage note; four deterministic exporter tests
  passed (units/color semantics, seam handling, invalid geometry, atomic saves).
- Existing original meshes round-tripped through Rhino-style Z-up millimetres
  and byte vertex colors, then exported Z-up metres by the script. Current native
  app consumed the files successfully:12 blocks/369 loops/54930 targets/12 print
  meshes, USD export verified. Point difference <1.57e-7mm; nearest IDs unchanged.
- Local RhinoCommon XML confirms UI/geometry APIs. Live UI test unavailable:
  Rhino router's stale session was unresponsive and replacement launch was denied
  by its process host; the alternative Rhino8 bridge was not running.
- Source files: alice2/scripts/rhino_prepare_pattern_inputs.py,
  alice2/scripts/Rhino_Alice2_inputs.txt,
  alice2/verification/test_rhino_prepare_inputs.py. No model or production input
  files modified. No C++ rebuild needed, no commit/push.

## 2026-11-12: Rhino unit enum compatibility fix
- User reports UnitSystem has no attribute None. Replaced reserved enum-member
  lookup with selected-value name validation; ordinary UnitScale conversion remains.
- Regression test uses a Rhino API stub with no None member and checks millimetres,
  None/None_/qualified None_, Unset and CustomUnits. All5 exporter tests pass.
- Same script path updated; no model or export files changed.

## 2026-11-12: Load and validate new Rhino-exported inputs
- User provides sterotomy_test.usda, patterns_test1.usda, patterns_test2.usda
  and requests input loading/compatibility check. Root inspected read-only local
  copies:19906vertices/19904quads, closed oriented topology, matching Z-upmetre
  bounds and valid normalized vertex colors. Source has18 red regions.
- native_section_export owns independent file choosers/persisted selection,
  variable-count title and actual native runs/build. stereotomy_native investigates
  existing terminalcap handling for two one-joint-loop regions. Root audits
  files, pipeline and outputs. No source mesh edits or exporter changes inferred.
- Keep original12-block geometry parity; test both new pattern variants; preserve
  all current dirty work, outputs and running user processes. No commit/push.
- Completed independent stereotomy/pattern file choosers, atomic saved selection,
  raw input previews and variable block counts. Exporter format is already valid.
- Terminalcap classification preserves160sourcefaces/64boundaryedges at each
  terminal, including reversed coplanar faces; accurate reviewReason retained.
  Native regression tests pass; original12preparation exactJSONparity retained.
- Final app tests both new variants:18blocks retained,17sliced/printmeshes,
 545loops/75986targets. Block17 chart mapping is ambiguous on layers22/23;
  preserve exact block with explicit failed flag and omit its paths/printmesh,
  continue otherblocks. Caps15/18 remain flagged for reversedsourcefaces.
- Independent audits pass both variants: nearestblue (bruteforce), staggerparity,
  3222pinnedfeaturetargets, consistent span counts,19011changedtargets between
  patterns. All17printmeshes each303944vertices/quads are finite,nondegenerate,
  closed,oriented; native dimensions/interpolation and USD/display agree.
- Original12 full regression passes369loops/54930targets/12printmeshes with
  exact unchanged pathdata and219720verifiedmeshvertices/quads.
- New pair runs:user_input_test/results/run_1794510487106 and1794510502882;
  timings9.166/10.551seconds. Audit JSONs retained in generatedrunfolders.

## 2026-11-12: Separate layer height and resampling controls
- User confirms targetspacing is resampling and requests printheightspacing as
  an Alice2 parameter. native_section_export owns sketch/UI/build/package:
  add layerheight default20mm, pass to nativeBatchRequest (already supported),
  distinguish Resamplelength label, persistsettings, remove hardcoded20status.
- Verify isolated20mm and30mm actual runs, requestvalues and changedlayercounts;
  preserve liveinputs, previousexecutables and existinggeometryreviewflags.
- Root verifies native pipeline already uses request.layerHeightMm for both main
  slicer and feature-reference pass. No slicer mathematics change required.
## 2026-11-12: Continue stagger across shared block joints
- User requests opposite offsets between adjacentblocks' endpointlayers;
  confirmed explicitly, keeping sharpfeaturepoints fixed. Need native shared
  sourceedge correspondence, aligned sampling and phaseconstraint solving.
- stereotomy_native adds sourceID/boundary provenance only; topology_advice owns
  Pattern joint harmonization/phase API and tests; root owns two-phase native
  pipeline integration; native_section_export owns UI/build/package verification.
- Preserve independently alternating targets/layers; never resolve contradictory
  jointconstraints through arbitrarypoint flips. Report unresolved/failingjoins
  explicitly, retaining exactsourcegeometry and prior reviewdecisions.
- Layercontrol completed and packaged:20/30mm requests verified independently;
  resampling remains separate. Latestbuild includes bothcontrols.
- User approved phase restarts at fixedcorners, then fixing corresponding
  alignmentpoints in neighboringblocks. Native sharedspanGF2solver now supports
  those choices explicitly; originalsharpcoordinates remain unchanged.
- Block17 diagnosis: overlapping flattened latechart gives three validtriangle
  interiors atonequery; opposite-cap traversal passes strictmapping. Controlled
  retry changes onlytags/anchor/jointdirection, keepsvertices/faces exact, and
  records slicingDirectionReversed. All18blockmeshes equalitychecked.
- Final2patterns x2heights passed:20mm569loops/131774targets;30mm383loops/89008targets;
  all18blocks/printmeshes, all20jointpairs verified, no unresolvedjoints.
  Independentchecks verify3540/3548movablejointtargetpairs opposite, everylayer
  flips, allphasechanges onlyatfixedfeatures, and originalcorners retained.
- Nativepatternsmoketests pass (includingrotation,reversal,solvable/contradictory
  cycles andsharedpinpropagation). Printmesh audits pass527096vertices/quads at
 20mm and356032 at30mm, finite/nondegenerate/closed/oriented andUSDalignment.
- Original12stillcomputes all12, withsixexplicitjointcorrespondencereviewflags
  aroundpreviousirregularfork/cropregions; no falsecompleteclaim foroldsource.
- Packaged alice2_shared_joints.exe behindsameLauncher, preservedliveinputs and
  previousbinaries. SHA e11945d60b54a5a307589bbf76798a786e7400aee9ba0149cf08a1d28b7e5030.
  README/joint_stagger_provenance.json recordresults. No commit/push/sourcefilewrites.
- Final packaged liveUNC-input smoke passed18blocks/569loops/18printmeshes and
  all20jointcontinuitychecks in13.068seconds; USDexporthash matchescomputedfile.
  Run batch_framework/results/run_1794514092651. Restrictedprocess couldnotread
  UNC; rerun withapprovedshared-fileaccess passed. No inputmeshmodifications.

## 2026-11-12: Editable normalized-blue response curve
- User requests graph-style nonlinear remap from screenshot. Optionalquestion
  offered draggablecontrols vs strength; defaultdraggablechosenafteropportunity
  toreply. Add native monotonecubicBezier graph x-inversion beforeamplitude.
- Root owns Pattern/API/pipeline/raw+remappedmetadata/tests; native_section_export
  owns reusableeditor/sketch/build/package. Preserveexistingjoints, pinnedpoints,
  layercontrols andsourcegeometry. NativeAPIdefaultdisabled preservescallers;
  appdefaultenabledreferencecurve approximateimage(P1=.98,0;P2=.68,1).
- GUI enables/disables, drags2handles, resetsLinear/ReferenceS, persists onCompute.
  Tests verifyendpoint/monotonic/bounded/analyticBezier/linear/invalidcontrols.
- Completed nativeColorRemap and reusable zColorCurveEditor with draggable
  controlpoints, enabletoggle, Linear/ReferenceS resets andpersistedsettings.
- Standardreleasebuild/editorinteractiontests/nativepatternsmoketestsPASS.
  Color tests cover graphx-inversion, endpoints,monotonicrange,analytic
  smoothstep,linearidentity andinvalidcontrols. Testplacement bugfoundduring
  compile wasfixed; freshunique remap_smoke.exe20:32:59 ranPASS.
- Actualenabled/disabled runs:18blocks569loops131774targets18printmeshes,
  all20jointchecks verified. Native colorstage~0.047sec enabled vs0.044disabled.
  IndependentpolynomialrootauditPASS:13659targetschanged;rawblue/basegeometry/
  normals/nearestIDs/phases unchanged;allfixedpoints remainfixed.
- Blue .250980392 maps .0264476905; .501960784 maps .1385825577;0/1 preserved.
  Disabledcurve exactlyreproduces previouspaths for all18blocks.
- Nativeprintmesh independentaudit527096vertices/quadsPASS:finite,closed,
  oriented,nondegenerate,nativedimensions andUSD/displayagreement.
- Packagedalice2_color_curve.exe withsameLauncher, preservedpreviousbinaries,
  liveinputpaths and20/20/10settings, backedupconfig thenenabledreferencecurve.
  Reports in native/color_remap_test/results/run_1794515333972(enabled) and
  run_1794515354943(disabled). No commit/push orinputmeshchanges.

## 2026-11-12: User clarification replaces editable graph with squared blue
- User answered optionalchoice: 'just make function that grow slow when closer
  to0, and faster at closer to1'. This supersedes the provisionalBeziereditor.
- Currentimplementation nowfixed factor=clamp(blue,0,1)^2, appliedbefore amplitude;
  no curveeditor or controlpoints. Appalwaysenables squaredresponse; nativeAPI
  retainsdisabledidentity onlyforcompatibility/regression. USD records square.
- Removedourneweditorhelper/UI, retainednative raw/remappedfactor auditing.
  Freshnative tests cover .25->.0625,.5->.25,.75->.5625,endpoints,clamp andNaN.
- Final squaredresponse actualapp run1794515732181 passed18blocks/569loops/
  131774targets/18meshes, all20sharedjoints verified in10.1seconds.
- Independentaudit confirms remappedfactor exactlyrawblue² at everytarget;
  13659offsettargetschanged versuslinear whilegeometry,nearestvertexIDs,
  phasefields andall6117fixedtargets remainunchanged. All3540movablejointpairs
  retainoppositesigns. Freshnative unit tests andstandardbuild passed.
## 2026-11-12: Trial tangent-cross-world-Z offset direction
- User requests directions tangent cross unitZ. Nativepipeline isY-up, so worldZ
  must be expressed as(0,1,0) there. Enableoptionalfixed-axis mode; retainprevious
  mode for othercallers andpreviousbinary. No progression/outward sign correction
  in trial: use exact normalized tangent cross axis.
- native_section_export ownsimplementation/build/tests/package; root independently
  inspectedcurrenttargets: nozero crossproduct, smallest2.88e-7 at17layer23target125
  withblue0(noactualoffset). Offsets must leaveworldheight unchanged.
- Joint phase constraints must account for counter-directed tangent frames;
  finalmatchedpair directiondots andactualdisplacementdots will be audited.
  Mixedunsupportedspan relation must be explicitlyflagged, neverfalselyverified.
- Trial nativebuild/unitchecks and actual18blockrun PASS:run1794516393363,
  569loops/131774targets/18printmeshes,13.5seconds. Rootindependent directionaudit
  confirms exactnormalized TcrossworldZforalltargets, zeroheightmovement,
  blue²/pinnedpoints preserved.17of20sharedjoints verified usingphysicalvector
  opposition(3079movablematches,497nonzeropairs).
- Threeforkpairs09/16,11/12,14/17 have directionrelation changeswithinsharedspans.
  They remainexplicitreview; noextraanchorsorunapprovedphaseexceptions added.
  Useraskedtrial, so packagednewalice2_tangent_z.exe behindsameLauncher with
  previousalice2_blue_squared.exe retained. README/provenance documentlimits.


### 13 November 2026 — direct topology paths and corner bead joins
- [x] User-authorized removal of SDF inset: BatchPipeline uses native basic structure/slice polygons, including section0; average counts, stable columns, linear blue, pinned features and aligned joints preserved.
- [x] Native section vertex normals are oriented by column progression. Audited degeneracy recovery uses section area normal, then projected local progression; real19 run needed6 section-area recoveries and0 progression recoveries.
- [x] Added opt-in CornerPrintMesh.h + focused smoke tests. Unit-edge miter, real bevel, strictly bounded collinear mesh consolidation; local overlapping capped-run/wedge fallback explicitly audited. Legacy generic builder and DLL behavior unchanged.
- [x] Standard zSpace Alice2 build passed. Real19 geometry at amplitude20:667loops/103678targets/19meshes/21joints. Prior18 at amplitude10:665loops/103402targets/18meshes/20joints. Source polygon distance <=5.08e-13mm; fixed targets preserved. Both mesh audits closed/oriented/nondegenerate; USD export hashes match.
- [x] Actual corner before/after geometry plot confirms backward shoulders removed at2/5/8/16. Current19 meshes457800vertices/434146faces;7900 local splitcorners reported. Envelope is not a fused solid; whole-solid self-intersection is not certified.
- [x] Packaged alice2_topology_paths.exe behind existing Launch all blocks.cmd; previous binaries retained, user config byte-preserved (height20/resample20/amplitude20 and live prepared inputs). README/provenance/preview updated.
Files: toolsets BatchPipeline.cpp, new CornerPrintMesh.h and zspace_toolsets_corner_print_mesh.cpp; Alice2 sketch_stereotomy_batch_pattern.cpp status label. Generated evidence: webviewer exports/sterotomy/native/direct_topology_test and corner_mesh_test. No commits/push or source geometry edits.


### 13 November 2026 — restore blue-squared response on topology paths
- [x] User-authorized narrow app change: request.colorRemap.Enabled=true; config/UI/export identify square response. Topology contours, corner mesh algorithms, average spacing and source inputs preserved. Latest saved user settings20/20/10 retained (user changed amplitude during verification); actual validation used20/20/20.
- [x] Standard build passed. Actual19 run1794571573411:667 loops/103678targets/19meshes/21verified joints.12,629 targets changed;4,634 fixed targets unchanged. Exact base/source polygons, phases, features, directions and nearest IDs retained; magnitudes20*blue^2.
- [x] Mesh audit passed19 closed/oriented/nondegenerate meshes,446380vertices. Export USD hash matches combined output. Screenshot confirms blue-squared UI.
- [x] Existing launcher now uses unique alice2_topology_blue_squared.exe; previous binaries kept, config backup saved, only response semantics changed. README/preview/provenance updated. No source geometry edits or commits.


### 16 November 2026 — shelf-compatible USD clipboard
- [x] Inspected referenced Blender/Rhino/Maya shelf sources: plain USDA clipboard protocol. Added explicit Paste stereotomy USD, Paste pattern USD, Copy computed USD actions; saves incoming originals and before-copy text backups. Copy uses latest successful displayed output only.
- [x] New native OpenUSD normalizer applies full transforms/units/up axis, indexed/inherited RGB, consistent per-vertex color collapse and handedness; rejects missing/conflicting colors, multiple meshes, instances/animation/holes. No topology splitting/repair. New focused smoke source covers transforms/indexing/mirroring/interpolation and invalid cases.
- [x] Standard build passed with direct OpenUSD link (consistent PRIVATE link signatures). Actual recovered history samples19906vertices/19904faces each pasted via real Windows clipboard;19 blocks/667loops/103678targets/19meshes/21joints computed.37,760,348-byte copied USD exactly matched exported file. Prior clipboard restored with sequence/data checks; target-app live paste remains untested.
- [x] Packaged alice2_usd_clipboard.exe behind existing launcher, prior binaries and config bytes preserved. UI screenshot validated, README/provenance/preview updated. No commits or shared-source mutations.
Files: new zUsdClipboard.h,zUsdClipboardInput.h/.cpp,usd_clipboard_input_smoke.cpp; sketch_stereotomy_batch_pattern.cpp,CMakeLists.txt. Evidence: webviewer exports/sterotomy/native/clipboard_app_test and usd_clipboard_test.


### 16 November 2026 — optional pattern input
- [x] Native BatchRequest accepts empty pattern path. Source-only preview and computation omit pattern mesh/color index/nearest lookup; paths equal base contours exactly with zero displacement. Metadata records patternPresent=false/effectiveAmplitudeMM=0; no fabricated nearest IDs or color mesh.
- [x] UI defaults missing pattern to none, adds Clear pattern, preserves latent amplitude and existing valid pattern selections until explicitly cleared. Clearing input invalidates old export. Clipboard source-only preparation works through existing callbacks.
- [x] Standard build passed. Source-only run1794826067122:19 blocks/667loops/103678targets/19meshes; closed/oriented/nondegenerate375990vertices. Missing-pattern-key startup preview passed. Pattern-restored run1794826084881 reproduces entire prior target block/joint arrays and display blocks including mesh geometry exactly. Both exported USD bytehashes match.
- [x] Same launcher now unique alice2_optional_pattern.exe; old binaries kept and production config bytes preserved. README/provenance/preview updated. No commits or source mesh edits.
Sources changed: BatchPipeline.cpp/.h and sketch_stereotomy_batch_pattern.cpp. Evidence: webviewer exports/sterotomy/native/optional_pattern_test.

### 16 November 2026 — explicitly directed open surface courses
- [x] Added reusable OpenSurface.h / OpenSurfaceSlicing.h: exact red-edge regions, validated rectangular quad grids, explicit per-region axes, average transverse/span sampling, fixed endpoints/source-column features, local surface normals and print frames. No source repair, caps or closed-edge invention.
- [x] Added separate native open-surface adapter in OpenSurfacePipeline.inl; compatible shared boundaries harmonize feature/span counts and aligned phases. Course/end-point transitions remain explicitly flagged. Optional blue-squared pattern and source-only zero displacement are retained. USD curves are nonperiodic; print meshes have capped course ends.
- [x] Added A/B direction previews and persistent source-fingerprinted choices in Alice2. New source geometry clears old choices. OBJ preparation accepts validated open grids while retaining boundary overlays and other geometry/color blockers.
- [x] Standard build passed. Actual source surface: 8 regions / 590 open courses / 60,624 targets / 8 print meshes. Independent source-path error <=1.21e-12 mm; all endpoints/features fixed. Eight compatible joints verified, three direction transitions flagged (1/2, 3/4, 6/7). Source-only targets equal base points exactly. Closed19 full target/display/mesh arrays identical to prior package; closed18 base/features/directions unchanged.
- [x] Surface print mesh audit: 285,780 vertices, all faces nondegenerate, closed and consistently oriented. Opt-in omission of entire float-collapsed optional wedge components tested; default closed behavior unchanged. Focused grid/sampling/OBJ/corner tests pass. Export hashes match native outputs; A/B callback and stale-signature invalidation verified.
- [x] Packaged unique alice2_open_surfaces.exe behind existing launcher. All previous binaries and current live input/settings bytes preserved. Separate Load surface example.cmd uses the supplied surface with confirmed choices, independent of the user's current input. Final A/B labels drawn explicitly for readability; packaged startup screenshot checked.
Evidence: webviewer exports/sterotomy/native/surface_test; package open_surfaces_provenance.json. No commits or shared original changes.

### 16 November 2026 — linear blue response for open/closed workflows
- [x] App now passes existing identity color response (Enabled=false), labels blue linear, and serializes {enabled:false,function:linear}; no native geometry/pattern phase algorithms changed.
- [x] Standard build passed; actual eight-region surface run1794851616198 retains590courses60624targets. All bases/features/directions/nearestIDs/axes/span phases exactly equal squared baseline.30181targets change; abs displacement=15*blue except2524 fixed targets zero. Export USD hash matches.
- [x] Updated eight print meshes pass finite/nondegenerate/closed/oriented audit (299334vertices). Screenshot labels verified. Unique alice2_open_surfaces_linear.exe packaged in ordinary and surface-example launchers; old binaries/config backups retained. Only color response config changed; current inputs/numeric settings/directions preserved.
Evidence: surface_test/linear_run.log, run1794851616198/linear_response_audit.json and corner_mesh_topology_audit.json, batch_framework/surface_linear_provenance.json. No commits/source mesh changes.

### 16 November 2026 — print-mesh face/float validity repair, paths unchanged
- [x] Added opt-in explicit triangulation of warped quads, selecting a nondegenerate float-coordinate diagonal. Noncoplanar sharp creases remain supported; coplanar overlap/degeneracy is rejected. No added vertices or rendered triangles. Face-range audit indices updated.
- [x] Optional corner wedges are checked for positive component volume and noncollapsed faces in both native float millimetres and exported float metres; invalid whole tiny wedges omitted. Enabled checks in closed and open batch routes. All path targets, bead widths/heights and source data are unchanged.
- [x] Standard build and focused corner smoke passed, including unchanged vertices/rendertriangle count after safe triangulation. Actual surface run1794854240263: pattern_targets exact against userrun1794852011654; exported USD parsed and matches audited float geometry. All8 meshes pass finite, nondegenerate, boundary/nonmanifold/winding and positive-component-volume checks in both precisions. Closed19run4248313 and closed18run4262752 pass USDfloat audits and path geometry/phase regression.
- [x] Surface totals:299334→299322 vertices;279877→317124 explicit faces;547656→547640 rendered triangles;28,741,546→29,369,019 USD bytes (~2.2%). Only two invalid tiny wedge components removed; warped-face tessellation is explicit.
- [x] Bounded shared-ring prototypes were tested and rejected: unrestricted changes distorted width/frame; conservative versions corrected only two points on the marked shoulder and did not justify approximation. Root's true3D union probe increased sample-course triangles over3x. No width/frame approximation or union dependency shipped; actual20mm bead overlaps/flat shoulder regions remain an explicit limitation.
- [x] Packaged alice2_mesh_validity.exe in both existing launchers; previous binaries retained, main/example config bytes and user cameras unchanged. Added isolated print-only/focused wireframe validation capture; final UIrun1794854498180 USD hash identical to audited output. README/provenance updated, no commits.
Changed source: CornerPrintMesh.h, BatchPipeline.cpp, OpenSurfacePipeline.inl, sketch_stereotomy_batch_pattern.cpp (validation hooks), tests/smoke/zspace_toolsets_corner_print_mesh.cpp. Evidence: surface_test and batch_framework/mesh_validity_provenance.json.

### 16 November 2026 — strict minimum resampling distance
- [x] Open and closed sampling enumerate feasible integer counts using actual adjacent base-point chords in double, native float millimetres and exported float metres. Minimum is strictly greater than half the target, with a numerical margin. Shared span classes intersect feasible counts; closed parity uses only admissible counts. Curved-span feasibility is not assumed monotone.
- [x] Fixed features, source sections and layer heights remain unchanged. Impossible fixed-feature/parity cases are preserved and explicitly reported through samplingMinimumComplete=false, review messages and USD metadata; no unconditional minimum guarantee. Displaced distances are audited separately.
- [x] Standard build and focused open/closed native tests passed: strict equality, bent curves, impossible fixed features/parity, shared caps and float storage. Actual surface590courses/43116targets minimum10.143102mm; closed19/18 minimum10.526276mm at target20mm. Independent geometry, feature, phase and exported mesh validity audits passed. Surface render triangles reduced to338044, vertices170550.
- [x] Final UI run1794855885399 targets and USD byte-identical to audited1794855708582. Packaged alice2_minimum_sampling.exe in both existing launchers, preserving old binaries and main/example configuration bytes and cameras. README/provenance include source list and evidence.
- [x] Current saved main source was separately tested against old and new binaries: both fail before sampling with ambiguous isolated red-band faces. This pre-existing input issue is documented; verified surface example remains available.
Evidence: batch_framework/minimum_sampling_provenance.json and surface_test/app/results/run_1794855708582, run_1794855717153, run_1794855730362. No commits or source-mesh edits.

### 16 November 2026 — adaptive paired target sampling
- [x] Add optional adaptive per-layer span counts with persistent identities, paired births/removals near fixed anchors, strict half-target minimum and jointly constrained endpoint layouts.
- [x] Preserve fixed features, native source sections/layer heights, linear blue response and shared-joint alignment; expose per-layer correspondence/events and transition markers.
- [x] Verify native tests, actual surface and closed18/19 outputs, fixed-mode regression, exported mesh validity and spacing improvement before packaging; preserve user settings/cameras/previous binaries.

Adaptive verification: reusable gap-first paired edits retain identities; actual event windows and survivor-motion bounds are audited. Zero-motion gap insertion/removal is preferred; necessary window edits plus relaxation stay within40mm at target20, outside-window relaxation within5mm. Endpoint layouts are exact and count trajectories anticipate their return. Non-improving spans select the fixed baseline; infeasible spans are explicitly reviewed. Source and layer geometry are unchanged.
Native adaptive, Pattern and open-slicing focused tests plus standard build PASS. Final surface run1794857733364:590courses41914targets,234pair events, min10.08317mm;19run1794857749874:667layers72990targets;18run1794857760551:665layers73368targets. Independent ID/sign/locality/minimum/feature/source/joint checks and native exported-float mesh audits PASS allthree. Surface rendered triangles329288 vs338044 fixed baseline. Final fixed-mode run1794857817378 geometry, colors, features and metadata exactly equal prior minimum build. One surface span and two spans in each closed fixture retain reviewed fixed sampling; two already-good surface spans retain fixed sampling because adaptation offered no improvement. Shared endpoint constraints may retain wider spacing; no claim that every interval equals20mm or that births/deaths have perfect one-to-one staggering.
Packaged unique alice2_adaptive_pairs.exe with both existing launchers, preserved config/camera bytes and old binaries. UI Adaptive toggle selects mode; Features / pair edits shows orange transition markers. Evidence: batch_framework/adaptive_sampling_provenance.json and final run audit JSON files. No commits.

### 17 November 2026 — RGB annotations and indexed RGBA USD import
- [x] Native OpenUSD normalization prefers authored vertexColors, then colorSet1, then displayColor; indexed float4/double4 RGBA is flattened and validated, preserving RGB exactly. Invalid selected color data fails explicitly. Existing ordered transforms, units, orientation and topology remain intact.
- [x] Independent green channel >0.9 seeds full longitudinal fixed-feature columns, with existing exact source-ID shared-joint propagation, for open and closed paths. Explicit green pins are not silently merged; closed green vertices outside longitudinal columns fail with a clear review error. Red boundaries and linear blue displacement remain independent. Adaptive sampling code unchanged.
- [x] RGBA normalization tests, native Pattern green propagation/full-blue pin tests, open green-column tests and standard build PASS. Actual clipboard5321vertices/5120quads: RGB exact and geometry/topology preserved. Original six-region topology is invalid for rectangular surface slicing; native UI correctly reports a non-rectangular quad disk, and no source repair was made.
- [x] Valid fixed-mode eight-region regression run1794922508367 retains590courses43116targets and all prior pattern geometry/feature/color fields exactly. Current user settings20/20/15 and adaptive=false preserved. Corrected input test waits for user approval to change only two red endpoints in a separate copy.
- [x] Packaged unique alice2_rgb_features.exe in both existing launchers, preserving configs, cameras, previous executables and original clipboard snapshot. Evidence: batch_framework/rgb_features_provenance.json; clipboard_test/normalized_rgb_audit.json; usd_clipboard_test/actual_rgba_audit.json; run1794922508367/independent_green_regression.json. No commits.

### 17 November 2026 — approved separate-copy RGB slicing test
- [x] Changed only R at source vertices52/54 from0 to1 in a normalized copy; G/B, geometry and topology unchanged. Original clipboard SHA D657... preserved.
- [x] Native grid/green-track analysis selected axes[0,1,0,0,0,0,0,0]; narrow strips use their long direction. Same corrected RGB mesh supplies stereotomy and pattern,20/20/15mm,linear blue,Adaptive OFF.
- [x] Actual packaged app run1794924318137:8blocks596courses42436targets8printmeshes. Independent audit verifies all126green source vertices as six continuous tracks,680 layer pins with zero displacement, blue response exact, min spacing10.03274895mm including exportfloat. All eight print meshes pass float topology/face/volume checks. Eight joins verified; three existing course-direction transitions remain reviewed.
- [x] Added isolated batch_framework/rgb_example and Load RGB example.cmd; existing configs/cameras unchanged. Computed RGB_print_paths_and_mesh.usda hash matches export. Evidence: rgb_example/verification.json and run independent audit files. No sampling changes, no commits.

### 17 November 2026 — ignore unused alpha in RGB slicing inputs
- [x] Removed alpha validation only from native float4/double4 color normalization. Alpha is unused; all RGB finite/range/index/topology checks remain. No geometry, green propagation, sampling or displacement changes.
- [x] Focused tests accept alpha2/3/negative/NaN with RGB unchanged and still reject invalid RGB. Standard build PASS. Actual current paste handler imports5321vertices5120faces; normalized mesh byte-matches independent current input normalization.
- [x] Fresh pasted current mesh computes8blocks596courses42436targets8printmeshes in run1794926368610 with20/20/15mm linear,Adaptive OFF; export hash matches. Existing three course-direction transition reviews remain.
- [x] Packaged unique alice2_rgb_alpha_ignored.exe in main/surface/RGB-example launchers, retaining previous binaries and exact config/camera bytes. User must reopen updated launcher for the new importer. Evidence: batch_framework/alpha_ignored_provenance.json and clipboard_test/alpha_ignored_audit.json. No commits.

## 2026-11-18 Harmonic and Topology slicer consolidation
- User requests remote-baseline layer generation with Harmonic and Topology only,
  retaining print-path sampling and TCP alignment. Report and approval precede push.
- Root handles local Alice2 integration and native verification. Toolsets changes
  are isolated on codex/slicer-sampling-tcp at build/worktrees/slicer-sampling-tcp,
  based on refreshed origin/slicer 3dbb30b8.
- Preserve the continuity runtime and stereotomy workflows. Existing tracked Alice2
  experiments are saved in stash 54dd5a4b82e6501814fd7cdad12002d505094470.
- Expected files are slicer UI/settings/verification, Core USD IO build wiring,
  and Toolsets sampling/seam/TCP post-processing with focused regression checks.
- Build through alice2/build_with_zspace.bat with the isolated Toolsets checkout,
  native OpenUSD and TetGen, output beneath build_seam_side/harmonic-topology.
- Check both methods, input units, independent inner spacing, outer junctions,
  opening-side seam continuity, substrate/top TCP indexing, normals/heights, export,
  repeatability, retained runtime hashes and final local diffs.
- Status implementation and verification in progress. Combined WASM build was
  attempted and requires the missing Core OpenUSD wasm32 SDK.
- Native verification complete: standard build succeeds and all23 registered
  tests pass. Both methods export the supplied example_facetags_3-6.usda model.
  At8mm spacing, Harmonic has61printedlayers/16395targets/244junctionmarkers,
  Topology65printedlayers/17719targets/260junctionmarkers. Measured TCP heights
  are5.8766..31.9897mm and6.7389..23.7294mm respectively.
- Real Alice2 saved-F1 screenshots verify the two method buttons, sampled targets,
  FaceTag junctions and the rectangular TCP-aligned print mesh. Original six
  reference executable/DLL SHA-256 hashes match the pre-change values.
- Launcher now selects build_seam_side/harmonic-topology. Default build output
  stays under build_seam_side and discovers the local review Toolsets checkout.
  Stereotomy source/build directories remain preserved.
- Remote generic Core USD IO uses stable TDP_printmesh/TDP_printpath prim names.
  The prior displayName metadata is absent with this remote IO implementation.
- Pending approval report. Source edits remain uncommitted. Browser runtime
  verification requires a Core OpenUSD wasm32 SDK that is unavailable locally.

## 2026-11-18 Compare slicer runtime speed
- User requests a timing benchmark for the exact shared example_facetags_3-6.usda.
- Root benchmarks the current two-method runtime, the previous launcher runtime
  under review-build, and the retained bin_continuity reference.
- Use identical input,20OpenMPthreads, normal method defaults, sequential
  executions and three repeats for Harmonic and Topology. Record application
  stage wall times, total pipeline time, layer counts and binary hashes.
- Preserve the user's running viewer and all binaries. Benchmark evidence goes
  beneath build_seam_side/harmonic-topology/benchmarks. No source/build change
  is needed for the initial measurements.
- Status benchmarking and seam-alignment cost diagnosis in progress.
- User narrowed the benchmark to Toolsets origin/slicer. Refreshed remote head
  is3dbb30b8bd30c9e24b730b0ae384dabf9303f92d. Main comparison is this clean
  detached source against published d11e47e4202884f156e574e65643c1c170e60407.
- Build matching native benchmark callers against each Toolsets interface,
  reusing identical Core DLLs/OpenUSD/TetGen and Release compiler settings.
  Run each method sequentially at20threads,3repetitions. Record complete
  slicing/postprocess/printmesh stages and output sizes with the input hash.
- Earlier comparison with retained application runtimes is supplementary.
- Benchmark complete. Refreshed slicer3dbb30b8 vs currentd11e47e4, identical
  supplied USD/shared dimensional settings/CoreDLLs/OpenUSD/TetGen, Release,
 20threads and3sequential fresh-process runs for each method/version.
- Median Harmonic20.643s ->30.530s (1.48x); Topology6.905s ->22.544s (3.26x).
  SDF field medians are1.352/1.447s and0.472/0.478s respectively.
- Separate current profiles attribute26.144/30.018s (87.1%) Harmonic and
 21.466/22.541s (95.2%) Topology to seam alignment. Both select reversed
  direction after many candidate searches. Harmonic performs78451inner-arc
  searches and52756point mappings; Topology performs74301inner-arc searches.
- Output sizes differ due sampled-path and substrate/TCP corrections:
  Harmonic62->61pathlayers,23348->16395targets; Topology66->65layers,
 25366->17719targets. Input section counts and shared authored settings match.
- Evidence is under build_seam_side/harmonic-topology/benchmarks/
 20261118-190056/toolsets-comparison/results/report.txt and raw JSON/logs.
  All original six reference executable/DLL hashes and the input hash match.
  Product code/binaries remain at the published versions.
