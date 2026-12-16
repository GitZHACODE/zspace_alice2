# Native assembly slicing

Build Alice2 with `ALICE2_WITH_ZSPACE_CORE=ON` and `ALICE2_PARTIAL_LAYER=ON`. Use the matching batch-production Toolsets checkout with USD I/O and TetGen enabled. The optional Toolsets target `AssemblyIO` converts a completed assembly to per-block Grasshopper stages. The slicer and viewer run without Python.

## Project layout

Use one input snapshot per block at `solver/Bxxx/input.usda` plus `job.json`. The two methods read the same input. For older projects the loader next looks for `solver/Topology/Bxxx/input.usda`, then for the requested method's snapshot. Keep the existing `inputs/Bxxx.usda` for Grasshopper conversion. The current assembly entry point targets blocks 000 through 026.

From the project root, with the executables on PATH, choose a new output directory for each run.

```powershell
$env:OMP_NUM_THREADS = '2'
alice2.exe --slice-assembly run . run01/Topology Topology
alice2.exe --slice-assembly run . run01/Harmonic Harmonic
AssemblyIO.exe . run01
$env:ALICE_ASSEMBLY_ROOT = (Resolve-Path ./run01).Path
alice2.exe
```

To export just one block, append its number to the slice command. The initial solve still builds the global station and pattern assignments. Skip the full Grasshopper conversion for a subset.

Each method writes a world-space `Assembly_original.usdc`, local `Bxxx.usdc` stages and `Bxxx.layers` inspection records. Keep them from the same run. Full batches also write `joints.csv`. Use `section_times.csv` for per-part timing. Thread seconds sum work across threads and can exceed wall time.

For Grasshopper read `USDA/Bxxx/<method>/output.usda`. It contains the root prim `/TDP_printpath`. The corresponding input stage only contains the design data.

## Inspect a course

| Keys | Action |
| --- | --- |
| T, H | Select Topology or Harmonic |
| [ and ] | Previous or next available block |
| A | Return to assembly |
| L | Toggle course inspection |
| J, K | Move by one course |
| U, I | Move by ten courses |
| E | Jump to the first extension course |
| P, M, N, S | Path, mesh, normals and accumulated courses |
| F | Unfolded wall SDF and contours before routing |
| D, W, B | Final path SDF, nearest width and paired maps |
| G, V | Print height and face tags |
| C | Toggle path traces on the maps |
| R | Recompute the current selection in a new directory |

Hover over a path map to inspect the nearest TCP. Distances, heights and widths are in millimetres. The final maps include routed returns and openings. A constant print width gives a uniform nearest-width field. The UV view shares the parent section for partial courses. Neither map is a volumetric harmonic potential.

## Harmonic streamlines

Harmonic uses a bidirectional side-wall gradient walk by default. Set `settings.flowRadius` in millimetres (default 22) and `settings.flowWeight` in (0,1] (default 0.85). To restrict the correction to selected bodies and their extensions, set `settings.harmonicHeightBlocks` to their integer IDs. An explicit empty list retains the uncorrected scalar field. Topology ignores these options.

The solver measures arc lengths to both caps, smooths the change in log odds against the equalized field and solves a second volume field with fixed caps. It uses the geometric mean of the area-weighted 2nd and 98th length percentiles divided by pitch. Set a part's optional `layerParity` to 0 or 1 for an externally imposed even or odd interval count. With no override the assembly recomputes joint budgets and pattern phases after solving. Rebuild all connected parts when counts change.

### Inputs without wall columns

For a Harmonic-only job, provide `guides` on each part as one world-space polyline per physical FaceTag boundary in cyclic `features` order. Each line has two or more XYZ triples from bottom to top. There is no requirement that these points coincide with mesh vertices. The `features` indices refer to the cyclic `blue` sample array. Include the existing frame, contact, bracing, seam and pattern metadata. The `rim` and `rows` fields can be omitted in this format. Legacy jobs derive the boundary curves from the feature entries of the existing rings. Retain those rings and the original aligned quads in dual-method jobs for Topology.

The Harmonic solve consumes the closed tagged mesh. It reconstructs section rims from the actual isosurface boundary, using the design curves only for tag registration. It orders the resulting arcs and samples them in 3D. The dense UV boundary drives the wall SDF. This assumes a single simple wall loop per section. Author cap classes and boundary curves explicitly for new geometry. A legacy synthetic quad fan on a cap can overlap on concave sections. The volume adapter triangulates that fan's oriented perimeter in memory and preserves the junction chord when feasible. Side quads and the input USD are untouched.

### Diagnostics

Inspect `section_times.csv` for complete seed counts, failed walks, covered wall area, length percentiles and time spent on the correction. A failed interior seed adds no data term to the smoothing system. The solve rejects empty or singular constraints. Small interior level shifts used to recover degenerate marching sections appear in the solver log. Verify nonpositive projections in the terminal output, and use `joints.csv` for count and pattern checks. These diagnostics do not qualify the geometry for fabrication.

The default Harmonic bed transition spans six bead widths, capped by the available intervals. The uncorrected control and Topology use two widths. All three use only the bed outline and the direction between cap centroids for bed registration.

To test independence from aligned rings, run a shared project with explicit `guides` and `ALICE_DUMP_TARGETS=1`. Use PowerShell 7 and the same executable and thread settings for the comparison. The test copies the shared mesh files to a new directory, removes `rim` and `rows`, then compares all target, layer and joint files by SHA-256.

```powershell
./alice2/tests/check_harmonic_guides.ps1 -Alice ./alice2.exe -Project ./project -Reference ./run01/Harmonic -Output ./no-rings
```
