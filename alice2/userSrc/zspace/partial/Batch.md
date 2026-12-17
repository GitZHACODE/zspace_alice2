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

## Prepare planar interfaces

Build the Toolsets AssemblyCaps target. Run `AssemblyCaps source_project new_project` on the packed assembly before either slice. Supply job.json with the original rings, features and joints, solver/Bxxx/input.usda and inputs/Bxxx.usda. The converter reads the project's single-line USDA arrays and preserves the original side strips and their attributes. It writes a separate project. Use that new root in both slice commands and AssemblyIO. The conversion is an offline geometry step. Both slicers use the same quad model and the viewer reads the corrected snapshot.

The shared body-to-extension plane is fitted through the two ends of the bearing chord. The transition is distributed over the last body rows and the extension rows, preserving the exterior end. Joints share vertex coordinates. Where two neighbours meet a column, the two sloping panels flank a separate planar strip in contact with their extension walls. The cap generator finds a common subdivision for the two ends, keeps the creases and turns each coarse triangle into three quads. It requires a packed ring layout with even panel boundaries. This preparation is independent of Harmonic's field solve.

For the final body courses the registered positions and normals blend toward the contact planes. The entire terminal bead width is checked against adjacent planes. On the first extension chord both tracks contract together at the ends to stay on the finite printed arms. The middle gap remains open. The first TCP axis reaches its measured foot at the requested pitch. Subsequent chord axes blend to the final cap normal, with local height projected on the new axis at each course.

Use O followed by Q for the individual input pieces, X for the last body course, E for the first extension and Z for the final course. N shows TCP axes. A cap is a geometric interface. The deposited paths still contain the designed openings and do not fill a solid face.

## Inspect a block

Use k and Shift+K to move forward and backward through ten views. The order is input with course, input mesh, all paths, full print mesh, sampled course, raw zero contour, solver SDF, solver width, print height and FaceTags. The input views load the actual solver snapshot, including the original quads and cap tags. Keep the solver folder alongside the run. The assembly files do not store tetrahedra or tracing curves.

| Keys | Action |
| --- | --- |
| T, H | Select Topology or Harmonic |
| [ and ] | Previous or next available block |
| A | Return to assembly |
| L | Enter or leave the course inspector |
| k, Shift+K | Next or previous view |
| Up, Down | Next or previous course |
| U, I | Move by ten courses |
| X, E, Z | Last body, first extension, last overall |
| O, B | Input mesh or input edges with selected path |
| Q | In either input view cycle both parts, body, extension when available |
| P, M, N, S | Path, mesh, normals and accumulated courses |
| F, Y | Combined UV path field and solver width |
| G, V | Print height and local FaceTags |
| C | Toggle solver contour overlay or full print mesh edges |
| R | Recompute the current selection in a new directory |

Hover on a height or FaceTag plot to inspect the closest TCP. These views project the exported targets without evaluating a distance field. There is no post-routing SDF or automatic coverage panel. The raw contour and UV views share one on-demand raster per selected course. The UV replay uses the stored solver inputs before outer pattern displacement. Legacy records only provide the uninterrupted wall field. A partial course uses the parent chart with a continuous brace. The full course includes the staggered brace opening.

## Combined fields

Both methods register shared stations on the uninterrupted UV wall contours. The routing pass uses the original Toolsets path, track and width kernels on the same lattice around the brace and seam. Those tiles include the wall boundaries. The remaining wall arcs keep their registered samples. The nominal return geometry supplies station order and guide positions. The combined zero contour determines the slot lips and brace samples. Straight returns include the wall junctions, while partial returns reuse their wall endpoints.

The default settings.amplitude is 2 mm. The signed outer-wall offset alternates by station and course, weighted by the square of the blue channel. Explicit job values override the default.

The optional settings.braceWidth is the printed width of one brace pass in mm. It defaults to settings.width. The width field shows geometric ownership before material selection. A routed brace retains the specified brace width at mixed-width wall junctions. The first extension chord sits on the two actual return arms, with stations redistributed around the opening. Pattern displacement still applies only to the outer wall after field extraction.

Rebuild the app and regenerate the layer records to use the composite maps. The inspector reconstructs the field from saved UV boundary coordinates, segment width IDs, slot and rib guides, trim fraction and widths. F shows the solver field, Y shows width ownership, and C toggles the zero crossings. D and W use final projected TCPs, including the postprocessing. The layer reader accepts the earlier wall-only format. The exporter accepts an optional block number as its third argument for a single-block job.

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
