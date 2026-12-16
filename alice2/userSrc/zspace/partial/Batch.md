# Native assembly slicing

Build Alice2 with `ALICE2_WITH_ZSPACE_CORE=ON` and `ALICE2_PARTIAL_LAYER=ON`. Use the matching batch-production Toolsets checkout with USD I/O and TetGen enabled. The optional Toolsets target `AssemblyIO` converts a completed assembly to per-block Grasshopper stages. The slicer and viewer run without Python.

## Project layout

Use a prepared project containing `job.json`, `solver/{Topology,Harmonic}/Bxxx/input.usda` and, for Grasshopper conversion, `inputs/Bxxx.usda`. These define the part frames, tagged wall strips, cap geometry, colors, seams and shared sampling constraints. The current assembly entry point targets blocks 000 through 026. Keep the snapshots and job description together.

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

## Experimental Harmonic height balancing

Add `"harmonicHeightBlocks": [3, 4, 16]` inside the existing `settings` object of a prepared job to select the three tested blocks. Omit the key to keep the existing solver settings. Topology ignores it. A selected block using partial layers is rejected.

This option mixes 35% of the standard equalised field with 65% of a harmonic solve constrained by normalized side-wall rail length. Cap values stay fixed. The rail coordinates extend to additional vertices on the side quads before the volume solve. The body layer budget uses the upper median rail length. Extensions use the geometric mean of the shortest and longest rails. The pitch converts the length to intervals. Budgets only increase and always in pairs to preserve pattern parity. The bed transition uses three times its usual span. Extension seating keeps the first chord one pitch above its receiving trajectory.

Regenerate connected parts together when producing a complete assembly. Changing extension counts can change station budgets on adjacent walls. In the 2 mm study, blocks 011 and 026 require updated counts. The three-block study is for inspection only. Check the exported height distribution and actual process limits before use.
