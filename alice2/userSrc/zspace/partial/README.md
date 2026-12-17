# Interactive partial courses

Build this sketch against the matching zspace_toolsets slicer branch. Rebuild the library and the sketch together when the settings structure changes. The application uses C++ throughout.

Import a V3 StackedJob USDA and select Topology or Harmonic. Keep the authored body rails and face labels. The Harmonic field uses tetrahedral gradients, while the drawing editor still uses authored rails to identify faces and return locations.

- Press u for the body drawing and Shift+U for the extension after slicing it. Use J and L to select a division, then Apply. The companion .insertion-curves.json stores the drawing.
- Press G on an unpinned Harmonic drawing to switch between the nominal field levels and dynamic scheduling. Set ALICE_HARMONIC_FIXED_LEVELS=0 to start in dynamic mode. An explicit positive slicer:PrintLayerCount takes precedence.
- Press k or K to inspect the display modes, H for deposited heights and N for axes. Use the arrow keys in the path views. The height summary uses the input LayerSpacing.
- If an offset leaves the relaxed Harmonic chart, the sketch retries the same geometry and schedule with the initial UV chart. The log records the miss and the status identifies the chart in use.

## Regression run

Set ALICE_STACKED_INPUT to the input file, ALICE_STACKED_METHOD to topology or harmonic, and ALICE_BRACE_TEST=1 for a braced preview. ALICE_SLICE_TIMING=1 logs the stages. ALICE_TEST_EDITORS=1 checks that both editors open on jobs with an extension. ALICE_TEST_PROFILES can name a file for the generated profile vertices in millimetres. Compute time includes the print mesh and excludes writing the test files.

The preview does not certify support or clearance. Inspect narrow partial gaps and transitions before fabrication.
